"""Emulated RP2350 subset: memory map for DMA, a DMA engine with chaining + read ring,
and a cycle-accurate interpreter for the PIO program captured from @rp2.asm_pio."""
import collections, json, os, struct, threading, time

DMA_BASE, PIO0_FDEBUG, PIO0_TXF0 = 0x50000000, 0x50200008, 0x50200010
PIO0_SM0_SHIFTCTRL = 0x502000D0
ALIAS_XOR, ALIAS_SET, ALIAS_CLR = 0x1000, 0x2000, 0x3000     # atomic register aliases (write-only here)
TXSTALL_SM0 = 1 << 24
FJOIN_TX, FJOIN_RX = 1 << 30, 1 << 31
SHIFTCTRL_INIT = FJOIN_TX | (1 << 19) | (1 << 17)       # what init sets for pulsegen: JOIN_TX, SHIFT_RIGHT, autopull


class PIOProg:
    def __init__(self, opts):
        self.opts, self.instrs, self.labels, self.wrap_target, self.wrap = opts, [], {}, 0, None
        self.delays = {}                                  # instruction index -> delay cycles ([n] in the program)

    def emit(self, ins):
        self.instrs.append(ins)

    def label(self, name):
        self.labels[name] = len(self.instrs)


class SMEmu:
    def __init__(self, prog, hw):
        self.prog, self.hw = prog, hw
        self.pc, self.osr, self.osr_cnt, self.x, self.fifo = 0, 0, 32, 0, []
        self.cleared_at = 0                             # cycle of the last 'irq clear 4'
        assert prog.opts.get("autopull") and prog.opts.get("pull_thresh") == 32
        assert all(prog.instrs[i][0] in ("irq", "wait") for i in prog.delays), "delays modelled on irq / wait only"

    def _next(self):
        self.pc = self.prog.wrap_target if self.pc == self.prog.wrap else self.pc + 1

    def next_tick(self, c):
        """First start-grid tick at or after cycle c: SM1 executes 'irq 4' at grid_origin + k * grid."""
        g, o = self.hw.grid, self.hw.grid_origin
        assert g, "the PIO program waits for IRQ 4 but no grid SM runs (HW.grid unset)"
        return o if c <= o else o + -(-(c - o) // g) * g

    def run(self, rec=None):
        P, hw = self.prog, self.hw
        while True:
            op = P.instrs[self.pc]
            if op[0] == "out":
                _, dest, n = op
                if self.osr_cnt >= 32:                       # autopull
                    if not self.fifo:
                        return                              # starved (TXSTALL)
                    self.osr, self.osr_cnt = self.fifo.pop(0), 0
                v = self.osr & ((1 << n) - 1)
                self.osr >>= n                               # SHIFT_RIGHT
                self.osr_cnt += n
                if dest == "pins":
                    hw.out = v & ((1 << len(P.opts["out_init"])) - 1)   # only OUT_COUNT pins are written
                    if rec is not None:
                        rec.append((hw.cycle, v))
                elif dest == "x":
                    self.x = v
                else:
                    raise NotImplementedError(dest)
                hw.cycle += 1
                self._next()
            elif op[0] == "jmp":
                _, cond, tgt = op
                t = P.labels[tgt]
                if cond is None:
                    hw.cycle += 1
                    self.pc = t
                elif cond == "not_x":
                    hw.cycle += 1
                    if self.x == 0:
                        self.pc = t
                    else:
                        self._next()
                elif cond == "x_dec":
                    if t == self.pc:                         # tight countdown: x + 1 cycles
                        hw.cycle += self.x + 1
                        self.x = 0xFFFFFFFF
                        self._next()
                    else:
                        hw.cycle += 1
                        nz = self.x != 0
                        self.x = (self.x - 1) & 0xFFFFFFFF
                        if nz:
                            self.pc = t
                        else:
                            self._next()
                else:
                    raise NotImplementedError(cond)
            elif op[0] == "irq":
                _, mod, idx = op
                assert mod == "clear" and idx == 4, "SM0 only clears IRQ flag 4"
                self.cleared_at = hw.cycle
                hw.cycle += 1 + P.delays.get(self.pc, 0)
                self._next()
            elif op[0] == "wait" and op[2] == "irq":
                # WAIT 1 IRQ 4 after 'irq clear 4' at cycle c0: the flag is set at the end of each tick cycle T (a tick
                # in the clear's own cycle wins), so the wait retires in cycle T + 1 for the first T >= c0, or at once
                # if that is already past; then its delay cycles (RP2350 datasheet 11.4.3.2 WAIT, 11.4.11 IRQ)
                _, pol, _, idx = op
                assert pol == 1 and idx == 4
                done = max(hw.cycle, self.next_tick(self.cleared_at) + 1)
                hw.cycle = done + 1 + P.delays.get(self.pc, 0)
                self._next()
            elif op[0] == "wait":
                _, pol, src, idx = op
                assert src == "pin" and idx == 0
                # The emulator samples GP17 directly, so a trigger wait ends 2 clocks after the edge (wait 0,
                # wait 1).  Silicon adds the 2-flop input synchroniser, about 4 clocks in all (MANUAL 8).
                hw.cycle = hw.wait_level(pol, hw.cycle) + 1
                self._next()
            else:
                raise NotImplementedError(op)


class Hardware:
    def __init__(self):
        self.lock = threading.RLock()
        self.regions, self.next = [], 0x20000104
        self.dmas, self.pins = {}, {}
        self.out, self.cycle, self.sm, self.stalled = 0, 0, None, True
        self.grid, self.grid_origin, self.grid_period = None, 0, None    # start grid (firmware IF_HZ): PIO0 SM1
        self.txstall = True                           # PIO0 FDEBUG TXSTALL for SM0: sticky, write 1 to clear
        self.sm_on, self.sm_inits = False, 0          # SM0 enabled; how often out_init has driven the pins low
        self.shiftctrl, self.fifo_dirty = SHIFTCTRL_INIT, False
        self.thread, self.abort_flag, self.data_ch = None, False, None
        self.dma_log = collections.deque(maxlen=64)   # ("en", ch, EN) / ("trigger", ch) / ("abort", ch), in order
        self.passes, self.pass_count, self.trig_rises = [], 0, []
        self.max_record, self.pass_sleep = 6, 0.0003
        self.trig_period, self.trig_high, self.trig_phase = 3_000_000, 1500, 777_777
        self.dump_path, self.run_end = None, 0         # run_end: cycle at which the last DMA chain ended
        self.modes = {}                               # GPIO -> "in" / "out", as the firmware last set it up
        self.supply5v = True                          # +5V on J4 (the timing board's logic supply); False: USB only
        self.oe_checks = []                           # (pins played, out) each time the firmware released GP16
        self.sr_shift, self.sr_out = 0, None          # two daisy-chained 74HC595 on GP21 (SER), GP22 (SRCLK), GP26 (RCLK):
                                                      # 16 bits, the low byte in U3 (audio filter), the high byte in the
                                                      # chip behind U3's QH' (receiver attenuators)

    def pin_write(self, pid, v):
        old = self.pins.get(pid, 0)
        self.pins[pid] = v
        if pid == 22 and v and not old:               # SRCLK rising edge: shift SER in
            self.sr_shift = ((self.sr_shift << 1) | self.pins.get(21, 0)) & 0xFFFF
        elif pid == 26 and v and not old:             # RCLK rising edge: latch to the outputs
            self.sr_out = self.sr_shift
            self.dump()
        elif pid == 16 and v != old:                  # OE_N: the tests read the buffer enable from the dump
            self.dump()

    def oe_released(self, released):
        """GP16 switched to an input (OE 1's +5V check) or back to an output: the tests read what the lanes held then."""
        if released:
            self.oe_checks.append(self.out)
        self.dump()

    def starve(self):
        """SM0 is waiting on an empty TX FIFO: TXSTALL is set (again)."""
        self.stalled = self.txstall = True

    # ---- trigger input (periodic pulses) ------------------------------------------------------
    def level(self, c):
        return int(c >= self.trig_phase and (c - self.trig_phase) % self.trig_period < self.trig_high)

    def wait_level(self, pol, c):
        if self.level(c) == pol:
            return c
        if pol == 1:
            k = max(0, -(-(c - self.trig_phase) // self.trig_period))
            r = self.trig_phase + k * self.trig_period
            self.trig_rises.append(r)
            return r
        k = (c - self.trig_phase) // self.trig_period
        return self.trig_phase + k * self.trig_period + self.trig_high

    # ---- memory ---------------------------------------------------------------------------------
    def addressof(self, obj):
        for base, o in self.regions:
            if o is obj:
                return base
        base = (self.next + 15) & ~15
        base += 0x30                                        # deliberately not 4 kB aligned
        self.regions.append((base, obj))
        self.next = base + len(obj) + 64
        return base

    def _find(self, a):
        for base, o in self.regions:
            if base <= a < base + len(o):
                return o, a - base
        return None, None

    def read32(self, a):
        o, off = self._find(a)
        if o is not None:
            return struct.unpack_from("<I", o, off)[0]
        if a == PIO0_FDEBUG:
            return TXSTALL_SM0 if self.txstall else 0
        if a == PIO0_SM0_SHIFTCTRL:
            return self.shiftctrl
        raise AssertionError("mem32 read of an address the emulator does not model: %#010x" % a)

    def write32(self, a, v):
        v &= 0xFFFFFFFF
        o, off = self._find(a)
        if o is not None:
            struct.pack_into("<I", o, off, v)
        elif a == PIO0_FDEBUG:
            if v & TXSTALL_SM0:                             # write 1 to clear; set again at once while starved
                self.txstall = self.stalled
        elif a == PIO0_SM0_SHIFTCTRL:
            if (v ^ self.shiftctrl) & (FJOIN_TX | FJOIN_RX):   # changing the join flushes both FIFOs
                if self.sm is not None:
                    self.sm.fifo.clear()
                self.fifo_dirty = False
            self.shiftctrl = v
        elif a == PIO0_SM0_SHIFTCTRL + ALIAS_XOR:           # the atomic aliases: flip, set or clear the bits written
            self.write32(PIO0_SM0_SHIFTCTRL, self.shiftctrl ^ v)
        elif a == PIO0_SM0_SHIFTCTRL + ALIAS_SET:
            self.write32(PIO0_SM0_SHIFTCTRL, self.shiftctrl | v)
        elif a == PIO0_SM0_SHIFTCTRL + ALIAS_CLR:
            self.write32(PIO0_SM0_SHIFTCTRL, self.shiftctrl & ~v)
        else:
            raise AssertionError("mem32 write of an address the emulator does not model: %#010x" % a)

    # ---- DMA ------------------------------------------------------------------------------------
    def trigger(self, data):
        self.abort(1 << data.channel)
        c = data.ctrl
        assert self.sm_on or self.grid, "SM0 must be running before the DMA feeds it (with the start grid, start() "\
                                       "enables it right after)"
        assert data.write == PIO0_TXF0 and c["treq_sel"] == 0 and c["size"] == 2, "data: 32-bit writes to TXF0 on DREQ 0"
        assert c["inc_read"] and not c["inc_write"], "data: read address increments, write address fixed"
        ctrl = self.dmas[c["chain_to"]]
        k = ctrl.ctrl
        assert ctrl is not data and ctrl.write == DMA_BASE + 0x40 * data.channel + 0x3C and ctrl.count == 1, \
            "control: one word per chain into the data channel's AL3_READ_ADDR_TRIG"
        assert k["ring_size"] == 12 and not k["ring_sel"] and k["size"] == 2, "control: 4 kB read ring"
        assert k["inc_read"] and not k["inc_write"], "control: steps through the list, fixed write address"
        assert k["chain_to"] == ctrl.channel and k["treq_sel"] == 0x3F, "control: unpaced, chains to itself (no chain)"
        assert c["enable"] and k["enable"], "CTRL.EN clear on the data or control channel: start() must enable both"
        self.passes, self.pass_count, self.trig_rises = [], 0, []
        self.stalled, self.abort_flag, self.data_ch = False, False, data.channel
        self.thread = threading.Thread(target=self._run, args=(data, ctrl), daemon=True)
        self.thread.start()

    def _run(self, data, ctrl):
        """One pass per turn; CTRL.EN is looked at between passes (a pass is atomic here).  Data EN = 0: the channel
        pauses, BUSY, until it is aborted.  A chain trigger into a control channel with EN = 0, or a re-arm of a data
        channel with EN = 0, is ignored and the chain ends (the TX FIFO may then still hold words on silicon)."""
        rd = data.read
        while not self.sm_on and not self.abort_flag:       # start grid: start() enables SM0 after the DMA trigger
            time.sleep(0.0002)
        while not self.abort_flag:
            if not data.ctrl.get("enable"):                         # paused: no transfers until an abort
                time.sleep(0.0002)
                continue
            with self.lock:
                words = [self.read32(rd + 4 * i) for i in range(data.count)]
                self.sm.fifo.extend(words)
                rec = []
                self.sm.run(rec)
                self.pass_count += 1
                if len(self.passes) < self.max_record:
                    self.passes.append(rec)
                if not data.ctrl.get("enable"):
                    continue                                        # EN cleared mid-pass: paused before its end
                entry = None
                if ctrl.ctrl.get("enable"):                         # data's CHAIN_TO starts the control channel
                    entry = self.read32(ctrl.read)                  # control channel: 1 word per chain
                    size = 1 << ctrl.ctrl["ring_size"]
                    ctrl.read = (ctrl.read & ~(size - 1)) | ((ctrl.read + 4) & (size - 1))
            if entry == 0:                                          # null trigger: chain ends
                break
            if entry is None or not data.ctrl.get("enable"):        # trigger ignored (EN = 0): chain ends
                self.fifo_dirty = True
                break
            rd = entry
            time.sleep(self.pass_sleep)
        if not self.abort_flag:
            self.run_end = self.cycle
            try:
                self.dump()                                         # the final dump first, then the stall
            finally:
                self.starve()                                       # the firmware sees (and reports DONE)

    def abort(self, mask):
        """DMA.active(0), once rp2.DMA.active has checked that no channel involved still has EN set (RP2350-E5).
        Only aborting the data channel stops the chain at once (a paused data channel stays BUSY until then)."""
        t = self.thread
        if t is None or not t.is_alive():
            self.thread = None
            return
        if not mask & (1 << self.data_ch):
            return
        self.abort_flag = True
        t.join()
        self.thread = None
        self.fifo_dirty = True                        # on silicon the TX FIFO still holds words of the next state
        self.dump()

    def busy(self):
        return self.thread is not None and self.thread.is_alive()

    def dump(self):
        """Write the state for the tests.  The DMA thread and the main thread (GP16, RCLK, sm.put) both dump: the
        lock keeps them from replacing each other's temporary file."""
        if not self.dump_path:
            return
        with self.lock:
            with open(self.dump_path + ".tmp", "w") as f:
                json.dump({"passes": self.passes, "pass_count": self.pass_count, "pins": self.out,
                           "oe_n": self.pins.get(16), "trig_rises": self.trig_rises[:10], "cycle": self.cycle,
                           "audio": None if self.sr_out is None else self.sr_out & 0xFF,
                           "rxatt": None if self.sr_out is None else self.sr_out >> 8, "sr16": self.sr_out,
                           "sm_inits": self.sm_inits, "run_end": self.run_end, "modes": self.modes,
                           "oe_checks": self.oe_checks}, f)
            os.replace(self.dump_path + ".tmp", self.dump_path)


HW = Hardware()
