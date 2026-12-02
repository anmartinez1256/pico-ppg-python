"""spi_emu.py - a model of the SPI slave that firmware/spi_link.py builds, so the real SpiLink runs on the PC.

load_spilink() imports firmware/spi_link.py (with firmware/spi_frame.py) against a stand-in rp2 module:
  - @asm_pio records each PIO program and checks its options (set_init whenever set() drives pins, out_init
    whenever out / mov drive pins, 32 instructions per PIO block);
  - StateMachine runs a program one instruction per clock against the pins, which it sees through the 2-clock
    input synchroniser (jmp, wait, in, out, mov with reverse / invert, set, pull / noblock, autopush, autopull);
  - DMA moves bytes between memory (the regions of tests/mocks/hw.py) and the PIO FIFOs with DREQ pacing,
    read / write rings, chaining, and the RP2350 endless count, and checks that each FIFO address goes with
    its DREQ and that a channel's CTRL.EN is clear before it is aborted (RP2350-E5; EN = 0 pauses it).
Master: an SPI mode-0 master with py-spidev's xfer2(), so transport.SpiTransport drives the real SpiLink
through it.  Time is in PIO clocks: `half` clocks per SCK half period (75 = 1 MHz at 150 MHz; 16 is harder on
the programs than the ~1 MHz the firmware is meant for).  Chip(bits=False) replaces the two state machines by
byte-level stand-ins (same FIFOs and DMA, much faster) for tests that move a lot of data.
This checks the logic, not the silicon: pad delays, slew and real DMA latency are not modelled."""
import importlib.util, os, sys, types

HERE = os.path.dirname(os.path.abspath(__file__))
ROOT = os.path.dirname(HERE)
if os.path.join(HERE, "mocks") not in sys.path:
    sys.path.insert(0, os.path.join(HERE, "mocks"))
import hw
if HERE not in sys.path:
    sys.path.insert(0, HERE)
import support

support.install_micropython_time(overwrite=False, machine=None)     # time.ticks_ms, sleep_ms ... where still missing

M32 = 0xFFFFFFFF
PIO_BASES = (0x50200000, 0x50300000, 0x50400000)
PIN_SPI = (18, 19, 27, 28)           # MOSI, SCK, MISO, CS (firmware/main.py make_link)
_CUR = [None]                        # the Chip that rp2.StateMachine / rp2.DMA build into


# ---- @rp2.asm_pio ----------------------------------------------------------------------------------------------
class Prog:
    def __init__(self, name, opts):
        self.name, self.opts, self.ins, self.labels, self.wrap_target, self.wrap = name, opts, [], {}, 0, None


_ASM_DEFAULTS = dict(out_init=None, set_init=None, sideset_init=None, side_pindir=False, in_shiftdir=0,
                     out_shiftdir=0, autopush=False, autopull=False, push_thresh=32, pull_thresh=32, fifo_join=0)
_SYMBOLS = dict(pins="pins", x="x", y="y", null="null", isr="isr", osr="osr", pindirs="pindirs", pc="pc",
                pin="pin", gpio="gpio", not_x="not_x", x_dec="x_dec", not_y="not_y", y_dec="y_dec",
                x_not_y="x_not_y", not_osre="not_osre", block="block", noblock="noblock", ifempty="ifempty",
                iffull="iffull", status="status")


def asm_pio(**opts):
    bad = set(opts) - set(_ASM_DEFAULTS)
    assert not bad, "unknown asm_pio options %s" % bad
    o = dict(_ASM_DEFAULTS, **opts)

    def deco(fn):
        prog = Prog(fn.__name__, o)
        e = prog.ins.append

        def jmp(a, b=None):
            e(("jmp", None, a) if b is None else ("jmp", a, b))

        def wrap_target():
            prog.wrap_target = len(prog.ins)

        def wrap():
            prog.wrap = len(prog.ins) - 1

        def label(name):
            prog.labels[name] = len(prog.ins)

        # the program body sees only the DSL, as on MicroPython (which swaps the function's globals)
        g = dict(_SYMBOLS, __builtins__=__builtins__, jmp=jmp, wrap_target=wrap_target, wrap=wrap, label=label,
                 wait=lambda pol, src, idx: e(("wait", pol, src, idx)), in_=lambda src, n: e(("in", src, n)),
                 out=lambda dst, n: e(("out", dst, n)), mov=lambda dst, src: e(("mov", dst, src)),
                 set=lambda dst, v: e(("set", dst, v)), pull=lambda *a: e(("pull", "noblock" not in a)),
                 nop=lambda: e(("mov", "y", "y")), reverse=lambda s: ("reverse", s), invert=lambda s: ("invert", s))
        types.FunctionType(fn.__code__, g)()
        if prog.wrap is None:
            prog.wrap = len(prog.ins) - 1
        sets = {i[1] for i in prog.ins if i[0] == "set"}
        outs = {i[1] for i in prog.ins if i[0] in ("out", "mov")}
        assert not sets & {"pins", "pindirs"} or o["set_init"] is not None, \
            "%s: set() drives pins but there is no set_init, so SET_COUNT is 0" % fn.__name__
        assert not outs & {"pins", "pindirs"} or o["out_init"] is not None, \
            "%s: out / mov drive pins but there is no out_init" % fn.__name__
        for i in prog.ins:
            assert i[0] != "jmp" or i[2] in prog.labels, "%s: no label %r" % (fn.__name__, i[2])
            assert i[0] != "set" or 0 <= i[2] <= 31, "%s: set value %r" % (fn.__name__, i[2])
        return prog
    return deco


class _PIO:
    IN_LOW, IN_HIGH, OUT_LOW, OUT_HIGH = 0, 1, 2, 3
    SHIFT_LEFT, SHIFT_RIGHT = 0, 1
    JOIN_NONE, JOIN_TX, JOIN_RX = 0, 1, 2


RP2 = types.ModuleType("rp2")
RP2.PIO, RP2.asm_pio = _PIO, asm_pio
RP2.StateMachine = lambda id, prog, **kw: _CUR[0].state_machine(id, prog, **kw)
RP2.DMA = lambda: _CUR[0].new_dma()


def _count(init):
    return 0 if init is None else len(init) if isinstance(init, (tuple, list)) else 1


def _rev32(v):
    return int("{:032b}".format(v)[::-1], 2)


# ---- state machine ---------------------------------------------------------------------------------------------
class SM:
    def __init__(self, chip, sm_id, prog, in_base=None, out_base=None, set_base=None, jmp_pin=None,
                 sideset_base=None, freq=None):
        o = prog.opts
        self.chip, self.id, self.prog = chip, sm_id, prog
        self.in_base = in_base.id if in_base is not None else 0
        self.out_base = out_base.id if out_base is not None else 0
        self.set_base = set_base.id if set_base is not None else 0
        self.jmp_pin = jmp_pin.id if jmp_pin is not None else None
        used = {i[1] for i in prog.ins if i[0] == "jmp"}
        assert "pin" not in used or jmp_pin is not None, "%s: jmp(pin) without jmp_pin" % prog.name
        assert o["out_init"] is None or out_base is not None, "%s: out_init without out_base" % prog.name
        assert o["set_init"] is None or set_base is not None, "%s: set_init without set_base" % prog.name
        self.out_n, self.set_n = _count(o["out_init"]), _count(o["set_init"])
        for base, init in ((self.out_base, o["out_init"]), (self.set_base, o["set_init"])):
            for k, lvl in enumerate(() if init is None else init if isinstance(init, (tuple, list)) else (init,)):
                chip.set_dir(base + k, lvl >= 2, lvl & 1)
        self.in_left, self.out_left = o["in_shiftdir"] == 0, o["out_shiftdir"] == 0
        self.autopush, self.autopull = o["autopush"], o["autopull"]
        self.push_th, self.pull_th = o["push_thresh"], o["pull_thresh"]
        j = o["fifo_join"]
        self.tx_depth = 8 if j == 1 else 0 if j == 2 else 4
        self.rx_depth = 8 if j == 2 else 0 if j == 1 else 4
        self.tx, self.rx = [], []
        self.pc, self.x, self.y, self.isr, self.osr, self.isr_n, self.osr_n = 0, 0, 0, 0, 0, 0, 32
        self.running = False
        self.labels = prog.labels
        self.ins = prog.ins

    def active(self, v=None):
        if v is not None:
            self.running = bool(v)
        return int(self.running)

    def _src(self, s, seen):
        if s == "pins":
            b = self.in_base
            return ((seen >> b) | (seen << (32 - b))) & M32
        return {"x": self.x, "y": self.y, "null": 0, "isr": self.isr, "osr": self.osr}[s]

    def _write(self, dst, v, n, base):
        if dst in ("pins", "pindirs"):
            for k in range(n):
                self.chip.drive(base + k, dst == "pindirs", (v >> k) & 1)
        elif dst == "x":
            self.x = v & M32
        elif dst == "y":
            self.y = v & M32
        elif dst == "isr":
            self.isr, self.isr_n = v & M32, 0
        elif dst == "osr":
            self.osr, self.osr_n = v & M32, 0
        elif dst != "null":
            raise NotImplementedError(dst)

    def step(self, seen):
        """One clock.  seen = pin levels as the state machine sees them (2 clocks old)."""
        op = self.ins[self.pc]
        k = op[0]
        nxt = self.prog.wrap_target if self.pc == self.prog.wrap else self.pc + 1
        if k == "jmp":
            c = op[1]
            if c is None:
                t = True
            elif c == "pin":
                t = (seen >> self.jmp_pin) & 1
            elif c == "not_x":
                t = self.x == 0
            elif c == "not_y":
                t = self.y == 0
            elif c == "x_dec":
                t, self.x = self.x != 0, (self.x - 1) & M32
            elif c == "y_dec":
                t, self.y = self.y != 0, (self.y - 1) & M32
            elif c == "x_not_y":
                t = self.x != self.y
            elif c == "not_osre":
                t = self.osr_n < self.pull_th
            else:
                raise NotImplementedError(c)
            self.pc = self.labels[op[2]] if t else nxt
        elif k == "wait":
            _, pol, src, idx = op
            g = (self.in_base + idx) % 32 if src == "pin" else idx
            if (seen >> g) & 1 != pol:
                return                                          # stall
            self.pc = nxt
        elif k == "in":
            _, src, n = op
            v = self._src(src, seen) & ((1 << n) - 1)
            if self.autopush and self.isr_n + n >= self.push_th and len(self.rx) >= self.rx_depth:
                self.chip.rx_stalls += 1
                return                                          # RX FIFO full: stall
            self.isr = ((self.isr << n) | v) & M32 if self.in_left else ((self.isr >> n) | (v << (32 - n))) & M32
            self.isr_n = min(32, self.isr_n + n)
            if self.autopush and self.isr_n >= self.push_th:
                self.rx.append(self.isr)
                self.isr, self.isr_n = 0, 0
            self.pc = nxt
        elif k == "out":
            _, dst, n = op
            if self.autopull and self.osr_n >= self.pull_th:
                if self.tx:
                    self.osr, self.osr_n = self.tx.pop(0), 0
                return                                          # the refill takes this clock (or stalls)
            if self.out_left:
                v, self.osr = self.osr >> (32 - n), (self.osr << n) & M32
            else:
                v, self.osr = self.osr & ((1 << n) - 1), self.osr >> n
            self.osr_n = min(32, self.osr_n + n)
            self._write(dst, v, self.out_n if dst in ("pins", "pindirs") else n, self.out_base)
            if self.autopull and self.osr_n >= self.pull_th and self.tx:
                self.osr, self.osr_n = self.tx.pop(0), 0
            self.pc = nxt
            return
        elif k == "mov":
            _, dst, src = op
            opn = None
            if isinstance(src, tuple):
                opn, src = src
            v = self._src(src, seen)
            if opn == "reverse":
                v = _rev32(v)
            elif opn == "invert":
                v = ~v & M32
            self._write(dst, v, self.out_n, self.out_base)
            self.pc = nxt
        elif k == "set":
            _, dst, v = op
            self._write(dst, v, self.set_n, self.set_base)
            self.pc = nxt
        elif k == "pull":
            if self.tx:
                self.osr, self.osr_n = self.tx.pop(0), 0
            elif not op[1]:
                self.osr, self.osr_n = self.x, 0                # pull noblock on an empty FIFO copies x
            else:
                return
            self.pc = nxt
        else:
            raise NotImplementedError(k)
        if self.autopull and self.osr_n >= self.pull_th and self.tx:  # background autopull
            self.osr, self.osr_n = self.tx.pop(0), 0


# ---- DMA -------------------------------------------------------------------------------------------------------
class Chan:
    KEYS = dict(enable=True, high_pri=False, size=2, inc_read=True, inc_write=True, ring_size=0, ring_sel=False,
                chain_to=None, treq_sel=0x3F, irq_quiet=True, bswap=False, sniff_en=False)

    def __init__(self, chip, n):
        self.chip, self.channel = chip, n
        self.read = self.write = self.count = self.reload = 0
        self.ctrl, self.busy, self.moved = None, False, 0
        self.aborts = 0

    def pack_ctrl(self, **kw):
        bad = set(kw) - set(self.KEYS)
        assert not bad, "unknown pack_ctrl keys %s" % bad
        d = dict(self.KEYS, chain_to=self.channel)
        d.update(kw)
        return d

    def config(self, read=None, write=None, count=None, ctrl=None, trigger=False):
        if read is not None:
            self.read = read if isinstance(read, int) else hw.HW.addressof(read)
        if write is not None:
            self.write = write if isinstance(write, int) else hw.HW.addressof(write)
        if count is not None:
            self.count = self.reload = count & M32
        if ctrl is not None:
            self.ctrl = ctrl
        if trigger:
            self.start()

    def active(self, v=None):
        if v is not None:
            if v:
                self.start()
            else:                                               # abort (SDK dma_channel_abort)
                assert self.ctrl is None or not self.ctrl["enable"], (
                    "DMA %d aborted with CTRL.EN set (RP2350-E5: it can start again)" % self.channel)
                self.busy = False
                self.aborts += 1
        return self.busy

    def start(self):
        c = self.ctrl
        assert c is not None and c["enable"], "DMA %d started without an enabled ctrl" % self.channel
        self.chip.check_dreq(self)
        self.count, self.busy = self.reload, True

    def _adv(self, a, size, ring):
        if not ring:
            return a + size
        m = (1 << ring) - 1
        return (a & ~m) | ((a + size) & m)

    def step(self):
        c = self.ctrl
        if not c["enable"]:                                     # EN = 0: a busy channel pauses
            return False
        if c["treq_sel"] != 0x3F and not self.chip.dreq(c["treq_sel"]):
            return False
        size = 1 << c["size"]
        self.chip.store(self.write, self.chip.load(self.read, size), size)
        if c["inc_read"]:
            self.read = self._adv(self.read, size, 0 if c["ring_sel"] else c["ring_size"])
        if c["inc_write"]:
            self.write = self._adv(self.write, size, c["ring_size"] if c["ring_sel"] else 0)
        self.moved += 1
        if self.count >> 28 != 0xF:                             # RP2350 mode 0xF: endless
            self.count -= 1
            if self.count == 0:
                self.busy = False
                if c["chain_to"] != self.channel:
                    self.chip.chans[c["chain_to"]].start()
        return True


# ---- the chip --------------------------------------------------------------------------------------------------
class Chip:
    def __init__(self, bits=True, pins=PIN_SPI):
        _CUR[0] = self
        self.bits = bits
        self.mosi, self.sck, self.miso, self.cs = pins
        self.lv = 1 << self.cs                                   # levels the master drives (CS idles high)
        self.s1 = self.s2 = self.lv                              # the synchroniser: 1 and 2 clocks old
        self.out_val = self.out_dir = 0
        self.sms, self.chans, self.loaded = {}, [], {}
        self.cycle, self.rx_stalls = 0, 0
        self.drv_cs_high, self.max_drv_cs_high = 0, 0            # clocks MISO stays driven with CS high
        self.undriven_samples = 0                                # master samples of an undriven MISO
        self.tx_byte = None                                      # bits=False: the byte in the TX state machine

    # stand-ins for rp2
    def state_machine(self, sm_id, prog, **kw):
        blk = sm_id // 4
        progs = self.loaded.setdefault(blk, [])
        if prog not in progs:
            progs.append(prog)
        assert sum(len(p.ins) for p in progs) <= 32, "PIO%d: programs need more than 32 instructions" % blk
        sm = SM(self, sm_id, prog, **kw)
        self.sms[sm_id] = sm
        return sm

    def new_dma(self):
        ch = Chan(self, len(self.chans))
        self.chans.append(ch)
        return ch

    # pins
    def set_pin(self, g, v):
        self.lv = (self.lv | (1 << g)) if v else (self.lv & ~(1 << g))

    def set_dir(self, g, out, v):
        self.drive(g, True, int(out))
        self.drive(g, False, v)

    def drive(self, g, is_dir, v):
        g %= 32
        if is_dir:
            self.out_dir = (self.out_dir | (1 << g)) if v else (self.out_dir & ~(1 << g))
        else:
            self.out_val = (self.out_val | (1 << g)) if v else (self.out_val & ~(1 << g))

    def miso_level(self):
        if not (self.out_dir >> self.miso) & 1:
            self.undriven_samples += 1
            return 0                                             # the Pi's pull-down on MISO
        return (self.out_val >> self.miso) & 1

    # FIFOs and memory
    def _fifo(self, addr):
        for sm_id, sm in self.sms.items():
            base = PIO_BASES[sm_id // 4]
            if addr == base + 0x010 + 4 * (sm_id % 4):
                return sm, "tx"
            if addr == base + 0x020 + 4 * (sm_id % 4):
                return sm, "rx"
        return None, None

    def check_dreq(self, ch):
        for a, kind in ((ch.write, "tx"), (ch.read, "rx")):
            sm, k = self._fifo(a)
            if sm is not None:
                assert k == kind, "DMA %d: %s FIFO used the wrong way" % (ch.channel, k)
                want = 8 * (sm.id // 4) + (0 if k == "tx" else 4) + sm.id % 4
                assert ch.ctrl["treq_sel"] == want, "DMA %d: %s FIFO of SM %d paced by DREQ %d, not %d" % (
                    ch.channel, k, sm.id, ch.ctrl["treq_sel"], want)

    def dreq(self, n):
        sm = self.sms.get(4 * (n // 8) + n % 4)                  # DREQ follows the FIFO level only
        if sm is None:
            return False
        return len(sm.tx) < sm.tx_depth if n % 8 < 4 else len(sm.rx) > 0

    def load(self, a, size):
        sm, k = self._fifo(a)
        if sm is not None:
            assert k == "rx" and sm.rx, "DMA read from an empty or TX FIFO"
            return (sm.rx.pop(0) >> 8 * (a & 3)) & ((1 << 8 * size) - 1)
        o, off = hw.HW._find(a)
        assert o is not None and off + size <= len(o), "DMA read of unmapped 0x%x" % a
        return int.from_bytes(bytes(o[off:off + size]), "little")

    def store(self, a, v, size):
        sm, k = self._fifo(a)
        if sm is not None:
            assert k == "tx" and len(sm.tx) < sm.tx_depth, "DMA write to a full or RX FIFO"
            sm.tx.append(v * {1: 0x01010101, 2: 0x00010001, 4: 1}[size])  # narrow writes fill every lane
            return
        o, off = hw.HW._find(a)
        assert o is not None and off + size <= len(o), "DMA write to unmapped 0x%x" % a
        o[off:off + size] = v.to_bytes(size, "little")

    # time
    def run(self, n):
        """n clocks: DMA, then both state machines, with the pins 2 clocks old."""
        sms = [s for s in self.sms.values() if s.running] if self.bits else []
        chans = self.chans
        for _ in range(n):
            seen, self.s2, self.s1 = self.s2, self.s1, self.lv
            for ch in chans:
                if ch.busy:
                    ch.step()
            for sm in sms:
                sm.step(seen)
            if (self.lv >> self.cs) & 1 and (self.out_dir >> self.miso) & 1:
                self.drv_cs_high += 1
                self.max_drv_cs_high = max(self.max_drv_cs_high, self.drv_cs_high)
            else:
                self.drv_cs_high = 0
            self.cycle += 1

    def settle(self):
        for _ in range(64):
            if not any(ch.busy and ch.step() for ch in self.chans):
                return

    def byte_xfer(self, mosi):
        """bits=False: one byte each way, as the two PIO programs do it at byte level."""
        tx = next(s for s in self.sms.values() if s.prog.name == "spi_tx")
        rx = next(s for s in self.sms.values() if s.prog.name == "spi_rx")
        self.settle()
        if self.tx_byte is None:
            self.tx_byte = (tx.tx.pop(0) >> 24) if tx.tx else 0
        out = self.tx_byte
        self.settle()
        self.tx_byte = (tx.tx.pop(0) >> 24) if tx.tx else 0      # pull noblock: 00 when the FIFO is empty
        assert len(rx.rx) < rx.rx_depth, "RX FIFO overflow"
        rx.rx.append(mosi)
        self.settle()
        return out


class Master:
    """SPI mode-0 master on the chip, with py-spidev's xfer2().  after() runs between transfers (the Pico's
    main loop); hook = (byte index, fn) runs fn once inside the next transfer, before that byte."""

    def __init__(self, chip, half=16, lead=None, lag=None, gap=None, after=None):
        self.chip, self.half = chip, half
        self.lead, self.lag = lead or half, lag or half
        self.gap = gap or 2 * half
        self.after, self.hook = after, None
        self.transfers = 0
        chip.set_pin(chip.cs, 1)
        chip.set_pin(chip.sck, 0)
        chip.run(self.gap)

    def xfer2(self, data, nbits=None):
        c, h = self.chip, self.half
        data = list(data)
        left = 8 * len(data) if nbits is None else nbits
        out = []
        c.set_pin(c.cs, 0)
        c.run(self.lead)
        for bi, b in enumerate(data):
            if self.hook and self.hook[0] == bi:
                fn, self.hook = self.hook[1], None
                fn()
            if not c.bits:
                out.append(c.byte_xfer(b))
                continue
            v = 0
            for k in range(7, -1, -1):
                if left == 0:
                    break
                left -= 1
                c.set_pin(c.mosi, (b >> k) & 1)                  # MOSI changes with the falling edge
                c.run(h)
                c.set_pin(c.sck, 1)
                v = (v << 1) | c.miso_level()                   # both sides sample on the rising edge
                c.run(h)
                c.set_pin(c.sck, 0)
            out.append(v)
        c.run(self.lag)
        c.set_pin(c.cs, 1)
        c.run(self.gap)
        self.transfers += 1
        if self.hook and self.hook[0] >= len(data):
            fn, self.hook = self.hook[1], None
            fn()
        if self.after:
            self.after()
        return out

    def close(self):
        pass


def load_spilink(fw=os.path.join(ROOT, "firmware")):
    """spi_link.py and spi_frame.py from fw as fresh modules, built against the stand-in rp2."""
    saved = {k: sys.modules.get(k) for k in ("rp2", "spi_frame")}
    try:
        sys.modules["rp2"] = RP2
        mods = {}
        for name in ("spi_frame", "spi_link"):
            spec = importlib.util.spec_from_file_location(name, os.path.join(fw, name + ".py"))
            mods[name] = importlib.util.module_from_spec(spec)
            sys.modules["spi_frame"] = mods["spi_frame"]
            spec.loader.exec_module(mods[name])
        return mods["spi_link"]
    finally:
        for k, v in saved.items():
            if v is None:
                sys.modules.pop(k, None)
            else:
                sys.modules[k] = v


class Slave:
    """The real SpiLink with a small main loop like main.py's: service() runs a few passes of it."""

    def __init__(self, spi_link, pins=PIN_SPI):
        self.link = spi_link.SpiLink(*pins)
        self.got = []                                            # command lines handled, in order

    def handle(self, line):
        self.got.append(line)
        p = line.split(" ", 1)
        if not p[0] or p[0] == "W":
            return None
        if p[0] == "*IDN?":
            return "OK PICO-PPG,9.9,ch=16,fsys=150000000,maxwords=32768,chip=RP2350"
        if p[0] == "PING":
            return "OK"
        if p[0] == "ECHO":
            return "OK " + (p[1] if len(p) > 1 else "")
        return "ERR unknown command"

    def service(self, passes=3):
        for _ in range(passes):
            if self.link.poll(0):
                line = self.link.readline()
                if line:
                    r = self.handle(line.strip())
                    if r:
                        self.link.write(r + "\n")
                        self.link.flush()

    def event(self, text):
        self.link.write(text + "\n")
        self.link.flush()
