import types
from hw import HW, PIOProg, SMEmu, SHIFTCTRL_INIT, DMA_BASE

class PIO:
    OUT_LOW, OUT_HIGH, IN_LOW, IN_HIGH = 0, 1, 0, 1
    SHIFT_LEFT, SHIFT_RIGHT = 0, 1
    JOIN_NONE, JOIN_TX, JOIN_RX = 0, 1, 2

def asm_pio(**opts):
    if opts:                                          # the pulse program; the grid program (SM1) has no options
        assert opts.get("out_shiftdir") == PIO.SHIFT_RIGHT and opts.get("fifo_join") == PIO.JOIN_TX
        assert len(opts.get("out_init", ())) == 16
    def deco(fn):
        prog = PIOProg(opts)
        class _Ins:                                   # what an instruction returns: [n] adds n delay cycles to it
            def __init__(self, i):
                self.i = i
            def __getitem__(self, n):
                assert 0 <= n <= 31, "PIO delay 0..31"
                prog.delays[self.i] = n
                return self
        def emit(ins):
            prog.emit(ins)
            return _Ins(len(prog.instrs) - 1)
        def jmp(a, b=None):
            return emit(("jmp", None, a) if b is None else ("jmp", a, b))
        def wrap_target():
            prog.wrap_target = len(prog.instrs)
        def wrap():
            prog.wrap = len(prog.instrs) - 1
        def irq(mod, index=None):                     # MicroPython: irq(4) sets flag 4, irq(clear, 4) clears it
            return emit(("irq", "set", mod) if index is None else ("irq", mod, index))
        def wait(p, s, i):                            # MicroPython passes its irq() function as the IRQ source
            return emit(("wait", p, "irq" if s is irq else s, i))
        dsl = dict(out=lambda d, n: emit(("out", d, n)), jmp=jmp, wait=wait, irq=irq, label=prog.label,
                   pull=lambda: emit(("pull",)), mov=lambda d, s: emit(("mov", d, s)),
                   wrap_target=wrap_target, wrap=wrap, pins="pins", x="x", y="y", osr="osr", clear="clear",
                   not_x="not_x", x_dec="x_dec", pin="pin", gpio="gpio")
        # MicroPython's asm_pio runs the body with the PIO names only (it clears the function's globals meanwhile), so a
        # module constant used inside a program raises NameError on the Pico: the mock gives it the same names only
        g = {"__builtins__": fn.__globals__.get("__builtins__")}
        g.update(dsl)
        types.FunctionType(fn.__code__, g)()
        return prog
    return deco

GRID_PROG = [("pull",), ("mov", "y", "osr"), ("irq", "set", 4), ("mov", "x", "y"), ("jmp", "x_dec", "d")]


class StateMachine:
    def __init__(self, id, prog, **kw):
        assert id in (0, 1), "firmware uses PIO0 SM0 (TXF0 / DREQ 0) and, with the start grid, SM1"
        self.id = id
        if id == 1:                                   # the start grid: modelled by its tick times (hw.SMEmu)
            assert prog.instrs == GRID_PROG and not kw, "SM1 runs the grid program only"
            assert HW.sm is None, "the grid SM starts before SM0, so the grid origin is fixed at boot"
            HW.grid_period = None
            return
        self.init(prog, **kw)
    def init(self, prog, freq=None, **kw):
        assert kw["out_base"].id == 0 and kw["in_base"].id == 17
        HW.sm = SMEmu(prog, HW)
        HW.out = 0                                    # out_init drives GP0..GP15 low at once
        HW.sm_inits += 1
        HW.sm_on, HW.shiftctrl, HW.fifo_dirty = False, SHIFTCTRL_INIT, False
        HW.starve()
    def active(self, v=None):
        if self.id == 1:                              # grid: tick at pull + mov (2 clocks), then every GRID clocks
            assert v == 1 and HW.grid_period, "the grid SM is started once, after its put()"
            HW.grid, HW.grid_origin = HW.grid_period, HW.cycle + 2
            return 1
        if v is not None:
            HW.sm_on = bool(v)
            if HW.sm_on:
                self._run()
        return int(HW.sm_on)
    def restart(self):
        """SM_RESTART (shift counters cleared, OSR empty) plus a jump to the program start."""
        assert not HW.sm_on, "restart SM0 while it is stopped"
        HW.sm.pc, HW.sm.osr_cnt = 0, 32
    def put(self, w):
        if self.id == 1:
            assert w >= 0, "grid: GRID_CLOCKS - 3 >= 0"
            HW.grid_period = w + 3                    # irq + mov + (y + 1) loop turns
            return
        assert not HW.busy() or HW.stalled, "put while the DMA is feeding SM0"
        assert not HW.fifo_dirty, "put after a DMA abort without flushing the TX FIFO"
        assert len(HW.sm.fifo) < 8, "TX FIFO (joined) is 8 words deep"
        HW.sm.fifo.append(w & 0xFFFFFFFF)
        if HW.sm_on:
            self._run()
    def _run(self):
        assert HW.shiftctrl == SHIFTCTRL_INIT, "SM0 runs with its FIFO join changed"
        with HW.lock:                                 # start() may enable SM0 after it has started the DMA thread
            HW.sm.run()
            if not HW.busy():
                HW.starve()
        HW.dump()

class DMA:
    """ctrl is a dict here (pack_ctrl), an int on the Pico.  Writing .ctrl, or config() without trigger, is the
    non-triggering AL1_CTRL write; HW.dma_log records every EN write, trigger and abort in order."""
    _next = 0
    def __init__(self):
        self.channel = DMA._next
        DMA._next += 1
        self.read = self.write = self.count = 0
        self._ctrl = {}                                 # CTRL after reset: EN = 0, no chain
        HW.dmas[self.channel] = self
    @property
    def ctrl(self):
        return self._ctrl
    @ctrl.setter
    def ctrl(self, v):
        if isinstance(v, int):                          # ctrl = 0, as MicroPython's DMA.close() writes it
            assert v == 0, "the mock packs ctrl as a dict: use pack_ctrl()"
            v = {}
        self._ctrl = v
        HW.dma_log.append(("en", self.channel, bool(v.get("enable"))))
    def pack_ctrl(self, **kw):
        d = dict(enable=True, high_pri=False, size=2, inc_read=True, inc_write=True, ring_size=0,
                 ring_sel=False, chain_to=self.channel, treq_sel=0x3F, irq_quiet=True, bswap=False, sniff_en=False)
        bad = set(kw) - set(d)
        assert not bad, f"unknown pack_ctrl keys {bad}"
        d.update(kw)
        return d
    def config(self, read=None, write=None, count=None, ctrl=None, trigger=False):
        if read is not None:
            self.read = read if isinstance(read, int) else HW.addressof(read)
        if write is not None:
            self.write = write
        if count is not None:
            self.count = count
        if ctrl is not None:
            self.ctrl = ctrl
        if trigger:
            HW.dma_log.append(("trigger", self.channel))
            HW.trigger(self)
    def _starts(self, other):
        """True if this channel can start `other`: CHAIN_TO, or DMA writes into other's registers (the control
        channel writes the data channel's AL3_READ_ADDR_TRIG)."""
        return self._ctrl.get("chain_to") == other.channel or \
            DMA_BASE + 0x40 * other.channel <= self.write < DMA_BASE + 0x40 * (other.channel + 1)
    def active(self, v=None):
        if v is not None and not v:                     # DMA.active(0) = SDK dma_channel_abort()
            on = [d.channel for d in HW.dmas.values()
                  if d._ctrl.get("enable") and (d is self or d._starts(self) or self._starts(d))]
            assert not on, ("RP2350-E5: DMA %d aborted while CTRL.EN is still set on channel %s; clear EN (a "
                            "non-triggering ctrl write) on the aborted channel and every channel chained to or from "
                            "it before any abort, or a trigger can start it again" % (self.channel, on))
            HW.dma_log.append(("abort", self.channel))
            HW.abort(1 << self.channel)
        return HW.busy()
