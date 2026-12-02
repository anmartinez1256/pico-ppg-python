from hw import HW

def freq(f=None):
    return 150_000_000

class Pin:
    IN, OUT, PULL_UP, PULL_DOWN, ALT_PIO0 = 0, 1, 2, 3, 6
    def __init__(self, id, mode=None, pull=None, value=None):
        self.id = id
        self.init(mode, pull, value)
    def init(self, mode=None, pull=None, value=None):
        if mode is not None:
            HW.modes[self.id] = "in" if mode == Pin.IN else "out"
        if value is not None:
            HW.pins[self.id] = int(bool(value))
        elif self.id not in HW.pins:
            HW.pins[self.id] = 1 if pull == Pin.PULL_UP else 0
        if self.id == 16 and mode is not None:
            HW.oe_released(mode == Pin.IN)
    def value(self, v=None):
        if v is None:
            if self.id == 17:
                return HW.level(HW.cycle)
            if self.id == 16 and HW.modes.get(16) == "in":      # released: OE_N on R30 / R31, high only with +5V (J4)
                return int(HW.supply5v)
            return HW.pins.get(self.id, 0)
        HW.pin_write(self.id, int(bool(v)))
    def on(self): self.value(1)
    def off(self): self.value(0)

class _Mem32:
    def __getitem__(self, a): return HW.read32(a)
    def __setitem__(self, a, v): HW.write32(a, v)

mem32 = _Mem32()


