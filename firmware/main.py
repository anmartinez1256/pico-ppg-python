# main.py - Pico-PPG-Software (formerly PPG-10): the PICO NMR Pulse Programmer's timing firmware for the
# Raspberry Pi Pico 2 (RP2350),
# MicroPython 1.24 or newer
#
#   GP0..GP15 -> two SN74ACT244 buffers: 0°, 90°, 180°, 270°, TX, RX, FIX, VAR, TRIG, AUX,
#                Att 1, Att 2, Att 4, Att 5, Att 10, Att 20 (transmitter attenuator TTL steps)
#                (rev3 board: GP0..GP7 then drive the on-board TC4428A switch driver, OUT J1-J8 / /OUT J19-J26
#                at 0 V / -VSW; only TRIG, AUX and the attenuator lines leave the board as TTL)
#                VER 2.0 board (draft, 2026-10-16): GP4..GP9 are MIX, TX1, TX2, RX1, TRIG, RX2, all TTL (J6 TX GATES,
#                J5 RX GATES).  Bit n of a pattern drives GPn on every board; the GUI (ppg_core.use_board) picks
#                which lane each bit is, and checks it against board= in *IDN? (the GP20 strap, below).
#   GP16      -> 1OE + 2OE of both 74ACT244 (low = outputs ON; OFF at boot: rev1 10k pull-up to 3V3; VER 2.0 R30 10k
#                to +5V / R31 15k to GND, so also OFF while 3V3 is absent).  OE 1 first checks that +5V (J4) is up
#                (3.7, supply_ok): GP16 released, OE_N on R30/R31 reads high only with +5V.
#   GP17      <- external trigger (3.3 V logic, rising edge)
#   GP18      -> RUN LED       GP19 -> FAULT LED   (rev1 and VER 1.1 only.  VER 2.0 has no LEDs: GP18/GP19 go to the
#                SPI header J7 as MOSI/SCK, so on a board that reads ver2 at boot (3.7) both stay inputs, never driven)
#   GP20      <- board-ID strap (3.6), pull-up on: LOW = VER 2.0 (R32, 1 kOhm to GND), HIGH = rev1 / VER 1.1 (open; rev1 J15
#                spare header).  *IDN? reports it as board=ver2 / board=rev1.  (VER 1.1 sheets 5.6-5.9 have DRV_STAT on
#                GP20, LOW while +5V_DRV is up: a VER 1.1 board would read as ver2 with its driver supply on; change the
#                detection before a VER 1.1 is ever built.)
#   GP21/22/26 -> two daisy-chained 74HCT595 (SER, SRCLK, RCLK), 16 static lines, set per scan, not per step:
#                U3 (fed from SER): the demodulator audio filter muxes,
#                  Q0..Q2 = channel I A0..A2, Q3 = I EN, Q4..Q6 = channel Q A0..A2, Q7 = Q EN
#                the second chip (fed from U3's QH'): the receiver attenuators (ZFAT-124 + ZFAT-51020),
#                  QA..QF = Rx Att 1, 2, 4, 5, 10, 20 dB (0..42 dB), QG / QH spare (always 0)
#                Each write shifts 16 bits MSB first (the attenuator byte, then the audio byte) and latches them together.
#
# Timing is done in hardware: a PIO state machine plays states, each two 32-bit words (the 16-bit
# output pattern, then the hold count) that DMA streams from RAM.  A second DMA channel re-arms
# the first one from a small control list, so repeated passes follow each other with no gap and
# the pass count is exact (if Python falls too far behind on a long run, the run ends early with
# FAULT underrun instead of replaying passes).  Python only handles the USB commands, so edges are
# exact to one clock (6.67 ns at 150 MHz, 5 ns at 200 MHz).
#
# Clock (rev2): the RP2350's XIN takes the lab's 10 MHz reference (the Pico 2's 12 MHz crystal removed, the sine
# squared up by the timing board), so the system clock, and with it every pulse edge, is locked to the signal
# generator and the IF.  That needs the PICO_NMR_EXT10MHZ build of MicroPython (firmware/micropython_board/),
# which knows XIN = 10 MHz; stock MicroPython assumes 12 MHz and its USB does not work from 10 MHz.  On an
# unmodified Pico 2 with stock MicroPython this file runs as before (ref=xtal in *IDN?, not locked).
#
# Protocol (115200 8N1 over USB CDC, one command per line, one "OK ..." / "ERR ..." reply each,
# except W which gets no reply):  *IDN?  PING  CLEAR  W <hex words>  COMMIT n sum idle  RUN n
# STOP  OE 0|1  SET hhhh  AUDIO hh  RXATT hh  STATUS?      Unsolicited lines: EVT ready, DONE n, FAULT ...
# Ctrl-C (Thonny, mpremote) switches the outputs off and stops the sequence before the REPL starts.
import sys, select, struct, time
from micropython import const

TRANSPORT = "usb"              # "usb" (serial over the USB cable) or "spi" (spi_link.py, pins MOSI/SCK/MISO/CS = 18, 19, 27, 28; GP18 / GP19 are then not LEDs)
LINE_MAX = const(1024)         # longest command line in characters (a PicoLink W line is 290)
READ_CHUNK = const(64)         # most bytes one readline() call takes, so service() also runs during a long line
TOO_LONG = "\x18"              # UsbLink.readline() puts this before the kept start of an over-long line


class UsbLink:
    """The USB serial port as a line link: poll(ms), readline(), write(s), flush().  readline() never
    blocks: it takes at most READ_CHUNK bytes per call until CR or LF, so neither a half-typed line
    nor a stream without line ends can stop service().  It is the upload's hot loop (a full 32768-word
    upload is about 300 kB), so it allocates nothing per byte: ipoll() reuses one result tuple where
    poll() builds a list and a tuple on every call, and the line fills a fixed buffer in place."""
    def __init__(self):
        self.p = select.poll()
        self.p.register(sys.stdin, select.POLLIN)
        # MicroPython's allocation-free ipoll; CPython (tests/fw_host.py) has only poll(), whose list iterates the same
        self.ip = getattr(self.p, "ipoll", self.p.poll)
        # bytes, not text: a text read(1) of a byte >= 0x80 waits for the rest of a UTF-8 character
        self.rd = getattr(sys.stdin, "buffer", sys.stdin).readinto
        self.b = bytearray(1)
        self.chars = bytearray(LINE_MAX)        # the line so far is its first self.n bytes
        self.view = memoryview(self.chars)
        self.n, self.cut = 0, False
    def poll(self, ms):
        for _ev in self.ip(ms):
            return True
        return False
    def readline(self):
        """One complete line, or "" if none has arrived yet (or the line is empty)."""
        ip, rd, b, ch, n = self.ip, self.rd, self.b, self.chars, self.n
        for _ in range(READ_CHUNK):
            for _ev in ip(0):                   # a byte waiting: go on and read it
                break
            else:
                break                           # none: the rest comes on a later loop turn
            if not rd(b):
                break
            c = b[0]
            if c == 10 or c == 13:              # LF or CR ends the line
                line = str(self.view[:n], "ascii")
                if self.cut:
                    line = TOO_LONG + line
                self.n, self.cut = 0, False
                return line
            if n < LINE_MAX:
                ch[n] = c if c < 0x80 else 0x3F     # not ASCII: kept as "?", so the command is refused
                n += 1
            else:
                self.cut = True                 # drop the rest; the line is refused when it ends
        self.n = n
        return ""
    def write(self, s):
        sys.stdout.write(s)
    def flush(self):
        pass


def make_link():
    if TRANSPORT == "spi":
        import spi_link
        return spi_link.SpiLink(18, 19, 27, 28)
    return UsbLink()


link = None
import machine, rp2, uctypes, micropython
from machine import Pin


def aligned_buffer(size, align):
    """(memoryview, address) of size bytes whose address is a multiple of align.  The view keeps its buffer alive
    (the DMA reaches the memory through the address only), so keep the view as long as a DMA channel uses it.
    firmware/main.py and firmware/spi_link.py carry identical copies (tests/test_all.py compares them), so each
    file still deploys on its own."""
    raw = bytearray(size + align)
    off = (-uctypes.addressof(raw)) % align
    return memoryview(raw)[off:off + size], uctypes.addressof(raw) + off

VERSION = "3.8"                  # 3.8 (2026-10-21): *IDN? id PICO-PPG (was PPG10-PICO; the GUI accepts both)
                                 # 3.7 (2026-10-19): OE 1 checks +5V on J4 (supply_ok); VER 2.0: GP18 / GP19 never driven
                                 # 3.6 (2026-10-16): board= in *IDN? (rev1 / ver2), from the GP20 board-ID strap
                                 # 3.5 (2026-10-13): RXATT hh (receiver attenuators on a second 74HCT595), rxatt= in STATUS?
                                 # 3.4 (2026-10-08): no watchdog
                                 # 3.3 (2026-10-01): interlock removed, no intlk= in *IDN? / STATUS?
NCH = const(16)
OUT_BASE = const(0)
OE_N_PIN = const(16)
TRIG_PIN = const(17)
LED_RUN_PIN = const(18)
LED_FAULT_PIN = const(19)
BOARD_ID_PIN = const(20)
AUD_SER_PIN = const(21)
AUD_SRCLK_PIN = const(22)
AUD_RCLK_PIN = const(26)
AUDIO_DEFAULT = const(0xAA)      # both channels at address 2 (10 kHz), both muxes enabled
RXATT_DEFAULT = const(0x00)      # receiver attenuators at boot: 0 dB, no step inserted (the owner's choice)
RXATT_MASK = const(0x3F)         # six lines: 1, 2, 4, 5, 10, 20 dB; QG / QH of that 74HCT595 are spare
PAT_BITS = const(16)
PAT_MASK = const(0xFFFF)
STATE_OVERHEAD = const(4)      # clocks a state takes beyond its hold word x (ppg_core.OVERHEAD must match)
IF_HZ = 0                      # start grid (audit fix F1).  0 = off: a RUN starts on the clock after the Python DMA
                               # start, a triggered scan 4-5 clocks after the GP17 edge.  Set the IF here (for example
                               # 10_000_000) when a directly digitised IF is averaged or compared across RUNs, or when
                               # J14 is driven by a source not locked to the 10 MHz with the scope triggered from J9:
                               # every RUN and every triggered scan then starts on a tick of a grid of GRID_CLOCKS
                               # clocks (a whole number of IF periods; 15 clocks = 100 ns at 10 MHz), so the start
                               # phase repeats.  A triggered scan then starts up to one grid step later, and STOP / SET
                               # take up to one grid step longer.  Keep 0 when the scope triggers from the trigger
                               # source (CH1/CH2 with its TRIG OUT into J14): there the grid only adds timing spread.


@rp2.asm_pio(out_init=(rp2.PIO.OUT_LOW,) * 16, out_shiftdir=rp2.PIO.SHIFT_RIGHT,
             autopull=True, pull_thresh=32, fifo_join=rp2.PIO.JOIN_TX)
def pulsegen():
    # Two FIFO words per pass through "top": the pattern word (low 16 bits go to GP0..GP15, the
    # OUT pin count), then the hold count x.  Autopull refills the OSR after each 32-bit OUT.
    # The pattern stays on the pins for x + STATE_OVERHEAD clocks: out, out, jmp not_x, and x + 1 loop turns.
    wrap_target()
    label("top")
    out(pins, 32)              # new output pattern on GP0..GP15
    out(x, 32)                 # hold time - 4 cycles
    jmp(not_x, "trig")         # x == 0: wait for the external trigger instead
    label("loop")
    jmp(x_dec, "loop")         # x + 1 cycles
    wrap()
    label("trig")
    wait(0, pin, 0)
    wait(1, pin, 0)            # rising edge on GP17
    jmp("top")


@rp2.asm_pio(out_init=(rp2.PIO.OUT_LOW,) * 16, out_shiftdir=rp2.PIO.SHIFT_RIGHT,
             autopull=True, pull_thresh=32, fifo_join=rp2.PIO.JOIN_TX)
def pulsegen_grid():
    # pulsegen with the start grid (IF_HZ): SM1 (grid) sets IRQ flag 4 every GRID_CLOCKS clocks.  An asm_pio body sees
    # only the PIO names (MicroPython's rp2.py clears its globals), so IF_HZ cannot switch instructions in here.
    irq(clear, 4)              # entry, after sm.restart(): a RUN's first state comes 3 clocks after a grid tick
    wait(1, irq, 4)[1]         # ([1]: the same clock after the tick as the trigger path below)
    wrap_target()
    label("top")
    out(pins, 32)              # new output pattern on GP0..GP15
    out(x, 32)                 # hold time - 4 cycles
    jmp(not_x, "trig")         # x == 0: wait for the external trigger instead
    label("loop")
    jmp(x_dec, "loop")         # x + 1 cycles
    wrap()
    label("trig")
    wait(0, pin, 0)
    wait(1, pin, 0)            # rising edge on GP17
    irq(clear, 4)              # then the next grid tick: the scan starts 3 clocks after it, a fixed IF phase
    wait(1, irq, 4)            # (WAIT 1 IRQ clears the flag as it proceeds)
    jmp("top")


@rp2.asm_pio()
def grid():
    # PIO0 SM1: IRQ flag 4 every y + 3 clocks (irq, mov, y + 1 loop turns); y = GRID_CLOCKS - 3 is pulled once
    pull()
    mov(y, osr)
    wrap_target()
    irq(4)
    mov(x, y)
    label("d")
    jmp(x_dec, "d")
    wrap()


FSYS_TARGET = 150_000_000      # system clock.  With the 10 MHz reference it must be a whole multiple of 10 MHz, so
                               # the edges stay locked: 150 MHz (x15, 6.67 ns steps) is the RP2350's rating; 200 MHz
                               # (x20, 5 ns steps) is an overclock that most chips take: check it on the bench first
REF_HZ = const(10_000_000)     # what XIN gets in the PICO_NMR_EXT10MHZ build
REF_TAG = "10MHz ref"          # MICROPY_HW_BOARD_NAME of that build contains this (firmware/micropython_board/)
EXT_REF = REF_TAG in getattr(sys.implementation, "_machine", "")
REF = "ext10MHz" if EXT_REF else "xtal"
if EXT_REF and FSYS_TARGET % REF_HZ:
    raise ValueError("FSYS_TARGET must be a whole multiple of 10 MHz to stay locked to the reference")
if machine.freq() != FSYS_TARGET:
    machine.freq(FSYS_TARGET)
FSYS = machine.freq()


def grid_clocks(fsys, if_hz):
    """Clocks per start-grid step: the shortest time that is a whole number of clocks and of IF periods (at least the 3
    the grid program needs), 0 when the grid is off.  More than 10 us is refused: STOP, SET and RUN wait up to one
    step at the entry gate, with the last pattern (TX included) still on the pins."""
    if not if_hz:
        return 0
    a, b = fsys, if_hz
    while b:
        a, b = b, a % b
    n = fsys // a
    n *= -(-3 // n)
    if n > fsys // 100_000:
        raise ValueError("IF_HZ %d gives a %d-clock start grid (over 10 us): choose an IF with a larger common factor "
                         "with the %d Hz clock, or IF_HZ = 0" % (if_hz, n, fsys))
    return n


GRID_CLOCKS = grid_clocks(FSYS, IF_HZ)          # raises before GP16 is set up: R30 / R31 keep the outputs off
CHIP = "RP2350" if "RP2350" in getattr(sys.implementation, "_machine", "") else "RP2040"
DMA_BASE = 0x50000000                          # same on RP2040 and RP2350
PIO0_FDEBUG = 0x50200008                       # PIO0 base 0x50200000 + FDEBUG, same on both chips
PIO0_TXF0 = 0x50200010
PIO0_SM0_SHIFTCTRL = 0x502000D0                # changing a FJOIN bit flushes SM0's FIFOs, same on both chips
PIO0_SM0_SHIFTCTRL_XOR = PIO0_SM0_SHIFTCTRL + 0x1000    # its atomic XOR alias: a write flips the bits written
FJOIN_RX = 1 << 31
TXSTALL_SM0 = 1 << 24
DREQ_PIO0_TX0 = const(0)
RING_BITS = const(12)                          # control list: 4096 bytes = 1024 entries
RING_BYTES = 1 << RING_BITS
RING_LEN = RING_BYTES // 4
MIN_SHORT_PASS_US = const(50)                  # shortest pass for which Python can refill the ring
MIN_SHORT_PASS = FSYS * MIN_SHORT_PASS_US // 1000000


class _NoPin:
    def value(self, v=None):
        return 0


led = Pin("LED", Pin.OUT, value=0)
smps_pwm = Pin(23, Pin.OUT, value=1)   # Pico 2 RT6150 in PWM mode: less 3V3 ripple into U6, the linear-biased 10 MHz squarer
oe_n = Pin(OE_N_PIN, Pin.OUT, value=1)          # outputs disabled until the host says OE 1
trig = Pin(TRIG_PIN, Pin.IN, Pin.PULL_DOWN)
board_id = Pin(BOARD_ID_PIN, Pin.IN, Pin.PULL_UP)   # the board-ID strap: 1 kOhm to GND on VER 2.0, nothing elsewhere


def board():
    """The timing board this Pico sits on, for *IDN? (the GUI picks its lane map from it): "ver2" when the VER 2.0
    strap holds GP20 low, else "rev1" (rev1 and VER 1.1 leave GP20 open, the pull-up reads high)."""
    return "ver2" if board_id.value() == 0 else "rev1"


time.sleep_us(100)                              # the GP20 pull-up settles before the boot read below
if TRANSPORT == "usb" and board() == "rev1":
    led_run = Pin(LED_RUN_PIN, Pin.OUT, value=0)
    led_fault = Pin(LED_FAULT_PIN, Pin.OUT, value=0)
else:
    # the SPI link's MOSI / SCK (spi_link sets them up), or VER 2.0's J7 header (an SPI master may drive them): never
    # drive GP18 / GP19.  USB on VER 2.0: plain inputs, no pull, so J7 sees nothing from this side
    if TRANSPORT == "usb":
        Pin(LED_RUN_PIN, Pin.IN)
        Pin(LED_FAULT_PIN, Pin.IN)
    led_run = led_fault = _NoPin()


aud_ser = Pin(AUD_SER_PIN, Pin.OUT, value=0)
aud_srclk = Pin(AUD_SRCLK_PIN, Pin.OUT, value=0)
aud_rclk = Pin(AUD_RCLK_PIN, Pin.OUT, value=0)
audio = AUDIO_DEFAULT
rxatt = RXATT_DEFAULT
if GRID_CLOCKS:
    grid_sm = rp2.StateMachine(1, grid)        # PIO0 SM1 (IRQ flag 4 is shared inside PIO0); runs from boot on
    grid_sm.put(GRID_CLOCKS - 3)
    grid_sm.active(1)
PULSEGEN = pulsegen_grid if GRID_CLOCKS else pulsegen
sm = rp2.StateMachine(0, PULSEGEN, out_base=Pin(OUT_BASE), in_base=trig)
sm.active(1)


def _alloc(n):
    while True:
        try:
            return bytearray(4 * n), n
        except MemoryError:
            if n <= 1024:
                raise
            n //= 2


buf, MAX_WORDS = _alloc(32768)
BUF_ADDR = uctypes.addressof(buf)
ring, RING_ADDR = aligned_buffer(RING_BYTES, RING_BYTES)       # 4 kB aligned for the DMA ring; `ring` keeps it alive
ZERO_RING = bytes(RING_BYTES)
FULL_RING = struct.pack("<I", BUF_ADDR) * RING_LEN

dma_data = rp2.DMA()                            # streams state words into the PIO TX FIFO
dma_ctrl = rp2.DMA()                            # re-arms dma_data from the control list
DATA_TRIG_REG = DMA_BASE + 0x40 * dma_data.channel + 0x3C      # AL3_READ_ADDR_TRIG of dma_data
_CTRL_KW = dict(size=2, inc_read=True, inc_write=False, ring_size=RING_BITS, ring_sel=False, treq_sel=0x3F,
                chain_to=dma_ctrl.channel, irq_quiet=True)      # one word per chain, unpaced, no chain of its own
_DATA_KW = dict(size=2, inc_read=True, inc_write=False, high_pri=True, treq_sel=DREQ_PIO0_TX0,
                chain_to=dma_ctrl.channel, irq_quiet=True)      # a pass into TXF0, then the control channel
CTRL_ON, CTRL_OFF = dma_ctrl.pack_ctrl(**_CTRL_KW), dma_ctrl.pack_ctrl(enable=False, **_CTRL_KW)
DATA_ON, DATA_OFF = dma_data.pack_ctrl(**_DATA_KW), dma_data.pack_ctrl(enable=False, **_DATA_KW)

nwords = 0            # committed sequence length (state words per pass)
pass_cycles = 0       # clocks per pass (trigger waits not counted)
idle = 0              # output pattern when stopped
held = 0              # the pattern halt() last put on the pins (idle or a SET): OE 1's supply check puts it back
up_n = 0              # words received since CLEAR
up_sum = 0            # running 32-bit checksum of the received words
up_cyc = 0            # running clock count of the received words
up_err = None
running = False
scans_req = 0         # passes requested by RUN (0 = until STOP)
refill = False        # the run is longer than the control list, so service_ring() re-arms it
issued = 0            # control-list entries written with the buffer address (passes after the first)
consumed = 0          # control-list entries read by the DMA
last_pos = 0
played = 0            # passes the last run played (reported by STATUS? once it has ended)
oe_on = False
halt_failed = False   # a halt() was cut short: main() answers the command with FAULT (the outputs are off already)


def send(s):
    link.write(s + "\n")
    try:
        link.flush()
    except AttributeError:
        pass


def write_sr(rx, aud):
    """Shift 16 bits into the two daisy-chained 74HCT595s, MSB first, then latch once: the receiver-attenuator byte
    goes in first, so it ends in the second chip (behind U3's QH'), and the audio byte ends in U3.  All 16 lines
    change together, so rewriting one byte leaves the other's lines where they are."""
    global audio, rxatt
    aud &= 0xFF
    rx &= RXATT_MASK
    w = rx << 8 | aud
    for i in range(15, -1, -1):
        aud_ser.value(w >> i & 1)
        aud_srclk.value(1)
        aud_srclk.value(0)
    aud_rclk.value(1)
    aud_rclk.value(0)
    aud_ser.value(0)                # rest low: a HIGH here would feed an unpowered +5 V rail through U3's input
    audio, rxatt = aud, rx         # clamp and could defeat supply_ok()'s "no +5 V on J4" check


def write_audio(b):
    """AUDIO hh: the audio-filter byte; the receiver attenuators keep their setting."""
    write_sr(rxatt, b)
    return "OK audio=%02x" % audio


def write_rxatt(b):
    """RXATT hh: the receiver-attenuator byte (bit 0 = 1 dB ... bit 5 = 20 dB); the audio filter keeps its setting.
    A value above 3f is refused, not masked: it would name a line that does not exist."""
    if b < 0 or b > RXATT_MASK:
        return "ERR rxatt must be 00..3f (bits 1, 2, 4, 5, 10, 20 dB)"
    write_sr(b, audio)
    return "OK rxatt=%02x" % rxatt


SUPPLY_WAIT_MS = const(1000)    # GP16 released this long before OE_N is read: R30 + R31 drain the back-fed rail


def supply_ok():
    """Is +5V (J4) up?  With +5V, R30 / R31 hold OE_N at about 3.0 V (2.4-3.2 V); with J4 off and USB on, the Pico
    back-feeds the dead rail to about 2.6 V through the '244 input clamps of every HIGH pin (lanes and GP16), and the
    rail (about 20 uF) needs about 1 s through R30 + R31 (tau 0.5 s) to fall under V_IL.  So: all lanes LOW (halt(0)),
    GP16 released to an input with its pull-down, wait SUPPLY_WAIT_MS, read it, GP16 back to an output HIGH, and the
    pattern held before goes back on the pins.  The buffers stay off throughout: a released GP16 leaves OE_N on the
    divider, high with +5V and 0 V without (when the '244s have no supply and are Hi-Z anyway).  Takes about 1 s; the
    GUI waits 2 s for the OE reply.  Only called while no sequence plays (set_oe)."""
    before = held
    halt(0)
    try:
        oe_n.init(Pin.IN, Pin.PULL_DOWN)
        time.sleep_ms(SUPPLY_WAIT_MS)
        ok = oe_n.value() == 1
    finally:
        oe_n.init(Pin.OUT, value=1)             # outputs off again whatever happened (Ctrl-C in the wait too)
    halt(before)
    return ok


def set_oe(on):
    global oe_on
    if on and not oe_on:                        # switching on: +5V must be there first (audit R-06)
        if running:
            return "ERR busy - STOP first (OE 1 checks +5V on J4 with the outputs idle)"
        if not supply_ok():
            return "ERR no +5V on J4 - outputs stay off"
    oe_on = bool(on)
    oe_n.value(0 if on else 1)
    return "OK oe=%d" % oe_on


def halt(pattern=None):
    """Stop immediately and hold `pattern` (default: idle) on the outputs.  The state machine is
    restarted, not re-initialised: sm.init() would re-run out_init and pull all 16 outputs low
    for tens of microseconds before the new pattern arrives.  Fail-safe: if any step raises, the
    outputs go off (OE_N high) before the error goes on, since a halt cut short can leave a paused
    DMA channel or any pattern on the pins, TX mid-pulse included; main() then sends FAULT.  No step
    builds a big int (the addresses and FJOIN_RX are module-level), so a full heap should not cut it short."""
    global running, halt_failed, held
    try:
        ring[:] = ZERO_RING                     # any re-arm still pending becomes a null trigger
        # RP2350-E5: a channel aborted while its CTRL.EN is set can be started again by a trigger (pico-sdk
        # dma_channel_abort(): clear EN of the aborted channel and of the channels chained to it first).  Here the
        # two channels start each other (dma_data's CHAIN_TO starts dma_ctrl, dma_ctrl's write to AL3_READ_ADDR_TRIG
        # starts dma_data), so both lose EN before either is aborted.  DMA.ctrl = ... is a non-triggering AL1_CTRL
        # write; a channel with EN = 0 ignores triggers and pauses a transfer in progress.
        dma_data.ctrl = DATA_OFF                # 1. data first: paused, it cannot end a pass, so its CHAIN_TO
                                                #    cannot fire into dma_ctrl any more
        dma_ctrl.ctrl = CTRL_OFF                # 2. a re-arm already in flight lands on the disabled data channel
                                                #    and is ignored
        dma_ctrl.active(0)                      # 3. DMA.active(0) = SDK dma_channel_abort(): aborts the channel and
        dma_data.active(0)                      #    waits until it is safe; neither channel can be started again
        sm.active(0)                            # the pins keep the current pattern
        # flush the FIFOs of words the DMA left: flip FJOIN_RX (never set in pulsegen's config) and back through the
        # atomic XOR alias, as pio_sm_clear_fifos() does.  No read-modify-write: SHIFTCTRL (0x400a0000) is past the
        # small-int range, so reading and masking it would allocate three big ints on every halt
        machine.mem32[PIO0_SM0_SHIFTCTRL_XOR] = FJOIN_RX
        machine.mem32[PIO0_SM0_SHIFTCTRL_XOR] = FJOIN_RX
        sm.restart()                            # clear the shift counters, jump to "top"
        held = (idle if pattern is None else pattern) & PAT_MASK
        sm.put(held)
        sm.put(1)                               # hold word: 5 clocks, then the SM waits, pins stay
        sm.active(1)                            # "top" puts the pattern out at once
        running = False
        led_run.value(0)
    except BaseException:
        halt_failed = True
        oe_off()
        raise


def stop_run():
    """Halt a running sequence at once; returns the passes it started, which STATUS? reports from then on.  Only
    the control-list position is read before the halt: re-arming entries first (service_ring) would keep the
    sequence playing, OE on, for work that halt() zeroes straight away.  The count is the one service_ring and
    scans_started() would give for that position."""
    global played
    m = RING_LEN - 1
    try:
        pos = ((dma_ctrl.read - RING_ADDR) >> 2) & m      # DMA.read = current READ_ADDR
    finally:
        halt()                                  # the sequence stops even if the read above failed
    n = 1 + consumed + ((pos - last_pos) & m)
    played = min(n, scans_req) if scans_req else n
    return played


def oe_off():
    """Outputs off with one pin write, no reply text: the path for errors and Ctrl-C."""
    global oe_on
    oe_n.value(1)
    oe_on = False


def safe_stop():
    """On the way out to the REPL (Ctrl-C): outputs off first, then stop the sequence."""
    oe_off()
    micropython.kbd_intr(-1)                    # a second Ctrl-C must not cut the stop short
    for _ in range(2):                          # a Ctrl-C already pending lands in the first try
        try:
            halt()
            break
        except BaseException:
            pass
    micropython.kbd_intr(3)


def sm_stalled():
    """True once the state machine has run out of words, i.e. the last pass has finished."""
    machine.mem32[PIO0_FDEBUG] = TXSTALL_SM0    # write-1-to-clear; re-sets every cycle while starved
    time.sleep_us(5)
    return bool(machine.mem32[PIO0_FDEBUG] & TXSTALL_SM0)


def start(scans):
    global running, scans_req, refill, issued, consumed, last_pos, played
    if scans < 0:
        return "ERR pass count must be >= 0 (0 = until STOP)"
    if not nwords:
        return "ERR no sequence loaded"
    if scans > RING_LEN and pass_cycles < MIN_SHORT_PASS:
        return "ERR more than %d passes need passes >= %d us; use RUN 0 or a longer period" % (
            RING_LEN, MIN_SHORT_PASS_US)
    halt()
    scans_req = scans
    refill = scans > RING_LEN
    if scans == 0:
        ring[:] = FULL_RING                     # endless: every re-arm points at the buffer again
        issued = 0
    else:
        k = RING_LEN - 2 if refill else scans - 1       # re-arms written now (see service_ring)
        ring[:] = ZERO_RING
        if k:
            ring[0:4 * k] = FULL_RING[0:4 * k]
        issued = k
    consumed = 0
    last_pos = 0
    played = 0
    if GRID_CLOCKS:                             # start grid: park SM0 at its entry gate with an empty FIFO (halt()'s
        sm.active(0)                            # idle and hold words may still wait there on a long grid: flush them,
        machine.mem32[PIO0_SM0_SHIFTCTRL_XOR] = FJOIN_RX    # as halt() does), so the run starts on a grid tick
        machine.mem32[PIO0_SM0_SHIFTCTRL_XOR] = FJOIN_RX
        sm.restart()
    dma_ctrl.config(read=RING_ADDR, write=DATA_TRIG_REG, count=1, ctrl=CTRL_ON)     # EN again, no trigger
    dma_data.config(read=BUF_ADDR, write=PIO0_TXF0, count=nwords, ctrl=DATA_ON, trigger=True)
    if GRID_CLOCKS:
        sm.active(1)                            # the FIFO is primed: the first state comes 3 clocks after the next tick
    running = True
    led_run.value(1)
    return "OK running scans=%d" % scans


def service_ring():
    """Count the control-list entries the DMA has read, and for runs longer than the list re-arm
    the ones behind it.  The two entries just behind the DMA stay 0: if this loop falls more than
    RING_LEN - 2 passes behind, the chain ends early (FAULT underrun) instead of replaying old
    entries, and fewer than RING_LEN entries are read between calls, so the count stays exact."""
    global consumed, issued, last_pos
    m = RING_LEN - 1
    pos = ((dma_ctrl.read - RING_ADDR) >> 2) & m      # DMA.read = current READ_ADDR
    d = (pos - last_pos) & m
    if not d:
        return
    if refill:
        struct.pack_into("<I", ring, 4 * ((pos - 1) & m), 0)
        struct.pack_into("<I", ring, 4 * ((pos - 2) & m), 0)
        j = (last_pos - 2) & m                          # arm the d entries after the armed window
        for _ in range(d):
            if issued < scans_req - 1:
                struct.pack_into("<I", ring, 4 * j, BUF_ADDR)
                issued += 1
            else:
                struct.pack_into("<I", ring, 4 * j, 0)
            j = (j + 1) & m
    consumed += d
    last_pos = pos


def chain_ended():
    """True once the DMA chain has stopped for good, so the TX FIFO gets no more words.  TXSTALL alone does not show
    that: passes of a few short states can starve the state machine for a moment at every chain turn while the chain
    still runs.  Here neither channel is busy and, for a run that fits the control list, the control channel stands
    at its closing null entry (position scans_req; it cannot get there earlier, so this part is exact).  A longer
    run ends at its last entry or, if this loop fell behind, at a guard entry: service() then also checks that the
    count did not move across the TXSTALL window."""
    if dma_data.active() or dma_ctrl.active():  # DMA.active() = CTRL.BUSY
        return False
    return refill or last_pos == scans_req & (RING_LEN - 1)


def scans_started():
    """Passes started so far while running; once stopped, the passes the last run played."""
    if not running:
        return played
    n = 1 + consumed
    return min(n, scans_req) if scans_req else n


def add_words(tokens):
    global up_n, up_err, up_sum, up_cyc
    n, s, cyc = up_n, up_sum, up_cyc
    for t in tokens:
        if n >= MAX_WORDS:
            up_err = "sequence longer than %d words" % MAX_WORDS
            break
        try:
            w = int(t, 16)
        except ValueError:
            w = -1
        if not 0 <= w <= 0xFFFFFFFF:
            up_err = "bad word '%s'" % t
            break
        struct.pack_into("<I", buf, 4 * n, w)
        s = (s + w) & 0xFFFFFFFF
        if n & 1 and w:                         # odd words are hold counts (0 = trigger wait)
            cyc += w + STATE_OVERHEAD
        n += 1
    up_n, up_sum, up_cyc = n, s, cyc


def commit(n, chk, pattern):
    global nwords, pass_cycles, idle
    if up_err:
        return "ERR " + up_err
    if n != up_n:
        return "ERR expected %d words, received %d" % (n, up_n)
    if n & 1:
        return "ERR odd word count: every state is a pattern word and a hold word"
    if up_sum != chk:
        return "ERR checksum mismatch - resend"
    nwords, pass_cycles, idle = n, up_cyc, pattern & PAT_MASK
    halt()
    return "OK words=%d cycles=%d" % (n, up_cyc)


def handle(line):
    global up_n, up_err, up_sum, up_cyc, nwords
    if line[:1] == TOO_LONG:
        err = "line longer than %d characters" % LINE_MAX
        p = line[1:].split()
        if p and p[0].upper() == "W":           # W never replies: latched for COMMIT like other W errors
            if not up_err:
                up_err = err
            return None
        return "ERR " + err
    p = line.split()
    if not p:
        return None
    c = p[0].upper()
    if c == "W":                                # never replies, so errors are latched for COMMIT
        if running:
            up_err = "busy"
        elif not up_err:
            try:
                add_words(p[1:])
            except Exception as ex:
                up_err = "W: %s" % ex
        return None
    if c == "*IDN?":
        return "OK PICO-PPG,%s,ch=%d,fsys=%d,maxwords=%d,chip=%s,grid=%d,ref=%s,board=%s" % (
            VERSION, NCH, FSYS, MAX_WORDS, CHIP, GRID_CLOCKS, REF, board())
    if c == "PING":
        return "OK pong"
    if c == "CLEAR":
        if running:
            return "ERR busy - STOP first"
        up_n, up_err, up_sum, up_cyc, nwords = 0, None, 0, 0, 0
        return "OK"
    if c == "COMMIT":
        if running:
            return "ERR busy - STOP first"
        return commit(int(p[1]), int(p[2], 16), int(p[3], 16) if len(p) > 3 else 0)
    if c == "RUN":
        if running:
            return "ERR already running"
        return start(int(p[1]) if len(p) > 1 else 1)
    if c == "STOP":
        if running:
            return "OK stopped after %d" % stop_run()
        halt()
        return "OK stopped after 0"
    if c == "OE":
        return set_oe(int(p[1]))
    if c == "SET":
        if running:
            return "ERR busy - STOP first"
        halt(int(p[1], 16) & PAT_MASK)
        return "OK"
    if c == "AUDIO":
        return write_audio(int(p[1], 16))
    if c == "RXATT":
        return write_rxatt(int(p[1], 16))
    if c == "STATUS?":
        return "OK running=%d scans=%d req=%d oe=%d trig=%d words=%d cycles=%d audio=%02x rxatt=%02x" % (
            running, scans_started(), scans_req, oe_on, trig.value(), nwords, pass_cycles, audio, rxatt)
    return "ERR unknown command " + c


def service():
    global running, played
    if running:
        service_ring()
        if scans_req and chain_ended() and sm_stalled():   # the chain first: then a stall means the last pass is over
            c = consumed
            service_ring()                      # count what the DMA read during the TXSTALL window
            if consumed == c:                   # nothing moved: the chain really has ended
                running = False                 # (first: should halt() fail, the FAULT is not repeated every turn)
                led_run.value(0)
                if refill and consumed < scans_req:
                    played = consumed           # the chain met a guard entry: this loop fell behind
                    oe_off()
                    halt()
                    send("FAULT underrun after %d of %d passes - outputs disabled" % (played, scans_req))
                else:
                    played = scans_req
                    halt()                      # idle pattern on the pins, glitch-free (the SM waits at "top"); the
                                                # DMA is stopped and the FIFO flushed first, so no word is ever
                                                # put in between words of a chain that is still running
                    send("DONE %d" % scans_req)
    led.value((time.ticks_ms() >> 9) & 1)       # heartbeat on the on-board LED


def fail_safe(ex):
    """The reaction to a firmware error: outputs off, stop the sequence, then tell the host (FAULT firmware error ...).
    None of the three steps can keep the others from running."""
    global halt_failed
    for f in (oe_off, halt):
        try:
            f()
        except Exception:
            pass
    halt_failed = False
    try:
        send("FAULT firmware error %s: %s" % (type(ex).__name__, ex))
    except Exception:
        pass


def main():
    global link, halt_failed
    try:
        halt(0)
        write_sr(RXATT_DEFAULT, AUDIO_DEFAULT)  # both shift registers: audio filter 10 kHz, receiver attenuators 0 dB
        link = make_link()
        halt_failed = False
        send("EVT ready")
        while True:
            try:
                if link.poll(2):
                    line = link.readline()
                    if line:
                        try:
                            r = handle(line.strip())
                        except Exception as ex:
                            r = "ERR %s" % ex
                            if halt_failed:     # STOP / SET / COMMIT / RUN could not stop the sequence: FAULT, then
                                fail_safe(ex)   # the reply (halt() has switched the outputs off already)
                        if r:
                            send(r)
                service()
            except Exception as ex:             # never crash into the REPL: outputs off, stop, report, carry on
                fail_safe(ex)
    except BaseException:                       # Ctrl-C (KeyboardInterrupt): make the outputs safe, then the REPL
        safe_stop()
        raise


if __name__ == "__main__":
    main()
