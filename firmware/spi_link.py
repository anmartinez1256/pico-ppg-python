# spi_link.py - reach the Pico over SPI instead of USB (MicroPython, RP2350).  Copy this file and spi_frame.py to
# the Pico next to main.py and set TRANSPORT = "spi" at the top of main.py.
#
# The Pico is an SPI slave (mode 0, MSB first, up to ~1 MHz) built from two PIO state machines on PIO1:
#   RX: samples MOSI on every SCK rising edge while CS is low, one byte per FIFO word, DMA into a 4 kB ring.
#       A byte cut short by CS going high is dropped, so every transaction starts on a byte boundary.
#   TX: shows the next bit on MISO after each SCK falling edge and uses it up only after the rising edge, so a
#       byte taken from the FIFO but not clocked yet waits for the next transaction.  A byte cut short by CS is
#       dropped; an empty FIFO sends 00.  MISO is an input while CS is high.
#   DMA: the reply channel is chained to the idle channel, so the idle stream follows a reply in hardware.
# Framing is spi_frame: the master sends C0 frames; the slave streams A5 frames, or A5 00 00 5A (a 4-byte DMA
# ring) while it has nothing to say.
#
# Pins (MOSI, SCK, MISO, CS): 18, 19, 27, 28 (the RUN / FAULT LEDs give up their pins).  SCK must be the GPIO after
#                              MOSI: the RX program reads MOSI and SCK as bits 0 and 1 of its pins
#
# NOT YET RUN ON SILICON: spi_frame, this file and both PIO programs run on the PC against a bit-level model
# (tests/spi_emu.py); the real pin timing needs a bench check with a logic analyser.
import rp2, time, uctypes
from machine import Pin
from micropython import const
import spi_frame

SM_RX = const(4)                    # PIO1 SM0 (state machine ids 4..7 are PIO1)
SM_TX = const(5)                    # PIO1 SM1
PIO1_BASE = 0x50300000              # addresses: plain ints, past const()'s small-int range
RXF_RX = PIO1_BASE + 0x020 + 4 * (SM_RX - 4)            # RXF0: the RX machine's receive FIFO
TXF_TX = PIO1_BASE + 0x010 + 4 * (SM_TX - 4)            # TXF1: the TX machine's transmit FIFO
DREQ_RX = const(12 + SM_RX - 4)     # RP2350 DREQs: PIO1 TX0..3 = 8..11, PIO1 RX0..3 = 12..15
DREQ_TX = const(8 + SM_TX - 4)
DMA_ENDLESS = 0xFFFFFFFF            # RP2350 TRANS_COUNT mode 0xF: the channel never finishes
RING_BITS = const(12)               # 4 kB receive ring: a power of two, aligned to its size
PENDING_MAX = const(2048)           # reply bytes kept while no master reads; the oldest lines go first
OVERFLOW = b"EVT link overflow\n"   # put in front of what is left once lines have been dropped


@rp2.asm_pio(in_shiftdir=rp2.PIO.SHIFT_LEFT, autopush=True, push_thresh=8, out_shiftdir=rp2.PIO.SHIFT_RIGHT,
             fifo_join=rp2.PIO.JOIN_RX)
def spi_rx():
    # pins bit 0 = MOSI (in_base), bit 1 = SCK; jmp pin = CS
    wrap_target()
    label("top")
    jmp(pin, "reset")          # CS high: drop the partial byte
    mov(osr, pins)
    out(null, 1)
    out(x, 1)                  # x = SCK
    jmp(not_x, "top")          # wait for the SCK rising edge, watching CS
    in_(pins, 1)               # sample MOSI; autopush every 8 bits
    wait(0, pin, 1)            # SCK low again
    jmp("top")
    label("reset")
    mov(isr, null)             # also empties the input shift count
    wrap()


@rp2.asm_pio(out_shiftdir=rp2.PIO.SHIFT_LEFT, fifo_join=rp2.PIO.JOIN_TX, out_init=rp2.PIO.IN_LOW,
             set_init=rp2.PIO.IN_LOW)
def spi_tx():
    # in_base = SCK, jmp pin = CS, out_base = set_base = MISO.  osr bits 31..24 = the byte being sent (a DMA
    # byte write fills all four lanes), y = bits of it still to send - 1.
    label("load")
    pull(noblock)              # next byte; x (00 in bits 31..24) when the FIFO is empty
    set(y, 7)
    label("bit")
    wait(0, pin, 0)            # SCK low: the master is between bits
    jmp(pin, "release")
    mov(pins, reverse(osr))    # MISO = osr bit 31, not used up yet
    set(pindirs, 1)
    label("high")
    jmp(pin, "release")        # CS rose before the next rising edge
    mov(isr, null)
    in_(pins, 1)
    mov(x, isr)                # x = SCK
    jmp(not_x, "high")
    out(null, 1)               # the master has sampled the bit: use it up
    jmp(y_dec, "bit")
    jmp("load")
    label("release")
    set(pindirs, 0)            # CS high: MISO is an input
    set(x, 7)
    label("cs_high")
    jmp(pin, "cs_high")        # wait for CS low
    jmp(x_not_y, "load")       # part of the byte went out: drop the rest
    jmp("bit")


def aligned_buffer(size, align):
    """(memoryview, address) of size bytes whose address is a multiple of align.  The view keeps its buffer alive
    (the DMA reaches the memory through the address only), so keep the view as long as a DMA channel uses it.
    firmware/main.py and firmware/spi_link.py carry identical copies (tests/test_all.py compares them), so each
    file still deploys on its own."""
    raw = bytearray(size + align)
    off = (-uctypes.addressof(raw)) % align
    return memoryview(raw)[off:off + size], uctypes.addressof(raw) + off


class SpiLink:
    """The SPI slave as a line link, with the calls of UsbLink in main.py: poll(ms), readline(), write(s), flush()."""

    def __init__(self, mosi, sck, miso, cs):
        assert sck == mosi + 1, "SCK must be the GPIO after MOSI"
        self.parser = spi_frame.CommandParser()
        self.lines = []                 # parsed commands (str), and bad frames (bytes)
        self.pending = b""              # reply text not framed yet
        self.busy = False               # a reply frame is on its way out
        self.bad = 0                    # bad command frames seen
        self.sm_rx = rp2.StateMachine(SM_RX, spi_rx, in_base=Pin(mosi, Pin.IN), jmp_pin=Pin(cs, Pin.IN, Pin.PULL_UP))
        self.sm_tx = rp2.StateMachine(SM_TX, spi_tx, in_base=Pin(sck, Pin.IN), out_base=Pin(miso),
                                      set_base=Pin(miso), jmp_pin=Pin(cs, Pin.IN, Pin.PULL_UP))
        # receive: MOSI bytes into the ring, forever (self.ring keeps the memory alive)
        self.ring, self.ring_addr = aligned_buffer(1 << RING_BITS, 1 << RING_BITS)
        self.rd = 0
        self.dma_rx = rp2.DMA()
        ctrl = self.dma_rx.pack_ctrl(size=0, inc_read=False, inc_write=True, ring_size=RING_BITS, ring_sel=True,
                                     treq_sel=DREQ_RX)
        self.dma_rx.config(read=RXF_RX, write=self.ring_addr, count=DMA_ENDLESS, ctrl=ctrl, trigger=True)
        # transmit: the idle channel loops over IDLE (self.idle keeps it alive); the reply channel sends one
        # frame from self.reply, then its chain restarts the idle channel
        self.idle, self.idle_addr = aligned_buffer(4, 4)
        self.idle[:] = spi_frame.IDLE
        self.reply = bytearray(0)
        self.dma_idle = rp2.DMA()
        self.dma_tx = rp2.DMA()
        self.ctrl_idle = self.dma_idle.pack_ctrl(size=0, inc_read=True, inc_write=False, ring_size=2,
                                                 ring_sel=False, treq_sel=DREQ_TX)
        self.ctrl_idle_off = self.dma_idle.pack_ctrl(enable=False, size=0, inc_read=True, inc_write=False,
                                                     ring_size=2, ring_sel=False, treq_sel=DREQ_TX)
        self.ctrl_reply = self.dma_tx.pack_ctrl(size=0, inc_read=True, inc_write=False, treq_sel=DREQ_TX,
                                                chain_to=self.dma_idle.channel)
        self._arm_idle(True)
        self.sm_rx.active(1)
        self.sm_tx.active(1)

    def _arm_idle(self, start):
        self.dma_idle.config(read=self.idle_addr, write=TXF_TX, count=DMA_ENDLESS, ctrl=self.ctrl_idle,
                             trigger=start)

    def _stop_idle(self):
        self.dma_idle.ctrl = self.ctrl_idle_off     # RP2350-E5: clear EN before the abort (a non-triggering
        self.dma_idle.active(0)                     # CTRL write), or the aborted channel can start again

    def _check(self):
        if self.busy and not self.dma_tx.active():
            self.busy = False           # the frame is in the FIFO and the chain has restarted the idle stream
            self.flush()
        w = (self.dma_rx.write - self.ring_addr) & ((1 << RING_BITS) - 1)
        if w != self.rd:
            if w > self.rd:
                data = bytes(self.ring[self.rd:w])
            else:
                data = bytes(self.ring[self.rd:]) + bytes(self.ring[:w])
            self.rd = w
            self.lines.extend(self.parser.feed(data))
        return bool(self.lines)

    def poll(self, ms=0):
        """True when a command line is waiting; waits up to ms for one, like select.poll.  Also starts the next
        reply frame once the last one has gone to the FIFO."""
        t0 = time.ticks_ms()
        while not self._check():
            if time.ticks_diff(time.ticks_ms(), t0) >= ms:
                return False
            time.sleep_ms(1)
        return True

    def readline(self):
        """The next command line with its newline, or "" (none waiting, or a bad frame was answered)."""
        while self.lines:
            s = self.lines.pop(0)
            if isinstance(s, str):
                return s + "\n"
            self.bad += 1
            if s[:2] != b"W ":          # W never replies: COMMIT's count and sum report the lost line
                self.write("ERR bad SPI frame\n")
                self.flush()
        return ""

    def write(self, s):
        """Queue reply text; it goes out when flush() is called (after every command, and for events).  While no
        master reads, only the newest PENDING_MAX bytes are kept, as whole lines behind one OVERFLOW line."""
        self.pending += s.encode() if isinstance(s, str) else bytes(s)
        if len(self.pending) > PENDING_MAX:
            p = self.pending
            i = p.find(b"\n", len(p) - PENDING_MAX + len(OVERFLOW))
            self.pending = OVERFLOW + (p[i + 1:] if i >= 0 else b"")

    def flush(self):
        """Send what is queued, at most spi_frame.MAX_FRAME bytes per frame (whole lines where they fit); the
        rest follows from poll() frame by frame."""
        if not self.pending or self.busy:
            return
        p = self.pending
        n = len(p)
        if n > spi_frame.MAX_FRAME:
            n = p.rfind(b"\n", 0, spi_frame.MAX_FRAME) + 1 or spi_frame.MAX_FRAME
        self.pending = p[n:]
        self.reply = bytearray(spi_frame.frame(spi_frame.ACK_MARK, p[:n]))     # the DMA reads it: keep it
        self._stop_idle()               # the FIFO still holds a few idle bytes; they go out before the frame
        self._arm_idle(False)           # started again by the reply channel's chain
        self.dma_tx.config(read=uctypes.addressof(self.reply), write=TXF_TX, count=len(self.reply),
                           ctrl=self.ctrl_reply, trigger=True)
        self.busy = True
