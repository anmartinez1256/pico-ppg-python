"""
transport.py - how the PC reaches the Pico: over USB serial (pyserial) or over SPI (spidev on a Raspberry Pi).
Both present the same byte-stream interface to PicoLink:  write(bytes), read() -> bytes, close().
A serial port is opened for exclusive use: PortBusyError (an OSError) if another program already has it.
The SPI transport frames every line with spi_frame, keeps every byte it clocks on MISO as one stream and
parses the slave's frames out of it; it raises OSError when nothing drives MISO (no slave answering).
"""
import errno, os, time
import spi_frame


class PortBusyError(OSError):
    """The serial port is open in another program (Thonny, mpremote, a serial terminal, a second GUI)."""


def _busy(ex):
    """True if a pyserial open error means another program holds the port."""
    s = str(ex)
    return (getattr(ex, "errno", None) in (errno.EAGAIN, errno.EWOULDBLOCK, errno.EBUSY)
            or "exclusively lock" in s                             # the flock taken by exclusive=True
            or (os.name == "nt" and "Access is denied" in s))      # Windows: the port is already open


class SerialTransport:
    kind = "usb"

    def __init__(self, port, baud=115200, exclusive=True):
        import serial
        self.port = port
        try:
            try:
                self.ser = serial.Serial(port, baud, timeout=0, write_timeout=10, exclusive=exclusive)
            except (TypeError, ValueError) as ex:                # pyserial < 3.3: "unexpected keyword arguments:
                if "exclusive" not in str(ex):                   # {'exclusive': True}" (a ValueError); Windows
                    raise                                        # refuses exclusive=False; either way, open plain
                self.ser = serial.Serial(port, baud, timeout=0, write_timeout=10)
        except serial.SerialException as ex:
            if _busy(ex):
                raise PortBusyError(f"{port} is busy: another program has it open (Thonny, mpremote, a serial "
                                    f"terminal or a second copy of this program). Close it and connect again.") from ex
            raise
        time.sleep(0.05)
        self.ser.reset_input_buffer()

    @property
    def name(self):
        return self.port

    def write(self, data):
        self.ser.write(data)

    def read(self, n=4096):
        return self.ser.read(n)

    def close(self):
        try:
            self.ser.close()
        except Exception:
            pass


class SpiTransport:
    """Master side of the SPI link: bus/device as in /dev/spidevB.D on the Pi (CE0 = the timing Pico in the wiring
    described in the README).  dev= lets the tests inject a fake spidev (xfer2, close)."""
    kind = "spi"
    PROBE = 12                  # bytes per read(): past the 9 idle bytes the slave may hold in front of a frame
    DEAD_S, DEAD_N = 0.2, 5     # probes all 0x00 or all 0xFF for this long and this often: no slave drives MISO
    MAX_XFER = 4096             # py-spidev's default bufsiz: the longest single transfer

    def __init__(self, bus=0, device=0, speed=500000, dev=None):
        self.bus, self.device = bus, device
        if dev is None:
            import spidev
            dev = spidev.SpiDev()
            dev.open(bus, device)
            dev.max_speed_hz = speed
            dev.mode = 0
        self.dev = dev
        self._out = b""         # start of a line not sent yet
        self._rx = b""          # MISO bytes clocked and not parsed yet: at most one partial frame
        self._dead_t, self._dead_n = None, 0
        self.bad_frames = 0     # frames dropped for a bad psum

    @property
    def name(self):
        return f"spi{self.bus}.{self.device}"

    def _xfer(self, data):
        got = bytes(self.dev.xfer2(list(data)))
        self._rx += got         # every byte clocked belongs to the slave's stream, command transfers included
        return got

    def write(self, data):
        """Send each complete line as one command frame (ValueError if a line is over spi_frame.MAX_FRAME)."""
        self._out += bytes(data)
        while b"\n" in self._out:
            line, self._out = self._out.split(b"\n", 1)
            self._xfer(spi_frame.command_frame(line))

    def read(self, n=4096):
        """Text of the complete frames the slave has sent (its lines end with a newline), b"" if none.  Clocks
        one probe of PROBE bytes, plus only the bytes a partial frame still lacks.  n is a soft limit."""
        out = b""
        probed = False
        budget = 4 * (spi_frame.MAX_FRAME + 5)
        while True:
            frames, self._rx, need = spi_frame.scan(self._rx, spi_frame.ACK_MARK)
            for ok, p in frames:
                if ok:
                    out += p
                else:
                    self.bad_frames += 1
            if len(out) >= n or budget <= 0 or (probed and not need):
                return out
            if need:
                k = min(need, budget, self.MAX_XFER)
                self._xfer(bytes(k))
            else:
                k = self.PROBE
                probed = True
                self._watch(self._xfer(bytes(k)))
            budget -= k

    def _watch(self, got):
        """A slave whose PIO runs always drives MISO (at least the idle frame); raise OSError once probes have
        read all 0x00 or all 0xFF (a Pico that is off, unplugged, resetting or not running spi_link) for DEAD_S
        seconds.  A Pico whose Python has stopped but whose PIO and DMA still run looks alive here: only reply
        timeouts show that."""
        if got.count(0) < len(got) and got.count(0xFF) < len(got):
            self._dead_t, self._dead_n = None, 0
            return
        now = time.monotonic()
        if self._dead_t is None:
            self._dead_t = now
        self._dead_n += 1
        if self._dead_n >= self.DEAD_N and now - self._dead_t >= self.DEAD_S:
            raise OSError(f"no SPI slave answering on {self.name} (MISO stays at 0x{got[0]:02x})")

    def close(self):
        self._out, self._rx = b"", b""
        try:
            self.dev.close()
        except Exception:
            pass


def open_transport(spec):
    """spec: {"type": "usb", "port": "..."} or {"type": "spi", "bus": 0, "device": 0, "speed": 500000}."""
    if spec.get("type", "usb") == "spi":
        return SpiTransport(int(spec.get("bus", 0)), int(spec.get("device", 0)), int(spec.get("speed", 500000)))
    return SerialTransport(spec["port"])
