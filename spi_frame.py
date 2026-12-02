"""
spi_frame.py - the framing used when a Pico is reached over SPI instead of USB.  Pure Python, shared by the
PC (transport.py) and the Picos (firmware/spi_link.py).  The two copies must stay byte-identical.

Every frame, in both directions:      mark n_lo n_hi hsum payload psum
    mark        C0 master -> slave (one command line, no newline); A5 slave -> master (reply and event lines)
    n_lo n_hi   payload length n = n_lo | n_hi << 7; both bytes are below 0x80, and n <= MAX_FRAME
    hsum psum   csum of (n_lo, n_hi) and of the payload, csum = (sum + 0x5A) & 0xFF; no psum when n = 0
While the slave has nothing to say it streams IDLE = A5 00 00 5A, a frame with no payload.  A length byte is
never A5 and the idle hsum is not A5, so idle bytes still in the slave's FIFO in front of a reply cannot
combine with the reply's header into a false one.  The 0x5A in csum makes an all-zero frame body fail.
MISO is one continuous stream: the master keeps every byte it clocks (also those clocked while it sends a
command), skips junk and idle frames, clocks only the bytes a frame still lacks, and on a bad header or psum
drops only the mark byte and scans on.  Nothing is sent twice: a frame that fails psum is lost.
tests/mpy_spi_check.py runs this file (and the builtins spi_link.py relies on) under MicroPython, with no SPI
wiring: micropython tests/mpy_spi_check.py, or mpremote mount firmware run tests/mpy_spi_check.py on a Pico.
"""
CMD, ACK_MARK = 0xC0, 0xA5
MAX_FRAME = 1024                # payload bytes per frame, both directions
CSUM_KEY = 0x5A


def sum8(data):
    return sum(data) & 0xFF


def csum(data):
    """Check byte of a header (the two length bytes) or of a payload."""
    return (sum(data) + CSUM_KEY) & 0xFF


def frame(mark, payload):
    """mark + payload (bytes, at most MAX_FRAME) -> one frame."""
    n = len(payload)
    if n > MAX_FRAME:
        raise ValueError("SPI frame too long (%d > %d bytes)" % (n, MAX_FRAME))
    lo, hi = n & 0x7F, n >> 7
    head = bytes((mark, lo, hi, csum((lo, hi))))
    return head + payload + bytes((csum(payload),)) if n else head


IDLE = frame(ACK_MARK, b"")


def command_frame(line):
    """Text line (str or bytes) -> bytes for one SPI transaction."""
    if isinstance(line, str):
        line = line.encode()
    return frame(CMD, line.rstrip(b"\n"))


def reply_frame(text):
    """Reply text (str or bytes, may hold several lines) -> the bytes the slave streams out."""
    return frame(ACK_MARK, text.encode() if isinstance(text, str) else bytes(text))


def header(buf, i):
    """Payload length of the frame whose mark is buf[i]; -1 if buf[i:i + 4] is not a valid header, -2 if buf
    ends before the header does and the bytes so far fit."""
    have = len(buf) - i
    lo = buf[i + 1] if have > 1 else 0
    hi = buf[i + 2] if have > 2 else 0
    n = lo | hi << 7
    if lo > 0x7F or hi > 0x7F or n > MAX_FRAME:
        return -1
    if have < 4:
        return -2
    return n if buf[i + 3] == csum((lo, hi)) else -1


def scan(buf, mark):
    """Split the frames with this mark off buf.  Returns (frames, rest, need): frames is a list of (ok, payload),
    ok False when psum is wrong; rest is a partial frame at the end of buf (empty if none) and need the number
    of bytes it still lacks.  Junk and false headers are skipped."""
    frames = []
    m = bytes((mark,))
    i = buf.find(m)
    while i >= 0:
        n = header(buf, i)
        if n == -2:
            return frames, buf[i:], i + 4 - len(buf)
        if n >= 0:
            end = i + 4 + (n + 1 if n else 0)
            if end > len(buf):
                return frames, buf[i:], end - len(buf)
            p = buf[i + 4:i + 4 + n]
            if n == 0 or buf[end - 1] == csum(p):
                frames.append((True, p))
                i = buf.find(m, end)
                continue
            frames.append((False, p))
        i = buf.find(m, i + 1)
    return frames, buf[:0], 0


class CommandParser:
    """Slave side: feed the bytes from the master, get back the command lines (str, no newline) in order.  A
    frame with a valid header whose payload fails psum or is not UTF-8 comes back as its payload bytes, so the
    slave can answer ERR.  Keeps at most one partial frame between feeds."""

    def __init__(self):
        self.buf = b""

    def feed(self, data):
        frames, self.buf, _ = scan(self.buf + bytes(data), CMD)
        out = []
        for ok, p in frames:
            if ok:
                try:
                    out.append(bytes(p).decode())
                    continue
                except ValueError:              # UnicodeError
                    pass
            out.append(bytes(p))
        return out
