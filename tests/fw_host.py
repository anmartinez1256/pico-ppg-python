"""Run a real firmware file (main.py by default, or the one named as the third argument) under CPython with
emulated hardware, stdio on a pty fd:  python3 tests/fw_host.py <pty master fd> <dump.json> [firmware.py]
A 0x03 byte raises KeyboardInterrupt like Ctrl-C on the USB port; the emulator then prints the REPL banner and
exits with status 130.  It also exits (status 0) when the other end of the pty is gone, so an orphan does not spin.
The tests start it through tests/support.py's FirmwareProcess, which waits for 'EVT ready' and keeps its stderr."""
import os, sys, importlib.util
HERE = os.path.dirname(os.path.abspath(__file__))
sys.path.insert(0, os.path.join(HERE, "mocks"))
fd, dump = int(sys.argv[1]), sys.argv[2]
FW = sys.argv[3] if len(sys.argv) > 3 else os.path.join(HERE, "..", "firmware", "main.py")
import hw, micropython, support
hw.HW.dump_path = dump
if os.environ.get("PPG_FW_GP20") == "0":           # a VER 2.0 board: its board-ID strap holds GP20 low (board=ver2)
    hw.HW.pins[20] = 0
if os.environ.get("PPG_FW_NO5V") == "1":           # USB only, J4 unplugged: OE 1's supply check reads GP16 low
    hw.HW.supply5v = False
support.install_micropython_time(wrap=True)       # rp2 ticks that wrap at 2**30 ms, crossed 5 s in


def _byte():
    try:
        b = os.read(fd, 1)
    except OSError:
        b = b""
    if not b:
        os._exit(0)                                               # EOF / EIO: the test process has gone
    if b == b"\x03" and micropython._intr_char == 3:
        raise KeyboardInterrupt
    return b


class Bytes:
    """sys.stdin.buffer: raw bytes."""
    def fileno(self): return fd
    def read(self, n=1):
        return b"".join(_byte() for _ in range(n))
    def readinto(self, b):
        for i in range(len(b)):
            b[i] = _byte()[0]
        return len(b)


class In:
    buffer = Bytes()
    def fileno(self): return fd
    def read(self, n=1):
        """n characters, like MicroPython's text stdin: a byte >= 0x80 starts a UTF-8 character, and read() waits
        for the 1-4 bytes that should follow it (a following LF is swallowed)."""
        out = bytearray()
        for _ in range(n):
            b = _byte()[0]
            out.append(b)
            k = 0 if b < 0x80 else 1 if b & 0xE0 == 0xC0 else 2 if b & 0xF0 == 0xE0 else 3 if b & 0xF8 == 0xF0 else 4
            for _ in range(k):
                out += _byte()
        return out.decode("utf-8", "replace")
    def readinto(self, b):
        return self.buffer.readinto(b)
    def readline(self):
        out = bytearray()
        while True:
            b = _byte()
            out += b
            if b == b"\n":
                break
        return out.decode("latin-1")

class Out:
    def write(self, s): os.write(fd, s.encode())
    def flush(self): pass

sys.stdin, sys.stdout = In(), Out()
spec = importlib.util.spec_from_file_location("ppg_fw", FW)
fw = importlib.util.module_from_spec(spec)
spec.loader.exec_module(fw)
try:
    fw.main()
except KeyboardInterrupt:
    os.write(fd, b"Traceback (most recent call last):\r\nKeyboardInterrupt: \r\n>>> ")
    os._exit(130)
