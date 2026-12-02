# mpy_spi_check.py - run spi_frame.py, and the builtins firmware/spi_link.py relies on, under MicroPython.
# No SPI wiring is needed.  Run it from the rev1 folder:
#   MicroPython unix port:  micropython tests/mpy_spi_check.py
#   any Pico (USB only):    mpremote mount firmware run tests/mpy_spi_check.py
#       Nothing is written to the Pico's flash (mount serves firmware/ from the PC), but mpremote stops the
#       main.py that is running for the length of the run: use a spare Pico, or the timing Pico with the RF
#       off and the outputs disabled, and unplug it or press reset afterwards so main.py starts again.
#   CPython:                python3 tests/mpy_spi_check.py      (tests/test_all.py runs it this way)
# It prints one line per failed check and ends with "PASS <n> checks" (exit 0) or "FAIL <k> of <n> checks"
# (exit 1).  Only MicroPython syntax here: no f-strings, no walrus, no bytes.hex() (tests/test_all.py checks).
import sys

try:
    import spi_frame
except ImportError:                     # run from the rev1 folder or from tests/: find firmware/spi_frame.py
    try:
        _here = __file__.rsplit("/", 1)[0] if "/" in __file__ else "."
    except NameError:                   # mpremote run executes the text: no __file__
        _here = "."
    for _d in ("firmware", "../firmware", _here + "/../firmware"):
        sys.path.append(_d)
    import spi_frame

N = [0, 0]                              # checks, failures


def check(ok, what):
    N[0] += 1
    if not ok:
        N[1] += 1
        print("FAIL: " + what)


def raises(fn, exc):
    try:
        fn()
    except exc:
        return True
    except Exception:
        return False
    return False


def group(name, fn):
    """Run one group of checks; an exception in it counts as one failed check."""
    try:
        fn()
    except Exception as ex:
        N[0] += 1
        N[1] += 1
        print("FAIL: %s raised %s: %s" % (name, type(ex).__name__, ex))


def builtin_ops():
    # bytes.find / rfind with start and end (spi_frame.scan, spi_link.write and spi_link.flush)
    check(b"xAyAz".find(b"A") == 1 and b"xAyAz".find(b"A", 2) == 3 and b"xAyAz".find(b"A", 4) == -1,
          "bytes.find(sub, start)")
    check(b"xAyAz".find(b"A", 9) == -1, "bytes.find with start past the end")
    p = b"a\nbb\ncc\n"
    check(p.rfind(b"\n", 0, 5) == 4 and p.rfind(b"\n", 0, 4) == 1 and p.rfind(b"\n", 0, 1) == -1,
          "bytes.rfind(sub, start, end): end is exclusive")
    check((p.rfind(b"\n", 0, 1) + 1 or 7) == 7 and (p.rfind(b"\n", 0, 5) + 1 or 7) == 5,
          "spi_link.flush's split: rfind(...) + 1 or MAX_FRAME")
    q = b"L1\nL2\nL3\n"
    i = q.find(b"\n", 3)
    check(i == 5 and q[i + 1:] == b"L3\n", "spi_link.write's trim: find(b'\\n', start), then the rest")
    # a failed UTF-8 decode is a ValueError (CommandParser.feed catches ValueError)
    check(raises(lambda: b"\xff\xfe".decode(), ValueError), "b'\\xff\\xfe'.decode() raises a ValueError (UnicodeError)")
    check(raises(lambda: b"OK \xc3".decode(), ValueError), "a cut-off UTF-8 sequence raises a ValueError")
    check(raises(lambda: b"\xff".decode(), UnicodeError), "the decode error is a UnicodeError")
    check(b"PING".decode() == "PING" and "OK 1\n".encode() == b"OK 1\n", "plain ASCII decode / encode")
    # memoryview slice assignment (spi_link: self.idle[:] = spi_frame.IDLE), bytes() of a view, bytearray(bytes)
    raw = bytearray(8)
    mv = memoryview(raw)[2:6]
    mv[:] = b"\xa5\x00\x00\x5a"
    check(raw == bytearray(b"\x00\x00\xa5\x00\x00\x5a\x00\x00") and len(mv) == 4, "memoryview slice assignment")
    ring = memoryview(bytearray(b"0123456789"))
    check(bytes(ring[7:]) + bytes(ring[:3]) == b"789012" and bytes(ring[2:5]) == b"234",
          "bytes() of a memoryview slice, and + (spi_link's ring wrap-around)")
    check(bytes(bytearray(b"\xa5\x01\x00\x5b")) == b"\xa5\x01\x00\x5b" and len(bytearray(b"abc")) == 3, "bytearray(bytes)")
    check(b"W 0000"[:2] == b"W " and b"PING"[:2] != b"W ", "bytes slice compare (spi_link.readline)")
    check((sum((200, 1)) + 0x5A) & 0xFF == 0x23 and sum(b"PING") == 302, "sum() of a tuple and of bytes")
    lines = ["a", b"b"]
    check(lines.pop(0) == "a" and isinstance(lines[0], bytes) and not isinstance(lines[0], str), "list.pop(0), isinstance")


def aligned():
    # spi_link.aligned_buffer / main.aligned_buffer: only where uctypes exists (MicroPython)
    try:
        import uctypes
    except ImportError:
        return
    for size, align in ((4, 4), (100, 256), (4096, 4096)):
        raw = bytearray(size + align)
        off = (-uctypes.addressof(raw)) % align
        view, addr = memoryview(raw)[off:off + size], uctypes.addressof(raw) + off
        view[0], view[-1] = 0x5A, 0xA5
        check(addr % align == 0 and len(view) == size and raw[off] == 0x5A and raw[off + size - 1] == 0xA5,
              "aligned_buffer(%d, %d): address aligned, the view writes there" % (size, align))
    idle = memoryview(bytearray(8))[4:8]
    idle[:] = spi_frame.IDLE
    check(bytes(idle) == b"\xa5\x00\x00\x5a", "idle[:] = spi_frame.IDLE")


def frames():
    sf = spi_frame
    check(sf.IDLE == b"\xa5\x00\x00\x5a" and sf.MAX_FRAME == 1024, "IDLE is A5 00 00 5A, MAX_FRAME 1024")
    check(sf.csum((0, 0)) == 0x5A and sf.csum(b"") == 0x5A and sf.sum8(b"\xff\x02") == 1, "csum / sum8")
    check(sf.command_frame("STATUS?") == b"\xc0\x07\x00\x61STATUS?\x7d", "command_frame('STATUS?')")
    check(sf.command_frame("STATUS?\n") == sf.command_frame(b"STATUS?"), "command_frame drops the newline, takes bytes")
    check(sf.command_frame("PING") == b"\xc0\x04\x00\x5ePING\x88", "command_frame('PING')")
    rf = sf.reply_frame("OK 1\n")
    check(rf[:4] == b"\xa5\x05\x00\x5f" and rf[4:9] == b"OK 1\n" and rf[9] == sf.csum(b"OK 1\n") and len(rf) == 10,
          "reply_frame('OK 1\\n')")
    check(sf.reply_frame(bytearray(b"OK 1\n")) == rf, "reply_frame(bytearray)")
    big = sf.reply_frame("x" * 300)
    check(big[1:4] == bytes((300 & 0x7F, 300 >> 7, sf.csum((300 & 0x7F, 300 >> 7)))) and len(big) == 305,
          "300-byte payload: 7-bit length bytes")
    check(raises(lambda: sf.frame(sf.CMD, b"x" * (sf.MAX_FRAME + 1)), ValueError), "a payload over MAX_FRAME is refused")
    check(len(sf.frame(sf.CMD, b"x" * sf.MAX_FRAME)) == sf.MAX_FRAME + 5, "a MAX_FRAME payload is framed")
    check(sf.header(rf, 0) == 5 and sf.header(rf[:3], 0) == -2 and sf.header(b"\xa5\x05\x00\x00", 0) == -1
          and sf.header(b"\xa5\xff", 0) == -1 and sf.header(b"\xa5\x00\x10\x6a", 0) == -1, "header(): n, -2 short, -1 bad")


def scanning():
    sf = spi_frame
    ev = sf.reply_frame("EVT b\n")
    buf = b"\x00\x13" + sf.IDLE + sf.reply_frame("OK a\n") + sf.IDLE + ev[:5]
    fr, rest, need = sf.scan(buf, sf.ACK_MARK)
    check(fr == [(True, b""), (True, b"OK a\n"), (True, b"")] and rest == ev[:5] and need == len(ev) - 5,
          "scan: junk skipped, idle frames, a reply, the partial frame kept: %r %r %r" % (fr, rest, need))
    fr, rest, need = sf.scan(rest + ev[5:], sf.ACK_MARK)
    check(fr == [(True, b"EVT b\n")] and rest == b"" and need == 0, "scan: the partial frame completes")
    bad = bytearray(sf.reply_frame("OK 2\n"))
    bad[-1] ^= 0x01
    fr, rest, need = sf.scan(bytes(bad) + sf.reply_frame("DONE 4\n"), sf.ACK_MARK)
    check(fr == [(False, b"OK 2\n"), (True, b"DONE 4\n")] and rest == b"" and need == 0,
          "scan: a bad psum comes back as (False, payload), the next frame parses: %r" % (fr,))
    fr, rest, need = sf.scan(b"\xa5\x00", sf.ACK_MARK)
    check(fr == [] and rest == b"\xa5\x00" and need == 2, "scan: a header cut short is kept")
    ph = 0
    for n in (0, 1, 5, 127, 128, 300, 1024):
        pay = bytes(0x41 + i % 26 for i in range(n))
        for st in range(8):
            fr, rest, need = sf.scan((sf.IDLE * 3)[1:1 + st] + sf.reply_frame(pay), sf.ACK_MARK)
            ph += bool(rest or need or [p for ok, p in fr if p or not ok] != ([pay] if n else []))
    check(ph == 0, "stale idle bytes never combine with a reply header (%d bad cases)" % ph)


def parser():
    sf = spi_frame
    cp = sf.CommandParser()
    check(cp.feed(b"\x00\x00" + sf.command_frame("PING") + sf.command_frame("OE 1")[:4]) == ["PING"],
          "parser: junk skipped, partial frame kept")
    check(cp.feed(sf.command_frame("OE 1")[4:]) == ["OE 1"], "parser: completed across feeds")
    out = []
    for b in sf.command_frame("STOP") + sf.command_frame("STATUS?"):
        out += cp.feed(bytes((b,)))
    check(out == ["STOP", "STATUS?"], "parser: fed one byte at a time: %r" % (out,))
    flip = bytearray(sf.command_frame("OE 0"))
    flip[5] ^= 0x01                                         # 'OE 0' -> 'OD 0'
    check(cp.feed(bytes(flip) + sf.command_frame("STOP")) == [b"OD 0", "STOP"],
          "parser: a flipped bit fails psum (bytes back), the next frame parses")
    r = cp.feed(sf.frame(sf.CMD, b"\xff\xfe") + sf.command_frame("PING"))
    check(r == [b"\xff\xfe", "PING"] and isinstance(r[0], bytes),
          "parser: a non-UTF-8 payload comes back as bytes, the next command parses: %r" % (r,))
    check(cp.feed(b"\xc0\xff\xff" + sf.command_frame("OE 0")) == ["OE 0"], "parser: C0 FF FF is no header")
    check(cp.feed(bytearray(sf.command_frame("CLEAR"))) == ["CLEAR"], "parser: fed a bytearray")
    check(cp.feed(memoryview(sf.command_frame("RUN 0"))) == ["RUN 0"], "parser: fed a memoryview")
    w = "W " + "00000000 " * 113                            # 1019 characters: one frame near MAX_FRAME
    wf = sf.command_frame(w)
    check(cp.feed(wf[:600]) == [] and cp.feed(wf[600:]) == [w], "parser: a near-MAX_FRAME W line")
    check(cp.buf == b"", "parser: nothing left over")


for _name, _fn in (("builtins", builtin_ops), ("aligned_buffer", aligned), ("frames", frames), ("scan", scanning),
                   ("CommandParser", parser)):
    group(_name, _fn)
_impl = getattr(sys, "implementation", None)
print("%s %s on %s, spi_frame from %s" % (getattr(_impl, "name", "?"), getattr(_impl, "version", "?"), sys.platform,
                                          getattr(spi_frame, "__file__", "?")))
if N[1]:
    print("FAIL %d of %d checks" % (N[1], N[0]))
    sys.exit(1)
print("PASS %d checks" % N[0])
