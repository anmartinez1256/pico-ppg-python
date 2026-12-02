"""
dsox.py - Keysight DSOX2002A (InfiniiVision 2000 X-series) over USB, for acquiring and storing the NMR signal.

The scope is a USB-TMC instrument: pip install pyvisa pyvisa-py pyusb plus a libusb backend (or NI-VISA / Keysight IO
Libraries), and it appears as a resource like USB0::0x2A8D::0x1797::MY5xxxxxxx::INSTR, or with Agilent's IDs on older
units (the bench's DSO-X 2002A: USB0::0x0957::0x179B::MY59127273::INSTR).  find_resources() lists the USB instruments and says why the list is empty; DSOX2002A.open() checks *IDN?.

Triggering in the PICO NMR Pulse Programmer (formerly PPG-10): the timing Pico's TRIG output (SMA J9) goes to the
scope's EXT TRIG input, so every scan's TRIG pulse starts an acquisition.  The scope's TRIG OUT is always on (with no
mask or WaveGen licence :CALibrate:OUTPut accepts only TRIGgers; MASK and WAVEgen give -220), so this driver leaves it
alone: cable it to the Pico's trigger input (J14) only when the scope should start runs (external start in the run
settings).

Waveforms come back as 16-bit words and are scaled with the preamble; save_csv() writes time / volts columns.
Points: while the scope runs, :WAVeform:POINts takes at most 50 000 (more gives -222 "Data out of range"), so apply()
sets the RAW points only in NORMal mode (AVER, at most 1000) and acquire() sets them after :STOP.
I/O: 3 s timeout for commands and short queries, longer for a waveform block in proportion to its size.  A timeout
or a transient I/O error (VI_ERROR_IO) sends a device clear and keeps the session (MAX_TIMEOUTS in a row close it); a
lost connection closes the session and raises ScopeLinkError.  pyvisa-py's USB sessions report a write timeout as a
ValueError ("[Errno 60] Operation timed out", pyusb's USBTimeoutError as its context) and have no device clear
(VI_ERROR_NSUP_OPER): both are handled, the clear then goes out as a USBTMC clear on the session's own USB handle,
which frees a scope whose parser hangs on a waveform query.  The "-310 System error" a clear leaves is read off.
PPG_NO_VISA=1 in the environment turns VISA off (emulators, previews, rehearsals): find_resources() scans nothing and
open() refuses a real resource; a device handed to open() (dev=, a FakeScope) still works.
FakeScope stands in for the instrument in the tests.
"""
import errno, math, os, struct, time
from types import SimpleNamespace

DEFAULT_SETTINGS = {
    "ch1": True, "ch2": True, "ch1_scale": 0.5, "ch2_scale": 0.5, "ch1_offset": 0.0, "ch2_offset": 0.0, "coupling": "DC",
    "timebase": 1e-4, "delay": 0.0,                      # s/div, trigger-to-centre delay
    "trig_source": "EXT", "trig_slope": "POS", "trig_level": 2.0,
    "acq_type": "AVER", "acq_count": 16, "points": 1000,  # AVER delivers at most 1000 points
}
CHANNELS = (1, 2)
CTRL_TIMEOUT_MS = 3000                                   # commands and short queries
DATA_BYTES_PER_MS = 100                                  # slowest transfer assumed when sizing the :WAVeform:DATA? timeout
MAX_TIMEOUTS = 3                                         # timeouts / I/O errors in a row before the session is closed
POINTS_NORMAL = (100, 250, 500, 1000)                    # :WAVeform:POINts in NORMal mode, and all that AVERage delivers
POINTS_RAW = (100, 250, 500, 1000, 2000, 5000, 10000, 20000, 50000, 100000)   # RAW mode (NORM, HRES), set after :STOP
POINTS_WHILE_RUNNING = 50000                             # most :WAVeform:POINts takes while the scope runs (else -222)
ACQ_COUNT_MIN, ACQ_COUNT_MAX = 2, 65536                  # :ACQuire:COUNt range
ACQ_TYPES = {"NORM": "NORMal", "AVER": "AVERage", "HRES": "HRESolution"}
PREAMBLE_TYPES = {0: "NORM", 1: "PEAK", 2: "AVER", 3: "HRES"}
VI_ERROR_TMO = -1073807339                               # VISA status codes (pyvisa VisaIOError.error_code)
VI_ERROR_IO = -1073807298                                # transient: handled like a timeout
VI_ERROR_NSUP_OPER = -1073807257                         # pyvisa-py's answer to a device clear on a USB session
VI_LINK_LOST = (-1073807194, -1073807346, -1073807343)   # CONN_LOST, INV_OBJECT, RSRC_NFOUND
USBTMC_INITIATE_CLEAR, USBTMC_CHECK_CLEAR_STATUS = 5, 6  # USBTMC class requests (USBTMC 1.0, 4.2.1.6 / 4.2.1.7)
USBTMC_SUCCESS, USBTMC_PENDING = 0x01, 0x02              # their status byte
USBTMC_REQ_IN = 0xA1                                     # bmRequestType: device to host, class, interface
CLEAR_CTRL_MS = 2000                                     # timeout of each USBTMC clear request
CLEAR_POLL_S, CLEAR_WAIT_S = 0.1, 2.0                    # CHECK_CLEAR_STATUS polled this often while pending, this long
CLEAR_DRAIN_MS = 1000                                    # timeout of the :SYSTem:ERRor? reads after a device clear
ERR_AFTER_CLEAR = -310                                   # "System error": what the scope queues for a device clear
NO_VISA_ENV = "PPG_NO_VISA"                              # set (1) = no VISA scan, no real resource opened


class ScopeError(RuntimeError):
    pass


class ScopeLinkError(ScopeError):
    """The connection to the scope is gone; the session has been closed."""
    pass


def visa_off():
    """True when PPG_NO_VISA is set (anything but '', 0, no, false, off): emulators and previews never touch the
    real instruments."""
    return os.environ.get(NO_VISA_ENV, "").strip().lower() not in ("", "0", "no", "false", "off")


def _inner(ex):
    """The error pyvisa-py wrapped: its USB write raises ValueError(str(e)) inside 'except usb.core.USBError as e', so
    the pyusb error is only the ValueError's __context__ (its __cause__ when chained with 'from').  None when ex has a
    VISA status or an errno of its own, or wraps nothing."""
    if getattr(ex, "error_code", None) is not None or isinstance(ex, OSError):
        return None
    return ex.__cause__ if ex.__cause__ is not None else ex.__context__


def _timeout_like(ex):
    """ex itself says timeout: VI_ERROR_TMO, TimeoutError, a ...Timeout... class (pyusb's USBTimeoutError, pyvisa-py's
    USBTimeoutException), errno ETIMEDOUT (60 on macOS, 110 on Linux; negative from libusb), or, with no status or
    errno of its own, the text 'timed out' (pyvisa-py's ValueError('[Errno 60] Operation timed out'))."""
    if getattr(ex, "error_code", None) == VI_ERROR_TMO or isinstance(ex, TimeoutError) or "timeout" in type(ex).__name__.lower():
        return True
    e = getattr(ex, "errno", None)
    if isinstance(e, int):
        return abs(e) == errno.ETIMEDOUT
    if getattr(ex, "error_code", None) is not None:
        return False
    return "timed out" in str(ex).lower()


def _is_timeout(ex):
    inner = _inner(ex)
    return _timeout_like(ex) or (inner is not None and _timeout_like(inner))


def _is_transient(ex):
    """A timeout or an I/O error that may clear up (VI_ERROR_IO, or pyusb's EIO / EPIPE, also wrapped by pyvisa-py)."""
    if _is_timeout(ex):
        return True
    return any(getattr(e, "error_code", None) == VI_ERROR_IO
               or (isinstance(e, OSError) and getattr(e, "errno", None) in (errno.EIO, errno.EPIPE))
               for e in (ex, _inner(ex)) if e is not None)


def _is_link_lost(ex):
    """A VISA 'connection lost' status, a closed session, or an OSError (pyusb: the device is gone), also the pyusb
    error pyvisa-py wrapped in a ValueError.  Checked after _is_transient."""
    return (getattr(ex, "error_code", None) in VI_LINK_LOST or type(ex).__name__ == "InvalidSession"
            or isinstance(ex, OSError) or isinstance(_inner(ex), OSError))


def _usbtmc_parts(inst):
    """(pyusb device, interface number, bulk endpoint addresses) behind an open pyvisa-py USB session; None when inst
    is not one (NI-VISA, a fake)."""
    try:
        intf = inst.visalib.sessions[inst.session].interface
        dev = intf.usb_dev
    except Exception:
        return None
    try:
        num = int(intf.usb_intf.bInterfaceNumber)
    except Exception:                                    # the USBTMC interface of the active configuration
        try:
            num = next(int(i.bInterfaceNumber) for i in dev.get_active_configuration()
                       if i.bInterfaceClass == 0xFE and i.bInterfaceSubClass == 3)
        except Exception:
            return None
    eps = []
    for name in ("usb_send_ep", "usb_recv_ep"):          # bulk-out (0x02 on the DSOX2002A), bulk-in (0x81)
        try:
            eps.append(int(getattr(intf, name).bEndpointAddress))
        except Exception:
            pass
    return dev, num, eps


def usbtmc_clear(inst, wait_s=CLEAR_WAIT_S):
    """Device clear as USBTMC requests through the open pyvisa-py session's own pyusb handle (a second handle gets
    'Access denied' while pyvisa holds the device), for a VISA without viClear on USB: INITIATE_CLEAR,
    CHECK_CLEAR_STATUS every CLEAR_POLL_S while it reports pending (wait_s at most), then the halt cleared on the
    bulk-out and bulk-in endpoints.  Every step guarded: never raises.  (True, '') when the scope finished the clear,
    else (False, why)."""
    parts = _usbtmc_parts(inst)
    if parts is None:
        return False, "not a pyvisa-py USB session"
    dev, num, eps = parts
    try:
        st = bytes(dev.ctrl_transfer(USBTMC_REQ_IN, USBTMC_INITIATE_CLEAR, 0, num, 1, timeout=CLEAR_CTRL_MS))
    except Exception as ex:
        return False, f"INITIATE_CLEAR: {ex}"
    ok, why = st[:1] == bytes([USBTMC_SUCCESS]), f"INITIATE_CLEAR answered {list(st)}"
    if ok:
        end = time.monotonic() + wait_s
        while True:
            try:
                st = bytes(dev.ctrl_transfer(USBTMC_REQ_IN, USBTMC_CHECK_CLEAR_STATUS, 0, num, 2, timeout=CLEAR_CTRL_MS))
            except Exception as ex:
                ok, why = False, f"CHECK_CLEAR_STATUS: {ex}"
                break
            if st[:1] != bytes([USBTMC_PENDING]):
                ok, why = st[:1] == bytes([USBTMC_SUCCESS]), f"CHECK_CLEAR_STATUS answered {list(st)}"
                break
            if time.monotonic() >= end:
                ok, why = False, f"clear still pending after {wait_s:g} s"
                break
            time.sleep(CLEAR_POLL_S)
    for ep in eps:
        try:
            dev.clear_halt(ep)
        except Exception:
            pass
    return ok, "" if ok else why


def _flag(reply):
    """'+1' / '1' -> True, '+0' or anything unreadable -> False."""
    try:
        return int(float(str(reply).strip())) != 0
    except (ValueError, OverflowError):
        return False


def _finite(s, key):
    try:
        v = float(s[key])
    except (TypeError, ValueError):
        raise ScopeError(f"{key} must be a number, not {s[key]!r}") from None
    if not math.isfinite(v):
        raise ScopeError(f"{key} must be a finite number, not {s[key]!r}")
    return v


def points_setting(acq_type, points):
    """(:WAVeform:POINts:MODE, points) the scope can deliver: NORMal and at most 1000 points when averaging, RAW
    otherwise; points round down to an allowed value (at least 100)."""
    avg = str(acq_type).upper() == "AVER"
    allowed = POINTS_NORMAL if avg else POINTS_RAW
    ok = [p for p in allowed if p <= points]
    return ("NORMal" if avg else "RAW"), (ok[-1] if ok else allowed[0])


def clamp_count(n):
    """An average count the scope accepts (2..65536)."""
    return max(ACQ_COUNT_MIN, min(int(n), ACQ_COUNT_MAX))


def _usb_hint(rm):
    """Why pyvisa-py sees no USB instrument ('' when that is not the reason)."""
    if not type(getattr(rm, "visalib", None)).__module__.startswith("pyvisa_py"):
        return ""
    try:
        import usb.core
        usb.core.find()
    except ImportError:
        return "pyvisa-py needs pyusb to see USB instruments: pip install pyusb (and a libusb backend)"
    except Exception as ex:
        return f"pyvisa-py found no libusb backend ({ex}): install libusb (brew install libusb, or pip install libusb-package)"
    return ""


def find_resources():
    """(VISA resource strings of USB instruments, reason): the reason says why the list is empty, '' when it is not.
    With PPG_NO_VISA set nothing is scanned (pyvisa is not even imported)."""
    if visa_off():
        return [], "VISA scan off (PPG_NO_VISA)"
    try:
        import pyvisa
    except ImportError:
        return [], "pyvisa is not installed: pip install pyvisa pyvisa-py pyusb"
    try:
        rm = pyvisa.ResourceManager()
        found = list(rm.list_resources())
    except Exception as ex:
        return [], f"VISA cannot list instruments: {ex}"
    res = [r for r in found if r.upper().startswith("USB") and r.upper().endswith("::INSTR")]
    if res:
        return res, ""
    return [], _usb_hint(rm) or "no USB instrument found: is the scope switched on and plugged in?"


def list_resources():
    """VISA resource strings of USB instruments (serial ASRL ports are left out); find_resources() says why it is empty."""
    return find_resources()[0]


def block_header(data):
    """IEEE 488.2 definite-length block header -> (header length, payload length)."""
    if not data or data[0:1] != b"#":
        raise ScopeError("waveform data is not a #-block")
    try:
        n = int(data[1:2])
        length = int(data[2:2 + n]) if n else 0
    except ValueError:
        raise ScopeError(f"bad block header {bytes(data[:12])!r}") from None
    if n == 0 or len(data) < 2 + n:
        raise ScopeError(f"bad block header {bytes(data[:12])!r}")
    return 2 + n, length


def parse_block(data):
    """IEEE 488.2 definite-length block (#8nnnnnnnn...) -> payload bytes; ScopeError when it is cut short."""
    head, length = block_header(data)
    if len(data) < head + length:
        raise ScopeError(f"waveform block cut short: {len(data) - head} of {length} bytes")
    return bytes(data[head:head + length])


class DSOX2002A:
    def __init__(self, log=None):
        self.inst, self.resource, self.idn = None, "", ""
        self.errors, self.failed = [], {}               # last :SYSTem:ERRor? entries; {ch: reason} of the last acquire
        self._timeouts = 0
        self.log = log or (lambda s: None)

    @property
    def connected(self):
        return self.inst is not None

    def open(self, resource, dev=None):
        """resource: VISA string; dev: an already open device (tests) with write / query / read_raw.  When the first
        *IDN? fails or does not come from a scope, a device clear is sent and *IDN? is asked once more (that clear also
        frees a scope an earlier program left hanging).  With PPG_NO_VISA set only dev= works."""
        self.close()
        if dev is None:
            if visa_off():
                raise ScopeError(f"cannot open {resource or 'the scope'}: VISA is off (PPG_NO_VISA is set)")
            try:
                import pyvisa
            except ImportError:
                raise ScopeError("pyvisa is not installed: pip install pyvisa pyvisa-py pyusb")
            try:
                dev = pyvisa.ResourceManager().open_resource(resource)
                dev.timeout = CTRL_TIMEOUT_MS
                dev.read_termination = "\n"
                dev.write_termination = "\n"
            except Exception as ex:
                if dev is not None:
                    try:
                        dev.close()
                    except Exception:
                        pass
                raise ScopeError(f"cannot open {resource}: {ex}") from ex
        self.inst, self.resource, self._timeouts = dev, resource, 0
        for attempt in (1, 2):                          # a second try only after a failure, behind a device clear
            try:
                idn = self.query("*IDN?").strip()
            except Exception as ex:
                if attempt == 2 or self.inst is None:   # _io_error has sent the clear, or closed on a lost link
                    self.close()
                    raise ScopeError(f"{resource} did not answer *IDN?: {ex}") from ex
                continue
            if "DSO" in idn.upper() or "MSO" in idn.upper():
                break
            if attempt == 2:
                self.close()
                raise ScopeError(f"{resource} answered '{idn}', not an InfiniiVision scope")
            self._clear()                               # maybe a reply left over from an earlier session
        self.idn = idn
        self.log(f"scope: {idn}")
        return idn

    def close(self):
        if self.inst is not None:
            try:
                self.inst.close()
            except Exception:
                pass
        self.inst = None

    # --- I/O: every call goes through _io, which turns VISA errors into ScopeError / ScopeLinkError ---------------
    def _io(self, what, name, *a):
        if self.inst is None:
            raise ScopeError("scope is not connected")
        try:
            r = getattr(self.inst, name)(*a)
        except Exception as ex:
            self._io_error(what, ex)
        self._timeouts = 0
        return r

    def _io_error(self, what, ex):
        if _is_transient(ex):
            self._timeouts += 1
            if self._timeouts < MAX_TIMEOUTS:
                sent = self._clear()
                kind = "timeout" if _is_timeout(ex) else "I/O error"
                raise ScopeError(f"{kind} on {what} (device clear {'sent' if sent else 'failed'}): {ex}") from ex
            why = f"{self._timeouts} timeouts or I/O errors in a row"
        elif _is_link_lost(ex):
            why = str(ex)
        else:
            self._clear()
            raise ScopeError(f"{what}: {ex}") from ex
        self.close()
        self.log(f"scope: connection lost on {what} ({why}); disconnected")
        raise ScopeLinkError(f"connection lost on {what} ({why}); disconnected") from ex

    def _clear(self):
        """Device clear: drops a reply still queued in the scope and frees a parser hanging on a query, so the next
        query is not answered late.  VISA's clear first; where that fails (pyvisa-py's USB sessions: VI_ERROR_NSUP_OPER)
        the USBTMC clear through the session's own USB handle (usbtmc_clear).  After a clear the error queue is read
        (_drain_after_clear).  Never raises; True when a clear went out."""
        inst = self.inst
        if inst is None:
            return False
        try:
            inst.clear()
        except Exception as ex:
            ok, why = usbtmc_clear(inst)
            if not ok:
                visa = str(ex).split(": ")[0] if str(ex).startswith("VI_") else str(ex)[:80]
                self.log(f"scope: device clear failed (VISA: {visa}; USBTMC: {why[:80]})")
                return False
            self.log("scope: device clear sent as a USBTMC clear on the open USB session (this VISA has no device clear)")
        self._drain_after_clear(inst)
        return True

    def _drain_after_clear(self, inst):
        """Read the error queue after a device clear: the '-310 System error' the scope queues for the clear is dropped,
        anything else is logged and kept in self.errors.  Straight on the session, not through _io (a timeout here must
        not send another clear), with a short timeout; never raises."""
        old = getattr(inst, "timeout", None)
        if old is not None:
            try:
                inst.timeout = CLEAR_DRAIN_MS
            except Exception:
                old = None
        kept, read = [], False
        try:
            for _ in range(20):
                try:
                    r = str(inst.query(":SYSTem:ERRor?")).strip()
                    code = int(r.split(",")[0])
                except Exception:
                    break
                read = True
                if code == 0:
                    break
                if code != ERR_AFTER_CLEAR:
                    kept.append(r)
        finally:
            if old is not None:
                try:
                    inst.timeout = old
                except Exception:
                    pass
        for e in kept:
            self.log(f"scope error (read after a device clear): {e}")
        if read:
            self.errors = kept

    def write(self, cmd):
        self._io(cmd, "write", cmd)

    def query(self, cmd):
        return self._io(cmd, "query", cmd)

    def check_errors(self, what=""):
        """Read the error queue (:SYSTem:ERRor?) until it is empty; the entries are logged, kept in self.errors and
        returned."""
        errs = []
        for _ in range(20):
            r = self.query(":SYSTem:ERRor?").strip()
            try:
                code = int(r.split(",")[0])
            except ValueError:
                break
            if code == 0:
                break
            errs.append(r)
        for e in errs:
            self.log(f"scope error{' after ' + what if what else ''}: {e}")
        self.errors = errs
        return errs

    # --- setup -------------------------------------------------------------------------------
    def apply(self, s=None):
        """Push a settings dict (see DEFAULT_SETTINGS; missing keys take the defaults) to the instrument; returns True.
        Every value is checked before anything is sent; points and the average count are fitted to what the scope
        accepts (logged when they change); errors the scope reports afterwards are logged and kept in self.errors."""
        s = {**DEFAULT_SETTINGS, **(s or {})}
        num = {k: _finite(s, k) for k in ("ch1_scale", "ch2_scale", "ch1_offset", "ch2_offset", "timebase", "delay",
                                          "trig_level", "acq_count", "points")}
        coupling = str(s["coupling"]).upper()
        if coupling not in ("DC", "AC"):
            raise ScopeError(f"coupling must be DC or AC, not {s['coupling']!r}")
        src = str(s["trig_source"]).upper()
        if src not in ("EXT", "CH1", "CH2", "1", "2"):
            raise ScopeError(f"trigger source must be EXT, CH1 or CH2, not {s['trig_source']!r}")
        typ = str(s["acq_type"]).upper()
        mode, pts = points_setting(typ, num["points"])
        if pts != num["points"]:
            self.log(f"scope: {num['points']:g} points is not possible with {typ}: using {pts}")
        count = clamp_count(num["acq_count"])
        if typ == "AVER" and count != num["acq_count"]:
            self.log(f"scope: {num['acq_count']:g} averages is outside {ACQ_COUNT_MIN} - {ACQ_COUNT_MAX}: using {count}")
        for ch in CHANNELS:
            on = bool(s[f"ch{ch}"])
            self.write(f":CHANnel{ch}:DISPlay {1 if on else 0}")
            if on:
                self.write(f":CHANnel{ch}:COUPling {coupling}")
                self.write(f":CHANnel{ch}:SCALe {num[f'ch{ch}_scale']:g}")
                self.write(f":CHANnel{ch}:OFFSet {num[f'ch{ch}_offset']:g}")
        self.write(f":TIMebase:SCALe {num['timebase']:g}")
        self.write(f":TIMebase:POSition {num['delay']:g}")
        self.write(":TRIGger:MODE EDGE")
        self.write(":TRIGger:EDGE:SOURce " + ("EXTernal" if src == "EXT" else f"CHANnel{src[-1]}"))
        self.write(":TRIGger:EDGE:SLOPe " + ("POSitive" if str(s["trig_slope"]).upper().startswith("P") else "NEGative"))
        self.write(f":TRIGger:EDGE:LEVel {num['trig_level']:g}")
        self.write(":TRIGger:SWEep NORMal")
        self.write(":ACQuire:TYPE " + ACQ_TYPES.get(typ, "NORMal"))
        if typ == "AVER":
            self.write(f":ACQuire:COUNt {count}")
        self.write(":WAVeform:FORMat WORD")
        self.write(":WAVeform:BYTeorder LSBFirst")
        self.write(":WAVeform:UNSigned 0")
        self.write(f":WAVeform:POINts:MODE {mode}")
        if mode == "NORMal":                             # RAW: acquire() sets the points after :STOP (more than
            self.write(f":WAVeform:POINts {pts}")        # POINTS_WHILE_RUNNING on a running scope gives -222)
        self.check_errors("apply")
        return True

    def arm(self, averaging_count=None):
        """Start acquiring: :SINGle for a one-shot capture, :RUN with averaging for many scans (the count is clamped to
        2..65536, logged when it changes).  :TER? is read first, so a trigger from before does not count for this run."""
        n = 0
        if averaging_count:
            c = float(averaging_count)
            if not math.isfinite(c):
                raise ScopeError(f"averaging count {averaging_count!r} is not a finite number")
            n = int(c)
        self.query(":TER?")
        if n > 1:
            cnt = clamp_count(n)
            if cnt != n:
                self.log(f"scope: {n} averages is more than the scope takes: averaging {cnt}")
            self.write(f":ACQuire:COUNt {cnt}")
            self.write(":RUN")
        else:
            self.write(":SINGle")
        self.check_errors("arm")
        return True

    def wait_armed(self, timeout_s=1.0):
        """Poll :AER? until the trigger system reports armed (True) or timeout_s passes (False).  Call it between arm()
        and starting the run, so the first TRIG pulse does not come before the scope is ready."""
        end = time.monotonic() + timeout_s
        while True:
            if _flag(self.query(":AER?")):
                return True
            if time.monotonic() >= end:
                return False
            time.sleep(0.02)

    def triggered(self):
        """True when the scope has triggered since the last :TER? read (arm() reads it); the read clears it."""
        return _flag(self.query(":TER?"))

    def stop(self):
        self.write(":STOP")

    # --- data --------------------------------------------------------------------------------
    def _read_block(self, cmd, expect):
        """Send a query that answers with a definite-length block and read all of it, however the VISA layer splits it
        (a read can stop at a 0x0A data byte when the term char is on); the payload bytes.  The timeout is scaled to
        the expected size for this read only."""
        inst = self.inst
        old = getattr(inst, "timeout", None)
        if old is not None:
            try:
                inst.timeout = CTRL_TIMEOUT_MS + int(expect) // DATA_BYTES_PER_MS
            except Exception:
                old = None
        try:
            self._io(cmd, "write", cmd)
            data = bytearray(self._io(cmd, "read_raw"))
            head, length = block_header(data)
            need = head + length + (1 if getattr(inst, "read_termination", None) else 0)
            while len(data) < need:
                more = self._io(cmd, "read_raw")
                if not more:
                    break
                data += more
            return parse_block(bytes(data))
        finally:
            if old is not None and self.inst is inst:
                try:
                    inst.timeout = old
                except Exception:
                    pass

    def fetch(self, ch):
        """One channel -> (t list, v list, info dict).  Call it on a stopped scope (acquire() stops it first).
        ScopeError when the preamble or the block is malformed, the format is not WORD, or no data came back."""
        ch = int(ch)
        self.write(f":WAVeform:SOURce CHANnel{ch}")
        reply = self.query(":WAVeform:PREamble?")
        try:
            pre = [float(x) for x in reply.strip().split(",")]
            fmt, typ, points, count, xinc, xorig, xref, yinc, yorig, yref = pre[:10]
            fmt, typ, points, count = int(fmt), int(typ), int(points), int(count)
        except (ValueError, OverflowError):
            raise ScopeError(f"channel {ch}: unreadable preamble '{reply.strip()[:60]}'") from None
        if fmt != 1:
            raise ScopeError(f"channel {ch}: waveform format {fmt} is not WORD (1): apply the settings first")
        raw = self._read_block(":WAVeform:DATA?", max(points, 0) * 2)
        if len(raw) % 2:
            raise ScopeError(f"channel {ch}: odd waveform block length {len(raw)}")
        n = len(raw) // 2
        if n == 0:
            raise ScopeError(f"channel {ch}: the scope returned no data (did it trigger?)")
        if n != points:
            self.log(f"scope: channel {ch}: {n} points, the preamble announced {points}")
        words = struct.unpack("<%dh" % n, raw)
        t = [(i - xref) * xinc + xorig for i in range(n)]
        v = [(w - yref) * yinc + yorig for w in words]
        return t, v, {"points": n, "count": count, "xinc": xinc, "xorig": xorig, "yinc": yinc, "yorig": yorig, "type": typ,
                      "acq_type": PREAMBLE_TYPES.get(typ, str(typ))}

    def acquire(self, settings=None, require_trigger=False):
        """Stop, then fetch every enabled channel -> {ch: (t, v, info)}.
        Each channel is fetched on its own: one that fails is logged and listed in self.failed ({ch: reason}) and the
        others are still returned; ScopeError when channels were asked for and none arrived.  A lost connection
        raises ScopeLinkError, unless a channel had already arrived: that data is returned and connected is False,
        so check connected after every call.
        require_trigger: raise ScopeError when :TER? reports no trigger since arm(); use it after a run, not for an
        'Acquire now' on a scope that was already stopped."""
        s = {**DEFAULT_SETTINGS, **(settings or {})}
        self.failed = {}
        fired = self.triggered() if require_trigger else True
        self.stop()
        if not fired:
            raise ScopeError("scope did not trigger during the run (TRIG cable, trigger level, or armed too late?)")
        mode, pts = points_setting(s["acq_type"], _finite(s, "points"))
        if mode == "RAW":                               # set only now: the RAW record is complete once stopped, and a
            self.write(f":WAVeform:POINts {pts}")      # running scope refuses more than POINTS_WHILE_RUNNING (-222)
        got = self.query(":WAVeform:POINts?").strip()
        if _flag(got) and int(float(got)) != pts:
            self.log(f"scope: {got} points available, {pts} asked for")
        out = {}
        want = [ch for ch in CHANNELS if s[f"ch{ch}"]]
        for ch in want:
            try:
                if not _flag(self.query(f":CHANnel{ch}:DISPlay?")):
                    raise ScopeError(f"channel {ch} is off on the scope: apply the settings first")
                out[ch] = self.fetch(ch)
            except ScopeLinkError as ex:                  # the session is closed: the other channels cannot come
                self.failed[ch] = str(ex)
                for c in want[want.index(ch) + 1:]:
                    self.failed[c] = "not fetched: the connection was lost"
                self.log(f"scope: channel {ch} not fetched: {ex}")
                if not out:
                    raise
                break
            except Exception as ex:
                self.failed[ch] = str(ex)
                self.log(f"scope: channel {ch} not fetched: {ex}")
        if self.failed and not out:
            raise ScopeError("no channel fetched: " + "; ".join(f"ch{c}: {e}" for c, e in self.failed.items()))
        if self.connected:
            try:
                self.check_errors("acquire")              # logged only: the data already fetched is still good
            except ScopeError:
                pass
        return out


def save_csv(path, traces, meta=None):
    """traces: {ch: (t, v, info)} -> CSV with a time column and one volts column per channel.  With meta, a first line
    '# key=value, key=value, ...' comes before the column names (plain text, not JSON; line breaks in a value become
    spaces so the line stays one comment)."""
    chans = sorted(traces)
    if not chans:
        raise ScopeError("no channel enabled")
    t = traces[chans[0]][0]
    os.makedirs(os.path.dirname(os.path.abspath(path)), exist_ok=True)
    with open(path, "w", encoding="utf-8") as f:
        if meta:
            f.write("# " + ", ".join(f"{k}=" + " ".join(str(v).splitlines()) for k, v in meta.items()) + "\n")
        f.write("time_s," + ",".join(f"ch{ch}_V" for ch in chans) + "\n")
        for i in range(len(t)):
            f.write(f"{t[i]:.9g}," + ",".join(f"{traces[ch][1][i]:.6g}" if i < len(traces[ch][1]) else "" for ch in chans) + "\n")
    return path


class _FakeVisaError(Exception):
    """Stands in for pyvisa's VisaIOError: carries the VISA status code."""
    def __init__(self, code, msg):
        super().__init__(msg)
        self.error_code = code


class _FakeUSBTimeoutError(OSError):
    """Stands in for pyusb's usb.core.USBTimeoutError (an OSError with errno ETIMEDOUT)."""


class _FakeUsbDev:
    """The pyusb device behind FakeScope(pyvisa_py=True)'s session: takes the USBTMC clear requests (ctrl_transfer)
    and clear_halt, and keeps them in .requests (bmRequestType, bRequest, wValue, wIndex, wLength) and .halts."""
    def __init__(self, scope):
        self.scope, self.requests, self.halts = scope, [], []

    def ctrl_transfer(self, bmRequestType, bRequest, wValue=0, wIndex=0, data_or_wLength=None, timeout=None):
        self.requests.append((bmRequestType, bRequest, wValue, wIndex, data_or_wLength))
        return self.scope._usbtmc(bRequest)

    def clear_halt(self, ep):
        self.halts.append(int(ep))


class FakeScope:
    """Behaves enough like the DSOX2002A over pyvisa for the tests: records commands, answers *IDN?, :TER?, :AER?,
    :SYSTem:ERRor? (pops self.errors) and the waveform queries with a decaying-sine FID.  read_raw() times out unless
    :WAVeform:DATA? was written first, as the real scope would.
    Points: :WAVeform:POINts sets how many points the preamble and the block carry (1000 at first).  As on the real
    scope, more than POINTS_WHILE_RUNNING is refused with -222 "Data out of range" while it runs (at power-up, after
    :RUN or :SINGle); once stopped (:STOP) it takes up to POINTS_MAX.
    fail= makes one thing go wrong, for the failure-path tests: 'idn' (*IDN? times out), 'idn_once' (only the first
    *IDN? times out), 'stale' (the first *IDN? gets a left-over '+1'), 'empty' (a zero-length block), 'short' (a block
    cut short), 'notrig' (:TER? reads 0), 'ch2' / 'io_ch2' (channel 2's preamble times out / gets VI_ERROR_IO),
    'lost_ch1' / 'lost_ch2' (the connection is lost at that channel's preamble), 'hung' (everything after *IDN? times
    out), 'lost' (everything after *IDN? reports a lost connection), 'stuck' (the parser hangs from the start, as
    jam() makes it hang at any time: every write / query / read raises what pyvisa-py raises then,
    ValueError('[Errno 60] Operation timed out') with a USBTimeoutError as its context, until a device clear).
    Every device clear frees the parser and queues '-310,"System error"', as the real scope does.
    pyvisa_py=True: the session looks like pyvisa-py's USB session: clear() raises VI_ERROR_NSUP_OPER and
    visalib.sessions[session].interface.usb_dev (.usb, a _FakeUsbDev) takes the USBTMC clear (INITIATE_CLEAR, then
    CHECK_CLEAR_STATUS answers pending once, then success).  clear_fails=True: those requests time out too."""
    CH_FAULTS = {"ch2": ("tmo", 2), "io_ch2": ("io", 2), "lost_ch1": ("lost", 1), "lost_ch2": ("lost", 2)}
    POINTS_MAX = 1000000                                 # RAW, stopped, with the MEMUP option

    def __init__(self, fail=None, pyvisa_py=False):
        self.cmds, self.timeout = [], 0
        self.read_termination = self.write_termination = "\n"
        self._pending, self._src = None, 1
        self.fail, self.errors, self.clears, self.idns = fail, [], 0, 0
        self.running, self.points = True, 1000           # a scope runs after power-up
        self.stuck, self.clear_fails, self._polls = fail == "stuck", False, 0
        self.pyvisa_py = pyvisa_py
        if pyvisa_py:
            self.usb = _FakeUsbDev(self)
            intf = SimpleNamespace(usb_dev=self.usb, usb_intf=SimpleNamespace(bInterfaceNumber=0),
                                   usb_send_ep=SimpleNamespace(bEndpointAddress=0x02),
                                   usb_recv_ep=SimpleNamespace(bEndpointAddress=0x81))
            self.session, self.visalib = 7, SimpleNamespace(sessions={7: SimpleNamespace(interface=intf)})

    @staticmethod
    def _timeout(what="Timeout expired before operation completed."):
        return _FakeVisaError(VI_ERROR_TMO, "VI_ERROR_TMO: " + what)

    @staticmethod
    def _lost():
        return _FakeVisaError(VI_LINK_LOST[0], "VI_ERROR_CONN_LOST: the connection was lost")

    @staticmethod
    def _usb_timeout():
        """pyvisa-py's USB write timing out: ValueError(str(e)) raised while handling pyusb's USBTimeoutError e."""
        try:
            raise _FakeUSBTimeoutError(errno.ETIMEDOUT, "Operation timed out")
        except OSError as e:
            raise ValueError(str(e))

    def jam(self):
        """The parser hangs (as on a waveform query to a running scope that has not triggered)."""
        self.stuck = True

    def _broken(self, cmd):
        if self.stuck:
            self._usb_timeout()
        if cmd != "*IDN?" and self.fail == "hung":
            raise self._timeout()
        if cmd != "*IDN?" and self.fail == "lost":
            raise self._lost()

    def write(self, cmd):
        self._broken(cmd)
        self.cmds.append(cmd)
        if cmd.startswith(":WAVeform:DATA?"):
            self._pending = "data"
        elif cmd.startswith(":WAVeform:SOURce CHANnel"):
            self._src = int(cmd[-1])
        elif cmd in (":RUN", ":SINGle"):
            self.running = True
        elif cmd == ":STOP":
            self.running = False
        elif cmd.startswith(":WAVeform:POINts "):
            try:
                n = int(float(cmd.split()[1]))
            except ValueError:
                n = 0
            if 100 <= n <= (POINTS_WHILE_RUNNING if self.running else self.POINTS_MAX):
                self.points = n
            else:
                self.errors.append('-222,"Data out of range"')

    def query(self, cmd):
        self._broken(cmd)
        self.cmds.append(cmd)
        if cmd == "*IDN?":
            self.idns += 1
            if self.fail == "idn" or (self.fail == "idn_once" and self.idns == 1):
                raise self._timeout()
            if self.fail == "stale" and self.idns == 1:
                return "+1\n"
            return "KEYSIGHT TECHNOLOGIES,DSO-X 2002A,MY00000001,02.65.2021102830\n"
        if cmd.startswith(":WAVeform:PREamble?"):
            kind, ch = self.CH_FAULTS.get(self.fail, (None, 0))
            if ch == self._src:
                raise {"tmo": self._timeout(), "io": _FakeVisaError(VI_ERROR_IO, "VI_ERROR_IO: I/O error"),
                       "lost": self._lost()}[kind]
            return f"1,2,{self.points},16,1e-06,-0.0001,0,0.001,0,0\n"   # WORD, average, xinc 1 us, yinc 1 mV
        if cmd == ":TER?":
            return "+0\n" if self.fail == "notrig" else "+1\n"
        if cmd == ":SYSTem:ERRor?":
            return (self.errors.pop(0) if self.errors else '+0,"No error"') + "\n"
        if cmd == ":WAVeform:POINts?":
            return f"{self.points}\n"
        return "1\n"

    def read_raw(self):
        self._broken("read_raw")
        if self._pending != "data":
            raise self._timeout("read with no query pending")
        self._pending = None
        if self.fail == "empty":
            return b"#10\n"
        n = self.points
        words = [int(2000 * math.exp(-i / 300) * math.cos(i / 10)) for i in range(n)]
        payload = struct.pack("<%dh" % n, *words)
        block = b"#8%08d" % len(payload) + payload
        return block[:10 + 500] if self.fail == "short" else block + b"\n"

    def _cleared(self):
        self.clears += 1
        self._pending, self.stuck = None, False
        self.errors.append('-310,"System error"')

    def clear(self):
        if self.pyvisa_py:
            raise _FakeVisaError(VI_ERROR_NSUP_OPER, "VI_ERROR_NSUP_OPER (-1073807257): The given session or object "
                                                     "reference does not support this operation.")
        self._cleared()

    def _usbtmc(self, request):
        """A USBTMC class request on the fake USB device: the status bytes it answers."""
        if self.clear_fails:
            self._usb_timeout_raw()
        if request == USBTMC_INITIATE_CLEAR:
            self._polls = 0
            self._cleared()
            return bytes([USBTMC_SUCCESS])
        if request == USBTMC_CHECK_CLEAR_STATUS:
            self._polls += 1
            return bytes([USBTMC_PENDING if self._polls == 1 else USBTMC_SUCCESS, 0])
        return bytes([0x80])                             # STATUS_FAILED

    @staticmethod
    def _usb_timeout_raw():
        raise _FakeUSBTimeoutError(errno.ETIMEDOUT, "Operation timed out")

    def close(self):
        pass
