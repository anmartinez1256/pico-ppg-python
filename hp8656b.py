"""
hp8656b.py - control of an HP 8656B signal generator (100 kHz - 990 MHz) from the PC.

The 8656B has an HP-IB (GPIB) interface and no USB, so a USB-to-GPIB adapter sits in between.  Three
kinds are supported:

    prologix   Prologix GPIB-USB controller or a compatible clone (AR488 and others).  It shows up as a serial
               port and takes "++" configuration commands, then passes plain text to the instrument.  open()
               asks it for "++ver" first and refuses a port where no GPIB adapter answers.
    visa       NI GPIB-USB-HS, Keysight/Agilent 82357 and similar, through pyvisa
               (pip install pyvisa, plus the vendor's VISA driver).  Resource e.g. GPIB0::7::INSTR.
    ni_usb     NI GPIB-USB-HS (USB 3923:709b) driven straight over USB, with no NI or VISA software: for computers
               NI ships no GPIB driver for, such as Apple Silicon Macs.  The driver is built in: ni_usb_hs.py, a port
               of the Linux kernel's ni_usb_gpib driver from linux-gpib (GPL-2.0-only, the one GPL file here).  It
               needs only pyusb and libusb (pip install pyusb; on a Mac brew install libusb).  Target: the adapter's
               serial number (ni_adapters() lists them), or "" / "auto" for the first adapter found.  open() pulses
               IFC (the adapter becomes controller-in-charge) and sets REN; every command goes out with LF and EOI,
               as with the other two types; close() clears REN, which puts the 8656B back in LOCAL.  With PPG_NO_VISA
               set in the environment (as for dsox.py: emulators, previews) ni_adapters() scans nothing and open()
               refuses: no real adapter.

The 8656B is a listener only: commands are written, nothing is read back, so this module cannot verify
what the instrument did.  Watch the front panel the first time.

Other instruments on the same GPIB bus (the Conductus LTC-20 temperature controller, ltc20.py) go through this
driver's adapter: bus_write(address, cmd) and bus_query(address, cmd) talk to another address and read its reply up
to EOI.  Prologix: '++addr' before each exchange with another address (and back before the next 8656B command),
'++read eoi' with '++eot_char 10' / '++eot_enable 1' set before the first read.  VISA: a second resource on the same
GPIB board.  ni_usb: device_write / device_read at that address.  A lock keeps one exchange on the adapter at a time,
so a device thread may call them while the window's thread sends 8656B commands.

Errors: ValueError for an out-of-range frequency, level or address (nothing is sent); SigGenError for a refused
command or a failed open, and (ni_usb) when no instrument listens at the address, which leaves the connection open;
SigGenLinkError (a SigGenError that is also an OSError) when the adapter or the bus fails during a write, after which
the driver has closed itself.

HP-IB program codes used (HP 8656B operating manual, "HP-IB codes"; check them against your manual and
use the raw command box if yours differ):
    FR <value> HZ|KZ|MZ     frequency               AP <value> DM   amplitude in dBm (also MV, UV)
    R3 / R2                 RF output on / off
"""
from __future__ import annotations
import os
import re
import threading
import time

FREQ_MIN_HZ, FREQ_MAX_HZ = 100e3, 990e6          # 8656B specification
LEVEL_MIN_DBM, LEVEL_MAX_DBM = -127.0, 13.0       # -127 to +13 dBm (some units/options differ)
DEFAULT_ADDRESS = 7                               # factory default HP-IB address of the 8656B
ADDRESS_MIN, ADDRESS_MAX = 0, 30                  # valid primary HP-IB addresses
PROLOGIX_BAUD = 115200                            # ignored by the adapter, but pyserial needs one
PROLOGIX_VER_TIMEOUT_S = 2.5                      # an Arduino-based AR488 reboots when the port opens
WRITE_TIMEOUT_S = 1.0                             # a few bytes per command: a longer wait means a dead link
QUERY_TIMEOUT_S = 1.0                             # bus_query: how long another instrument has to answer
VI_ERROR_TMO, VI_ERROR_NLISTENERS = -1073807339, -1073807265     # VISA: timeout, no listeners (the bus still works)
MICROPYTHON_USB_ID = (0x2E8A, 0x0005)             # USB VID:PID of a MicroPython rp2 board (the Picos)
PYUSB_INSTALL = "pip install pyusb (needs libusb: brew install libusb)"      # all the ni_usb type needs
# NI-USB error numbers (ni_usb_hs.GpibError.code) as linux-gpib names them (ni_usb_gpib.h, enum ni_usb_error_codes).
# 7 is not in that list: the adapter gave it for the first command bytes when no IFC had been sent (open() sends one).
NI_ERRORS = {0: "NO_ERROR", 1: "ABORTED", 2: "ATN_STATE", 3: "ADDRESSING", 4: "EOSMODE", 5: "NO_BUS",
             7: "not controller-in-charge, no IFC yet?", 8: "NO_LISTENER", 10: "TIMEOUT"}
NI_NOBODY = (5, 8)            # NO_BUS (no device on the bus switched on), NO_LISTENER: nobody at the address
NO_INSTRUMENTS_ENV = "PPG_NO_VISA"                # dsox.py's switch: set (1) = emulators / previews, no real adapter


def _num(v, digits):
    s = f"{v:.{digits}f}"
    if "." in s:                                  # trailing zeros only after the point: 100 stays 100
        s = s.rstrip("0").rstrip(".")
    return "0" if s in ("", "-", "-0") else s


def freq_command(hz):
    """'FR 123.456789 MZ' - frequency in the largest unit that keeps the digits readable."""
    if hz >= 1e6:
        return f"FR {_num(hz / 1e6, 6)} MZ"
    if hz >= 1e3:
        return f"FR {_num(hz / 1e3, 3)} KZ"
    return f"FR {_num(hz, 0)} HZ"


def level_command(dbm):
    return f"AP {_num(dbm, 1)} DM"


def rf_command(on):
    return "R3" if on else "R2"


def check_frequency(hz):
    if not FREQ_MIN_HZ <= hz <= FREQ_MAX_HZ:
        raise ValueError(f"frequency {hz / 1e6:g} MHz is outside the 8656B range 0.1 - 990 MHz")


def check_level(dbm):
    if not LEVEL_MIN_DBM <= dbm <= LEVEL_MAX_DBM:
        raise ValueError(f"level {dbm:g} dBm is outside the 8656B range {LEVEL_MIN_DBM:g} to +{LEVEL_MAX_DBM:g} dBm")


def check_address(address):
    """The primary HP-IB address as an int; ValueError when it is not a whole number 0..30."""
    try:
        a = int(str(address).strip())
    except ValueError:
        raise ValueError(f"GPIB address {address!r} is not a whole number") from None
    if not ADDRESS_MIN <= a <= ADDRESS_MAX:
        raise ValueError(f"GPIB address {a} is outside {ADDRESS_MIN} - {ADDRESS_MAX}")
    return a


def visa_address(resource):
    """The primary address in a VISA GPIB resource ('GPIB0::7::INSTR' -> 7), None when it has none."""
    m = re.fullmatch(r"\s*GPIB\d*::(\d+)(::\d+)?(::INSTR)?\s*", resource or "", re.IGNORECASE)
    return int(m.group(1)) if m else None


class SigGenError(RuntimeError):
    pass


class SigGenLinkError(SigGenError, OSError):
    """The adapter or the bus failed during a write (serial error, VISA error of any kind, NI GPIB-USB-HS USB error or
    GPIB error other than nobody listening); the driver is closed.
    It is also an OSError, so callers that treat OSError as a lost connection keep working."""
    pass


def _usb_id(device):
    try:
        from serial.tools import list_ports
        for p in list_ports.comports():
            if p.device == device:
                return p.vid, p.pid
    except Exception:
        pass
    return None, None


def instruments_off():
    """True when PPG_NO_VISA is set (anything but '', 0, no, false, off; the same rule as dsox.visa_off())."""
    return os.environ.get(NO_INSTRUMENTS_ENV, "").strip().lower() not in ("", "0", "no", "false", "off")


def ni_adapters():
    """Serial numbers of the NI GPIB-USB-HS adapters on USB, in the order the ni_usb backend finds them ('' for one
    whose serial cannot be read); [] when pyusb or libusb is missing, or PPG_NO_VISA is set.  Reads USB descriptors
    only (ni_usb_hs.find_adapters): no GPIB traffic."""
    if instruments_off():
        return []
    try:
        import ni_usb_hs
        return ni_usb_hs.find_adapters()
    except Exception:                                 # ImportError (no pyusb), NoBackendError (no libusb), USBError
        return []


class _NIAdapter:
    """An NI GPIB-USB-HS as system controller (GPIB address 0) through ni_usb_hs.py, this project's port of the Linux
    kernel driver, sending to one GPIB address; it has write(cmd) and close() like a VISA resource."""

    def __init__(self, serial, address, log):
        if instruments_off():
            raise SigGenError(f"the NI GPIB-USB-HS is off here: {NO_INSTRUMENTS_ENV} is set (emulator or preview)")
        try:
            import ni_usb_hs as ni                    # imports pyusb (usb.core, usb.util) at its top
        except ImportError as ex:
            no_pyusb = (ex.name or "").split(".")[0] == "usb"
            raise SigGenError(("pyusb is not installed" if no_pyusb else f"ni_usb_hs cannot be imported ({ex})")
                              + f": {PYUSB_INSTALL}") from ex
        self.ni, self.address, self.log, self._gp = ni, address, log, None
        gp = ni.GpibUsbHs(serial=serial, pad=0)
        try:
            gp.open(ifc=True)                         # claim, ready-wait, chip init as system controller, IFC -> CIC
        except Exception as ex:                       # open() has released the adapter again
            busy = getattr(ex, "errno", None) in (13, 16)                     # EACCES, EBUSY
            raise SigGenError(f"cannot open the NI GPIB-USB-HS{' ' + serial if serial else ''}: {self._describe(ex)}"
                              + (" (is another program using it?)" if busy else "")
                              + (": brew install libusb" if type(ex).__name__ == "NoBackendError" else "")) from ex
        self.serial = str(gp.info.get("usb_serial") or serial or "?")
        try:
            if not gp.ibsta & ni.CIC:
                raise SigGenError(f"NI GPIB-USB-HS {self.serial}: not controller-in-charge after IFC "
                                  f"(status 0x{gp.ibsta:04x}): unplug it, plug it in again and Connect")
            try:
                gp.remote_enable(True)
            except Exception as ex:
                raise SigGenError(f"NI GPIB-USB-HS {self.serial}: REN on failed: {self._describe(ex)}") from ex
        except BaseException:
            try:
                gp.close()
            except Exception:
                pass
            raise
        self._gp = gp

    @staticmethod
    def _name(code):
        return f"GPIB error {code} ({NI_ERRORS[code]})" if code in NI_ERRORS else f"GPIB error {code}"

    def _describe(self, ex):
        if isinstance(ex, self.ni.GpibError):
            return self._name(ex.code) if ex.code is not None else str(ex)
        return f"{type(ex).__name__}: {ex}"

    def write(self, cmd):
        """Send cmd + LF with EOI on the LF, as the visa type (write_termination "\\n") and the prologix type (++eos 2,
        ++eoi 1) send it.  Nobody listening: SigGenError (the bus still works).  Anything else: SigGenLinkError."""
        self.write_to(self.address, cmd)

    def write_to(self, address, cmd):
        """write() to any address on the bus (bus_write: another instrument)."""
        try:
            self._gp.device_write(address, (cmd + "\n").encode(), eoi=True, timeout_s=WRITE_TIMEOUT_S)
        except self.ni.GpibTimeout as ex:             # before GpibError (its base); both are OSErrors, so before those too
            raise SigGenLinkError(f"NI GPIB-USB-HS {self.serial}: {self._describe(ex)}") from ex
        except self.ni.GpibError as ex:
            if ex.code in NI_NOBODY:
                who = "the 8656B" if address == self.address else "it"
                raise SigGenError(f"no instrument answered at GPIB address {address} ({cmd} not delivered, "
                                  f"{NI_ERRORS[ex.code]}): is {who} on, at that address, and cabled?") from ex
            raise SigGenLinkError(f"NI GPIB-USB-HS {self.serial}: {self._describe(ex)}") from ex
        except Exception as ex:                       # usb.core.USBError (the adapter unplugged), anything unexpected
            raise SigGenLinkError(f"NI GPIB-USB-HS {self.serial}: {self._describe(ex)}") from ex

    def query(self, address, cmd, timeout_s, maxlen=256):
        """write_to, then read the instrument's reply up to EOI -> text.  No reply in time (or nobody talking):
        SigGenError, the bus still works.  A failure of the adapter: SigGenLinkError."""
        self.write_to(address, cmd)
        try:
            data, _ = self._gp.device_read(address, maxlen, timeout_s)
        except self.ni.GpibTimeout as ex:
            raise SigGenError(f"no reply from GPIB address {address} to {cmd} within {timeout_s:g} s") from ex
        except self.ni.GpibError as ex:
            if ex.code in NI_NOBODY:
                raise SigGenError(f"no reply from GPIB address {address} to {cmd} ({NI_ERRORS[ex.code]})") from ex
            raise SigGenLinkError(f"NI GPIB-USB-HS {self.serial}: {self._describe(ex)}") from ex
        except Exception as ex:
            raise SigGenLinkError(f"NI GPIB-USB-HS {self.serial}: {self._describe(ex)}") from ex
        return bytes(data).decode("ascii", "replace")

    def close(self):
        """REN off (the 8656B goes back to LOCAL), chip reset, the USB device released: GpibUsbHs.close(), which stops
        at the first step that fails.  Never raises."""
        gp, self._gp = self._gp, None
        if gp is None:
            return
        try:
            gp.close()
        except Exception:
            pass
        note = ("REN off: the 8656B is back in LOCAL" if not gp.ren_state else
                "REN not cleared (the adapter did not take it): set the 8656B to LOCAL on its front panel")
        self.log(f"HP 8656B: NI GPIB-USB-HS {self.serial} released, {note}")


class HP8656B:
    """One connection to the generator.  All set_* methods return the command string they sent."""

    def __init__(self, log=None):
        self.backend, self.target, self.address = None, None, DEFAULT_ADDRESS
        self.adapter = ""                                    # the Prologix '++ver' reply, the VISA resource or the NI adapter
        self._ser, self._inst = None, None                   # _inst: the VISA resource or the _NIAdapter (write, close)
        self.frequency_hz, self.level_dbm, self.rf_on = None, None, None
        self.rf_on_closed = None                             # rf_on as it was when the driver last closed (a lost link)
        self.log = log or (lambda s: None)
        # the bus is shared with other instruments (bus_query / bus_write, from a device thread): one exchange at a time
        self._lock = threading.RLock()
        self._addressed = None                               # prologix: the address '++addr' last set
        self._eot = False                                    # prologix: '++eot_char 10' / '++eot_enable 1' sent
        self._others = {}                                    # visa: address -> the resource of another instrument

    @property
    def connected(self):
        return self._ser is not None or self._inst is not None

    @staticmethod
    def serial_ports():
        """[(device, label, looks_like_gpib)]: GPIB adapters first, MicroPython boards (the Picos) last."""
        try:
            from serial.tools import list_ports
        except ImportError:
            return []
        out, pico = [], set()
        for p in list_ports.comports():
            desc = (p.description or "").lower() + " " + (p.manufacturer or "").lower()
            out.append((p.device, f"{p.device}  {p.description or ''}".strip(), "prologix" in desc or "gpib" in desc))
            if (p.vid, p.pid) == MICROPYTHON_USB_ID:
                pico.add(p.device)
        out.sort(key=lambda x: (not x[2], x[0] in pico, x[0]))
        return out

    def open(self, target, backend="prologix", address=None):
        """Connect and return the GPIB address actually used.  address None: 7 for Prologix and ni_usb, the address
        in the resource string for VISA; an address that contradicts the resource string is refused.  ni_usb: target is
        the adapter's serial number, or "" / "auto" for the first one found."""
        with self._lock:
            return self._open(target, backend, address)

    def _open(self, target, backend, address):
        self.close()
        backend = (backend or "").lower()
        addr = None if address is None else check_address(address)
        if backend == "prologix":
            addr = DEFAULT_ADDRESS if addr is None else addr
            if _usb_id(target) == MICROPYTHON_USB_ID:
                raise SigGenError(f"{target} is a MicroPython board (a Pico?), not a GPIB adapter")
            import serial
            try:
                ser = serial.Serial(target, PROLOGIX_BAUD, timeout=0.5, write_timeout=WRITE_TIMEOUT_S, exclusive=True)
            except serial.SerialException as ex:
                if "lock" in str(ex).lower():
                    raise SigGenError(f"{target} is busy: another program (or a Pico link) has it open") from ex
                raise
            try:
                ver = self._prologix_ver(ser, target)
                for cmd in ("++savecfg 0", "++mode 1", f"++addr {addr}", "++auto 0", "++eoi 1", "++eos 2", "++ifc"):
                    ser.write((cmd + "\n").encode())
                    time.sleep(0.02)
                ser.reset_input_buffer()
            except BaseException:
                ser.close()
                raise
            self._ser, self.adapter = ser, ver
            self._addressed = addr
        elif backend == "visa":
            try:
                import pyvisa
            except ImportError:
                raise SigGenError("pyvisa is not installed: pip install pyvisa (and the vendor's VISA driver)")
            res = target if "::" in (target or "") else f"GPIB0::{DEFAULT_ADDRESS if addr is None else addr}::INSTR"
            found = visa_address(res)
            if found is not None and addr is not None and found != addr:
                raise SigGenError(f"resource {res} is GPIB address {found}, but address {addr} was asked for: make them agree")
            if found is not None:
                addr = found
            elif addr is None:
                addr = DEFAULT_ADDRESS
                self.log(f"HP 8656B: {res} carries no GPIB address; the resource decides where commands go")
            try:
                inst = pyvisa.ResourceManager().open_resource(res)
            except Exception as ex:
                raise SigGenError(f"cannot open {res}: {ex}") from ex
            try:
                inst.write_termination = "\n"
                inst.timeout = int(WRITE_TIMEOUT_S * 1000)
            except Exception as ex:
                try:
                    inst.close()
                except Exception:
                    pass
                raise SigGenError(f"cannot set up {res}: {ex}") from ex
            self._inst, self.adapter = inst, res
        elif backend == "ni_usb":
            addr = DEFAULT_ADDRESS if addr is None else addr
            serial = (target or "").strip()
            ni = _NIAdapter(None if serial.lower() in ("", "auto") else serial, addr, self.log)
            self._inst, self.adapter = ni, f"NI GPIB-USB-HS {ni.serial}"
        else:
            raise SigGenError(f"unknown adapter type '{backend}' (prologix, visa or ni_usb)")
        self.backend, self.target, self.address = backend, target, addr
        via = f"{self.adapter} (IFC sent, REN on)" if backend == "ni_usb" else f"{backend} on {target}"
        self.log(f"HP 8656B: connected via {via}, GPIB address {self.address}"
                 + (f" ({self.adapter})" if backend == "prologix" and self.adapter else ""))
        return self.address

    @staticmethod
    def _prologix_ver(ser, target):
        """Ask the adapter for '++ver' until it answers (up to PROLOGIX_VER_TIMEOUT_S); the reply, or SigGenError when
        nothing answers or the answer is not from a GPIB adapter (for example the timing Pico's 'ERR ...').  An echo
        of the command (AR488 in verbose mode) is skipped."""
        end = time.monotonic() + PROLOGIX_VER_TIMEOUT_S
        buf, ask = "", True
        while True:
            if ask:
                ser.reset_input_buffer()
                ser.write(b"++ver\n")
                ask = False
            buf += ser.readline().decode("ascii", "replace")
            line = buf.strip()
            if any(k in line.upper() for k in ("GPIB", "PROLOGIX", "AR488")):
                return line
            if buf.endswith("\n") and "++VER" in line.upper():
                buf = ""                                   # the echo: the answer follows
            elif buf.endswith("\n") and line:
                raise SigGenError(f"{target} answered '++ver' with '{line[:60]}': not a GPIB adapter")
            elif not buf or buf.endswith("\n"):
                buf, ask = "", True                        # nothing yet, or a blank line: ask again
            if time.monotonic() >= end:
                raise SigGenError(f"no GPIB adapter answered on {target}" + (f" (got '{line[:60]}')" if line else ""))

    def close(self):
        with self._lock:
            for obj in (*self._others.values(), self._ser, self._inst):
                if obj is not None:
                    try:
                        obj.close()
                    except Exception:
                        pass
            self._ser = self._inst = None
            self._others, self._addressed, self._eot = {}, None, False
            self.rf_on_closed = self.rf_on
            self.frequency_hz, self.level_dbm, self.rf_on = None, None, None

    def write(self, cmd):
        """Send one raw HP-IB command string to the 8656B.  A failure of the adapter or the bus closes the driver
        and raises SigGenLinkError; nobody listening at the address (ni_usb) raises SigGenError and keeps it open."""
        cmd = cmd.strip()
        if not cmd:
            return cmd
        if any(not " " <= c <= "~" for c in cmd):    # a newline would let a second line (e.g. ++addr) reach the adapter
            raise SigGenError("one HP-IB command per line, plain ASCII only")
        with self._lock:
            if self._ser is None and self._inst is None:
                raise SigGenError("HP 8656B is not connected")
            if self._ser is not None and cmd.startswith("+"):   # never let a raw command reconfigure the adapter
                raise SigGenError("commands for the instrument must not start with '+'")
            try:
                if self._ser is not None:
                    if self._addressed != self.address:      # the adapter talked to another instrument since
                        self._ser.write(f"++addr {self.address}\n".encode())
                        self._addressed = self.address
                    self._ser.write((cmd + "\n").encode())
                else:
                    self._inst.write(cmd)
            except Exception as ex:
                if isinstance(ex, SigGenError) and not isinstance(ex, SigGenLinkError):
                    raise                             # the bus works, the instrument did not take it (ni_usb: nobody listening)
                self.close()
                raise SigGenLinkError(f"link to the generator lost while sending {cmd}: {ex}") from ex
        self.log(f"HP 8656B <- {cmd}")
        return cmd

    # ---------------------------------------------------------------- other instruments on the same bus
    def bus_write(self, address, cmd):
        """Send cmd to another instrument on this adapter's GPIB bus (the LTC-20 temperature controller).  Nobody
        listening: SigGenError, the link stays.  A failure of the adapter or the bus closes the driver (the 8656B
        goes with it) and raises SigGenLinkError.  Nothing is logged: device threads call it."""
        self._bus(address, cmd, None)

    def bus_query(self, address, cmd, timeout_s=QUERY_TIMEOUT_S, maxlen=256):
        """bus_write, then the instrument's reply up to EOI -> text.  No reply within timeout_s: SigGenError (the bus
        works, the instrument did not talk)."""
        return self._bus(address, cmd, timeout_s, maxlen)

    def _bus(self, address, cmd, timeout_s, maxlen=256):
        a = check_address(address)
        cmd = cmd.strip()
        if not cmd or any(not " " <= c <= "~" for c in cmd) or cmd.startswith("+"):
            raise SigGenError("one GPIB command, plain ASCII, not starting with '+'")
        with self._lock:
            if self._ser is None and self._inst is None:
                raise SigGenError("the GPIB adapter is not connected: Connect it in the HP 8656B panel")
            if a == self.address:
                raise SigGenError(f"GPIB address {a} is the HP 8656B's: give the other instrument its own address")
            try:
                if self._ser is not None:
                    return self._prologix_bus(a, cmd, timeout_s)
                if self.backend == "ni_usb":
                    return self._inst.write_to(a, cmd) if timeout_s is None else self._inst.query(a, cmd, timeout_s, maxlen)
                return self._visa_bus(a, cmd, timeout_s)
            except Exception as ex:
                if isinstance(ex, SigGenError) and not isinstance(ex, SigGenLinkError):
                    raise                             # the bus works: nobody there, or no reply
                self.close()
                raise SigGenLinkError(f"GPIB link lost while sending {cmd} to address {a}: {ex}") from ex

    def _prologix_bus(self, a, cmd, timeout_s):
        ser = self._ser
        if self._addressed != a:
            ser.write(f"++addr {a}\n".encode())
            self._addressed = a
        if timeout_s is not None and not self._eot:   # a reply ends with EOI: the adapter adds a LF there
            ser.write(b"++eot_char 10\n++eot_enable 1\n")
            self._eot = True
        ser.reset_input_buffer()
        ser.write((cmd + "\n").encode())
        if timeout_s is None:
            return None
        ser.write(b"++read eoi\n")
        end, buf = time.monotonic() + timeout_s, b""
        while not buf.endswith(b"\n") and time.monotonic() < end:
            buf += ser.read(max(1, ser.in_waiting))   # the port's own timeout (0.5 s) bounds each read
        text = buf.decode("ascii", "replace").strip("\r\n")
        if not buf.endswith(b"\n") and not text.strip():
            raise SigGenError(f"no reply from GPIB address {a} to {cmd} within {timeout_s:g} s")
        return text

    def _visa_bus(self, a, cmd, timeout_s):
        inst = self._others.get(a)
        if inst is None:
            m = re.match(r"\s*GPIB(\d*)::", self.adapter or "", re.IGNORECASE)
            if not m:
                raise SigGenError(f"{self.adapter} is not a GPIB resource: no other instrument can be reached through it")
            res = f"GPIB{m.group(1)}::{a}::INSTR"
            try:
                import pyvisa
                inst = pyvisa.ResourceManager().open_resource(res)
                inst.write_termination = "\n"
            except Exception as ex:
                raise SigGenError(f"cannot open {res}: {ex}") from ex
            self._others[a] = inst
        try:
            inst.timeout = int(1000 * (WRITE_TIMEOUT_S if timeout_s is None else timeout_s))
            inst.write(cmd)
            return None if timeout_s is None else inst.read()
        except Exception as ex:
            if getattr(ex, "error_code", None) in (VI_ERROR_TMO, VI_ERROR_NLISTENERS):
                raise SigGenError(f"no reply from GPIB address {a} to {cmd}: {ex}") from ex
            raise

    def set_frequency(self, hz):
        check_frequency(hz)
        cmd = self.write(freq_command(hz))
        self.frequency_hz = hz
        return cmd

    def set_level(self, dbm):
        check_level(dbm)
        cmd = self.write(level_command(dbm))
        self.level_dbm = dbm
        return cmd

    def rf(self, on):
        cmd = self.write(rf_command(on))
        self.rf_on = bool(on)
        return cmd
