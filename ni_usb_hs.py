# SPDX-License-Identifier: GPL-2.0-only
"""
ni_usb_hs.py - minimal userspace driver for the National Instruments GPIB-USB-HS (USB 3923:709b) through pyusb +
libusb.  No NI-488.2, NI-VISA or kernel driver needed (written for macOS on Apple Silicon; should run on Linux too
when the kernel's ni_usb_gpib module is not bound to the adapter).

Ported from the Linux kernel GPIB driver
    drivers/gpib/ni_usb/ni_usb_gpib.c and ni_usb_gpib.h   (Frank Mori Hess, GPL-2.0)
    torvalds/linux master, last change to ni_usb_gpib.c = commit 7c19b47f5a18 (2026-05-23,
    "gpib: Suppress setting END on error from NI_USB dongle"), tree at Linux 7.3-rc5.
    (Formerly drivers/staging/gpib/ni_usb/; upstream project linux-gpib.sourceforge.io.)
Register and command-byte values: drivers/gpib/include/nec7210_registers.h, tnt4882_registers.h, gpib_cmd.h,
include/uapi/linux/gpib.h.  Serial poll: drivers/gpib/common/gpib_os.c (serial_poll_single).  Listener check:
linux-gpib-user lib/ibFindLstn.c (listenerFound).  As a port of GPL-2.0 code this file is GPL-2.0 as well (the
only GPL file in this project; hp8656b.py uses it for the "NI GPIB-USB-HS" adapter type).  Written and probed on the
user's adapter (serial 01C3FC19) on 2026-10-01; the probe notes are in PICO_PPG/software/instruments-2026-10-01/gpib/README.md.
Needs pyusb and libusb (pip install pyusb; brew install libusb), nothing else.

Protocol in one paragraph: every operation is one bulk OUT transfer to EP 0x02 (an opcode block, padded to 4
bytes, ending with the termination block 04 00 00 00) answered by one bulk IN transfer from EP 0x84 that starts
with an 8-byte status block [id, ibsta_hi, ibsta_lo, error, count_lo, count_hi, x, x].  Chip registers of the
TNT4882 (the NEC 7210-compatible GPIB chip inside) are written/read with opcodes 0x09/0x08.  Vendor control
requests on EP0: 0x41 serial number, 0x40 poll-ready, 0x21 status / interrupt mask, 0x20 stop.

Usage:
    from ni_usb_hs import GpibUsbHs
    with GpibUsbHs() as gp:            # claim, HS ready-wait, chip init as system controller, IFC -> CIC
        print(gp.find_listener(7))     # command bytes only
        gp.remote_enable(True)
        gp.device_write(7, b"FR 10 MZ\\n")
"""
from __future__ import annotations
import time
import usb.core
import usb.util

VID, PID = 0x3923, 0x709B                  # National Instruments, GPIB-USB-HS
EP_OUT, EP_IN, EP_INT = 0x02, 0x84, 0x81   # NIUSB_HS_BULK_OUT / _BULK_IN / _INTERRUPT_IN
CTRL_IN_VENDOR = 0xC0                      # USB_DIR_IN | USB_TYPE_VENDOR | USB_RECIP_DEVICE

# vendor control requests (enum ni_usb_control_requests)
REQ_STOP, REQ_WAIT, REQ_POLL_READY, REQ_SERIAL = 0x20, 0x21, 0x40, 0x41
# bulk opcodes (enum ni_usb_bulk_ids + the literal ones in ni_usb_read/write/command_chunk)
OP_CAC, OP_TERM, OP_GTS, OP_REG_READ, OP_REG_WRITE = 0x01, 0x04, 0x06, 0x08, 0x09
OP_READ, OP_CMD, OP_WRITE, OP_SIC = 0x0A, 0x0C, 0x0D, 0x0F
ID_RD_DATA, ID_RD_XDATA, ID_RD_STATUS, ID_REGRD_START, ID_REGRD_END = 0x36, 0x37, 0x38, 0x34, 0x35
TERM = bytes([OP_TERM, 0, 0, 0])

# sub-devices and TNT4882 registers (7210 registers sit at 2*offset)
TNT, DEV2, DEV3 = 1, 2, 3
R_IMR1, R_IMR2, R_ADMR, R_AUXMR, R_ADR = 2, 4, 8, 0x0A, 0x0C     # 2 * nec7210 IMR1, IMR2, ADMR, AUXMR, ADR
R_AUXCR, R_HSSEL, R_IMR3, R_KEYREG, R_CMDR, R_IMR0, R_BSR = 0x06, 0x0D, 0x12, 0x17, 0x1C, 0x1D, 0x1F
# AUXMR auxiliary commands / register selects
AUX_PON, AUX_CPPF, AUX_CR, AUX_RTL, AUX_CIFC, AUX_CREN, AUX_SREN = 0x00, 0x01, 0x02, 0x05, 0x16, 0x17, 0x1F
AUX_HLDI, AUX_CLEAR_END = 0x51, 0x55
AUXRA, AUXRB, AUXRG, AUXRI = 0x80, 0xA0, 0x40, 0xE0
HR_HLDA, HR_TRI, NTNL_BIT, SISB, USTD = 0x01, 0x04, 0x08, 0x01, 0x08
SOFT_RESET, SETSC = 0x22, 0x03

# ibsta bits
IBSTA = {0x8000: "ERR", 0x4000: "TIMO", 0x2000: "END", 0x1000: "SRQI", 0x0800: "RQS", 0x0100: "CMPL",
         0x0080: "LOK", 0x0040: "REM", 0x0020: "CIC", 0x0010: "ATN", 0x0008: "TACS", 0x0004: "LACS",
         0x0002: "DTAS", 0x0001: "DCAS"}
LACS, ATN, CIC, END = 0x0004, 0x0010, 0x0020, 0x2000
# BSR bus line bits (1 = line asserted)
BSR_LINES = {0x80: "ATN", 0x40: "DAV", 0x20: "NDAC", 0x10: "NRFD", 0x08: "EOI", 0x04: "SRQ", 0x02: "IFC", 0x01: "REN"}
BSR_NDAC, BSR_NRFD = 0x20, 0x10

ERRORS = {0: "no error", 1: "aborted", 2: "ATN state error", 3: "addressing error", 4: "EOS mode error",
          5: "no bus (no device connected / powered)", 8: "no listener", 10: "GPIB timeout"}

# GPIB command bytes (gpib_cmd.h)
GTL, SDC, GET, TCT, LLO, DCL, SPE, SPD, UNL, UNT = 0x01, 0x04, 0x08, 0x09, 0x11, 0x14, 0x18, 0x19, 0x3F, 0x5F
# Refused by command() unless allow_dangerous=True: device clears preset some HP generators, GET/LLO/TCT change state.
DANGEROUS = {SDC: "SDC", GET: "GET", TCT: "TCT", LLO: "LLO", DCL: "DCL"}


def MLA(pad):
    return 0x20 | (pad & 0x1F)


def MTA(pad):
    return 0x40 | (pad & 0x1F)


def timeout_code(seconds):
    """ni_usb_timeout_code(): the adapter's GPIB timeout byte (NI T10us .. T1000s steps)."""
    us = seconds * 1e6
    if us <= 0:
        return 0xF0
    steps = (10, 30, 100, 300, 1e3, 3e3, 1e4, 3e4, 1e5, 3e5, 1e6, 3e6, 1e7, 3e7, 1e8)
    for code, lim in zip(range(0xF1, 0x100), steps):
        if us <= lim:
            return code
    return 0x01 if us <= 3e8 else 0x02


def ibsta_str(s):
    return "|".join(n for b, n in IBSTA.items() if s & b) or "0"


def lines_str(bsr):
    return " ".join(n for b, n in BSR_LINES.items() if bsr & b) or "(none asserted)"


def hexs(b):
    return " ".join(f"{x:02x}" for x in b)


def find_adapters():
    """USB serial numbers of the attached GPIB-USB-HS adapters, in the order open() finds them ('' when a serial
    cannot be read).  Reads descriptors only; works while an adapter is open."""
    out = []
    for d in usb.core.find(find_all=True, idVendor=VID, idProduct=PID):
        try:
            out.append(usb.util.get_string(d, d.iSerialNumber) or "")
        except (usb.core.USBError, ValueError):
            out.append("")
    return out


class GpibError(IOError):
    def __init__(self, msg, code=None, ibsta=None):
        super().__init__(msg)
        self.code, self.ibsta = code, ibsta


class GpibTimeout(GpibError):
    pass


class Status:
    """The 8-byte status block that starts every reply."""
    def __init__(self, b):
        if len(b) < 8:                                       # a cut-off reply: a GpibError, not an IndexError
            raise GpibError(f"reply too short for a status block ({len(b)} bytes): {hexs(b)}")
        self.id, self.ibsta, self.error = b[0], (b[1] << 8) | b[2], b[3]
        self.count = (-(b[4] | (b[5] << 8))) & 0xFFFF       # bytes NOT transferred

    def __repr__(self):
        return f"<id 0x{self.id:02x} ibsta 0x{self.ibsta:04x} [{ibsta_str(self.ibsta)}] err {self.error} count {self.count}>"


class GpibUsbHs:
    def __init__(self, serial=None, pad=0, trace=None):
        self.serial, self.pad, self.trace = serial, pad, trace
        self.dev, self.ibsta, self.info = None, 0, {}
        self.ren_state = False                  # REN as last set by remote_enable() (ni_priv->ren_state)

    # ---------------------------------------------------------------- USB plumbing
    def _t(self, *a):
        if self.trace:
            self.trace(*a)

    def _ctrl(self, req, value=0, index=0, length=16, timeout_ms=1000):
        b = bytes(self.dev.ctrl_transfer(CTRL_IN_VENDOR, req, value, index, length, timeout=timeout_ms))
        self._t(f"CTRL IN  req 0x{req:02x} wValue 0x{value:04x} wIndex 0x{index:04x} -> {hexs(b)}")
        return b

    def _xfer(self, out, in_len=512, timeout_ms=1000):
        """One opcode block out on EP 0x02, its reply in from EP 0x84."""
        out = bytes(out)
        t0 = time.perf_counter()
        self._t(f"BULK OUT 0x{EP_OUT:02x} ({len(out)}): {hexs(out)}")
        n = self.dev.write(EP_OUT, out, timeout=1000)
        if n != len(out):
            raise GpibError(f"short bulk write {n}/{len(out)}")
        in_len = max(512, (in_len + 511) // 512 * 512)
        try:
            b = bytes(self.dev.read(EP_IN, in_len, timeout=timeout_ms))
        except usb.core.USBTimeoutError:
            # like the kernel on a signal: ask the adapter to stop, then collect its (aborted) reply
            self._t("bulk IN timed out: sending STOP request")
            try:
                self._ctrl(REQ_STOP, length=8)
                b = bytes(self.dev.read(EP_IN, in_len, timeout=1000))
            except usb.core.USBError:
                raise GpibError("adapter did not answer (USB timeout)") from None
        self._t(f"BULK IN  0x{EP_IN:02x} ({len(b)}) {1e3 * (time.perf_counter() - t0):.2f} ms: {hexs(b)}")
        return b

    @staticmethod
    def _pad4(b):
        b = bytearray(b)
        while len(b) % 4:
            b.append(0)
        return b

    def _simple(self, op, arg=0, expect=12):
        """Opcodes with a 4-byte body and a 12-byte reply (status block + termination): CAC, GTS, SIC."""
        b = self._xfer(bytes([op, arg, 0, 0]) + TERM)
        if len(b) != expect:
            raise GpibError(f"opcode 0x{op:02x}: expected {expect} reply bytes, got {len(b)}: {hexs(b)}")
        st = Status(b)
        self.ibsta = st.ibsta
        return st

    def write_registers(self, writes):
        """[(subdevice, address, value)] -> ibsta (ni_usb_write_registers)."""
        out = bytearray([OP_REG_WRITE, len(writes), 0])
        for d, a, v in writes:
            out += bytes([d, a, v])
        b = self._xfer(self._pad4(out) + TERM)
        if len(b) != 16:
            raise GpibError(f"register write: expected 16 reply bytes, got {len(b)}: {hexs(b)}")
        st, done = Status(b), b[8]
        if st.id != OP_REG_WRITE or st.error or done != len(writes):
            raise GpibError(f"register write failed: {st}, {done}/{len(writes)} done", st.error, st.ibsta)
        self.ibsta = st.ibsta
        return st.ibsta

    def read_registers(self, regs):
        """[(subdevice, address)] -> [values] (ni_usb_parse_register_read_block)."""
        out = bytearray([OP_REG_READ, len(regs)])
        for d, a in regs:
            out += bytes([d, a])
        b = self._xfer(self._pad4(out) + TERM)
        vals, i = [], 0
        while len(vals) < len(regs):
            if b[i] != ID_REGRD_START:
                raise GpibError(f"register read: bad block {hexs(b)}")
            i += 1
            for _ in range(3):
                if len(vals) < len(regs):
                    vals.append(b[i])
                    i += 1
            i = (i + 3) // 4 * 4
        if b[i] != ID_REGRD_END:
            raise GpibError(f"register read: no end block {hexs(b)}")
        return vals

    # ---------------------------------------------------------------- board setup
    def open(self, ifc=True):
        """Claim the adapter, do the HS ready-wait (ni_usb_hs_wait_for_ready), init the chip as system controller
        (ni_usb_init), and pulse IFC so the board becomes controller-in-charge."""
        kw = {"idVendor": VID, "idProduct": PID}
        if self.serial:
            kw["serial_number"] = self.serial
        self.dev = usb.core.find(**kw)
        if self.dev is None:
            raise GpibError("no GPIB-USB-HS (3923:709b) found")
        try:                                    # from here on a failure releases the device (busy, unreadable, ...)
            self.info["usb_serial"] = usb.util.get_string(self.dev, self.dev.iSerialNumber)
            self.info["bcdDevice"] = f"{self.dev.bcdDevice >> 8:x}.{self.dev.bcdDevice & 0xFF:02x}"
            usb.util.claim_interface(self.dev, 0)
            for ep in (EP_OUT, EP_IN):          # stands in for the kernel's usb_reset_configuration()
                self.dev.clear_halt(ep)
            self._hs_wait_for_ready()
            self._ctrl(REQ_WAIT, 0x300, 0, 8)   # interrupt monitor mask 0 (as attach does before init)
            self.board_init()
            self.info["ibsta_after_init"] = ibsta_str(self.ibsta)
            if ifc:
                self.interface_clear()
        except BaseException:
            self._release()
            raise
        return self.info

    def _hs_wait_for_ready(self, tries=50):
        b = self._ctrl(REQ_SERIAL, length=16)
        self.info["serial_reply"] = hexs(b)
        if b[0] == REQ_SERIAL and len(b) >= 5:
            self.info["serial_number"] = f"{int.from_bytes(b[1:5], 'little'):08X}"
        for i in range(tries):
            b = self._ctrl(REQ_POLL_READY, length=16, timeout_ms=100)
            if len(b) >= 11 and (b[6] or b[7] or b[10]):
                self.info["ready_reply"] = hexs(b)
                self.info["ready_after_polls"] = i + 1
                return b
            time.sleep(0.1)
        raise GpibError(f"adapter never reported ready (last reply {hexs(b)})")

    def board_init(self, t1_ns=500):
        """The 26 register writes of ni_usb_setup_init() for pad 0, no secondary address, no EOS, master."""
        w = [(DEV3, 0x10, 0x00),
             (TNT, R_CMDR, SOFT_RESET),
             (TNT, R_AUXMR, AUXRA | HR_HLDA),
             (TNT, R_AUXCR, AUXRA | HR_HLDA),
             (TNT, R_HSSEL, 0x01),                       # TNT_ONE_CHIP_BIT
             (TNT, R_AUXMR, AUX_CR),
             (TNT, R_IMR0, 0x80),                        # TNT_IMR0_ALWAYS_BITS
             (TNT, R_IMR1, 0x00), (TNT, R_IMR2, 0x00), (TNT, R_IMR3, 0x00),
             (TNT, R_AUXMR, AUX_HLDI),
             # T1 delay (ni_usb_setup_t1_delay)
             (TNT, R_AUXMR, AUXRI | SISB | (USTD if t1_ns <= 1100 else 0)),
             (TNT, R_AUXMR, AUXRB | (HR_TRI if t1_ns <= 500 else 0)),
             (TNT, R_KEYREG, 0x20 if t1_ns <= 350 else 0x00),
             (TNT, R_AUXMR, AUXRG | NTNL_BIT),           # no talking when no listeners
             (TNT, R_CMDR, SETSC),                       # system controller
             (TNT, R_AUXMR, AUX_CIFC),
             (TNT, R_ADR, self.pad), (DEV2, 0x00, self.pad),
             (TNT, R_ADR, 0xE0), (TNT, R_ADMR, 0x31), (DEV2, 0x01, 0x00),   # no secondary address
             (DEV2, 0x02, 0xFD),
             (TNT, 0x0F, 0x11),                          # undocumented, as in the kernel driver
             (TNT, R_AUXMR, AUX_PON),
             (TNT, R_AUXMR, AUX_CPPF)]
        return self.write_registers(w)

    # ---------------------------------------------------------------- bus control
    def interface_clear(self):
        """Pulse IFC (NIUSB_IBSIC); the system controller becomes controller-in-charge."""
        return self._simple(OP_SIC)

    def take_control(self, sync=None):
        """Assert ATN (NIUSB_IBCAC).  Like ibcac(): nothing if ATN is already on; synchronous only as listener."""
        if self.ibsta & ATN and sync is None:
            return None
        if sync is None:
            sync = bool(self.ibsta & LACS)
        return self._simple(OP_CAC, 1 if sync else 0)

    def go_to_standby(self):
        """Release ATN (NIUSB_IBGTS)."""
        return self._simple(OP_GTS)

    def remote_enable(self, on):
        ibsta = self.write_registers([(TNT, R_AUXMR, AUX_SREN if on else AUX_CREN)])
        self.ren_state = bool(on)               # only once the adapter took it, as ni_usb_remote_enable does
        return ibsta

    def status(self):
        """ibsta from the WAIT control request (ni_usb_update_status)."""
        st = Status(self._ctrl(REQ_WAIT, 0x200, 0, 8))
        self.ibsta = st.ibsta
        return st.ibsta

    def line_status(self):
        """The TNT4882 bus status register: bit set = line asserted (BSR_LINES)."""
        return self.read_registers([(TNT, R_BSR)])[0]

    def command(self, cmd, timeout_s=1.0, allow_dangerous=False):
        """Send GPIB command bytes with ATN asserted, 16 per transfer (ni_usb_command_chunk)."""
        cmd = bytes(cmd)
        bad = [DANGEROUS[c & 0x7F] for c in cmd if (c & 0x7F) in DANGEROUS]
        if bad and not allow_dangerous:
            raise GpibError(f"refusing command byte(s) {bad}: pass allow_dangerous=True if you really mean it")
        self.take_control()
        sent = 0
        while sent < len(cmd):
            chunk = cmd[sent:sent + 16]
            out = bytearray([OP_CMD, (~(len(chunk) - 1)) & 0xFF, 0, timeout_code(timeout_s)]) + chunk
            b = self._xfer(self._pad4(out) + TERM, timeout_ms=int(2000 + timeout_s * 2000))
            st = Status(b)
            self.ibsta = st.ibsta
            if st.error:
                raise (GpibTimeout if st.error == 10 else GpibError)(
                    f"command {hexs(chunk)}: {ERRORS.get(st.error, st.error)} {st}", st.error, st.ibsta)
            if st.count >= len(chunk):                       # nothing taken and no error: would resend forever
                raise GpibError(f"command {hexs(chunk)}: the adapter took none of it {st}", None, st.ibsta)
            sent += len(chunk) - st.count
        return sent

    def write(self, data, eoi=True, timeout_s=1.0):
        """Send data bytes (ATN off; the board must be addressed as talker) (ni_usb_write).  Returns bytes sent."""
        data = bytes(data)
        if not 0 < len(data) <= 0xFFFF:
            raise ValueError("1..65535 bytes per write")
        c = (~(len(data) - 1)) & 0xFFFF
        out = bytearray([OP_WRITE, c & 0xFF, c >> 8, timeout_code(timeout_s), 0, 0, 0x08 if eoi else 0, 0]) + data
        b = self._xfer(self._pad4(out) + TERM, timeout_ms=int(2000 + timeout_s * 2000))
        st = Status(b)
        self.ibsta = st.ibsta
        if st.error:
            raise (GpibTimeout if st.error == 10 else GpibError)(
                f"write: {ERRORS.get(st.error, st.error)} {st}", st.error, st.ibsta)
        return len(data) - st.count

    def read(self, maxlen=4096, timeout_s=1.0):
        """Read data bytes until EOI, maxlen or timeout (ni_usb_read, looped like ibrd).  -> (bytes, end_seen)."""
        got = bytearray()
        while len(got) < maxlen:
            n = min(maxlen - len(got), 0xFFFF)
            c = (~(n - 1)) & 0xFFFF
            out = bytearray([OP_READ, 0, 0, timeout_code(timeout_s), c & 0xFF, c >> 8, 0, 0,
                             OP_REG_WRITE, 2, 0, TNT, R_AUXMR, AUX_HLDI, TNT, R_AUXMR, AUX_CLEAR_END])
            b = self._xfer(self._pad4(out) + TERM, in_len=(n // 30 + 1) * 32 + 32,
                           timeout_ms=int(2000 + timeout_s * 2000))
            data, st = self._parse_read(b)
            got += data
            self.ibsta = st.ibsta
            if st.error == 10:
                raise GpibTimeout(f"read timeout after {len(got)} bytes {st}", 10, st.ibsta)
            if st.error:
                raise GpibError(f"read: {ERRORS.get(st.error, st.error)} {st}", st.error, st.ibsta)
            if st.ibsta & END or not data:
                return bytes(got), bool(st.ibsta & END)
        return bytes(got), False

    @staticmethod
    def _parse_read(b):
        """parse_board_ibrd_readback(): 0x36 blocks (15 data bytes) or 0x37 blocks (0, 30 data bytes), then the
        0x38 status block, a byte, the byte count of the last block, 2 zeros, the register-write status."""
        i, blocks, blen, data = 0, 0, 0, bytearray()
        while b[i] in (ID_RD_DATA, ID_RD_XDATA):
            blen = 15 if b[i] == ID_RD_DATA else 30
            i += 1 if b[i] == ID_RD_DATA else 2
            data += b[i:i + blen]
            i += blen
            blocks += 1
        st = Status(b[i:i + 8])
        if st.id != ID_RD_STATUS:
            raise GpibError(f"read reply: status id 0x{st.id:02x}, expected 0x38: {hexs(b)}")
        i += 9
        n = (blocks - 1) * blen + b[i] if blocks else 0
        return bytes(data[:n]), st

    # ---------------------------------------------------------------- 488.2-style helpers
    def find_listener(self, pad, settle_s=0.0015):
        """FindLstn / ibln for one primary address, command bytes only: UNL, MTA(board), LAD(pad), release ATN,
        wait 1.5 ms, read NDAC/NRFD.  pad=None checks for a listener with nobody addressed (listen-always devices).
        -> (found, bsr byte)."""
        self.command([UNL, MTA(self.pad)] + ([MLA(pad)] if pad is not None else []))
        self.go_to_standby()
        time.sleep(settle_s)
        bsr = self.line_status()
        return bool(bsr & (BSR_NDAC | BSR_NRFD)), bsr

    def serial_poll(self, pad, timeout_s=0.3):
        """Serial poll one device (gpib_os.c serial_poll_single): UNL MLA(board) SPE, MTA(pad), GTS, read 1 byte,
        then SPD UNT.  -> status byte, or None when nobody talks (timeout)."""
        self.command([UNL, MLA(self.pad), SPE])
        try:
            self.command([MTA(pad)])
            self.go_to_standby()
            try:
                data, _ = self.read(1, timeout_s)
            except GpibTimeout:
                return None
            return data[0] if data else None
        finally:
            self.command([SPD, UNT])

    def device_write(self, pad, data, eoi=True, timeout_s=1.0):
        """Address pad as the only listener, the board as talker, send data, then UNL UNT."""
        self.command([UNL, UNT, MLA(pad), MTA(self.pad)])
        try:
            self.go_to_standby()
            return self.write(data, eoi, timeout_s)
        finally:
            self.command([UNL, UNT])

    def device_read(self, pad, maxlen=4096, timeout_s=1.0):
        """Address pad as talker, the board as listener, read until EOI, then UNL UNT.  -> (bytes, end_seen)."""
        self.command([UNL, UNT, MTA(pad), MLA(self.pad)])
        try:
            self.go_to_standby()
            return self.read(maxlen, timeout_s)
        finally:
            self.command([UNL, UNT])

    def gtl(self, pad):
        """Go To Local for one device (addressed command, ATN only)."""
        return self.command([UNL, MLA(pad), GTL, UNL])

    # ---------------------------------------------------------------- shutdown
    def close(self):
        """REN off, then what ni_usb_detach does (interrupt mask 0, chip reset, dev3 reg 0x10 = 0), release USB.
        Stops at the first step that fails (an unplugged or hung adapter fails the rest too, each after its own
        timeout); ren_state then tells whether REN went off.  Never raises."""
        if self.dev is None:
            return
        try:
            for f in (lambda: self.remote_enable(False),
                      lambda: self._ctrl(REQ_WAIT, 0x300, 0, 8),
                      lambda: self.write_registers([(TNT, R_AUXMR, AUX_CR), (DEV3, 0x10, 0x00)])):
                try:
                    f()
                except Exception as ex:
                    self._t(f"close: {ex!r}")
                    break
        finally:
            self._release()

    def _release(self):
        if self.dev is not None:
            try:
                usb.util.release_interface(self.dev, 0)
            except usb.core.USBError as ex:     # unplugged: pyusb's own dispose ignores this too
                self._t(f"release: {ex!r}")
            finally:
                usb.util.dispose_resources(self.dev)
                self.dev = None

    def __enter__(self):
        self.open()
        return self

    def __exit__(self, *exc):
        self.close()
