"""
ltc20.py - the Conductus LTC-20 cryogenic temperature controller (and its successor, the Neocera LTC-21) over GPIB.

The LTC-20 sits on the same GPIB bus as the HP 8656B and is reached through the 8656B's adapter: the bus object is an
hp8656b.HP8656B that is connected (bus_query / bus_write talk to another address on its adapter).  Every call blocks
for up to a second or so, so the GUI makes them on a device thread, never on the window's thread.

Commands used (Neocera LTC-21 User's Manual, part 3000-140 rev. C, Appendix A; the LTC-20 has the same set: the
manual's own GPIB example program is a "GPIB test for LTC 20".  Copy in
PICO_PPG/software/instruments-2026-10-01/manuals/Neocera_LTC-21_Users_Manual_3000-140.pdf):
    *IDN?;              identification ("Neocera Model LTC-21 version" on an LTC-21)
    QSAMP?<1|2>;        a sensor's reading with its unit as the last character, e.g. "  77.123K;".  -1.00 means over or
                        under range; an LTC-20 with no sensor answers ". . . . .K", an LTC-21 "------"
    QSETP?1;            the heater set point, in the same form
    SETP1,<value>;      the heater set point, in the display unit (this module needs K)
    QHEAT?;             heater output in % of full scale
    QISTATE?;           0 monitor, 1 control, 2 autotune, 3 off
    SCONT;              control mode: the heater regulates to the set point
    SLLOCK0;            the front panel is free again (any remote command locks it until LOCAL is pressed)
Every command ends with ';' and has no ',' between its name and its first parameter; replies end with EOI.  The
factory GPIB address is 15 (0-15, front panel Setup > Misc > Remote I/O).  The controller wants a short pause between
commands (the manual's example program waits after each write): GAP_S.

Errors: ValueError for a set point or address out of range (nothing sent); LTCError when the controller answers
something unusable or refuses (wrong unit, no sensor, autotune running); the bus's own errors (hp8656b.SigGenError,
SigGenLinkError when the adapter itself failed) pass through.
"""
from __future__ import annotations
import random
import re
import threading
import time

import hp8656b

DEFAULT_ADDRESS = 15                    # factory GPIB address of the LTC-20 / LTC-21
ADDRESS_MIN, ADDRESS_MAX = 0, 15        # SADDR takes 0-15
SENSORS = (1, 2)
SETPOINT_MIN_K, SETPOINT_MAX_K = 1.0, 400.0   # what this program sends: a typo (3000 K, -5 K) is refused here
QUERY_TIMEOUT_S = 1.0
IDN_TIMEOUT_S = 3.0                     # *IDN? can take 1.5 s (PSI's LTC-21 driver gives it three timeouts)
GAP_S = 0.1                             # pause between two commands to the controller
SET_GAP_S = 0.3                         # ... after a setting command (SETP, SCONT): PSI's LTC driver waits 200 ms
SETPOINT_MATCH_K = 0.002                # the set point read back must agree to this (SETP sends 3 decimals)
STATES = {0: "MONITOR", 1: "CONTROL", 2: "AUTOTUNE", 3: "OFF"}
NO_SENSOR = re.compile(r"(\.\s*){3,}|-{3,}")        # ". . . . ." (LTC-20), "------" (LTC-21)
READING = re.compile(r"([-+]?(?:\d+\.?\d*|\.\d+))\s*([KCFNVO]?)", re.IGNORECASE)
UNITS = {"K": "K", "C": "°C", "F": "°F", "N": "nonlinear", "V": "V", "O": "Ω"}


class LTCError(RuntimeError):
    """The controller answered, but with something this module cannot use, or refused what was asked."""


def check_address(address):
    """The GPIB address as an int; ValueError when it is not a whole number 0..15."""
    try:
        a = int(str(address).strip())
    except ValueError:
        raise ValueError(f"LTC-20 GPIB address {address!r} is not a whole number") from None
    if not ADDRESS_MIN <= a <= ADDRESS_MAX:
        raise ValueError(f"LTC-20 GPIB address {a} is outside {ADDRESS_MIN} - {ADDRESS_MAX}")
    return a


def check_setpoint(kelvin):
    """The set point as a float in K; ValueError outside SETPOINT_MIN_K .. SETPOINT_MAX_K (or not a number)."""
    try:
        k = float(kelvin)
    except (TypeError, ValueError):
        raise ValueError(f"set point {kelvin!r} is not a number") from None
    if not SETPOINT_MIN_K <= k <= SETPOINT_MAX_K:            # also refuses nan and inf
        raise ValueError(f"set point {k:g} K is outside {SETPOINT_MIN_K:g} - {SETPOINT_MAX_K:g} K")
    return k


def parse_reading(text, what="reading"):
    """'  77.123K;' -> (77.123, 'K').  LTCError for no sensor (". . . . .K", "------"), the over / under range mark
    (-1.00) and a reply that holds no number."""
    s = (text or "").replace(";", " ").strip()
    if NO_SENSOR.search(s):
        raise LTCError(f"no {what}: the sensor is not connected or not assigned ({s!r})")
    m = READING.fullmatch(s)
    if not m:
        raise LTCError(f"cannot read the {what} in {text!r}")
    value, unit = float(m.group(1)), m.group(2).upper()
    if value == -1.0:
        raise LTCError(f"{what} over or under range (-1.00): the sensor is out of its table or not connected")
    return value, unit


class LTC20:
    """One LTC-20 on a GPIB bus.  bus: an object with bus_query(address, cmd, timeout_s) -> str and
    bus_write(address, cmd) (a connected hp8656b.HP8656B).  sensor: the input whose reading is the temperature (1 or 2);
    the set point is always the heater output's (channel 1)."""

    def __init__(self, bus, address=DEFAULT_ADDRESS, sensor=1, log=None):
        self.bus, self.address = bus, check_address(address)
        if sensor not in SENSORS:
            raise ValueError(f"sensor {sensor!r}: 1 or 2")
        self.sensor = sensor
        self.log = log or (lambda s: None)
        self.idn = ""
        self.closed = False                              # released or lost: nothing more goes out (a poll under way stops)
        self._last = 0.0                                 # time.monotonic() of the last command (GAP_S)
        self._lock = threading.RLock()                   # one exchange at a time, with its gap

    def _pace(self):
        wait = self._last + GAP_S - time.monotonic()
        if wait > 0:
            time.sleep(wait)

    def query(self, cmd, timeout_s=QUERY_TIMEOUT_S):
        """One query (';' added when missing) -> the reply text, stripped of whitespace."""
        cmd = cmd.strip() if cmd.strip().endswith(";") else cmd.strip() + ";"
        with self._lock:
            if self.closed:
                raise LTCError("the LTC-20 has been disconnected")
            self._pace()
            try:
                return self.bus.bus_query(self.address, cmd, timeout_s).strip()
            finally:
                self._last = time.monotonic()

    def write(self, cmd):
        cmd = cmd.strip() if cmd.strip().endswith(";") else cmd.strip() + ";"
        with self._lock:
            if self.closed:
                raise LTCError("the LTC-20 has been disconnected")
            self._pace()
            try:
                self.bus.bus_write(self.address, cmd)
            finally:
                self._last = time.monotonic() + max(0.0, SET_GAP_S - GAP_S)
        return cmd

    def identify(self):
        """*IDN? -> the reply; LTCError when it is empty."""
        r = self.query("*IDN?", IDN_TIMEOUT_S)
        if not r.strip(" ;"):
            raise LTCError(f"GPIB address {self.address} answered *IDN? with nothing")
        self.idn = r.strip(" ;")
        return self.idn

    def _kelvin(self, cmd, what):
        value, unit = parse_reading(self.query(cmd), what)
        if unit and unit != "K":
            raise LTCError(f"the LTC-20 shows its {what} in {UNITS.get(unit, unit)}: set its display unit to K "
                           f"(Setup > Display units)")
        return value

    def temperature(self):
        """The selected sensor's reading in K."""
        return self._kelvin(f"QSAMP?{self.sensor}", f"sensor {self.sensor} reading")

    def setpoint(self):
        """The heater set point in K."""
        return self._kelvin("QSETP?1", "set point")

    def heater(self):
        """Heater output, % of full scale."""
        r = self.query("QHEAT?")
        try:
            return float(r.strip(" ;%"))
        except ValueError:
            raise LTCError(f"cannot read the heater output in {r!r}") from None

    def state(self):
        """0 monitor, 1 control, 2 autotune, 3 off."""
        r = self.query("QISTATE?")
        try:
            return int(r.strip(" ;"))
        except ValueError:
            raise LTCError(f"cannot read the controller state in {r!r}") from None

    def read_all(self):
        """One look at the controller: {'t': K, 'sp': K, 'heater': %, 'state': int}; a reading that fails is None and
        its error is in 'errors' (the others are still read).  No reply to the temperature query fails the whole poll
        (the bus's SigGenError: the caller counts it); no reply to one of the others is only that reading's error, so a
        controller that lacks a query still gives its temperature."""
        out, errors = {}, []
        for key, fn in (("t", self.temperature), ("sp", self.setpoint), ("heater", self.heater), ("state", self.state)):
            try:
                out[key] = fn()
            except (LTCError, hp8656b.SigGenError) as ex:
                if key == "t" and not isinstance(ex, LTCError) or isinstance(ex, hp8656b.SigGenLinkError):
                    raise
                out[key] = None
                errors.append(str(ex) if isinstance(ex, LTCError) else f"{key}: {ex}")
        out["errors"] = errors
        return out

    def set_setpoint(self, kelvin):
        """Send the heater set point, read it back, and make sure the controller regulates (CONTROL mode, SCONT when
        it was in MONITOR or OFF).  Returns the set point read back.  ValueError out of range (nothing sent); LTCError
        when the read-back differs or the controller does not regulate (autotune running, SCONT refused)."""
        k = check_setpoint(kelvin)
        self.write(f"SETP1,{k:.3f}")
        got = self.setpoint()
        if abs(got - k) > SETPOINT_MATCH_K:
            raise LTCError(f"set point sent {k:.3f} K, the controller holds {got:.3f} K")
        st = self.state()
        if st == 2:
            raise LTCError("autotune is running on the LTC-20: let it finish (or stop it) first")
        if st != 1:
            self.write("SCONT")
            st = self.state()
            if st != 1:
                raise LTCError(f"the LTC-20 did not go to CONTROL (state {st}: {STATES.get(st, '?')}): check its "
                               f"heater setup on the front panel")
            self.log("LTC-20: CONTROL mode on")
        return got

    def release(self):
        """SLLOCK0: the front panel works again; then nothing more is sent (any remote command would lock it again),
        so a poll still under way on another thread stops there."""
        with self._lock:
            try:
                return self.write("SLLOCK0")
            finally:
                self.closed = True


class FakeLTC20:
    """A stand-in for the bus with an LTC-20 at one address, for tests and previews: it answers the commands above,
    and its temperature relaxes towards the set point (time constant tau_s) while in CONTROL.  bus_query /
    bus_write as hp8656b.HP8656B has them; address mismatch: the SigGenError the real bus would give."""

    def __init__(self, address=DEFAULT_ADDRESS, t0=295.0, tau_s=20.0, noise_k=0.0):
        self.address, self.t, self.sp, self.tau_s, self.noise_k = address, t0, t0, tau_s, noise_k
        self.istate, self.unit, self.locked, self.sensor_ok = 0, "K", False, True
        self.got = []                                    # every command received, in order
        self.fail = None                                 # an exception to raise on the next call (then cleared)
        self.connected = True
        self._t_last = time.monotonic()

    def _advance(self):
        now = time.monotonic()
        dt, self._t_last = now - self._t_last, now
        if self.istate == 1 and self.tau_s > 0:
            self.t += (self.sp - self.t) * min(1.0, dt / self.tau_s)

    def _check(self, address):
        if self.fail is not None:
            ex, self.fail = self.fail, None
            raise ex
        if not self.connected:
            raise hp8656b.SigGenError("the GPIB adapter is not connected")
        if address != self.address:
            raise hp8656b.SigGenError(f"no instrument answered at GPIB address {address}")

    def bus_write(self, address, cmd):
        self._check(address)
        self._advance()
        self.got.append(cmd)
        self.locked = True
        c = cmd.replace(" ", "").rstrip(";").upper()
        if c.startswith("SETP1,"):
            self.sp = float(c[6:])
        elif c == "SCONT":
            self.istate = 1
        elif c == "SMON":
            self.istate = 0
        elif c.startswith("SLLOCK"):
            self.locked = c == "SLLOCK1"

    def bus_query(self, address, cmd, timeout_s=QUERY_TIMEOUT_S):
        self._check(address)
        self._advance()
        self.got.append(cmd)
        self.locked = True
        c = cmd.replace(" ", "").rstrip(";").upper()
        if c == "*IDN?":
            return "Conductus LTC-20 (emulated);"
        if c.startswith("QSAMP?"):
            if not self.sensor_ok:
                return ". . . . .K;"
            return f"{self.t + random.uniform(-self.noise_k, self.noise_k):10.3f}{self.unit};"
        if c == "QSETP?1":
            return f"{self.sp:10.3f}{self.unit};"
        if c == "QHEAT?":
            return f"{max(0.0, min(100.0, 20 + 5 * (self.sp - self.t))) if self.istate == 1 else 0.0:.1f};"
        if c == "QISTATE?":
            return f"{self.istate};"
        raise hp8656b.SigGenError(f"no reply from GPIB address {address} to {cmd}")
