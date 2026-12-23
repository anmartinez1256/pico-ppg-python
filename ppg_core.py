"""
ppg_core.py - core of Pico-PPG-Software (formerly PPG-10), the software of the PICO NMR Pulse Programmer:
Raspberry Pi Pico 2 + 2 x SN74ACT244.
No GUI code, so it can be imported from your own scripts too.

Sixteen outputs on GP0..GP15 (the rev1 and VER 1.1 boards; VER 2.0 below):
    0°, 90°, 180°, 270°   phase gates (one RF phase each)
    TX, RX                transmitter gate, receiver gate
    FIX, VAR              transmitter path gates: fixed path (0 dB) and variable path (through the attenuators)
    TRIG, AUX             trigger output (scope / digitiser), general-purpose pulse (gate, diagnostics)
    Att 1/2/4/5/10/20     the six TTL steps of the transmitter attenuators (ZFAT-124 + ZFAT-51020):
                          high = that step inserted, so the total is the sum of the high steps (0..42 dB)
The VER 2.0 board (draft, owner 2026-10-16) renames and reorders GP4..GP9, which leave as TTL on J6 TX GATES and
J5 RX GATES for a separate driver board: GP4 MIX (opens around every RF pulse, as TX does), GP5 TX1 and GP6 TX2
(turned on per step; TX1 also comes on with every RF pulse by itself, since 2026-12-22, and counts as transmit in the
checks; TX2 is general-purpose), GP7 RX1 (the receiver gate, as
RX), GP8 TRIG, GP9 RX2 (general-purpose, as AUX).  It has no path gates, so every RF pulse passes the attenuators.
The firmware plays bit n on GPn on every board; use_board() (the GUI: Engineer > System > Timing board, or --board)
picks the lane map.
Static lines, set per scan (not per step) through two daisy-chained 74HCT595s on GP21 / GP22 / GP26:
    the demodulator audio filter (AUDIO hh, audio_byte) and the receiver attenuators, a second ZFAT-124 +
    ZFAT-51020 pair with the same six steps (RXATT hh, rx_att_byte; firmware 3.5 and later, 0 dB at boot)

Two ways to program them (the GUI's two program tabs; the other two, Experiment and Scope / Data, run and record):
    Manual          every output has its own delay (from the start of the scan), width,
                    number of pulses and interval, like a 10-channel delay generator
    Pulse sequence  a list of pulses; each has a duration and turns on at most one phase plus any of
                    RX, TRIG, AUX (VER 2.0: TX1, TX2, RX1, TRIG, RX2).  Each pulse starts a chosen delay after the end
                    (or start) of another pulse: the previous one by default, the scan START, or any
                    earlier step.  Blocks of steps can be looped, and a phase entry such as "0 180" is
                    cycled over successive scans.  Pulses may overlap; overlapping outputs are ORed.
                    Each RF pulse can also select an attenuator setting: the six attenuator bits are a
                    level that changes `att_lead` before the pulse starts (but never while an earlier
                    attenuated RF pulse still has its gates open) and holds until the next change.
                    Pulses without a phase never switch the attenuators (their setting is not used);
                    between scans and when stopped they sit at the idle setting.
                    A pulse with a phase is an RF pulse: TX opens automatically tx_lead before it and
                    closes tx_lag after it, and the transmitter path gate FIX (attenuation in effect 0 dB)
                    or VAR (anything else) opens path_lead before and closes path_lag after it.  While an RF
                    pulse plays only its own path may be open, so a 0 dB pulse and an attenuated one need
                    a gap of at least the earlier one's path_lag and the later one's path_lead.
                    VER 2.0: MIX takes TX's place and there is no path gate, so the attenuators also hold
                    still through a 0 dB pulse until its gates close (path_lead / path_lag are not used).

Both compile to states for the Pico's PIO program, two 32-bit FIFO words per state:
    pattern word    bit n drives GPn (GP0..GP15; the upper 16 bits are unused)
    hold word x     the pattern is held for x + 4 clock cycles (OVERHEAD = 4)
    x = 0 is reserved: hold the pattern and wait for a rising edge on the trigger input (GP17)
The outputs are enabled by OE on GP16 (low = on), which the firmware drives; see firmware/main.py.
"""
from __future__ import annotations
import json, logging, math, re, time
from bisect import bisect_right
from typing import NamedTuple
from dataclasses import MISSING, dataclass, field, asdict, fields


@dataclass(frozen=True)
class Output:
    key: str
    name: str
    gpio: int
    chip: str
    a_pin: str
    y_pin: str
    color: str


OUTPUTS_REV1 = (                             # the rev1 and VER 1.1 (rev3) boards
    Output("PH0", "0°", 0, "U1", "1A1 (2)", "1Y1 (18)", "#d62728"),
    Output("PH90", "90°", 1, "U1", "1A2 (4)", "1Y2 (16)", "#ff7f0e"),
    Output("PH180", "180°", 2, "U1", "1A3 (6)", "1Y3 (14)", "#2ca02c"),
    Output("PH270", "270°", 3, "U1", "1A4 (8)", "1Y4 (12)", "#1f77b4"),
    Output("TX", "TX", 4, "U1", "2A1 (11)", "2Y1 (9)", "#8b0000"),
    Output("RX", "RX", 5, "U1", "2A2 (13)", "2Y2 (7)", "#008b8b"),
    Output("FIX", "FIX", 6, "U1", "2A3 (15)", "2Y3 (5)", "#8c564b"),
    Output("VAR", "VAR", 7, "U1", "2A4 (17)", "2Y4 (3)", "#9467bd"),
    Output("TRIG", "TRIG", 8, "U2", "1A1 (2)", "1Y1 (18)", "#17becf"),
    Output("AUX", "AUX", 9, "U2", "1A2 (4)", "1Y2 (16)", "#e377c2"),
    Output("ATT1", "Att 1 dB", 10, "U2", "1A3 (6)", "1Y3 (14)", "#7f7f7f"),
    Output("ATT2", "Att 2 dB", 11, "U2", "1A4 (8)", "1Y4 (12)", "#7f7f7f"),
    Output("ATT4", "Att 4 dB", 12, "U2", "2A1 (11)", "2Y1 (9)", "#7f7f7f"),
    Output("ATT5", "Att 5 dB", 13, "U2", "2A2 (13)", "2Y2 (7)", "#7f7f7f"),
    Output("ATT10", "Att 10 dB", 14, "U2", "2A3 (15)", "2Y3 (5)", "#7f7f7f"),
    Output("ATT20", "Att 20 dB", 15, "U2", "2A4 (17)", "2Y4 (3)", "#7f7f7f"),
)
# VER 2.0 (draft, owner 2026-10-16): GP4..GP9 renamed and reordered; the same buffers, the same pins per GP.  A lane keeps
# the colour of the rev1 lane whose job it took (MIX TX's, RX1 RX's, RX2 AUX's); TX1 / TX2 take FIX / VAR's.
OUTPUTS_VER2 = OUTPUTS_REV1[:4] + (
    Output("MIX", "MIX", 4, "U1", "2A1 (11)", "2Y1 (9)", "#8b0000"),
    Output("TX1", "TX1", 5, "U1", "2A2 (13)", "2Y2 (7)", "#8c564b"),
    Output("TX2", "TX2", 6, "U1", "2A3 (15)", "2Y3 (5)", "#9467bd"),
    Output("RX1", "RX1", 7, "U1", "2A4 (17)", "2Y4 (3)", "#008b8b"),
) + OUTPUTS_REV1[8:9] + (
    Output("RX2", "RX2", 9, "U2", "1A2 (4)", "1Y2 (16)", "#e377c2"),
) + OUTPUTS_REV1[10:]


@dataclass(frozen=True)
class Board:
    """A timing board's lanes and what its gate lanes do.  The firmware plays bit n on GPn on every board, so only the
    GUI and the compiler need to know which board it is: use_board() picks it."""
    key: str                    # config.json "board", --board, a setup file's "board" (no "board" = BOARD_DEFAULT)
    name: str                   # what the GUI shows
    outputs: tuple              # the 16 Output rows, in GP order
    tx_gate: str                # opens tx_lead before every RF (phase) pulse and closes tx_lag after it
    paths: tuple                # the transmitter path gates (0 dB, attenuated), picked by each RF pulse's level; () =
                                # none, so every RF pulse passes the attenuators (and path_lead / path_lag are not used)
    seq_lines: tuple            # the lines a step turns on itself (the Pulse-sequence tab's Outputs)
    rx: tuple                   # receiver gates: warned when open while a tx line is on or the attenuators switch
    tx: tuple                   # the transmit lines of that warning; with the phase gates, RF_MASK (the CW-RF guard)
    aliases: dict               # names from earlier versions or the other board -> this board's lane with that job
    driver: tuple = ()          # lanes that reach the RF switches through a TC4428A driver channel (74LS07 -> J175 ->
                                # TC4428A on the VER 1.0 driver board; on board on VER 1.1): the gate-delay table's lanes
    rf_lines: tuple = ()        # lines every RF (phase) pulse turns on for its own length, ticked or not (VER 2.0: TX1,
                                # the combined TX board's TXON: without it no RF leaves that board)
    tx_lead: str = "0us"        # the tx gate's lead and lag of a new step, and the least the transmit board needs: an RF
    tx_lag: str = "0us"         # step with less is warned ("0us" = no check)


BOARDS = {b.key: b for b in (
    Board("rev1", "rev1 / VER 1.1", OUTPUTS_REV1, "TX", ("FIX", "VAR"), ("RX", "TRIG", "AUX"), ("RX",), ("TX",),
          {"VAR1": "VAR", "VAR2": "FIX", "ADC": "AUX", "SCOPE": "TRIG", "MIX": "TX", "RX1": "RX", "RX2": "AUX"},
          driver=("PH0", "PH90", "PH180", "PH270", "TX", "RX", "FIX", "VAR")),          # VER 1.1: GP0..GP7 on board
    Board("ver2", "VER 2.0", OUTPUTS_VER2, "MIX", (), ("TX1", "TX2", "RX1", "TRIG", "RX2"), ("RX1",), ("MIX", "TX1"),
          {"ADC": "RX2", "SCOPE": "TRIG", "TX": "MIX", "RX": "RX1", "AUX": "RX2"},     # FIX / VAR: no lane with their job
          driver=("PH0", "PH90", "PH180", "PH270", "MIX", "TX1", "TX2", "RX1", "RX2"),   # the driver board's 9 channels
          # combined TX board (CTL-J2): MIX -> TXEN, TX1 -> TXON; TXEN on >= 12 us before TXON, off >= 7 us after it
          rf_lines=("TX1",), tx_lead="12us", tx_lag="7us"),
)}
BOARD_DEFAULT = "rev1"
ATT_KEYS = ("ATT1", "ATT2", "ATT4", "ATT5", "ATT10", "ATT20")
ATT_DB = {"ATT1": 1, "ATT2": 2, "ATT4": 4, "ATT5": 5, "ATT10": 10, "ATT20": 20}
PHASE_KEYS = ("PH0", "PH90", "PH180", "PH270")
PHASE_MASK = sum(1 << o.gpio for o in OUTPUTS_REV1 if o.key in PHASE_KEYS)     # GP0..GP3 and GP10..GP15 on every board
ATT_MASK = sum(1 << o.gpio for o in OUTPUTS_REV1 if o.key in ATT_KEYS)
ATT_ALL = "1+2+4+5+10+20"                    # every step inserted: 42 dB, the most attenuation (not the default idle)


def use_board(key):
    """Make board `key` (a key of BOARDS) the one the tables below and every compile and setup file use, and return
    it.  One board per process: the GUI calls this before it builds its tabs, and Setup.from_json moves a file saved
    for the other board onto this one by job.  ValueError for an unknown board."""
    global BOARD, OUTPUTS, PULSE_OUTPUTS, KEYS, NAME, BIT, LINE_KEYS, SEQ_LINE_KEYS, LEGACY_KEYS, RF_MASK
    b = BOARDS.get(str(key).strip().lower())
    if b is None:
        raise ValueError(f"unknown timing board '{key}' (use {' or '.join(BOARDS)})")
    BOARD, OUTPUTS = b, b.outputs
    PULSE_OUTPUTS = OUTPUTS[:10]             # the ten pulse outputs of the Manual tab and the sequence boxes
    KEYS = tuple(o.key for o in OUTPUTS)
    NAME = {o.key: o.name for o in OUTPUTS}
    BIT = {o.key: 1 << o.gpio for o in OUTPUTS}
    LINE_KEYS = tuple(k for k in KEYS[:10] if k not in PHASE_KEYS)
    SEQ_LINE_KEYS = b.seq_lines             # the sequence tab's boxes: the tx gate follows the phases (rev1: VAR / FIX the attenuation)
    LEGACY_KEYS = b.aliases                 # names used by earlier setup files and by the other board's
    RF_MASK = PHASE_MASK | sum(BIT[k] for k in b.tx)
    return b


use_board(BOARD_DEFAULT)
_PHASE_TOKENS = {"0": "PH0", "90": "PH90", "180": "PH180", "270": "PH270",
                 "x": "PH0", "+x": "PH0", "y": "PH90", "+y": "PH90", "-x": "PH180", "-y": "PH270"}

FSYS_DEFAULT = 150_000_000
PAT_BITS, X_BITS = 16, 32           # a state is two FIFO words: the pattern word, then the hold word
PAT_MASK = (1 << PAT_BITS) - 1
OVERHEAD = 4                        # PIO cycles per state besides the countdown
MIN_STATE = OVERHEAD + 1            # x >= 1 (x = 0 means "wait for trigger")
MAX_STATE = (1 << X_BITS) - 1 + OVERHEAD
MAX_WORDS_DEFAULT = 32768           # FIFO words, i.e. 16384 states
MAX_PULSES = MAX_WORDS_DEFAULT // 4         # pulses one Manual output can hold with the default buffer (the compiler uses max_words)
MAX_EXPANDED = MAX_WORDS_DEFAULT            # pulses a looped sequence may expand to with the default buffer (memory guard)
MAX_PHASE_CYCLE = 64
ZFAT_SWITCH_S = 15e-6               # the ZFAT-124 / ZFAT-51020 attenuators settle within 15 us of a TTL change
IF_HZ = 10_000_000                  # an IF digitised directly: the period warning below uses it (firmware/main.py IF_HZ,
                                    # the scan-start grid, is off by default; set both to the same IF when it is used)
MAX_TIME_S = 86400.0                # longest time any field accepts (1 day), so clock counts stay bounded
MAX_SCANS = 2**31 - 1               # largest finite scan count
MODES = ("manual", "sequence")      # Setup.mode: which tab's program runs

# ------------------------------------------------------------------------------------------------ units
_UNIT = {"s": 1.0, "sec": 1.0, "min": 60.0, "ms": 1e-3, "us": 1e-6, "u": 1e-6, "ns": 1e-9, "n": 1e-9}
_NUM = re.compile(r"^\s*([-+]?(?:\d+\.?\d*|\.\d+)(?:[eE][-+]?\d+)?)\s*([a-zA-Z]*)\s*$")


def parse_time(text, default_unit="us"):
    """'5' -> 5 us, '2.5us', '120 ns', '3ms', '1 s', '2 min', '1e-3 s'.  Returns seconds.
    Values that are not finite or longer than MAX_TIME_S (either sign) raise ValueError."""
    s = str(text).replace("\u00b5", "u").replace("\u03bc", "u")
    m = _NUM.match(s)
    if not m:
        raise ValueError(f"'{text}' is not a time (e.g. 5, 2.5us, 120 ns, 3 ms, 1 s, 2 min)")
    unit = (m.group(2) or default_unit).lower()
    if unit == "m":
        raise ValueError(f"'{text}': write ms for milliseconds or min for minutes")
    if unit not in _UNIT:
        raise ValueError(f"unknown unit '{m.group(2)}' in '{text}' (use ns, us, ms, s or min)")
    v = float(m.group(1)) * _UNIT[unit]
    if not math.isfinite(v) or abs(v) > MAX_TIME_S:
        raise ValueError(f"'{text}' is too long (at most {MAX_TIME_S / 3600:g} h)")
    return v


def parse_count(text, what="count", minimum=1, maximum=None):
    """A whole number >= minimum (and <= maximum when given): '3', '3.0' or '1e3'.  Non-numbers, fractions,
    'inf' and 'nan' raise ValueError with a message naming `what`."""
    msg = f"{what} must be a whole number >= {minimum}"
    try:
        f = float(str(text).strip())
    except ValueError:
        raise ValueError(msg)
    if not math.isfinite(f) or f != int(f) or f < minimum:
        raise ValueError(msg)
    n = int(f)
    if maximum is not None and n > maximum:
        raise ValueError(f"{what} must be at most {maximum}")
    return n


def fmt_time(t, digits=6):
    a = abs(t)
    if a == 0:
        return "0 s"
    for unit, f in (("s", 1.0), ("ms", 1e-3), ("µs", 1e-6), ("ns", 1e-9)):
        if a >= f * 0.9999999 or unit == "ns":
            return f"{t / f:.{digits}g} {unit}"


def pattern_names(p):
    return " + ".join(o.name for o in OUTPUTS if p >> o.gpio & 1)


def parse_atten(text):
    """Attenuator combination text -> pattern bits: the steps to insert, '1+4', '5', '0' or 'none' (no step),
    or the GUI's display form '5 dB (1+4)'.  Bare totals are not accepted ('9' is not '4+5'): list the steps."""
    t = str(text).strip().lower()
    if "(" in t and ")" in t:                           # display form "5 dB (1+4)"
        t = t[t.index("(") + 1:t.rindex(")")]
    if t in ("", "0", "none", "thru", "0 db"):
        return 0
    bits, seen = 0, set()
    for tok in t.replace(",", "+").replace(" ", "+").split("+"):
        if not tok:
            continue
        key = "ATT" + tok
        if key not in ATT_DB or key in seen:
            raise ValueError(f"'{text}' is not an attenuator combination (steps 1, 2, 4, 5, 10, 20, e.g. 1+4)")
        seen.add(key)
        bits |= BIT[key]
    return bits


def atten_db(bits):
    return sum(ATT_DB[k] for k in ATT_KEYS if bits & BIT[k])


def atten_combo(bits):
    """Pattern bits -> '1+4' style text ('0' for no step)."""
    parts = [str(ATT_DB[k]) for k in ATT_KEYS if bits & BIT[k]]
    return "+".join(parts) if parts else "0"


def atten_label(bits):
    """Pattern bits -> the GUI's display text, e.g. '5 dB (1+4)' or '0 dB (none)'."""
    return f"{atten_db(bits)} dB ({atten_combo(bits) if bits else 'none'})"


# ---- demodulator audio filter (UAF42 sections, corner selected by ADG1408 muxes, one 3-bit address per channel)
AUDIO_POSITIONS = (   # key, address (mux input S1..S5), corner label, RF resistor (D4 board VER 1.0, bank since rev D.1, 5k49 HP shunt)
    ("1k", 0, "1 kHz", "39.2 kΩ"),
    ("3k", 1, "3 kHz", "13.0 kΩ"),
    ("10k", 2, "10 kHz", "3.92 kΩ"),
    ("30k", 3, "30 kHz", "1.30 kΩ"),
    ("100k", 4, "100 kHz (~75 kHz achieved)", "499 Ω"),
)
AUDIO_KEYS = tuple(p[0] for p in AUDIO_POSITIONS)
AUDIO_LABELS = {p[0]: f"{p[3]}  ->  {p[2]}" for p in AUDIO_POSITIONS}


def default_audio():
    return {"i": "10k", "q": "10k", "link": True}


def audio_byte(i_key, q_key, enable=True):
    """The byte the Pico shifts into the 74HCT595: Q0..Q2 = channel I A0..A2, Q3 = I EN,
    Q4..Q6 = channel Q A0..A2, Q7 = Q EN."""
    pos = {p[0]: p[1] for p in AUDIO_POSITIONS}
    if i_key not in pos or q_key not in pos:
        raise ValueError(f"audio filter position must be one of {', '.join(AUDIO_KEYS)}")
    en = 8 if enable else 0
    return (pos[i_key] | en) | ((pos[q_key] | en) << 4)


def audio_decode(byte):
    """Byte -> (I key, Q key, I enabled, Q enabled); unused addresses decode to None."""
    keys = {p[1]: p[0] for p in AUDIO_POSITIONS}
    return keys.get(byte & 7), keys.get(byte >> 4 & 7), bool(byte & 8), bool(byte & 0x80)


# ---- receiver attenuators (a second ZFAT-124 + ZFAT-51020 pair behind the audio filter's 74HCT595, firmware 3.5)
RX_ATT_SHIFT = min(o.gpio for o in OUTPUTS if o.key in ATT_KEYS)    # 10: Att 1 dB is bit 0 of the RXATT byte


def rx_att_byte(text):
    """Attenuator combination text ('1+4', '0', '5 dB (1+4)'; parse_atten's forms) -> the RXATT byte, 0..0x3f:
    bit 0 = 1 dB, 1 = 2 dB, 2 = 4 dB, 3 = 5 dB, 4 = 10 dB, 5 = 20 dB, the transmitter steps' order."""
    return parse_atten(text) >> RX_ATT_SHIFT


def rx_att_bits(byte):
    """RXATT byte -> the transmitter-attenuator pattern bits, so atten_combo / atten_label / atten_db name it."""
    byte = int(byte)
    if not 0 <= byte <= 0x3F:
        raise ValueError(f"receiver attenuator byte {byte:#x} is out of range (00..3f)")
    return byte << RX_ATT_SHIFT


def rx_att_text(byte):
    """RXATT byte -> setup text: '1+4' style, '0' for no step (rx_att_byte's inverse)."""
    return atten_combo(rx_att_bits(byte))


def rx_att_label(byte):
    """RXATT byte -> the GUI's display text, e.g. '5 dB (1+4)' or '0 dB (none)'."""
    return atten_label(rx_att_bits(byte))


def atten_combinations():
    """All 64 attenuator settings as (bits, label), sorted by total dB, then by the steps used."""
    combos = []
    for n in range(64):
        bits = sum(BIT[k] for i, k in enumerate(ATT_KEYS) if n >> i & 1)
        combos.append((atten_db(bits), [ATT_DB[k] for k in ATT_KEYS if bits & BIT[k]], bits))
    combos.sort()
    return [(bits, atten_label(bits)) for _, _, bits in combos]


# ------------------------------------------------------------------------------------------------ model
@dataclass
class ManualChannel:
    enabled: bool = False
    delay: str = "0"
    width: str = "1us"
    count: str = "1"
    interval: str = "10us"


@dataclass
class Step:
    label: str = ""
    after: str = "prev"         # which pulse this one is timed from: "START", "prev" or a step number
    edge: str = "end"           # from the "end" or the "start" of that pulse
    delay: str = "0us"          # time from that edge to the start of this pulse
    duration: str = "10us"
    phase: str = "0"            # "-", "0", "90", "180", "270" (or x, y, -x, -y); several = cycled over scans
    atten: str = "0"            # attenuator setting for this RF pulse, e.g. "1+4"; "0" = no step (rev1: FIX path); "" = keep;
                                # not used by a step without a phase (only RF pulses switch the attenuators)
    tx_lead: str = field(default_factory=lambda: BOARD.tx_lead)      # TX (VER 2.0: MIX) opens this long before a phase
    tx_lag: str = field(default_factory=lambda: BOARD.tx_lag)        # pulse and closes this long after it (new step: rev1
                                # 0 and 0, VER 2.0 12us and 7us, what the combined TX board needs)
    path_lead: str = "0us"      # FIX / VAR opens this long before a phase pulse ...
    path_lag: str = "0us"       # ... and closes this long after it (next to an RF pulse on the other path, the
                                # gap must cover the earlier pulse's lag and the later one's lead); VER 2.0: not used
    on: list = field(default_factory=list)       # any of SEQ_LINE_KEYS (the tx gate and FIX / VAR are derived, not read from here)
    loop_from: str = ""         # loop back to this step number ("" = this step)
    loop_times: str = ""        # how many times the block runs in total ("" or 1 = no loop)
    loop_gap: str = ""          # Gap: the delay of repeats 2..N of that loop, in place of Delay ("" = use Delay)


def first_step():
    """The step a new, empty sequence starts with: an RF pulse whose delay leaves room for the tx gate's lead."""
    return Step(label="step 1", after="START", delay=BOARD.tx_lead)


def default_siggen():
    return {"frequency_mhz": "17.5", "level_dbm": "0", "rf_on": False}


def default_temp():
    """A tab's LTC-20 temperature: set point in K ("" = none), the tolerance in K the reading must stay within ("" = the
    Temperature panel's default) and the hold time Run waits within it."""
    return {"setpoint_k": "", "tolerance_k": "", "hold": ""}


def parse_temperature(text, what="temperature"):
    """A temperature in K ('77.5', '77.5 K'), None when empty; ValueError for anything else or 0 K and below."""
    t = re.sub(r"\s*[Kk]$", "", str(text).strip())
    if not t:
        return None
    try:
        k = float(t)
    except ValueError:
        raise ValueError(f"{what} '{text}' is not a number of K") from None
    if not math.isfinite(k) or k <= 0:
        raise ValueError(f"{what} '{text}' must be above 0 K")
    return k


def parse_tolerance(text, what="tolerance"):
    """A tolerance in K ('0.1', '0.1 K'), None when empty; ValueError for anything else or 0 K and below."""
    t = re.sub(r"\s*[Kk]$", "", str(text).strip())
    if not t:
        return None
    try:
        k = float(t)
    except ValueError:
        raise ValueError(f"{what} '{text}' is not a number of K") from None
    if not math.isfinite(k) or k <= 0:
        raise ValueError(f"{what} '{text}' must be above 0 K")
    return k


def parse_hold(text, what="equilibrate"):
    """A hold time in seconds: a bare number is minutes, '' is 0; ValueError for a bad or negative time."""
    if not str(text).strip():
        return 0.0
    s = parse_time(text, default_unit="min")
    if s < 0:
        raise ValueError(f"{what} '{text}' is negative")
    return s


def _is_manual(mode):
    """The one test for which tab a mode names: 'manual' is the Manual tab, anything else the Pulse-sequence tab
    (Setup.from_json accepts only MODES, and compile_setup refuses anything else)."""
    return str(mode).strip().lower() == "manual"


def _as_bool(v, what):
    """JSON value -> bool: true/false, 0/1 or their text forms; anything else raises ValueError."""
    if isinstance(v, bool):
        return v
    if isinstance(v, (int, float)) and v in (0, 1):
        return bool(v)
    if isinstance(v, str) and v.strip().lower() in ("true", "false", "1", "0", "yes", "no", "on", "off"):
        return v.strip().lower() in ("true", "1", "yes", "on")
    raise ValueError(f"{what} must be true or false, not {v!r}")


def _as_str(v, what):
    """JSON value -> str: text as is, numbers written out ('5' for 5); lists, dicts and null raise ValueError."""
    if isinstance(v, str):
        return v
    if isinstance(v, (int, float)) and not isinstance(v, bool):
        return str(v)
    raise ValueError(f"{what} must be text, not {v!r}")


def _as_keys(v, what):
    """JSON value -> list of output keys: a list, or one text such as 'RX' or 'RX, AUX'."""
    if isinstance(v, str):
        return [k for k in re.split(r"[\s,+]+", v.strip()) if k]
    if isinstance(v, list):
        return [_as_str(k, what) for k in v]
    raise ValueError(f"{what} must be a list of outputs, not {v!r}")


def _as_list(v, what):
    """JSON value -> list (null -> empty); anything else raises ValueError."""
    if v is None:
        return []
    if not isinstance(v, list):
        raise ValueError(f"{what} must be a list, not {v!r}")
    return v


def _from_dict(cls, d, what):
    """Build a ManualChannel / Step / ExperimentItem from a JSON object: unknown keys are ignored and every
    value is coerced to the field's type (str, bool or list), so a hand-edited file fails here, not later."""
    if not isinstance(d, dict):
        raise ValueError(f"{what} must be an object, not {d!r}")
    kw = {}
    for f in fields(cls):
        if f.name in d:
            conv = {"bool": _as_bool, "list": _as_keys}.get(f.type, _as_str)
            kw[f.name] = conv(d[f.name], f"{what}: {f.name}")
    try:
        return cls(**kw)
    except TypeError:
        missing = [f.name for f in fields(cls) if f.name not in kw and f.default is MISSING and f.default_factory is MISSING]
        raise ValueError(f"{what} has no {', '.join(missing)}")


def _merge_dict(default, src, what):
    """A settings object (siggen, audio): the defaults updated with the known keys of src, each value
    coerced to the default's type."""
    if src is None:
        src = {}
    if not isinstance(src, dict):
        raise ValueError(f"{what} must be an object, not {src!r}")
    base = dict(default)
    for k, v in src.items():
        if k in base:
            base[k] = _as_bool(v, f"{what}: {k}") if isinstance(base[k], bool) else _as_str(v, f"{what}: {k}")
    return base


def _scope_settings(src, notes=None):
    """Setup.scope from a file: the Scope / Data tab's acquisition settings saved with the program (keys of
    dsox.DEFAULT_SETTINGS).  Plain values (text, numbers, true / false) are kept as they are; the GUI checks each one
    as its Scope tab checks a typed value (ScopeTab.put_settings).  Nothing here stops a load: a scope entry that is
    not an object, or a value that is a list, an object or null, is left out with a note."""
    if src is None:
        return {}
    if not isinstance(src, dict):
        if notes is not None:
            notes.append("the scope settings in this file are not an object and are ignored (the Scope / Data tab keeps its own)")
        return {}
    out, bad = {}, []
    for k, v in src.items():
        if isinstance(v, (str, bool, int, float)):
            out[str(k)] = v
        else:
            bad.append(str(k))
    if bad and notes is not None:
        notes.append(f"scope setting{'s' if len(bad) > 1 else ''} {', '.join(bad)} ignored: not a number, text or true / false")
    return out


def _who(steps):
    """[2] -> 'Step 2', [1, 3] -> 'Steps 1, 3' (1-based step numbers, for messages)."""
    return f"Step {steps[0]}" if len(steps) == 1 else "Steps " + ", ".join(map(str, steps))


def step_on_notes(steps):
    """Notes for the outputs a step table lists in Step.on that the compiler ignores: the tx gate (TX, VER 2.0 MIX)
    and FIX and VAR (set per step by earlier versions; the tx gate now opens with every phase pulse and FIX / VAR
    follow the attenuation) and names that are not outputs of the Pulse-sequence tab.  [] when every entry is one of
    SEQ_LINE_KEYS.  Setup.from_json gives these to its `notes` list, so the GUI can show them when a file is opened."""
    derived, unknown = {}, {}
    for i, st in enumerate(steps, 1):
        for k in st.on:
            if k not in SEQ_LINE_KEYS:
                (derived if k in LINE_KEYS else unknown).setdefault(k, []).append(i)
    out = []
    if derived:
        where = sorted({i for lst in derived.values() for i in lst})
        keys = [k for k in LINE_KEYS if k in derived]
        many = len(keys) > 1
        tx = NAME[BOARD.tx_gate]
        why = (f"{tx} opens with every phase pulse and {' / '.join(BOARD.paths)} follow the attenuation (each step's "
               f"{tx} and {'/'.join(BOARD.paths)} lead and lag set their timing)" if BOARD.paths else
               f"{tx} opens with every phase pulse (each step's {tx} lead and lag set its timing)")
        out.append(f"{_who(where)}: the output{'s' if many else ''} {', '.join(keys)} {'are' if many else 'is'} ignored: {why}")
    for k, where in unknown.items():
        out.append(f"{_who(sorted(set(where)))}: '{k}' is not an output of the pulse sequence "
                   f"(use {', '.join(SEQ_LINE_KEYS)}) and is ignored")
    return out


def _file_board(d):
    """The Board a setup file was saved for: its "board", or BOARD_DEFAULT for a file without one (every file from
    before VER 2.0).  ValueError for a board this version does not know."""
    key = d.get("board", BOARD_DEFAULT)
    b = BOARDS.get(str(key).strip().lower()) if isinstance(key, str) else None
    if b is None:
        raise ValueError(f"this file is for a timing board this version does not know ({key!r}; it knows "
                         f"{' and '.join(BOARDS)})")
    return b


def _manual_by_job(man, src, notes=None):
    """A file's Manual outputs, saved for board `src` (in its GP order), moved onto this board's lanes by job: the
    same name, else LEGACY_KEYS (RX -> RX1, AUX -> RX2, TX -> MIX and back).  An output with no lane of that job here
    (FIX / VAR on VER 2.0, TX1 / TX2 on rev1) is left out: it is noted when it was switched on.  The lanes no output
    lands on stay off.  `notes` gets one line saying the file was for the other board."""
    here = {o.key: i for i, o in enumerate(PULSE_OUTPUTS)}
    out, moved, lost = [ManualChannel() for _ in PULSE_OUTPUTS], [], []
    for o, ch in zip(src.outputs, man):
        k = o.key if o.key in here else LEGACY_KEYS.get(o.key)
        if k in here:
            out[here[k]] = ch
            if k != o.key:
                moved.append(f"{o.name} → {NAME[k]}")
        elif ch.enabled:
            lost.append(o.name)
    if notes is not None:
        notes.append(f"this file was saved for the {src.name} board: its outputs are moved to this {BOARD.name} board's "
                     f"lanes by job ({', '.join(moved)})" + (
                         f"; Manual output{'s' if len(lost) > 1 else ''} {', '.join(lost)} {'have' if len(lost) > 1 else 'has'} "
                         f"no lane here and {'are' if len(lost) > 1 else 'is'} left off" if lost else ""))
    return out


# The settings each program tab has for itself: Setup.<shared> belongs to the Pulse-sequence tab and
# Setup.<own> to the Manual tab.  Setup.tab(name, mode) picks the right one; files from before the tabs had
# their own settings give the shared value to both.
_TAB_FIELDS = {"period": "period_manual", "scans": "scans_manual", "trigger": "trigger_manual",
               "att_idle": "att_idle_manual", "siggen": "siggen_manual", "audio": "audio_manual",
               "rx_att": "rx_att_manual", "temp": "temp_manual"}


@dataclass
class Setup:
    mode: str = "manual"        # which tab runs: manual | sequence
    period: str = "3 s"         # Pulse-sequence tab: scan repetition period (internal) / trigger hold-off (external)
    period_manual: str = "3 s"  # Manual tab: its own period
    scans: str = "4096"         # Pulse-sequence tab: scans to run, 0 = until Stop
    scans_manual: str = "1"     # Manual tab: its own
    trigger: str = "internal"   # Pulse-sequence tab: internal | external
    trigger_manual: str = "internal"
    manual: list = field(default_factory=lambda: [ManualChannel() for _ in PULSE_OUTPUTS])
    att_manual: str = "0"       # attenuator setting during a Manual-tab scan
    att_lead: str = "0"         # sequence tab: the attenuators switch this long before an RF pulse that changes them (ZFAT: 15 us max; the compiler warns when it is shorter)
    att_idle: str = "0"         # Pulse-sequence tab: attenuator setting between scans and when stopped
    att_idle_manual: str = "0"       # Manual tab: its own
    steps: list = field(default_factory=lambda: [first_step()])
    siggen: dict = field(default_factory=default_siggen)          # Pulse-sequence tab: HP 8656B frequency / level
    siggen_manual: dict = field(default_factory=default_siggen)   # Manual tab: its own
    audio: dict = field(default_factory=default_audio)            # Pulse-sequence tab: demodulator filter I/Q corners
    audio_manual: dict = field(default_factory=default_audio)     # Manual tab: its own
    rx_att: str = "0"           # Pulse-sequence tab: receiver attenuators for the whole run (rx_att_byte; files from before 2026-10-13 load 0)
    rx_att_manual: str = "0"    # Manual tab: its own
    temp: dict = field(default_factory=default_temp)          # Pulse-sequence tab: LTC-20 set point and hold, Run waits for it
    temp_manual: dict = field(default_factory=default_temp)   # Manual tab: its own
    scope: dict = field(default_factory=dict)     # Scope / Data tab: this program's acquisition settings (dsox keys); one
                                                  # for both program tabs; {} = none, Open leaves the tab as it is

    # the settings that belong to a tab ("manual" | "sequence"); mode=None means the active tab
    def tab(self, name, mode=None):
        """The active (or the given) tab's own value of a per-tab setting: name is a key of _TAB_FIELDS."""
        return getattr(self, _TAB_FIELDS[name] if _is_manual(mode or self.mode) else name)

    def tab_period(self, mode=None):
        return self.tab("period", mode)

    def tab_scans(self, mode=None):
        return self.tab("scans", mode)

    def tab_trigger(self, mode=None):
        return self.tab("trigger", mode)

    def tab_att_idle(self, mode=None):
        return self.tab("att_idle", mode)

    def tab_siggen(self, mode=None):
        return self.tab("siggen", mode)

    def tab_audio(self, mode=None):
        return self.tab("audio", mode)

    def tab_rx_att(self, mode=None):
        return self.tab("rx_att", mode)

    def tab_temp(self, mode=None):
        return self.tab("temp", mode)

    def temp_target(self, mode=None):
        """The tab's temperature as (K, hold s, tolerance K or None for the default), or None when it sets none;
        ValueError for a bad value."""
        t = self.tab_temp(mode)
        k = parse_temperature(t.get("setpoint_k", ""))
        if k is None:
            return None
        return k, parse_hold(t.get("hold", ""), "hold"), parse_tolerance(t.get("tolerance_k", ""))

    def to_json(self):
        """The setup file text, for the board in use (use_board): a file for VER 2.0 says so in "board" (first); one for
        BOARD_DEFAULT has no "board", as before VER 2.0."""
        d = asdict(self)
        if not d["scope"]:
            del d["scope"]                  # no scope settings: written as before they were saved with a program
        if d["rx_att"] == d["rx_att_manual"] == "0":
            del d["rx_att"], d["rx_att_manual"]     # both 0 dB: written as before the receiver attenuators (bench files
                                                    # byte-identical); never one alone, a lone rx_att would fill the other
        if d["temp"] == d["temp_manual"] == default_temp():
            del d["temp"], d["temp_manual"]         # no temperature in either tab: written as before them
        if BOARD.key != BOARD_DEFAULT:
            d = {"board": BOARD.key, **d}           # the Manual outputs are in this board's GP order
        return json.dumps(d, indent=2, ensure_ascii=False)

    @staticmethod
    def from_json(text, notes=None):
        """Load a setup file.  Unknown keys are ignored (the "interlock" object of files from before 2026-10-01
        among them), missing ones take their defaults, values are coerced to their field types, and a file that cannot
        be understood (for example an unknown mode) raises ValueError.
        A file saved for the other timing board ("board"; none = rev1) is moved onto the board in use by job: the
        Manual outputs (_manual_by_job) and the steps' outputs (LEGACY_KEYS: RX -> RX1, AUX -> RX2 and back).
        notes: an optional list that receives load-time notes for the user (step_on_notes: TX / FIX / VAR ticked
        in a step by an earlier version are ignored; scope settings that are left out; a file for the other board);
        the loaded values are not changed by them.  "scope" is optional (files from before 2026-10-07 have none) and
        never stops a load (_scope_settings)."""
        d = json.loads(text)
        if not isinstance(d, dict):
            raise ValueError("a setup file must hold one JSON object")
        src = _file_board(d)
        man = [_from_dict(ManualChannel, c, f"Manual output {i + 1}") for i, c in enumerate(_as_list(d.get("manual"), "manual"))]
        man = (man + [ManualChannel() for _ in PULSE_OUTPUTS])[:len(PULSE_OUTPUTS)]
        if src is not BOARD:
            man = _manual_by_job(man, src, notes)
        raw_steps = _as_list(d.get("steps"), "steps")
        steps = [_from_dict(Step, s, f"Step {i + 1}") for i, s in enumerate(raw_steps)]
        for st in steps:
            st.on = [LEGACY_KEYS.get(k, k) for k in st.on]
        for k in ("tx_lead", "tx_lag", "path_lead", "path_lag"):        # files from before the trims were per pulse
            if k in d:
                for st, raw in zip(steps, raw_steps):
                    if k not in raw:
                        setattr(st, k, _as_str(d[k], k))
        if not steps:
            steps = [first_step()]
        kinds = {f.name: f.type for f in fields(Setup)}
        top = {k: _as_str(d[k], k) for k, t in kinds.items() if t == "str" and k in d}
        if "mode" in top:
            top["mode"] = top["mode"].strip().lower()
            if top["mode"] not in MODES:
                raise ValueError(f"unknown mode '{d['mode']}' (use {' or '.join(MODES)})")
        dicts = {}
        for f in fields(Setup):
            if f.type != "dict" or f.name == "scope":
                continue
            shared = next((s for s, own in _TAB_FIELDS.items() if own == f.name), None)
            src = d.get(f.name)
            if src is None and shared is not None:
                src = d.get(shared)                         # files from before the tabs had their own settings
            dicts[f.name] = _merge_dict(f.default_factory(), src, f.name)
        dicts["scope"] = _scope_settings(d.get("scope"), notes)
        for shared, own in _TAB_FIELDS.items():
            if kinds[own] == "str" and own not in top and shared in top:
                top[own] = top[shared]                      # files from before the tabs had separate settings
        if notes is not None:
            notes.extend(step_on_notes(steps))
        return Setup(manual=man, steps=steps, **dicts, **top)


@dataclass
class ExperimentItem:
    path: str                   # a saved setup file (.json), its own mode, period, scans, RF and filter settings apply;
                                # or an experiment list (.exp.json), whose files then run in its place (one level deep);
                                # in the list file a relative path is found beside the list first (resolve_row_path)
    repeat: str = "1"           # how many times to run it in a row
    enabled: bool = True
    temperature: str = ""       # LTC-20 set point in K, reached before this row runs ("" = the temperature as it is)
    equilibrate: str = ""       # how long the reading must stay within the tolerance before the row runs (bare = min)
    tolerance: str = ""         # that tolerance in K ("" = the list's t_band)

    def times(self):
        """Repeat as a whole number >= 1; ValueError otherwise (for example '2.5', 'inf' or '3x')."""
        return parse_count(self.repeat, "Repeat")

    def setpoint_k(self):
        """The temperature as a number of K, None when empty; ValueError for anything else."""
        return parse_temperature(self.temperature)

    def hold_s(self):
        """Equilibrate in seconds (a bare number is minutes, '' is 0); ValueError for a bad or negative time."""
        return parse_hold(self.equilibrate)

    def tolerance_k(self):
        """The row's own tolerance in K, None when empty (the list's t_band applies); ValueError for a bad one."""
        return parse_tolerance(self.tolerance)


def resolve_row_path(path, folder):
    """Where a row of an experiment list in folder finds its file: a relative path beside the list (as PICO Pulse
    Designer's Save list and Collect into folder write them, bare names), unless no file is there and one is relative to
    the working folder (the bench lists' bench/setups/..., from the code folder); an absolute path as it is."""
    if os.path.isabs(path):
        return path
    beside = os.path.normpath(os.path.join(folder, path))
    return beside if os.path.exists(beside) or not os.path.exists(path) else path


def relative_row_path(path, folder):
    """A row's path as a list saved in folder writes it: relative to folder, with /, for a file in that folder or below
    it (the list and its programs can then be moved or sent together); as it is otherwise (absolute, or relative to the
    working folder as a bench list's)."""
    try:
        rel = os.path.relpath(os.path.abspath(path), folder)
    except ValueError:                                  # another drive (Windows)
        return path
    if rel == os.pardir or rel.startswith(os.pardir + os.sep):
        return path
    return rel.replace(os.sep, "/")


@dataclass
class Experiment:
    """A list of setup files to run one after the other (the Experiment tab)."""
    items: list = field(default_factory=list)
    settle: str = "1 s"         # pause between programs, after the previous one has finished
    t_band: str = "0.1"         # temperature rows without their own tolerance: the reading counts as there within +- this

    def to_json(self, folder=None):
        """The list file; temperature, equilibrate, tolerance and t_band only when a row has one (a list without them
        is written as before them).  folder: where it is saved; a file in it or below is then written relative to it
        (relative_row_path)."""
        d = asdict(self)
        temp = any(it.temperature.strip() or it.equilibrate.strip() or it.tolerance.strip() for it in self.items)
        for it in d["items"]:
            if folder:
                it["path"] = relative_row_path(it["path"], folder)
            for k in ("temperature", "equilibrate", "tolerance"):
                if not it[k].strip():
                    del it[k]
        if not temp:
            del d["t_band"]
        return json.dumps(d, indent=2, ensure_ascii=False)

    @staticmethod
    def from_json(text, folder=None):
        """folder: where the list file is; a relative row path is then found from there first (resolve_row_path)."""
        d = json.loads(text)
        if not isinstance(d, dict):
            raise ValueError("an experiment list must hold one JSON object")
        items = [_from_dict(ExperimentItem, it, f"Item {i + 1}") for i, it in enumerate(_as_list(d.get("items"), "items"))]
        if folder:
            for it in items:
                it.path = resolve_row_path(it.path, folder)
        return Experiment(items=items, settle=_as_str(d.get("settle", "1 s"), "settle"),
                          t_band=_as_str(d.get("t_band", "0.1"), "t_band"))

    def band_k(self):
        """t_band as K > 0; ValueError otherwise."""
        k = parse_tolerance(self.t_band, "temperature tolerance")
        if k is None:
            raise ValueError("the default temperature tolerance is empty")
        return k


def is_experiment_list(path):
    """True when path holds an experiment list (a JSON object with "items"; a setup file has none), False otherwise,
    also for a file that cannot be read or is not JSON (read as a setup file, its own error then says why)."""
    try:
        with open(path, encoding="utf-8") as f:
            d = json.load(f)
    except (OSError, ValueError):
        return False
    return isinstance(d, dict) and "items" in d


def read_experiment_list(path):
    """The Experiment in path when the file is an experiment list (a JSON object with "items"), its relative row paths
    found from the list's folder (resolve_row_path); None when it is something else (a setup file).  OSError /
    ValueError when it cannot be read or understood."""
    with open(path, encoding="utf-8") as f:
        text = f.read()
    d = json.loads(text)
    if not isinstance(d, dict) or "items" not in d:
        return None
    return Experiment.from_json(text, os.path.dirname(os.path.abspath(path)))


def expand_list(path):
    """An experiment list used as one row of another: its enabled rows as [(setup path, repeat text)], a relative path
    found from the list's own folder (resolve_row_path).  ValueError for a list that is empty, holds another list (one
    level only), or whose rows set a temperature (temperatures belong to the outer list)."""
    exp = read_experiment_list(path)
    if exp is None:
        raise ValueError(f"{os.path.basename(path)} is not an experiment list")
    out = []
    for i, it in enumerate(exp.items):
        if not it.enabled:
            continue
        p = it.path
        if it.temperature.strip():
            raise ValueError(f"row {i + 1} of {os.path.basename(path)} sets a temperature: inside a list that runs as one "
                             f"row, give the temperature to the outer row")
        if is_experiment_list(p):
            raise ValueError(f"row {i + 1} of {os.path.basename(path)} is itself a list: one level of lists only")
        out.append((p, it.repeat))
    if not out:
        raise ValueError(f"{os.path.basename(path)} has no enabled rows")
    return out


def check_experiment_item(setup, fsys=FSYS_DEFAULT, max_words=MAX_WORDS_DEFAULT, repeat=None):
    """Compile a setup as the Experiment tab will run it; returns (Compiled, error text or None).
    repeat: the item's Repeat text, checked too when given."""
    comp = compile_setup(setup, fsys, max_words)
    if not comp.ok:
        return comp, comp.errors[0]
    if comp.passes == 0:
        return comp, "Scans is 0 (run until Stop): an experiment needs a finite number of scans"
    if repeat is not None:
        try:
            parse_count(repeat, "Repeat")
        except ValueError as ex:
            return comp, str(ex)
    return comp, None


# ------------------------------------------------------------------------------------------------ compiler
@dataclass
class Compiled:
    ok: bool
    errors: list
    warnings: list
    notes: list
    fsys: int
    mode: str
    words: list
    scan_cycles: int            # length of one scan
    cycle_len: int              # scans per pass (phase cycle length)
    scan_states: list           # per scan: [(pattern, cycles)], idle tail included
    scan_pulses: list           # per scan: {key: [(start, end)]} relative to the scan start
    active_cycles: int          # longest programmed part of a scan, before the idle tail
    scans: int                  # scans requested (0 = until Stop)
    passes: int                 # buffer passes to run (0 = until Stop)
    external: bool
    idle: int = 0               # pattern held between scans and when stopped (the idle attenuator setting)
    placed: list = field(default_factory=list)   # sequence mode: [(step index, start, end)] in play order
    att_changes: list = field(default_factory=list)   # sequence mode: [(time, bits)] attenuator changes

    @property
    def pass_cycles(self):
        return self.scan_cycles * self.cycle_len

    @property
    def states(self):
        return [s for st in self.scan_states for s in st]

    def summary(self):
        if not self.ok:
            return f"{len(self.errors)} error(s)"
        s = f"{len(self.words) // 2} states, scan {fmt_time(self.scan_cycles / self.fsys)}"
        if self.cycle_len > 1:
            s += f", {self.cycle_len}-scan phase cycle"
        if self.external:
            s += ", external trigger"
        return s + f", resolution {fmt_time(1 / self.fsys, 4)}"


class _Labelled(ValueError):
    """A ValueError whose text already names its field ('Step 2 delay must not be negative'): no prefix is added."""


def _err(ex, owner):
    """Error text for a field of `owner` ('Step 3', 'TX', ...), without naming the owner twice."""
    return str(ex) if isinstance(ex, _Labelled) else f"{owner}: {ex}"


class _Ctx:
    def __init__(self, fsys):
        self.fsys, self.E, self.W, self.N = fsys, [], [], []
        self.partial = False            # not every scan was built: the program was already too large

    def cycles(self, label, text):
        try:
            t = parse_time(text)
        except ValueError as ex:
            raise _Labelled(f"{label}: {ex}")
        if t < 0:
            raise _Labelled(f"{label} must not be negative")
        c = round(t * self.fsys)
        if abs(c - t * self.fsys) > 1e-6 * max(1.0, t * self.fsys):
            self.N.append(f"{label}: {fmt_time(t)} -> {c} clocks = {fmt_time(c / self.fsys, 8)}")
        return c

    def ft(self, c, digits=6):
        return fmt_time(c / self.fsys, digits)


def _count(text, what="pulse count"):
    return parse_count(text, what)


def _pulses(states):
    res, on, t, prev = {k: [] for k in KEYS}, {}, 0, 0
    for pat, dur in states:
        ch = pat ^ prev
        if ch:
            for o in OUTPUTS:
                if ch >> o.gpio & 1:
                    if pat >> o.gpio & 1:
                        on[o.key] = t
                    else:
                        res[o.key].append((on.pop(o.key), t))
            prev = pat
        t += dur
    for k, s in on.items():
        res[k].append((s, t))
    return res


def _add(lst, a, b):
    """Append the interval (a, b) to one output's list, merged with the last one when they touch or overlap (the
    union is what _sweep plays), so a long run of back-to-back pulses costs one interval, not thousands."""
    if lst and a <= lst[-1][1] and b >= lst[-1][0]:
        s, e = lst[-1]
        lst[-1] = (min(s, a), max(e, b))
    else:
        lst.append((a, b))


def _sweep(pulses):
    """{key: [(start, end)]} -> [(pattern, duration)] states.  Overlapping pulses of one output
    are ORed (reference counted), so an output stays on until its last overlapping pulse ends.
    A new state starts only where the pattern changes (an edge inside an output that stays on is none)."""
    ev = sorted((t, BIT[key], on) for key, lst in pulses.items() for s, e in lst for t, on in ((s, 1), (e, -1)))
    states, cnt, mask, t_prev, i = [], {}, 0, 0, 0
    while i < len(ev):
        t = ev[i][0]
        new = mask
        while i < len(ev) and ev[i][0] == t:
            _, b, d = ev[i]
            c = cnt[b] = cnt.get(b, 0) + d
            new = new | b if c > 0 else new & ~b
            i += 1
        if new != mask:
            if t > t_prev:
                states.append((mask, t - t_prev))
                t_prev = t
            mask = new
    return states


# ------------------------------------------------------------------------------ gate-delay compensation (audit R-01)
# Each driver channel (74LS07 -> J175 -> TC4428A) reaches its RF switch tdA after the pin rises (assert, the slow edge,
# about 100-145 ns) and tdR after it falls (release, about 70-110 ns), so a gate comes out 37-53 ns short and channels
# differ by 6-39 ns.  With a measured table (Engineer > System > Gate delays, use_gate_cal) the compiler plays each
# driver-lane gate tdA early and ends it so that its width at the switch is the programmed one: start = s - round(tdA),
# end = start + round(width + tdA - tdR), both edges rounded together, so the width is within half a clock (not the
# up to 6.6 ns two separately rounded edges give).  All delays are measured from the TRIG OUT edge (its own ~6 ns
# included), so gates line up with the scope's trigger.  A table of zeros, or one switched off, compiles exactly as
# without it.
CAL_MIN_GATE = 20                   # clocks: the shortest gate played on a compensated lane (133 ns at 150 MHz); a
                                    # shorter pin pulse may not swing the J175's drain: no or a partial gate
VSW_TOLERANCE = 0.2                 # V: the delays move 4.5-4.8 ns per volt of -VSW, so +-0.2 V is about +-1 ns
CAL_MAX_NS = 1000.0                 # a delay entry above this is a typing error (the chain is about 100-150 ns)
GATE_CAL = None                     # the table in use as given (use_gate_cal), None = no compensation


def default_gate_cal():
    """The gate-delay table as config.json keeps it ("gate_cal"): on/off, -VSW at the measurement and as set now (V,
    negative), the date measured, and {lane: [tdA, tdR]} in ns.  Empty lanes = all zeros = no compensation."""
    return {"on": True, "vsw": -7.5, "vsw_now": -7.5, "date": "", "lanes": {}}


def gate_cal_clean(cal):
    """Check and normalise a gate-delay table (a dict as default_gate_cal; None = none): {"on", "vsw", "vsw_now",
    "date", "lanes": {key: (tdA, tdR)}} with floats, only the driver lanes of the board in use, zero rows dropped.
    ValueError with the reason for a bad one."""
    d = default_gate_cal()
    if cal is None:
        cal = {"on": False}
    if not isinstance(cal, dict):
        raise ValueError("the gate-delay table must be a JSON object")
    d.update({k: v for k, v in cal.items() if k in d})
    out = {"on": bool(d["on"]), "date": str(d["date"] or "")}
    for k in ("vsw", "vsw_now"):
        try:
            v = float(d[k])
        except (TypeError, ValueError):
            raise ValueError(f"-VSW ({k}) must be a number of volts, not {d[k]!r}")
        if not math.isfinite(v) or abs(v) > 30:
            raise ValueError(f"-VSW ({k}) {v} V is out of range")
        out[k] = v
    lanes = {}
    for key, pair in dict(d["lanes"] or {}).items():
        key = LEGACY_KEYS.get(key, key) if key not in KEYS else key
        if key not in BOARD.driver:
            continue                                # another board's lane (or TRIG / an attenuator line): not used
        try:
            a, r = (float(x) for x in pair)
        except (TypeError, ValueError):
            raise ValueError(f"{NAME.get(key, key)}: the delays must be two numbers (assert, release) in ns")
        for what, v in (("assert", a), ("release", r)):
            if not math.isfinite(v) or not 0 <= v <= CAL_MAX_NS:
                raise ValueError(f"{NAME[key]}: {what} delay {v:g} ns is outside 0..{CAL_MAX_NS:g} ns")
        if a or r:
            lanes[key] = (a, r)
    out["lanes"] = lanes
    return out


def use_gate_cal(cal):
    """Install the gate-delay table every compile uses (None = none) and return it cleaned (gate_cal_clean).  The GUI
    calls it at start and after the Engineer saves a table.  It is kept as given and cleaned for the board in use at
    each compile, so use_board() may come before or after.  ValueError for a bad table (the one in use is kept)."""
    global GATE_CAL
    clean = gate_cal_clean(cal)
    GATE_CAL = json.loads(json.dumps(cal)) if cal is not None else None
    return clean


def gate_cal_active():
    """The table in use, cleaned for the board in use, if it is on and has a non-zero row; else None."""
    try:
        c = gate_cal_clean(GATE_CAL) if GATE_CAL is not None else None
    except ValueError:
        return None                                  # use_gate_cal refuses a bad table, so only a changed board gets here
    return c if c and c["on"] and c["lanes"] else None


def _union(lst):
    """One output's intervals sorted and merged where they touch or overlap (what _sweep plays for it)."""
    out = []
    for a, b in sorted(lst):
        if out and a <= out[-1][1]:
            if b > out[-1][1]:
                out[-1] = (out[-1][0], b)
        else:
            out.append((a, b))
    return out


class _CalLog:
    """What the compensation reported over all scans of one compile, each kind once."""
    def __init__(self):
        self.short, self.early, self.snapped, self.used = {}, {}, [], set()


def _compensate(ctx, pulses, cal, log, anchors=(0,)):
    """{key: [(start, end)]} -> the same with every driver-lane gate in the table shifted (see above), then any edges
    the shift brought within MIN_STATE of each other (edges of different outputs, or one lane's end and next start)
    snapped onto the earliest of them: the PIO cannot hold a state shorter than MIN_STATE, so up to MIN_STATE - 1
    clocks of correction are lost there (warned).  Groups of edges the shift did not touch are left for _finish to
    judge, as without compensation.  anchors: times that stay edges (the scan start, the end of the programmed part);
    returns (pulses, the anchors after snapping)."""
    k_ns = ctx.fsys * 1e-9
    edges = []                                       # [time, original time, key, interval number, 0 start / 1 end]
    ivs = {}
    for key, lst in pulses.items():
        lst = _union(lst)
        td = cal["lanes"].get(key)
        for j, (s, e) in enumerate(lst):
            s2, e2 = s, e
            if td:
                log.used.add(key)
                s2 = s - round(td[0] * k_ns)
                e2 = s2 + round(e - s + (td[0] - td[1]) * k_ns)
                if e2 - s2 < CAL_MIN_GATE and key not in log.short:
                    log.short[key] = (s, e - s, e2 - s2, CAL_MIN_GATE - (td[0] - td[1]) * k_ns)
                if s2 < 0:
                    log.early.setdefault(key, (s, -s2))
                    s2 = 0
                    e2 = max(e2, MIN_STATE)              # ends before the scan starts: the shortest gate at 0 (warned)
            edges += [[s2, s, key, j, 0], [e2, e, key, j, 1]]
        ivs[key] = [[s, e] for s, e in lst]
    edges += [[t, t, None, i, 0] for i, t in enumerate(anchors)]
    edges.sort(key=lambda x: (x[0], x[1]))
    i = 0
    while i < len(edges):
        j = i + 1
        while j < len(edges) and edges[j][0] - edges[i][0] < MIN_STATE:
            j += 1
        group = edges[i:j]
        if len({x[0] for x in group}) > 1 and any(x[0] != x[1] for x in group):
            t0 = group[0][0]
            for x in group[1:]:
                if x[0] != t0:
                    log.snapped.append((x[0] - t0, x[1], x[2]))      # (clocks lost, programmed time, lane)
                    x[0] = t0
        i = j
    out_anchors = list(anchors)
    for t, _, key, j, end in edges:
        if key is None:
            out_anchors[j] = t
        else:
            ivs[key][j][end] = t
    return {key: [(s, e) for s, e in lst if e > s] for key, lst in ivs.items()}, out_anchors


def _cal_report(ctx, cal, log):
    """Errors, warnings and the note of one compile's compensation (_CalLog)."""
    ft = ctx.ft
    for key, (s, w, w2, need) in log.short.items():
        ctx.E.append(f"{NAME[key]}: the gate at t = {ft(s)} ({ft(w)}) plays as {w2} clocks once its delays are "
                     f"compensated, under the {CAL_MIN_GATE} clocks ({ft(CAL_MIN_GATE, 4)}) a driver channel passes whole: "
                     f"make it at least {ft(max(MIN_STATE, math.ceil(need - 1e-9)), 4)}")
    for key, (s, lost) in log.early.items():
        ctx.W.append(f"{NAME[key]}: the gate at t = {ft(s)} would have to start {ft(lost, 4)} before the scan starts to "
                     f"make up its delay, so it opens that much late: start it at least {ft(s + lost, 4)} into the scan")
    if log.snapped:
        lost, t, key = max(log.snapped)
        ctx.W.append(f"Gate-delay compensation: {len(log.snapped)} edge(s) came closer than {ft(MIN_STATE, 4)} to another "
                     f"edge and were moved onto it, losing up to {lost / ctx.fsys * 1e9:.1f} ns of correction "
                     f"(the most: {NAME[key] if key else 'the end of the program'} at t = {ft(t)})")
    if log.used:
        if abs(cal["vsw_now"] - cal["vsw"]) > VSW_TOLERANCE:
            ctx.W.append(f"-VSW is set to {cal['vsw_now']:g} V but the gate-delay table was measured at {cal['vsw']:g} V: "
                         f"more than {VSW_TOLERANCE:g} V apart the delays are off by about 4.5-4.8 ns per volt (measure "
                         f"the table again, or set -VSW back; Engineer > System)")
        when = f" measured {cal['date']}" if cal["date"] else ""
        ctx.N.append(f"Gate delays compensated ({', '.join(NAME[k] for k in KEYS if k in log.used)}; table{when} at "
                     f"{cal['vsw']:g} V): the diagram shows the pin edges, each gate early by its delay")


def calibration_setup(setup, key):
    """A copy of `setup` holding the fixed test sequence for measuring driver lane `key`'s delays (Engineer > System >
    Gate delays): Manual tab, internal trigger, 20 us period, until Stop.  TRIG goes high at t = 0 for 1 us (the scope
    triggers on TRIG OUT, J9), the lane opens at 2 us and closes at 4 us; for a phase lane MIX (rev1: TX) is open from
    1 to 5 us, and for MIX / TX the 0° gate, so the lane under test sets both RF edges.  Measure, at the RF switch
    output with the cable in use, the 50 % points of the RF envelope: tdA = rise - 2 us, tdR = fall - 4 us.  Compile it
    with the table off.  ValueError for a lane that is not a driver lane of the board in use."""
    if key not in BOARD.driver:
        raise ValueError(f"{NAME.get(key, key)} is not a driver lane of the {BOARD.name} board")
    chans = [ManualChannel() for _ in PULSE_OUTPUTS]
    pos = {o.key: i for i, o in enumerate(PULSE_OUTPUTS)}
    chans[pos["TRIG"]] = ManualChannel(True, "0", "1us")
    chans[pos[key]] = ManualChannel(True, "2us", "2us")
    helper = BOARD.tx_gate if key in PHASE_KEYS else ("PH0" if key == BOARD.tx_gate else None)
    if helper:
        chans[pos[helper]] = ManualChannel(True, "1us", "4us")
    from dataclasses import replace
    return replace(setup, mode="manual", manual=chans, period_manual="20us", scans_manual="0",
                   trigger_manual="internal")


def compile_manual(setup, fsys=FSYS_DEFAULT, max_words=MAX_WORDS_DEFAULT):
    ctx = _Ctx(fsys)
    pulses = {}
    budget = max_words // 2
    for o, ch in zip(PULSE_OUTPUTS, setup.manual):
        if not ch.enabled:
            continue
        try:
            d = ctx.cycles(f"{o.name} delay", ch.delay)
            w = ctx.cycles(f"{o.name} width", ch.width)
            n = parse_count(ch.count, "pulse count")
            iv = ctx.cycles(f"{o.name} interval", ch.interval) if n > 1 else 0
        except ValueError as ex:
            ctx.E.append(_err(ex, o.name))
            continue
        if w < MIN_STATE:
            ctx.E.append(f"{o.name}: width {ctx.ft(w)} is below the minimum {ctx.ft(MIN_STATE, 4)}")
        elif n > 1 and iv <= w:
            ctx.E.append(f"{o.name}: interval ({ctx.ft(iv)}) must be longer than the width ({ctx.ft(w)})")
        elif 2 * n - 1 > budget:                  # n pulses and n - 1 gaps need that many states on their own
            ctx.E.append(f"{o.name}: {n} pulses need at least {2 * n - 1} states; the Pico holds {budget} "
                         f"(at most {(budget + 1) // 2} pulses per output)")
        else:
            pulses[o.key] = [(d + k * iv, d + k * iv + w) for k in range(n)]
    if not pulses and not ctx.E:
        ctx.W.append("No outputs are switched on in the Manual tab")
    rf = [iv for k in PHASE_KEYS for iv in pulses.get(k, ())]
    if rf and BOARD.rf_lines:                     # this tab plays only what is set: nothing opens the transmitter by itself
        shut = [NAME[k] for k in (BOARD.tx_gate,) + BOARD.rf_lines
                if not any(s < e2 and s2 < e for s, e in rf for s2, e2 in pulses.get(k, ()))]
        if shut:
            ctx.W.append(f"{' and '.join(shut)} {'are' if len(shut) > 1 else 'is'} never on during a phase pulse, so no RF "
                         f"leaves the transmit board (the Manual tab does not add {'them' if len(shut) > 1 else 'it'})")
    end = max((e for lst in pulses.values() for _, e in lst), default=0)
    try:
        att = parse_atten(setup.att_manual)
    except ValueError as ex:
        ctx.E.append(f"Attenuation: {ex}")
        att = 0
    try:
        idle = parse_atten(setup.att_idle_manual)
    except ValueError:
        idle = att                                  # _finish reports a bad idle setting
    thru = BOARD.paths[1] if BOARD.paths else None  # the attenuated path's gate (VAR); VER 2.0 has none: all RF passes them
    if att != idle and (thru is None or thru in pulses):    # the attenuators switch as each scan starts, with no lead
        lead, src = round(ZFAT_SWITCH_S * ctx.fsys), "the ZFAT switching time, 15 µs max."   # this tab has no lead field
        try:                                        # the other tab's lead only lengthens it; a bad one is its own error
            seq_lead = round(parse_time(setup.att_lead) * ctx.fsys)
        except ValueError:
            seq_lead = 0
        if seq_lead > lead:
            lead, src = seq_lead, "the Attenuator lead of the Pulse sequence tab"
        var = [p for p in pulses[thru] if p[0] < lead] if thru else [(0, lead)]
        t_rf = min((max(s, vs) for k in PHASE_KEYS for s, e in pulses.get(k, ()) if s < lead
                    for vs, ve in var if max(s, vs) < min(e, ve)), default=lead)
        if t_rf < lead:                             # a phase gate with VAR open (VER 2.0: any): RF through the attenuators
            ctx.W.append(f"The attenuators switch from {atten_label(idle)} to {atten_label(att)} as each scan starts, "
                         f"but an RF pulse{f' on the {NAME[thru]} path' if thru else ''} starts {ctx.ft(t_rf)} after that, less than {ctx.ft(lead)} "
                         f"({src}): it may play at the wrong level. Start it at {ctx.ft(lead)} or later, or set "
                         f"Transmitter Idle to {atten_label(att)}")
    for k in ATT_KEYS:
        if att & BIT[k] and end:
            pulses[k] = [(0, end)]
    cal = gate_cal_active()
    if cal and not ctx.E:
        log = _CalLog()
        pulses, _ = _compensate(ctx, pulses, cal, log)
        _cal_report(ctx, cal, log)
    return _finish(ctx, setup, [_sweep(pulses)], "manual", max_words)


def _parse_phase(text):
    s = str(text).strip().lower().replace("°", " ").replace(",", " ").replace("−", "-")
    if s in ("", "-", "—", "none", "off"):
        return [None]
    res = []
    for tok in s.split():
        if tok in ("-", "—", "none", "off"):
            res.append(None)
        elif tok in _PHASE_TOKENS:
            res.append(_PHASE_TOKENS[tok])
        else:
            raise ValueError(f"unknown phase '{tok}' (use 0, 90, 180, 270, or x, y, -x, -y)")
    return res


def _parse_ref(text, i):
    """'After' field of step i (1-based) -> 'START', 'prev' or a 0-based step index."""
    s = str(text).strip().lower()
    if s in ("", "prev", "previous", "last"):
        return "START" if i == 1 else "prev"
    if s in ("start", "0"):
        return "START"
    if s.isdigit():
        n = int(s)
        if n >= i:
            raise ValueError(f"'After' must name an earlier step than {i}, not step {n}")
        return n - 1
    raise ValueError(f"'After' must be START, prev or a step number, not '{text}'")


def _loops(steps, E, W):
    spans = []
    for i, st in enumerate(steps):
        t = str(st.loop_times).strip()
        if t in ("", "1"):
            if str(st.loop_from).strip():
                W.append(f"Step {i + 1}: 'Loop to #' is set but '× times' is empty, so it does not loop")
            continue
        try:
            times = parse_count(t, "loop count")
            f = str(st.loop_from).strip()
            start = parse_count(f, "loop start step") - 1 if f else i
        except ValueError as ex:
            E.append(f"Step {i + 1}: {ex}")
            continue
        if start > i:
            E.append(f"Step {i + 1}: a loop must go back to an earlier step (or itself), not to step {start + 1}")
            continue
        spans.append((start, i, times))
    for a in spans:
        for b in spans:
            if a[0] < b[0] <= a[1] < b[1]:
                E.append(f"Loops {a[0] + 1}-{a[1] + 1} and {b[0] + 1}-{b[1] + 1} overlap: loops must be nested or separate")
                return None
    return spans


def _expand(n, spans, limit=MAX_EXPANDED, gaps=None):
    """Play order of the step indices with the loops unrolled; OverflowError beyond `limit` pulses.
    gaps ({loop's last step: clocks}, the steps whose Gap is set): also return, for every pulse played, the delay it
    uses instead of its own (None = its own Delay): the first pulse of passes 2..N of such a loop gets that Gap."""
    want, gaps = gaps is not None, gaps or {}

    def rec(a, b, exclude):
        out, gap, i = [], [], a
        while i <= b:
            cand = [sp for sp in spans if sp[0] == i and sp[1] <= b and (sp[0], sp[1]) != exclude]
            if cand:
                s, e, t = max(cand, key=lambda sp: sp[1])
                body, bgap = rec(s, e, (s, e))
                if len(out) + len(body) * t > limit:
                    raise OverflowError
                out.extend(body * t)
                gap.extend(bgap)
                again = bgap if gaps.get(e) is None else [gaps[e]] + bgap[1:]
                gap.extend(again * (t - 1))
                i = e + 1
            else:
                out.append(i)
                gap.append(None)
                i += 1
        if len(out) > limit:
            raise OverflowError
        return out, gap
    order, gap = rec(0, n - 1, None)
    return (order, gap) if want else order


class _ParsedStep(NamedTuple):
    """One row of the step table in clocks (what compile_steps works from)."""
    dur: int
    dly: int
    phases: list                # phase key (or None) for each scan of this step's own cycle
    ref: object                 # "START", "prev" or the 0-based index of the step it is timed from
    edge: str                   # "end" or "start" of that step
    lines: int                  # RX / TRIG / AUX bits (VER 2.0: TX1 / TX2 / RX1 / TRIG / RX2)
    att: object                 # attenuator bits, or None to keep the current setting
    tx_lead: int
    tx_lag: int
    path_lead: int              # 0 on a board without path gates (VER 2.0)
    path_lag: int
    gap: object = None          # clocks: the delay of a repeat after the first (Step.loop_gap), None = use dly

    @property
    def rf(self):
        """A phase in any scan: an RF pulse, wrapped by the TX (VER 2.0: MIX) and FIX / VAR gates."""
        return any(self.phases)

    @property
    def lag(self):
        """How long the gates stay open after an RF pulse ends (0 for other pulses)."""
        return max(self.tx_lag, self.path_lag) if self.rf else 0


MAX_ATT_CONFLICTS = 3               # attenuator errors (and late-switch warnings) listed one by one before "... and N more"


class _Abort(Exception):
    """Raised by a compile_steps helper once an error makes the rest of the compile pointless (the reason is
    already in ctx.E): compile_steps then returns the errors with an empty scan."""


def _parse_steps(ctx, steps):
    """The step table in clocks: one _ParsedStep per row, None for a row with an error (reported in ctx.E).
    Also warns once for the RF steps whose FIX/VAR lead is shorter than their TX lead, and once for those whose TX (MIX)
    lead or lag is under what the board's transmitter needs (Board.tx_lead / tx_lag).  A board without path gates
    (VER 2.0) reads no path_lead / path_lag: they are 0 (and a file's value for them is kept, not checked)."""
    parsed, short_lead, short_gate = [], [], []
    need_lead, need_lag = (round(parse_time(t) * ctx.fsys) for t in (BOARD.tx_lead, BOARD.tx_lag))
    tx, paths = NAME[BOARD.tx_gate], "/".join(NAME[k] for k in BOARD.paths)
    trim_names = (("tx_lead", f"{tx} lead"), ("tx_lag", f"{tx} lag"))
    if BOARD.paths:
        trim_names += (("path_lead", f"{paths} lead"), ("path_lag", f"{paths} lag"))
    for i, st in enumerate(steps, 1):
        try:
            dur = ctx.cycles(f"Step {i} duration", st.duration)
            dly = ctx.cycles(f"Step {i} delay", st.delay)
            ph = _parse_phase(st.phase)
            ref = _parse_ref(st.after, i)
            edge = (st.edge or "end").strip().lower()
            if edge not in ("end", "start"):
                raise ValueError(f"edge must be 'end' or 'start', not '{st.edge}'")
            att = None if str(st.atten).strip().lower() in ("", "keep", "-", "—") else parse_atten(st.atten)
            trims = [ctx.cycles(f"Step {i} {lbl}", getattr(st, k)) for k, lbl in trim_names] + [0] * (4 - len(trim_names))
            gap = None
            if str(st.loop_gap).strip():              # parsed like Delay, but only where × times makes a loop
                if str(st.loop_times).strip() in ("", "1"):
                    ctx.W.append(f"Step {i}: 'Gap' is set but '× times' is empty, so it is not used")
                else:
                    gap = ctx.cycles(f"Step {i} gap", st.loop_gap)
        except ValueError as ex:
            ctx.E.append(_err(ex, f"Step {i}"))
            parsed.append(None)
            continue
        if dur < MIN_STATE:
            ctx.E.append(f"Step {i}: duration {ctx.ft(dur)} is below the minimum {ctx.ft(MIN_STATE, 4)}")
        lines = 0
        for k in st.on:
            if k in SEQ_LINE_KEYS:                    # TX (MIX) / FIX / VAR are derived (see step_on_notes), not read from here
                lines |= BIT[k]
        p = _ParsedStep(dur, dly, ph, ref, edge, lines, att, *trims, gap)
        if p.rf and BOARD.paths and p.path_lead < p.tx_lead:
            short_lead.append(i)
        if p.rf and (p.tx_lead < need_lead or p.tx_lag < need_lag):
            short_gate.append(i)
        parsed.append(p)
    if short_lead:
        ctx.W.append(f"{_who(short_lead)}: {paths} lead is shorter than {tx} lead, so {tx} opens before the path is selected")
    if short_gate:
        ctx.W.append(f"{_who(short_gate)}: the transmit board needs {tx} on {ctx.ft(need_lead)} before the RF and {ctx.ft(need_lag)} "
                     f"after it: set {tx} lead to {BOARD.tx_lead} and {tx} lag to {BOARD.tx_lag} or more")
    return parsed


def _tx_settings(ctx, setup):
    """(attenuator lead time in clocks, idle attenuator bits); 0 for a field with an error (reported in ctx.E)."""
    try:
        lead = ctx.cycles("Attenuator lead time", setup.att_lead)
    except ValueError as ex:
        ctx.E.append(_err(ex, "Attenuator lead time"))
        lead = 0
    try:
        idle_att = parse_atten(setup.att_idle)
    except ValueError as ex:
        ctx.E.append(f"Idle attenuation: {ex}")             # _finish reports the same text; it is listed once
        idle_att = 0
    return lead, idle_att


def _play_order(ctx, steps, max_words, parsed):
    """(the step indices in play order, loops unrolled; the Gap each pulse uses in place of its Delay, or None).
    _Abort when there is any error so far (the step table's included), the loops are malformed, or they unroll past
    the memory guard."""
    spans = _loops(steps, ctx.E, ctx.W)
    if ctx.E or spans is None:
        raise _Abort
    limit = max_words                               # memory guard; the state budget in _finish is the real limit
    gaps = {i: p.gap for i, p in enumerate(parsed) if p.gap is not None}
    try:
        return _expand(len(steps), spans, limit, gaps)
    except OverflowError:
        ctx.E.append(f"The loops expand to more than {limit} steps (the Pico holds {max_words // 2} states)")
        raise _Abort


def _where(order, n):
    """'Step 3', or 'Step 3 (loop pass 2)', for the n-th pulse played (built only for messages)."""
    idx = order[n]
    k = order[:n].count(idx)
    return f"Step {idx + 1}" + (f" (loop pass {k + 1})" if k else "")


def _place(ctx, parsed, order, gaps=None):
    """Every pulse instance in play order as (step index, start, end): start = (end|start of its reference) + delay,
    where a repeat's delay is its loop's Gap when gaps (from _play_order) gives one.
    _Abort when a pulse would start before the one played before it."""
    placed, last_of = [], {}                      # last_of: step -> its latest instance (n)
    for n, idx in enumerate(order):
        p = parsed[idx]
        if p.ref == "START" or (p.ref == "prev" and n == 0):
            # scan start; when a loop repeats the step, later passes start right after the previous pulse
            base = 0 if idx not in last_of else placed[n - 1][2]
        else:
            m = n - 1 if p.ref == "prev" else last_of.get(p.ref)
            if m is None:
                ctx.E.append(f"{_where(order, n)} is timed from step {p.ref + 1}, which has not played yet: choose an earlier pulse")
                raise _Abort
            _, rs, re_ = placed[m]
            base = re_ if p.edge == "end" else rs
        start = base + (p.dly if gaps is None or gaps[n] is None else gaps[n])
        if placed and start < placed[-1][1]:
            ctx.E.append(f"{_where(order, n)} would start {ctx.ft(placed[-1][1] - start)} before the pulse played before it "
                         f"(pulses must be in time order): change its After, edge or delay")
            raise _Abort
        placed.append((idx, start, start + p.dur))
        last_of[idx] = n
    return placed


class _AttPlan(NamedTuple):
    """The attenuator level over a scan: idle until the first change, then each change until the next one."""
    changes: list               # [(time, bits)], times rising
    times: list                 # the change times, for bisect
    idle: int                   # idle attenuator bits
    prog: list                  # for each pulse (n): the level programmed for it (RF pulses), None (no RF)
    held: dict                  # RF pulse n -> (switch time, pulse m): its switch waited for the earlier pulse m

    def level_at(self, t):
        """Attenuator bits in effect at time t (the last change at or before t, else idle), and that change's index."""
        i = bisect_right(self.times, t) - 1
        return (self.changes[i][1] if i >= 0 else self.idle), i


def _att_levels(ctx, parsed, placed, lead, idle_att):
    """The attenuator plan.  The attenuators sit in the transmit path, so only RF pulses switch them: a pulse without RF
    (a wait, an RX window, TRIG or AUX) keeps whatever is set, and its Atten is ignored (one warning names the steps
    set to anything but 0 dB or keep).  An RF pulse plays at its programmed level: its own setting, else that of the
    last RF pulse before it in play order, else idle.  When that differs from the level in effect, the attenuators
    switch `lead` before the pulse starts (clamped to t = 0 with a warning), but never before every earlier RF pulse
    is safe from the change: an attenuated pulse (VAR path) once its gates have closed (end + lag), a 0 dB pulse (FIX
    path, which bypasses the attenuators) once it has started, MIN_STATE later so that its start still selects FIX
    (_att_conflicts refuses an attenuated pulse that comes so close to a 0 dB one that both path gates are open
    while either plays).  A switch held back that way but still no later than the pulse's start is warned once (the attenuators get less
    than the lead time to settle); one held back past the start is left there for _att_conflicts to report.
    The level holds until the next change: idle before the first one (and, see _att_pulses, after the programmed
    part).  One pass over the pulses: `free` is the earliest time a switch may happen, `free_by` the pulse that set it.
    The unused-setting warning also names each RF step set to keep that plays at another level than it would if the
    ignored settings were applied (`kept`: the level they would give), so a saved setup that relied on them shows
    which pulse changed.
    A board without path gates (VER 2.0) has no FIX path past the attenuators: every RF pulse, 0 dB too, passes them,
    so each is safe from a change only once its gates have closed, and each needs the lead time to settle (`thru`)."""
    unused = [i for i, p in enumerate(parsed, 1) if not p.rf and p.att]      # att: bits, 0 or None (keep)
    changes, prog, held, moved = [], [], {}, {}
    settles = []                                # (step, time from its switch to its RF pulse) for each switch
    level = cur = kept = idle_att               # level: the last change's bits; cur: the programmed level
    free, free_by, clamped = 0, None, 0
    thru = not BOARD.paths                      # every RF pulse passes the attenuators, 0 dB ones too
    for n, (idx, start, end) in enumerate(placed):
        p = parsed[idx]
        if not p.rf:
            prog.append(None)
            if p.att:
                kept = p.att
            continue
        if p.att is not None:
            cur = kept = p.att
        elif kept != cur and idx not in moved:            # a keep step whose level an ignored setting would change
            moved[idx] = (cur, kept)
        prog.append(cur)
        if cur != level:
            want = start - lead
            t = max(want, free, 0)
            if t > want and t > 0:
                held[n] = (t, free_by)
            elif want < 0:
                clamped += 1
            if changes and changes[-1][0] >= t:          # only after an error (a switch held back past its pulse)
                changes[-1] = (changes[-1][0], cur)
            else:
                changes.append((t, cur))
            if cur or thru:                             # a 0 dB pulse takes the FIX path, past the attenuators
                settles.append((idx, start - t))
            level = cur
        release = end + p.lag if cur or thru else start + MIN_STATE
        if release > free:
            free, free_by = release, n
    if unused:
        one = len(unused) == 1
        items = [f"step {idx + 1} (keep) plays at {atten_label(a)}, not {atten_label(b)}"
                 for idx, (a, b) in list(moved.items())[:MAX_ATT_CONFLICTS]]
        if len(moved) > MAX_ATT_CONFLICTS:
            items.append(f"... and {len(moved) - MAX_ATT_CONFLICTS} more")
        ctx.W.append(f"{_who(unused)} {'has' if one else 'have'} no RF pulse, so {'its' if one else 'their'} "
                     f"attenuator setting is not used" + (": " + "; ".join(items) if items else ""))
    if clamped:
        ctx.W.append(f"{clamped} attenuator setting(s) would switch before the scan starts (lead time "
                     f"{ctx.ft(lead)}): they are applied at t = 0 instead, so the first pulse may see the "
                     f"attenuators still settling")
    late = {}                                   # step -> (settling time, n, m): the least settling time of its pulses
    for n, (t, m) in held.items():
        idx, s, _ = placed[n]
        if t <= s and (prog[n] or thru) and (idx not in late or s - t < late[idx][0]):
            late[idx] = (s - t, n, m)
    if late:
        items = []
        for idx, (settle, n, m) in list(late.items())[:MAX_ATT_CONFLICTS]:
            when = (f"only {ctx.ft(settle)}" + ("" if items else " before its RF pulse") if settle else
                    "as its RF pulse starts")
            after = (f"the gates of step {placed[m][0] + 1}'s {atten_db(prog[m])} dB pulse close" if prog[m] or thru
                     else f"step {placed[m][0] + 1}'s 0 dB pulse starts")
            items.append(f"step {idx + 1} {'' if items else 'switches its attenuators '}{when}, after {after}")
        more = f"; ... and {len(late) - MAX_ATT_CONFLICTS} more" if len(late) > MAX_ATT_CONFLICTS else ""
        text = "; ".join(items) + more
        ctx.W.append(f"{text[0].upper()}{text[1:]} (lead time {ctx.ft(lead)}): "
                     f"{'its start' if len(late) == 1 else 'their starts'} may see the attenuators still settling")
    zfat = round(ZFAT_SWITCH_S * ctx.fsys)          # the Attenuator lead itself is shorter than the ZFATs need
    short = sorted({idx + 1 for idx, settle in settles if 0 <= settle < zfat and idx not in late})
    if lead < zfat and short:
        ctx.W.append(f"Attenuator lead is {ctx.ft(lead)}, shorter than the ZFAT switching time ({ctx.ft(zfat)} max): "
                     f"the RF pulse of step{'s' if len(short) > 1 else ''} {', '.join(map(str, short))} may start "
                     f"while the attenuators still settle. Set Attenuator lead to {ctx.ft(zfat)} or more")
    return _AttPlan(changes, [t for t, _ in changes], idle_att, prog, held)


def _att_conflicts(ctx, parsed, placed, order, plan, lead):
    """Safety net over the finished plan, and the path check.  Every RF pulse must play at its programmed level
    (plan.prog): at its start the level decides the path (FIX at 0 dB, VAR otherwise), and on VAR it must hold until
    the pulse's gates close (FIX bypasses the attenuators, so a change during a 0 dB pulse does not affect it).
    _att_levels never places a change inside a pulse, so this fires only when a pulse needs another level than the
    one in effect and starts before an earlier RF pulse is safe from the switch: before an earlier attenuated pulse's
    gates have closed (its end + lag, so a visible gap can still be too short), or within MIN_STATE of an earlier
    0 dB pulse's start.  And only that pulse's own path may be open while it plays: it must not start
    while an earlier RF pulse on the other path still holds that path's gate open (its end + FIX/VAR lag), and its
    own gate (open FIX/VAR lead before it) must not open while an earlier pulse on the other path still plays;
    otherwise part of an RF pulse would pass through both paths, one of them at the wrong attenuation (a pulse
    meant for VAR partly unattenuated through FIX, say).  Paths are the programmed ones, and a step counts as RF in
    every scan, as for the attenuator plan.  One error per step (its worst pulse, whichever check), naming how much
    later it must start.  A later pulse at the same level that starts before such a late switch fails too; it is
    not listed, being fixed with the step that is.  Errors go to ctx.E (no _Abort).
    A board without path gates (VER 2.0, `thru`) has no path check, and a 0 dB pulse must hold its level until its
    gates close, as an attenuated one does (nothing bypasses the attenuators)."""
    changes, ct, prog = plan.changes, plan.times, plan.prog
    worst, other, late_any = {}, None, False    # worst: step -> (delay it needs, n, kind, m)
    thru = not BOARD.paths
    fix, var = BOARD.paths or (None, None)
    gate = {fix: (None, None), var: (None, None)}           # path -> (latest gate close, pulse) of the RF pulses so far
    rf_end = {fix: (None, None), var: (None, None)}         # path -> (latest RF end, pulse)
    for n, (idx, s, e) in enumerate(placed):
        want = prog[n]
        if want is None:
            continue
        p = parsed[idx]
        lvl, i = plan.level_at(s)
        bad = lvl != want
        j, w = i + 1, e + p.lag
        while not bad and (want or thru) and j < len(ct) and ct[j] < w:     # 0 dB (FIX) bypasses the attenuators
            bad = changes[j][1] != want
            j += 1
        cand = []                                   # (delay it needs, kind, the earlier pulse); ties: first listed
        t = plan.held.get(n, (s, None))[0]          # its own switch, if it waited for an earlier pulse
        if bad:
            if t > s:
                cand.append((t - s, "att", plan.held[n][1]))
                late_any = True
            elif other is None:
                other = n
        mine, theirs = (var, fix) if want else (fix, var)
        if not thru:
            gc, ma = gate[theirs]
            re_, mb = rf_end[theirs]
            if ma is not None and gc > s:                # the other path's gate still open as this pulse starts
                cand.append((gc - s, "gate", ma))
            if mb is not None and re_ > s - p.path_lead:  # this pulse's gate opens while the other path still plays
                cand.append((re_ - (s - p.path_lead), "lead", mb))
        if cand and not bad and t > s:                # a 0 dB pulse whose own switch comes late, harmless only
            cand.append((t - s, "att", plan.held[n][1]))      # because the level was already 0: a delay must cover it
        if cand:
            d, kind, m = max(cand, key=lambda c: c[0])
            if idx not in worst or d > worst[idx][0]:
                worst[idx] = (d, n, kind, m)
        if thru:
            continue
        if gate[mine][1] is None or e + p.path_lag > gate[mine][0]:
            gate[mine] = (e + p.path_lag, n)
        if rf_end[mine][1] is None or e > rf_end[mine][0]:
            rf_end[mine] = (e, n)
    if other is not None and not late_any:        # defensive: nothing explains it, so the plan itself is wrong
        ctx.E.append(f"The RF pulse of {_where(order, other).lower()} would not play at its attenuation "
                     f"{atten_label(prog[other])} (internal attenuator check: please report this program)")
    for d, n, kind, m in list(worst.values())[:MAX_ATT_CONFLICTS]:
        idx, s, _ = placed[n]
        wn, wm = _where(order, n).lower(), _where(order, m).lower()
        keep = (f"give both the same attenuation, or set step {idx + 1}'s Atten to keep" if parsed[idx].att is not None
                else "or give both the same attenuation")         # a keep step clashing on the path it inherited
        if kind == "att":
            t = plan.held[n][0]
            why = (f"keeps its gates open until t = {ctx.ft(t)}" if prog[m] or thru else
                   f"starts at t = {ctx.ft(placed[m][1])} and must start on the {fix} path")
            ctx.E.append(f"The attenuator change for {wn} (to {atten_label(prog[n])}) cannot come before its RF pulse "
                         f"starts at t = {ctx.ft(s)}, because the RF pulse of {wm} ({atten_label(prog[m])}) {why}: "
                         f"delay step {idx + 1} by at least {ctx.ft(d)} ({ctx.ft(d + lead)} gives the attenuators their "
                         f"full lead time), {keep}")
            continue
        mine, theirs = (var, fix) if prog[n] else (fix, var)
        pm = parsed[placed[m][0]]
        if kind == "gate":
            what = (f"puts its RF pulse on the {mine} path at t = {ctx.ft(s)}, while the RF pulse of {wm} "
                    f"({atten_label(prog[m])}) holds the {theirs} gate open until t = {ctx.ft(placed[m][2] + pm.path_lag)}")
        else:
            what = (f"opens the {mine} gate at t = {ctx.ft(max(0, s - parsed[idx].path_lead))}, while the RF pulse of "
                    f"{wm} ({atten_label(prog[m])}) plays on {theirs} until t = {ctx.ft(placed[m][2])}")
        trims = _path_trims(parsed, placed, prog, n)
        if trims and len({g for _, g in trims}) == 1:
            names = [k for k, _ in trims]
            trims = [(" and ".join(names), trims[0][1])]
        items = [f"{k} to 0" if g == 0 else f"{k} to at most {ctx.ft(g)}" for k, g in trims]
        short = (("set " if all(g == 0 for _, g in trims) else "shorten ") +
                 (", ".join(items[:-1]) + " and " if len(items) > 1 else "") + items[-1] + ", ") if trims else ""
        ctx.E.append(f"The attenuator change for {wn} (to {atten_label(prog[n])}) {what}, so both paths would be open "
                     f"during an RF pulse: delay step {idx + 1} by at least {ctx.ft(d)}, {short}{keep}")
    if len(worst) > MAX_ATT_CONFLICTS:
        ctx.E.append(f"... and {len(worst) - MAX_ATT_CONFLICTS} more steps whose RF pulse comes too close to one at "
                     f"another attenuation")


def _path_trims(parsed, placed, prog, n):
    """For an RF pulse n that comes too close to RF pulses on the other path: the FIX/VAR trims that would clear it
    without moving anything, as [(what, the most it may be)]: the lag of each earlier step whose gate is still open
    as n starts, n's own lead when its gate opens while one of them plays.  [] when the RF pulses themselves overlap
    (no trim helps).  Walks the earlier pulses: called only for the few errors listed."""
    idx, s, _ = placed[n]
    theirs_fix = bool(prog[n])                  # n on VAR: the other path is FIX (0 dB), and the other way round
    lags, lead_gap = {}, None
    for m in range(n):
        b = prog[m]
        if b is None or (b == 0) != theirs_fix:
            continue
        mi, _, em = placed[m]
        if em > s:
            return []
        if em + parsed[mi].path_lag > s:
            lags[mi] = min(lags.get(mi, s - em), s - em)
        if em > s - parsed[idx].path_lead:
            lead_gap = s - em if lead_gap is None else min(lead_gap, s - em)
    out = [(f"step {mi + 1}'s FIX/VAR lag", g) for mi, g in sorted(lags.items())]
    return out + ([(f"step {idx + 1}'s FIX/VAR lead", lead_gap)] if lead_gap is not None else [])


def _att_pulses(plan, active_end):
    """{ATT key: [(start, end)]} for the programmed part [0, active_end): each level from its change to the next
    (_finish adds the idle tail)."""
    att_pulses = {k: [] for k in ATT_KEYS}
    changes = plan.changes
    levels = [(0, plan.idle)] + changes if not changes or changes[0][0] > 0 else list(changes)
    for i, (t, bits) in enumerate(levels):
        t_next = levels[i + 1][0] if i + 1 < len(levels) else active_end
        if t_next <= t:
            continue
        for k in ATT_KEYS:
            if bits & BIT[k]:
                att_pulses[k].append((t, t_next))
    return att_pulses


def _att_tail(comp, parsed, placed, plan, lead):
    """A scan that ends at another level than idle switches the attenuators back to idle only at its end, so an RF
    pulse of the next scan that plays at the idle level before anything switches in that scan has had only the idle
    tail plus its own start to settle.  Warn when that is less than the lead time in a scan that follows another one
    (the first scan of a run starts from a long idle).  The tail is the least time: an external trigger's wait adds
    to it."""
    if not comp.ok or not plan.changes or plan.changes[-1][1] == plan.idle:
        return
    K = comp.cycle_len
    follows = [k > 0 or not comp.scans or comp.passes > 1 for k in range(K)]       # scan k of the cycle has one before it
    tail = comp.scan_cycles - comp.active_cycles

    def idle_since_tail(t):     # no change up to t switched away from idle (one replaced at t = 0 may name idle again)
        return all(bits == plan.idle for _, bits in plan.changes[:plan.level_at(t)[1] + 1])
    late = sorted({idx + 1 for idx, s, _ in placed if tail + s < lead and idle_since_tail(s) and
                   any(f and parsed[idx].phases[k % len(parsed[idx].phases)] for k, f in enumerate(follows))})
    if late:
        many, ft = len(late) > 1, lambda c: fmt_time(c / comp.fsys)
        comp.warnings.append(f"The attenuators return to idle ({atten_label(plan.idle)}) only {ft(tail)}"
                             f"{' plus the trigger wait' if comp.external else ''} before the next scan starts, less than "
                             f"the lead time {ft(lead)}: the RF pulse{'s' if many else ''} of {_who(late).lower()} may see "
                             f"them still settling (lengthen the {'hold-off' if comp.external else 'period'} or delay "
                             f"{'those pulses' if many else 'that pulse'})")


def _phase_cycle(ctx, parsed, order):
    """Scans in one phase cycle: the least common multiple of the played steps' phase-list lengths.
    _Abort beyond MAX_PHASE_CYCLE."""
    K = 1
    for idx in set(order):
        n = len(parsed[idx].phases)
        K = K * n // math.gcd(K, n)
    if K > MAX_PHASE_CYCLE:
        ctx.E.append(f"The phase lists make a cycle of {K} scans (maximum {MAX_PHASE_CYCLE})")
        raise _Abort
    return K


def _phase_scans(ctx, parsed, placed, K, path, att_pulses, max_words, cal=None, active_end=0):
    """The K scans of the phase cycle as [(pattern, duration)] states.  Each RF pulse gets its phase gate for that
    scan, the board's rf_lines with it (VER 2.0: TX1, ticked or not), TX (VER 2.0: MIX) from tx_lead before to tx_lag
    after it and its path gate (path[n]: FIX or VAR; None on a
    board without path gates) from path_lead before to path_lag after it; gates that would open before t = 0 open at
    0 (one warning).  Once the states built exceed the budget, the remaining scans are left empty (ctx.partial).
    cal: the gate-delay table (gate_cal_active) or None; with one each scan is compensated (_compensate) and padded to
    the end of its programmed part (active_end, moved with any edge snapped onto it)."""
    budget = max_words // 2
    line_keys = {idx: [o.key for o in OUTPUTS if parsed[idx].lines >> o.gpio & 1] for idx in {i for i, _, _ in placed}}
    scans, clamped_gates, used, cal_log = [], 0, 0, _CalLog()
    for k in range(K):
        if used > budget:                                    # already too large: skip the remaining scans
            ctx.partial = True
            scans.append([])
            continue
        pulses = {key: [] for key in KEYS}
        for k_att, lst in att_pulses.items():
            pulses[k_att] = list(lst)
        for (idx, s, e), gate in zip(placed, path):
            p = parsed[idx]
            for key in line_keys[idx]:
                _add(pulses[key], s, e)
            ph = p.phases[k % len(p.phases)]
            if ph:                                           # RF pulse: TX gate and transmitter path gate around it
                _add(pulses[ph], s, e)
                for key in BOARD.rf_lines:                   # VER 2.0: TX1 (a ticked one is the same interval: merged)
                    _add(pulses[key], s, e)
                t0, t1 = s - p.tx_lead, e + p.tx_lag
                g0, g1 = s - p.path_lead, e + p.path_lag
                if t0 < 0 or (gate and g0 < 0):
                    clamped_gates += 1
                _add(pulses[BOARD.tx_gate], max(0, t0), t1)
                if gate:
                    _add(pulses[gate], max(0, g0), g1)
        if cal:
            pulses, (_, end) = _compensate(ctx, pulses, cal, cal_log, anchors=(0, active_end))
            st = _sweep(pulses)
            length = sum(d for _, d in st)
            if end > length:
                st.append((0, end - length))
        else:
            st = _sweep(pulses)
        used += len(st)
        scans.append(st)
    if cal:
        _cal_report(ctx, cal, cal_log)
    if clamped_gates:
        gates = f"{NAME[BOARD.tx_gate]} / path gate(s)" if BOARD.paths else f"{NAME[BOARD.tx_gate]} gate(s)"
        ctx.W.append(f"{clamped_gates} {gates} would open before the scan starts: they open at t = 0 (increase the first delay)")
    return scans


def compile_steps(setup, fsys=FSYS_DEFAULT, max_words=MAX_WORDS_DEFAULT):
    """Compile the Pulse-sequence tab (compile_setup's arguments): parse the step table, unroll the loops, place
    the pulses, plan the attenuator levels, build the scans of the phase cycle, _finish, then check the attenuators'
    idle tail between scans (_att_tail).  A helper raises _Abort when an error makes the rest pointless; the errors
    then come back with an empty scan."""
    ctx = _Ctx(fsys)
    steps = list(setup.steps)
    try:
        if not steps:
            ctx.E.append("The pulse sequence has no steps")
            raise _Abort
        parsed = _parse_steps(ctx, steps)
        lead, idle_att = _tx_settings(ctx, setup)
        order, gaps = _play_order(ctx, steps, max_words, parsed)
        placed = _place(ctx, parsed, order, gaps)
        # the programmed part ends when the last pulse, or the last TX / path gate trailing it, is over
        active_end = max((e + parsed[idx].lag for idx, _, e in placed), default=0)
        plan = _att_levels(ctx, parsed, placed, lead, idle_att)
        _att_conflicts(ctx, parsed, placed, order, plan, lead)
        att_pulses = _att_pulses(plan, active_end)
        K = _phase_cycle(ctx, parsed, order)
    except _Abort:
        return _finish(ctx, setup, [[]], "sequence", max_words)
    # transmitter path gate of each RF pulse: FIX at 0 dB, VAR otherwise (the level in effect at its start); none on a
    # board without path gates (VER 2.0)
    fix, var = BOARD.paths or (None, None)
    path = [(fix if plan.level_at(s)[0] == 0 else var) if parsed[idx].rf else None for idx, s, _ in placed]
    cal = gate_cal_active() if not ctx.E else None
    scans = _phase_scans(ctx, parsed, placed, K, path, att_pulses, max_words, cal, active_end)
    if all(p.lines == 0 and p.phases == [None] for p in parsed):
        ctx.W.append("No step switches any output on")
    comp = _finish(ctx, setup, scans, "sequence", max_words, active_min=0 if cal else active_end)
    _att_tail(comp, parsed, placed, plan, lead)
    comp.placed = placed
    comp.att_changes = plan.changes
    return comp


def _finish(ctx, setup, scans, mode, max_words, active_min=0):
    """active_min: the scan's programmed part lasts at least this long even if nothing switches at its end
    (a trailing pulse without outputs), so the idle attenuation returns only after the last pulse.
    The state budget is checked before any word is built, and no words are built once there are errors."""
    E, W, N, fsys = ctx.E, ctx.W, ctx.N, ctx.fsys
    scans = [list(st) for st in scans]
    for st in scans:
        length = sum(d for _, d in st)
        if active_min > length:
            st.append((0, active_min - length))
    try:
        period = round(parse_time(setup.tab_period(mode)) * fsys)
    except ValueError as ex:
        E.append(f"Period: {ex}")
        period = None
    try:
        nscans = parse_count(setup.tab_scans(mode), "Scans", minimum=0)
    except ValueError:
        E.append("Scans must be a whole number >= 0 (0 = run until Stop)")
        nscans = 0
    if nscans > MAX_SCANS:
        E.append(f"Scans must be at most {MAX_SCANS} (0 = run until Stop)")
        nscans = 0
    if period is not None and period < 0:
        E.append(f"Period must not be negative (it is {ctx.ft(period)})")
        period = None
    period_bad, period = period is None, period or 0
    try:
        idle_pat = parse_atten(setup.tab_att_idle(mode))
    except ValueError as ex:
        msg = f"Idle attenuation: {ex}"
        if msg not in E:                              # compile_steps may already have reported it
            E.append(msg)
        idle_pat = 0
    external = str(setup.tab_trigger(mode)).lower().startswith("ext")
    K = max(1, len(scans))
    lengths = [sum(d for _, d in s) for s in scans]
    active = max(lengths, default=0)
    if external:
        scan_len = max(period, active + MIN_STATE)
        if period and period < active + MIN_STATE:
            N.append("External trigger: the hold-off is shorter than the sequence, using the sequence length")
        if period:
            N.append(f"External trigger: a trigger is taken only once the hold-off ({ctx.ft(scan_len)}) has ended, so "
                     f"one that comes exactly one hold-off after the last is missed; keep the hold-off at least 1 us "
                     f"shorter than the trigger period")
    else:
        scan_len = period
        if period < active + MIN_STATE and not period_bad:          # a bad period is already reported
            E.append(f"The sequence lasts {ctx.ft(active)} but the period is only {ctx.ft(period)}")
        grid = fsys // math.gcd(fsys, IF_HZ)
        if period and not period_bad and period % grid:
            W.append(f"The period ({ctx.ft(period)}) is not a whole number of {ctx.ft(grid)}: at a "
                     f"{IF_HZ / 1e6:g} MHz IF each scan starts {360 * (period % grid) * IF_HZ / fsys % 360:.0f} deg "
                     f"later in the IF cycle than the one before, and an average of the IF smears")
    scan_states, bad, had_errors = [], 0, bool(E)     # edges are checked only when nothing else is wrong
    for k, s in enumerate(scans):
        st = list(s)
        tail = scan_len - lengths[k]
        if tail > 0:
            if st and st[-1][0] == idle_pat:
                st[-1] = (idle_pat, st[-1][1] + tail)
            else:
                st.append((idle_pat, tail))
        t = 0
        for pat, dur in st:
            if dur < MIN_STATE and not had_errors:
                bad += 1
                if bad <= 5:
                    where = f" in scan {k + 1}" if K > 1 else ""
                    E.append(f"Edges only {ctx.ft(dur, 4)} apart at t = {ctx.ft(t, 8)}{where} "
                             f"(minimum {ctx.ft(MIN_STATE, 4)}): make them coincide or move them apart")
            t += dur
        scan_states.append(st)
    if bad > 5:
        E.append(f"... and {bad - 5} more edges too close together")
    need = sum(-(-dur // MAX_STATE) for st in scan_states for _, dur in st if dur >= MIN_STATE) + (K if external else 0)
    if need > max_words // 2:
        E.append(f"The sequence needs {'at least ' if ctx.partial else ''}{need} states; the Pico holds {max_words // 2}")
    words = []
    if not E:
        for st in scan_states:
            if external:
                words += [idle_pat, 0]                # hold = 0: wait for the trigger at the idle pattern
            for pat, dur in st:
                if dur < MIN_STATE:
                    continue
                n = -(-dur // MAX_STATE)
                base, rem = divmod(dur, n)
                for j in range(n):
                    words += [pat & PAT_MASK, base + (1 if j < rem else 0) - OVERHEAD]

    txrx = ph2 = attrx = False
    rx = [(BIT[k], NAME[k]) for k in BOARD.rx]                 # receiver gates (RX; VER 2.0: RX1)
    tx = [(BIT[k], NAME[k]) for k in BOARD.tx]                 # transmit lines (TX; VER 2.0: MIX, TX1)
    rx_mask, tx_mask = sum(b for b, _ in rx), sum(b for b, _ in tx)
    for k, st in enumerate(scan_states):
        t, att_before = 0, None
        for pat, dur in st:
            if not attrx and att_before is not None and pat & ATT_MASK != att_before and pat & rx_mask:
                W.append(f"The attenuator lines switch while {next(n for b, n in rx if pat & b)} is on (t = {ctx.ft(t)}"
                         f"{f', scan {k + 1}' if K > 1 else ''}): the switching transient comes at the same time in "
                         f"every scan, so averaging does not remove it")
                attrx = True
            att_before = pat & ATT_MASK
            if not txrx and pat & tx_mask and pat & rx_mask:
                W.append(f"{next(n for b, n in rx if pat & b)} is on while {next(n for b, n in tx if pat & b)} is on "
                         f"(t = {ctx.ft(t)}{f', scan {k + 1}' if K > 1 else ''}): the receiver is open during transmit")
                txrx = True
            if not ph2 and bin(pat & PHASE_MASK).count("1") > 1:
                W.append(f"Two phase gates are on at the same time (t = {ctx.ft(t)}{f', scan {k + 1}' if K > 1 else ''})")
                ph2 = True
            t += dur
    passes = -(-nscans // K) if nscans else 0
    if nscans and nscans % K:
        W.append(f"The phase cycle has {K} scans, so {passes * K} scans will run (whole cycles only)")
    return Compiled(ok=not E, errors=E, warnings=W, notes=N, fsys=fsys, mode=mode, words=words,
                    scan_cycles=scan_len, cycle_len=K, scan_states=scan_states,
                    scan_pulses=[_pulses(st) for st in scan_states], active_cycles=active,
                    scans=nscans, passes=passes, external=external, idle=idle_pat)


def _failed(fsys, mode, error):
    """A Compiled that only carries an error (nothing could be compiled)."""
    return Compiled(ok=False, errors=[error], warnings=[], notes=[], fsys=fsys, mode=mode, words=[], scan_cycles=0,
                    cycle_len=1, scan_states=[[]], scan_pulses=[{k: [] for k in KEYS}], active_cycles=0, scans=0,
                    passes=0, external=False)


def compile_setup(setup, fsys=FSYS_DEFAULT, max_words=MAX_WORDS_DEFAULT):
    """Compile the active tab of a Setup.
    Never raises: a program that cannot be compiled comes back with ok=False and the reason in errors."""
    mode = str(setup.mode).strip().lower()
    try:
        if mode == "sequence":
            return compile_steps(setup, fsys, max_words)
        if mode == "manual":
            return compile_manual(setup, fsys, max_words)
        return _failed(fsys, "manual", f"Unknown mode '{setup.mode}' (use {' or '.join(MODES)})")
    except Exception as ex:                             # a bug or a malformed Setup: report it, never crash the caller
        return _failed(fsys, "sequence" if mode == "sequence" else "manual",
                       f"Internal compiler error ({type(ex).__name__}: {ex}): please report this program")


# ------------------------------------------------------------------------------------------------ USB link
class LinkError(RuntimeError):
    pass


class LinkLost(LinkError, OSError):
    """The timing Pico stopped answering: LOST_AFTER commands in a row got no reply.  It is also an OSError, so
    code that treats OSError as a lost link (a pulled USB cable raises one) closes the link the same way."""


TIMING_ID = "PICO-PPG"              # *IDN? id of the timing firmware (firmware/main.py), since firmware 3.8
TIMING_IDS = (TIMING_ID, "PPG10-PICO")    # open() also accepts the PPG-10 id of firmware 3.7 and older
POLL_TIMEOUT = 0.3                  # s, for background STATUS? polls: the firmware answers within milliseconds
LOST_AFTER = 3                      # commands in a row without a reply before PicoLink raises LinkLost
STALE_KEEP = 100                    # stale events PicoLink keeps in stale_events
_logger = logging.getLogger("ppg_core")    # PicoLink's default log: prints to stderr unless logging is configured


def _parse_idn(reply):
    """'PICO-PPG,3.8,ch=16,fsys=150000000,...' -> {"id": ..., "version": ..., "ch": "16", ...}.  A comma-separated
    piece without '=' continues the value before it, so a value may itself contain commas."""
    parts = reply.split(",")
    info = {"id": parts[0].strip(), "version": parts[1].strip() if len(parts) > 1 else "?"}
    last = None
    for f in parts[2:]:
        if "=" in f:
            k, v = f.split("=", 1)
            last = k.strip()
            info[last] = v
        elif last is not None:
            info[last] += "," + f
    return info


class PicoLink:
    """Text protocol: one reply line per command, 'OK ...' or 'ERR ...'; 'W' lines get no reply.
    A command that gets no reply raises LinkError; the LOST_AFTER-th in a row raises LinkLost (an OSError)."""
    VID = 0x2E8A

    def __init__(self, log=None):
        self.ser, self.info, self.events = None, {}, []      # self.ser is the transport (name kept for the GUI console)
        self.fsys, self.max_words = FSYS_DEFAULT, MAX_WORDS_DEFAULT
        self.log = log or _logger.warning                    # called with one line of text for the console
        self._rx = b""
        self.timeouts = 0                   # commands in a row that got no reply
        self.stale_events = []              # events set aside by open(), left from earlier connections (last STALE_KEEP)

    @staticmethod
    def serial_available():
        try:
            import serial  # noqa: F401
            return True
        except ImportError:
            return False

    @staticmethod
    def ports():
        try:
            from serial.tools import list_ports
        except ImportError:
            return []
        out = []
        for p in list_ports.comports():
            pico = p.vid == PicoLink.VID
            out.append((p.device, f"{p.device}  {'[Pico] ' if pico else ''}{p.description or ''}".strip(), pico))
        out.sort(key=lambda x: (not x[2], x[0]))
        return out

    @property
    def connected(self):
        return self.ser is not None

    def open(self, port):
        """port: a serial port name, or a transport spec dict ({"type": "spi", ...}) or an open transport.
        Events still queued from an earlier connection are not delivered: they are logged and added to
        stale_events, so a DONE or FAULT from before a disconnect is not taken as news but stays in the record.
        Any failure closes the link again."""
        import transport
        self.close()
        stale, self.events = self.events, []
        for ev in stale:
            self.log(f"stale event from the previous connection (not acted on): {ev}")
        self.stale_events = (self.stale_events + stale)[-STALE_KEEP:]
        if isinstance(port, str):
            self.ser = transport.SerialTransport(port)
        elif isinstance(port, dict):
            self.ser = transport.open_transport(port)
        else:
            self.ser = port
        self._rx, self.timeouts = b"", 0
        name = getattr(self.ser, "name", port)
        try:
            self.ser.write(b"\n")
            try:
                reply = self.cmd("*IDN?", timeout=2.0)
            except LinkError as ex:
                raise LinkError(f"No pulse-programmer firmware ({TIMING_ID}) answering on {name} ({ex}). "
                                f"Is main.py on the Pico?")
            info = _parse_idn(reply)
            if info["id"] not in TIMING_IDS:
                raise LinkError(f"{name} is not the timing Pico (it says: {reply}): choose another port")
            if info.get("ch") != str(len(OUTPUTS)):
                raise LinkError(f"The timing Pico on {name} reports ch={info.get('ch')}, but this program drives "
                                f"{len(OUTPUTS)} outputs: its firmware is out of date. Copy firmware/main.py to it again.")
            try:
                fsys = int(info.get("fsys", FSYS_DEFAULT))
                max_words = int(info.get("maxwords", MAX_WORDS_DEFAULT))
            except ValueError:
                raise LinkError(f"The timing Pico on {name} sent an unreadable *IDN? reply: {reply}")
        except Exception:
            self.close()
            raise
        self.info, self.fsys, self.max_words = info, fsys, max_words
        return reply

    def close(self):
        if self.ser is not None:
            try:
                self.ser.close()
            except Exception:
                pass
        self.ser = None

    def _readline(self, timeout):
        deadline = time.monotonic() + timeout
        while True:
            if b"\n" in self._rx:
                line, self._rx = self._rx.split(b"\n", 1)
                return line.decode(errors="replace").strip()
            chunk = self.ser.read(4096)
            if chunk:
                self._rx += chunk
                continue
            if time.monotonic() >= deadline:
                return None
            time.sleep(0.002)

    def _drain(self):
        """Take in whatever has arrived while no command is waiting for its reply (before a command is sent, and in
        poll_events).  Events are kept; an OK / ERR line here is the late reply to an earlier command that timed out,
        so it is dropped (and logged) instead of being taken as the reply to the next command or handed out as an
        event.  A late reply also shows the Pico is alive, so the timeout count restarts."""
        while True:
            r = self._readline(0)
            if r is None:
                return
            if r.startswith("OK") or r.startswith("ERR"):
                self.timeouts = 0
                self.log(f"late reply dropped: {r}")
            elif r:
                self.events.append(r)

    def cmd(self, line, timeout=2.0):
        if self.ser is None:
            raise LinkError("not connected")
        self._drain()
        self.ser.write((line + "\n").encode())
        deadline = time.monotonic() + timeout
        while True:
            left = deadline - time.monotonic()
            if left <= 0:
                self.timeouts += 1
                what = (line.split() or [line])[0]
                if self.timeouts >= LOST_AFTER:
                    raise LinkLost(f"no reply to '{what}' ({self.timeouts} commands in a row): the timing Pico is not answering")
                raise LinkError(f"no reply to '{what}'")
            r = self._readline(left)
            if not r:
                continue
            if r.startswith("OK"):
                self.timeouts = 0
                return r[2:].strip()
            if r.startswith("ERR"):
                self.timeouts = 0
                raise LinkError(r[3:].strip() or "error")
            self.events.append(r)

    def poll_events(self):
        """The event lines (DONE, FAULT, EVT ...) that came in since the last call, each handed out once.  Lines are
        read as _drain reads them: an OK / ERR line is a late reply (a command that timed out), so it is logged and
        dropped, never handed out as an event, and it restarts the timeout count (the GUI's background poll reads
        events before its STATUS?, so a late reply to one poll is seen here)."""
        if self.ser is None:
            return []
        self._drain()
        ev, self.events = self.events, []
        return ev

    def upload(self, comp: Compiled, progress=None):
        if not comp.ok:
            raise LinkError("the program has errors")
        if comp.fsys != self.fsys:
            raise LinkError(f"the program was compiled for {comp.fsys / 1e6:g} MHz but the Pico runs at "
                            f"{self.fsys / 1e6:g} MHz: recompile it with the Pico's clock (link.fsys)")
        if len(comp.words) > self.max_words:
            raise LinkError(f"{len(comp.words)} words > {self.max_words}")
        self.cmd("CLEAR")
        words = comp.words
        for i in range(0, len(words), 32):
            self.ser.write(("W " + " ".join("%08x" % w for w in words[i:i + 32]) + "\n").encode())
            if progress:
                progress(min(1.0, (i + 32) / len(words)))
        return self.cmd("COMMIT %d %08x %04x" % (len(words), sum(words) & 0xFFFFFFFF, comp.idle), timeout=20)

    def run(self, passes):
        return self.cmd(f"RUN {int(passes)}")

    def stop(self, timeout=2.0):
        return self.cmd("STOP", timeout)

    def output_enable(self, on, timeout=2.0):
        return self.cmd(f"OE {1 if on else 0}", timeout)

    def set_static(self, pattern):
        return self.cmd("SET %04x" % (pattern & PAT_MASK))

    def set_audio(self, byte):
        """Load the audio-filter shift register: AUDIO hh (see audio_byte)."""
        return self.cmd("AUDIO %02x" % (byte & 0xFF))

    def set_rx_att(self, byte):
        """Load the receiver attenuators: RXATT hh (see rx_att_byte; firmware 3.5 and later).  The audio filter keeps
        its setting.  Older firmware answers ERR unknown command RXATT, raised as LinkError like any ERR."""
        return self.cmd("RXATT %02x" % (byte & 0x3F))

    def status(self, timeout=2.0):
        """STATUS? parsed into a dict of strings.  timeout: POLL_TIMEOUT suits background polls (a Pico that stopped
        answering then holds the caller 0.3 s per poll, and the LOST_AFTER-th silent poll raises LinkLost)."""
        r = self.cmd("STATUS?", timeout)
        return dict(kv.split("=", 1) for kv in r.split() if "=" in kv)


# ------------------------------------------------------------------------------------------------ configuration
import hashlib, os, secrets, shutil

CONFIG_PATH = os.path.join(os.path.expanduser("~"), ".pico-ppg-software", "config.json")
LEGACY_CONFIG_PATH = os.path.join(os.path.expanduser("~"), ".ppg10", "config.json")    # the PPG-10 name, until 2026-10-21
DEFAULT_PASSWORDS = {"engineer": "admin"}      # change it in the Engineer window


def adopt_legacy_config(path=CONFIG_PATH, legacy=LEGACY_CONFIG_PATH):
    """Copy the PPG-10 settings (legacy and its .bak) to path when path does not exist yet and legacy does.  The old
    folder is left as it is, for older copies of the code.  Returns legacy when it copied, else None; OSError if a copy
    fails."""
    if os.path.exists(path) or not os.path.exists(legacy):
        return None
    os.makedirs(os.path.dirname(path) or ".", exist_ok=True)
    for ext in (".bak", ""):            # config.json last: a copy cut short leaves none, so the next start copies again
        if os.path.exists(legacy + ext):
            shutil.copy2(legacy + ext, path + ext)
    return legacy


class Config:
    """GUI configuration kept in ~/.pico-ppg-software/config.json (until 2026-10-21 ~/.ppg10/config.json, copied over
    at the first start: adopt_legacy_config): the Engineer password (salted SHA-256), how the timing Pico is reached
    (USB port or SPI bus/device), the timing board (its lane map), the Scope tab's settings and display options."""
    DEFAULTS = {
        "fullscreen": True, "spi_speed": 500000, "timing_link": {"type": "usb", "port": ""},
        "board": BOARD_DEFAULT,         # the timing board (BOARDS key): its lanes, from the next start of the GUI
        "gate_cal": default_gate_cal(), # the gate-delay table (Engineer > System > Gate delays, use_gate_cal)
        "scope": {"resource": "", "data_dir": "", "prefix": "nmr", "auto": True, "settings": {}},
    }
    # settings of the interlock (with the sensor Pico's link and log folder) and its "user" password, removed
    # 2026-10-01: load() drops them from an older file, so the next save() does not write them back
    OBSOLETE = ("min_period_s", "tx_duty_warn", "sensor_link", "software_sources", "log_dir", "user_pw")

    def __init__(self, path=None):
        self.path = path or CONFIG_PATH
        self.adopted_from, self.adopt_error = None, ""     # the default file only: PPG-10 settings copied over (or why not)
        if path is None:
            try:
                self.adopted_from = adopt_legacy_config(self.path)
            except OSError as ex:
                self.adopt_error = f"{LEGACY_CONFIG_PATH} could not be copied to {self.path} ({ex})"
        self.data = json.loads(json.dumps(self.DEFAULTS))
        self.data["salt"] = secrets.token_hex(8)
        for role, pw in DEFAULT_PASSWORDS.items():
            self.data[role + "_pw"] = self._hash(pw)
        self.load()

    def _hash(self, pw, salt=None):
        return hashlib.sha256(((salt or self.data["salt"]) + pw).encode()).hexdigest()

    def load(self):
        """Read the config file, or its .bak when the file itself cannot be read.  Returns True when settings were read.
        self.load_status tells the GUI what happened: "ok"; "missing" (no file yet, defaults in use); "restored" (the
        file was damaged and the backup was used); "damaged" (neither could be read: defaults in use, including the
        default password).  A damaged file is kept as .damaged; self.load_error holds the reason.  The OBSOLETE keys of
        an older file are dropped."""
        self.load_status, self.load_error = "ok", ""
        try:
            d = self._read(self.path)
        except FileNotFoundError:
            self.load_status = "missing"
            return False
        except (OSError, ValueError) as ex:
            self.load_error = f"{self.path} could not be read ({ex})"
            try:
                shutil.copyfile(self.path, self.path + ".damaged")
            except OSError:
                pass
            try:
                d = self._read(self.path + ".bak")
                self.load_status = "restored"
            except (OSError, ValueError):
                self.load_status = "damaged"
                return False
        for k, v in d.items():
            if k in self.OBSOLETE:
                continue
            if isinstance(self.data.get(k), dict) and isinstance(v, dict):
                self.data[k].update(v)
            else:
                self.data[k] = v
        return True

    @staticmethod
    def _read(path):
        with open(path, encoding="utf-8") as f:
            d = json.load(f)
        if not isinstance(d, dict):
            raise ValueError("not a JSON object")
        return d

    def save(self):
        """Write the file atomically: a temporary file, flushed to disk, renamed over the old one.  The old file is kept
        as .bak first, but only if it can be read, so a damaged file never replaces a good backup."""
        folder = os.path.dirname(self.path) or "."
        os.makedirs(folder, exist_ok=True)
        tmp = self.path + ".tmp"
        with open(tmp, "w", encoding="utf-8") as f:
            json.dump(self.data, f, indent=2)
            f.flush()
            os.fsync(f.fileno())
        try:
            self._read(self.path)
            shutil.copyfile(self.path, tmp + ".bak")
            os.replace(tmp + ".bak", self.path + ".bak")
        except (OSError, ValueError):
            pass
        os.replace(tmp, self.path)

    def check_password(self, role, pw):
        return secrets.compare_digest(self.data.get(role + "_pw", ""), self._hash(pw))

    def set_password(self, role, pw):
        if len(pw) < 4:
            raise ValueError("a password needs at least 4 characters")
        self.data[role + "_pw"] = self._hash(pw)
        self.save()

    def uses_default_password(self, role):
        return self.check_password(role, DEFAULT_PASSWORDS[role])

    def __getitem__(self, k):
        return self.data[k]

    def __setitem__(self, k, v):
        self.data[k] = v
