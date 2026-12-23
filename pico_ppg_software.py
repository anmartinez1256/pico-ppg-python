#!/usr/bin/env python3
"""
pico_ppg_software.py - Pico-PPG-Software (formerly PPG-10, ppg10_qt.py until 2026-10-21): the PICO NMR Pulse
Programmer GUI in Qt (PySide6; PyQt6 works as a fallback).

Sixteen output lines from a Raspberry Pi Pico 2 through two SN74ACT244 buffers: 0°, 90°, 180°, 270° phase
gates, TX, RX, FIX, VAR, TRIG, AUX and the six steps of the transmitter attenuators.  On the rev3 board the eight
gates (0° to VAR) are not TTL outputs: they drive the on-board -VSW switch driver (OUT J1-J8, /OUT J19-J26, 0 V or
-VSW); TRIG and AUX stay TTL on J9/J10.  The VER 2.0 board (Engineer > System > Timing board, or --board ver2) has
MIX, TX1, TX2, RX1, TRIG, RX2 on GP4..GP9, all TTL (J6 TX GATES, J5 RX GATES): MIX opens around every RF pulse as TX
does (new rows: 12us before, 7us after), TX1 comes on with every RF pulse by itself, a step turns TX1, TX2, RX1, TRIG and
RX2 on from a tick list, and there are no FIX / VAR path gates.  The board
is picked at start (use_board), before the tabs are built from it.

Window layout
  The title, centred; the Pico 2 panel (port / connect, outputs on/off, Query PICO command box) over the HP 8656B
  connection panel, with the Status panel beside the two (Pico, run, outputs, RF) and right of it
  View / Graph window, Run and Stop (Save… is on the Pulse sequence and Experiment tabs; scans, start, upload and
  open live inside each program tab).
  Tabs:  Pulse sequence  pulses timed from each other, attenuation per pulse, loops, phase cycling
         Experiment      a list of saved setup files that run one after the other
         Scope / Data    the DSOX2002A and the saved data
         Manual          per-output delay / width / pulses / interval, static levels (last, but it opens first)
  The code finds a tab by name (MainWindow.tab / show_tab), never by its place, so the order can change freely.
  The Manual and Pulse sequence tabs each carry their OWN period, scans, start mode, idle attenuation, HP 8656B
  frequency / level, demodulator audio-filter corners and receiver attenuation (RXATT, firmware 3.5; older firmware
  shows "not supported" and runs without it); Run applies the active tab's settings before starting.  In
  a sequence the VAR / FIX transmitter-path gates follow the attenuation: an RF pulse raises FIX at 0 dB, VAR
  otherwise (rev1 / VER 1.1), and only RF pulses switch the attenuators (ppg_core._att_levels has the rules).
  The timing diagram (bars over a time axis) sits beside the run settings on the Manual tab, full width below a
  grip on the Pulse sequence tab (its run settings and pulses above), and below the tabs on Experiment and Scope.  The log (Query PICO
  replies show there) is below the tabs on the Manual tab only.  The grips between them drag;
  View Controls / Balanced / Graph sets the split in one tap; Graph window moves the diagram into its own
  half-screen window with all 16 lines (closing it puts the diagram back).

Device I/O
  The timing Pico's background polls (its events and STATUS?) and all of the scope's I/O run on IOWorker threads, so a
  slow or silent device never holds up the window; GuiLink puts every exchange with the timing Pico under one lock.
  The commands that switch things stay on the GUI thread, in order: Run, Stop, OE, uploads, Query PICO, and the
  switch-off at Quit (and at a Stop after a lost link): RF off, STOP and OE 0 (MainWindow._make_safe; only what got
  through is shown as off).  A FAULT or a lost link switches the generator's RF off and stops the experiment
  (MainWindow._rf_off_after); nothing is latched.  An upload handles no other event, but a FAULT from the timing Pico
  is still read between its W lines (MainWindow._upload_watch): RF goes off at once and the upload ends before
  COMMIT.  A late reply (its command had timed out) is dropped wherever it is read, also as the answer to STATUS?
  (GuiLink.status), and logged as 'pico: late reply dropped: ...'.

Requires Python 3.8+, PySide6 (pip install PySide6) or PyQt6, and pyserial.
    python pico_ppg_software.py [--port /dev/cu.usbmodem1101] [--run] [--board rev1|ver2]
Keys: F5 = run, Esc = stop, F11 = full screen, Ctrl+Shift+E = Engineer window.  Diagram: wheel = zoom, drag = pan,
double-click = fit.  PPG_QT=pyqt6 forces PyQt6.  MANUAL.md section 5 describes the window, docs/CODE_MANUAL.pdf the code.
"""
import atexit, bisect, collections, contextlib, dataclasses, math, os, queue, re, sys, threading, time, traceback

QT_LIB = None
if os.environ.get("PPG_QT", "").lower() != "pyqt6":
    try:
        from PySide6 import QtCore, QtGui, QtWidgets
        from PySide6.QtCore import Qt, QTimer
        QT_LIB = "PySide6"
    except ImportError:
        pass
if QT_LIB is None:                                   # PyQt6: the apt package on a Raspberry Pi (python3-pyqt6)
    try:
        from PyQt6 import QtCore, QtGui, QtWidgets
        from PyQt6.QtCore import Qt, QTimer
        QT_LIB = "PyQt6"
    except ImportError as ex:
        sys.exit(f"No usable Qt binding for {sys.executable}: {ex}\n\n"
                 "Install one for this Python:\n"
                 "    python3 -m pip install PySide6 pyserial        (Mac / Windows / Linux)\n"
                 "    sudo apt install python3-pyqt6 python3-serial  (Raspberry Pi OS Bookworm)\n"
                 "If PyQt6 is installed but reports 'unknown location', reinstall it:\n"
                 "    python3 -m pip install --force-reinstall PyQt6")
Signal = QtCore.Signal if QT_LIB == "PySide6" else QtCore.pyqtSignal

import ppg_core as core
import hp8656b
import ltc20
import dsox
import transport

OUT = core.OUTPUTS                      # all 16 outputs (use_board sets these three for the board in use)
POUT = core.PULSE_OUTPUTS               # the ten pulse outputs
LINES = core.SEQ_LINE_KEYS              # the sequence tab's output boxes (VAR / FIX follow the attenuation)
ATT_COMBOS = core.atten_combinations()
ATT_LABELS = [lbl for _, lbl in ATT_COMBOS]
AUDIO_LABELS = [core.AUDIO_LABELS[k] for k in core.AUDIO_KEYS]
PHASE_CHOICES = ("—", "0", "90", "180", "270")     # one phase (one TX channel) per step: no cycles offered
APP_NAME = "PICO NMR Pulse Programmer"
CHECKED_BTN = "QPushButton:checked { background: #2d6cdf; color: white; font-weight: bold; }"
ATT_COLOR = "#5b7c99"
ATT_RGB = tuple(int(ATT_COLOR[i:i + 2], 16) for i in (1, 3, 5))     # the diagram shades it by dB
ORANGE = "#ff9f1a"
YELLOW = "#e6b800"                      # a state the GUI cannot vouch for: '? RF unknown', '? outputs unknown'
SEL_BG, ROW_BG = "#ffd27f", "#e6e6e6"
# The dark look (the Mac's Dark mode, or a dark desktop theme).  The platform's palette is followed as it is; the
# colours the GUI sets itself have a twin here that reads on a dark window: DARK_INK for text and lines, DARK_PAPER for
# the backgrounds they sit on (the graphs, the log, the step numbers).  In the light look nothing is swapped.
DARK_INK = {"#000": "#e6e6e6", "#1a1a1a": "#e6e6e6", "#223": "#e6e6e6", "#333": "#d0d0d0", "#444": "#c4c4c4",
            "#555": "#b4b4b4", "#666": "#a6a6a6", "#777": "#9a9a9a", "#888": "#8e8e8e", "#999": "#868686",
            "#1a7f1a": "#4cc35a", "#c00000": "#ff6b6b", "#b36b00": "#f0a030", "#1f4e9c": "#7aa7ff",
            "#c8c8c8": "#55585e", "#dcdcdc": "#3a3c41", "#e8e8e8": "#2e3035", "#ddd": "#3a3c41",
            "#8b0000": "#ff5c5c", "#008b8b": "#2ec4c4", "#8c564b": "#c99a8f", "#1f77b4": "#4da3e0",
            "#9467bd": "#b48ee0", "#5b7c99": "#8fb3d6"}
DARK_PAPER = {"white": "#1b1c1f", "#ffffff": "#1b1c1f", "#fafafa": "#1b1c1f", "#f5f5f5": "#232428",
              "#e6e6e6": "#3a3d42"}
_CSS_COLOR = re.compile(r"(background(?:-color)?|color|border[\w-]*)\s*:\s*([^;}]*)")


def dark_look():
    """True while the palette in use is dark (a dark window background)."""
    app = QtWidgets.QApplication.instance()
    return app is not None and app.palette().color(QtGui.QPalette.ColorRole.Window).lightness() < 128


def ink(color):
    """A colour for text or a line, as the look in use shows it (DARK_INK)."""
    return DARK_INK.get(color.lower(), color) if dark_look() else color


def paper(color):
    """A background colour, as the look in use shows it (DARK_PAPER)."""
    return DARK_PAPER.get(color.lower(), color) if dark_look() else color


def css_for_look(css):
    """A style sheet with its colours swapped for their dark twins in the dark look; unchanged in the light one."""
    if not dark_look():
        return css

    def one(m):
        table = DARK_PAPER if m.group(1).startswith("background") else DARK_INK
        val = re.sub(r"#[0-9a-fA-F]{3,6}\b|\bwhite\b", lambda c: table.get(c.group().lower(), c.group()), m.group(2))
        return f"{m.group(1)}: {val}"
    return _CSS_COLOR.sub(one, css)


def set_css(w, css):
    """setStyleSheet in the look in use; the sheet as written is kept, so restyle() can redo it in the other look."""
    w._css = css
    w.setStyleSheet(css_for_look(css))


def restyle(app):
    """The system appearance changed (light <-> dark): every style sheet set through set_css again, and everything
    drawn again (the graphs take ink() / paper() as they paint)."""
    for w in app.allWidgets():
        css = getattr(w, "_css", None)
        if css is not None:
            w.setStyleSheet(css_for_look(css))
        w.update()


# Spacing is a golden-ratio scale: each step is φ ≈ 1.618 times the one below (8 px × φ^n rounds to the Fibonacci
# numbers, so each step is also the sum of the two below it: 5 + 8 = 13).  Margins are one step wider than tall;
# table rows sit XXS apart, form rows XS, controls in a row S, panels M, groups of controls within one row L.
PHI = (1 + 5 ** 0.5) / 2
SP_XXS, SP_XS, SP_S, SP_M, SP_L, SP_XL = (round(8 * PHI ** n) for n in range(-3, 3))   # 2 3 5 8 13 21 px
# Type follows the same ratio: the 9 pt body × φ^(n/4) (four steps make one φ), rounded to whole points: FS_S for the
# diagram's axis and GPn labels, FS_M body, FS_L box titles and headings, FS_XL the window title (9 pt × φ).
FS_S, FS_M, FS_L, FS_XL = (round(9 * PHI ** (n / 4)) for n in (-1, 0, 1, 4))     # 8 9 10 15 pt
HEADING = f"font-size: {FS_L}pt; font-weight: 600;"     # group-box titles and the View / Control headings beside them
# A button is one body line (15 px: 9 pt on the Pi's 96 dpi screen) × φ tall, to the even pixel, so its text sits
# 4.5 px from top and bottom and φ times that (SP_M) from the sides; Run / Stop are half a golden step taller.
LINE_PX = 15
BTN_H = 2 * round(LINE_PX * PHI / 2)                     # 24 px
BTN_H_BIG = 2 * round(BTN_H * PHI ** 0.5 / 2)            # 30 px
BTN_MIN_H = BTN_H - 2 * SP_XS - 2                        # the style sheet's min-height: less SP_XS padding and 1 px frame
MARGINS = (SP_M, SP_S, SP_M, SP_S)                   # left, top, right, bottom of a panel, page or window
LOG_LINES = 5000                  # the log panel keeps the newest lines only (each line costs memory and relayout time)
ATT_CONFLICT = re.compile(r"The attenuator change for step (\d+).*? the RF pulse of step (\d+)")   # ppg_core's error text
INSPECT_KEEP = 256                # Experiment files whose check result MainWindow.exp_inspect keeps (a few hundred bytes each)
RUN_HOLD_MAX_S = 1.0              # a Run whose RUN is held up longer than this after the scope armed (a dialog opened
                                  # meanwhile) is cancelled: pulses never start long after the operator pressed Run
# the FAULT line that also means the timing Pico's run has ended (every FAULT means its outputs are already off)
FAULT_ENDED = re.compile(r"underrun after (\d+) of (\d+) passes")
# an HP-IB R2 / R3 code (RF off / on) in a raw command with the spaces taken out: at the start, after a unit or after a
# non-letter, so the R and digit of a value such as FR3MZ (3 MHz) are not taken for one
HP_RF_CODE = re.compile(r"(?:^|(?<=HZ)|(?<=KZ)|(?<=MZ)|(?<=DM)|(?<=MV)|(?<=UV)|(?<=DB)|(?<=PC)|(?<=[^A-Z]))R([23])(?![0-9.])")


def hp_rf_codes(cmd):
    """The RF switch codes in a raw HP-IB command, in order: True for R3 (on), False for R2 (off), None for an R3 that
    cannot be placed (after a code HP_RF_CODE does not know), so RF may be on.  The R of FR with a value (FR3MZ) is no
    code.  'FR 100 MZ R3' -> [True]; 'AM 30 PC R2' -> [False]; 'FR 300 MZ' -> []; 'XY 5 QQ R3' -> [None]."""
    s = re.sub(r"\s+", "", cmd.upper())
    codes = {m.start(): m.group(1) == "3" for m in HP_RF_CODE.finditer(s)}
    for m in re.finditer("R3", s):
        if s[m.start() - 1:m.start()] != "F":
            codes.setdefault(m.start(), None)
    return [codes[i] for i in sorted(codes)]


def att_display(text):
    """Setup text ('1+4', '' = keep) -> dropdown label."""
    t = str(text).strip()
    if not t or t.lower() in ("keep", "-", "—"):
        return "keep"
    try:
        return core.atten_label(core.parse_atten(t))
    except ValueError:
        return t


def att_value(label):
    """Dropdown label -> setup text ('1+4', '0', or '' for keep)."""
    if label.strip().lower() in ("", "keep"):
        return ""
    try:
        return core.atten_combo(core.parse_atten(label))
    except ValueError:
        return label


def audio_key(label):
    return core.AUDIO_KEYS[AUDIO_LABELS.index(label)] if label in AUDIO_LABELS else "10k"


def describe_audio(byte):
    # A clear EN bit is not "off": the D4 filter board VER 1.0 holds EN high (R46 / R50 not fitted), so the
    # channel stays on at its addressed corner; the note only says which EN bits are clear.
    i, q, ei, eq = core.audio_decode(byte)
    name = lambda k: core.AUDIO_LABELS[k].split("->")[1].strip() if k else "unused address"
    clear = " and ".join(c for c, e in (("I", ei), ("Q", eq)) if not e)
    note = f" (EN bit 0 on {clear}, ignored on D4 VER 1.0)" if clear else ""
    return f"I {name(i)}, Q {name(q)}{note}"


# The Combined Rx board VER 1.3 (Kirchhoff; Angel's decisions OD-32 and OD-11, 2026-10-21).  Its receive gate (RX_EN and
# LO_EN, from RX1 and RX2 on the VER 2.0 timing board's J5) closes 130-160 ns and opens 30-40 ns after the TTL edge, and
# its converter (LO = 160 - F MHz) folds a mirror of the line into the IF when F is near 80, 106.667 or 120 MHz.  The GUI
# only warns (rx_board_checks): nothing is refused.
RX_GATE_LEAD = 200e-9             # s: a receiver gate goes low at least this long before a transmit line or phase gate opens
RX_GATE_OPEN = 50e-9              # s: TRIG (the acquisition) goes high at least this long after a receiver gate opens
MIRROR_ZONES = ((80.0, 0.050, 0.225), (106.667, 0.033, 0.150), (120.0, 0.025, 0.113))   # MHz: centre, ± inner, ± outer


def rx_gate_keys():
    """The lanes that gate the Combined Rx board: RX1 (RX_EN) and RX2 (LO_EN, always at RX1's level) on the VER 2.0
    board's J5; rev1 / VER 1.1 has no J5, so its receiver gate RX (AUX is general-purpose there)."""
    return tuple(k for k in ("RX1", "RX2") if k in core.BIT) or tuple(core.BOARD.rx)


def rx_gate_warnings(comp):
    """The Combined Rx board's gate timing in a compiled program, at the pins (after any gate-delay compensation), its
    scans played in order and round again into the first: a receiver gate that goes low less than RX_GATE_LEAD before a
    transmit line or phase gate opens (RX2 also when it is still high then; the compiler warns about RX1 / RX), and
    TRIG less than RX_GATE_OPEN after a receiver gate goes high.  One warning of each kind, at its first place."""
    if comp is None or not comp.ok or not comp.scan_states:
        return []
    gates = [(k, core.BIT[k], core.NAME[k]) for k in rx_gate_keys()]
    opens = [(core.BIT[k], core.NAME[k]) for k in tuple(core.BOARD.tx) + core.PHASE_KEYS]   # named in this order
    trig = core.BIT.get("TRIG", 0)
    lead, settle = round(RX_GATE_LEAD * comp.fsys), round(RX_GATE_OPEN * comp.fsys)
    ft = lambda c: core.fmt_time(c / comp.fsys, 4)
    fell, rose, found = {}, {}, {}
    K, prev, t = len(comp.scan_states), comp.idle, 0
    for n, k in enumerate(list(range(K)) + [0]):          # the last scan runs into the first again (the next pass)
        ts = 0
        for pat, dur in comp.scan_states[k]:
            if n == K and ts > max(lead, settle):            # past the join: the rest of that scan was checked already
                break
            on, off = pat & ~prev, prev & ~pat
            where = f"t = {ft(ts)}{f', scan {k + 1}' if K > 1 else ''}"
            for key, b, _ in gates:
                if off & b:
                    fell[key] = t
                if on & b:
                    rose[key] = t
            tx = next((name for b, name in opens if on & b), None)
            for key, b, name in gates if tx else ():
                if pat & b:
                    if key not in core.BOARD.rx and "on" not in found:
                        found["on"] = (f"{name} is still on when {tx} opens ({where}): it gates the Rx board (LO_EN, at "
                                       f"RX1's level), so take it low at least 200 ns before transmit")
                elif key in fell and t - fell[key] < lead and "lead" not in found:
                    d = t - fell[key]
                    found["lead"] = (f"{name} goes low {f'only {ft(d)} before' if d else 'just as'} {tx} opens ({where}): "
                                     f"the Rx board's gate closes 130-160 ns after its edge, so take {name} low at least "
                                     f"200 ns before transmit")
            if on & trig and "open" not in found:
                for key, b, name in gates:
                    if pat & b and key in rose and t - rose[key] < settle:
                        d = t - rose[key]
                        found["open"] = (f"TRIG goes high {f'only {ft(d)} after' if d else 'together with'} {name} "
                                         f"({where}): the Rx board's gate opens 30-40 ns after its edge, so start TRIG "
                                         f"at least 50 ns later")
                        break
            prev, t, ts = pat, t + dur, ts + dur
    return [found[w] for w in ("lead", "on", "open") if w in found]


def mirror_text(freq_text):
    """(text, inner) for F (MHz, an HP 8656B box) in a mirror zone of the Rx board's converter (MIRROR_ZONES; inner:
    the mirror lands in the baseband), ('', False) outside them or for a box that holds no number."""
    try:
        f = float(str(freq_text).strip())
    except ValueError:
        return "", False
    for c, inner, outer in MIRROR_ZONES:
        for w, is_inner in ((inner, True), (outer, False)):
            if abs(f - c) <= w + 1e-9:                       # the zone's edge counts as inside
                near = f"F = {f:g} MHz is within ±{w * 1000:g} kHz of {c:g} MHz"
                if is_inner:
                    return (f"{near}: the Rx converter (LO = 160 - F) folds a mirror of the line into the ±100 kHz "
                            f"baseband; move F out of it, or use 4-step phase cycling (0/90/180/270, CYCLOPS) with the "
                            f"receiver following it"), True
                return (f"{near}: a mirror of the line reaches the Rx board's J13/J14 outside the ±100 kHz baseband "
                        f"(the D4 filter removes it)"), False
    return "", False


def rx_board_checks(comp, setup):
    """(warnings, notes) for the Combined Rx board: the gate timing (rx_gate_warnings) and the mirror zone of the tab's
    HP 8656B frequency (inner: a warning, outer: a note)."""
    sg = setup.tab_siggen()
    text, inner = mirror_text(sg.get("frequency_mhz", "") if isinstance(sg, dict) else "")
    warn = ([text] if inner else []) + rx_gate_warnings(comp)
    return warn, [text] if text and not inner else []


def hms(seconds):
    """Seconds as hh:mm:ss; the hours go past 24 (26:00:00), where strftime would start again at 00."""
    s = int(max(0, seconds))
    h, rest = divmod(s, 3600)
    return f"{h:02d}:{rest // 60:02d}:{rest % 60:02d}"


def clock_at(t):
    """A time.time() value as the wall-clock time, with the day in front when it is not today."""
    lt = time.localtime(t)
    today = time.strftime("%Y%m%d", lt) == time.strftime("%Y%m%d")
    return time.strftime("%H:%M:%S" if today else "%a %d %b  %H:%M:%S", lt)


def step_number(text):
    """The step number in an After or Loop to # field ('3', ' 03'), or None when it is not a plain whole number.
    isdecimal, not isdigit: '²' is a digit that int() refuses, and a hand-edited file must not crash the table."""
    t = str(text).strip()
    if not t.isdecimal():
        return None
    try:
        return int(t)
    except ValueError:                  # more digits than int() will convert
        return None


def write_text(path, text):
    """Write a text file whole or not at all: a temporary file beside it, then renamed over it.  OSError on failure
    (read-only stick, full disk, no permission), with the old file left as it was."""
    tmp = path + ".tmp"
    try:
        with open(tmp, "w", encoding="utf-8") as f:
            f.write(text)
        os.replace(tmp, path)
    except OSError:
        try:
            os.remove(tmp)
        except OSError:
            pass
        raise


@contextlib.contextmanager
def wait_cursor(busy=False):
    """The wait cursor while a blocking instrument call runs on the GUI thread (connecting can take seconds); busy: the
    arrow with a spinner, for a device job the window stays live through (wait_done)."""
    QtWidgets.QApplication.setOverrideCursor(QtGui.QCursor(Qt.CursorShape.BusyCursor if busy else Qt.CursorShape.WaitCursor))
    try:
        yield
    finally:
        QtWidgets.QApplication.restoreOverrideCursor()


# ---------------------------------------------------------------------------------------- device I/O off the GUI thread
def on_gui_thread():
    """True on the thread that runs the window (the main thread: main() and the tests make the QApplication there)."""
    return threading.current_thread() is threading.main_thread()


def wait_done(start, held=None):
    """start(then) begins something that calls then(value) later on the GUI thread (a device job); wait for it with the
    event loop going, so the window stays live meanwhile (timers, polls, Stop), under the busy cursor.  Returns the
    value, or None when the program quits first.  held (a dict) gets 'held': the seconds the wait went on after the
    value had come.  Nested event loops end last-in first-out, so a modal dialog opened meanwhile keeps this wait from
    returning until that dialog is closed."""
    box, loop = {}, QtCore.QEventLoop()

    def then(v=None):
        box["v"], box["t"] = v, time.monotonic()
        loop.quit()
    with wait_cursor(busy=True):
        start(then)
        if "v" not in box:
            loop.exec()
    if held is not None:
        held["held"] = time.monotonic() - box["t"] if "t" in box else 0.0
    return box.get("v")


class IOCancelled(Exception):
    """A device job that never ran: its thread was stopped first (Quit)."""


_IO_WORKERS = []                        # every IOWorker not yet stopped, for the exit handler


class IOWorker(QtCore.QThread):
    """A thread for blocking device I/O, so a slow or silent instrument never holds up the window: the timing Pico's
    background polls ('poll') and all of the scope's I/O ('scope').  Jobs run one at a time in the order submitted.  A
    job touches only its driver, never a widget, and returns plain data; its callback then(result, exception) runs on
    the GUI thread (the job_done signal is queued there).  submit, call and stop are for the GUI thread."""
    job_done = Signal()

    def __init__(self, name):
        super().__init__()
        self.setObjectName(name)
        self.stopping = False
        self._jobs, self._results, self._then, self._n = queue.Queue(), queue.Queue(), {}, 0
        self.job_done.connect(self._deliver)
        _IO_WORKERS.append(self)
        self.start()

    def run(self):                                   # the device thread
        while True:
            job = self._jobs.get()
            if job is None:
                return
            n, fn, a = job
            try:
                r, ex = fn(*a), None
            except Exception as e:                   # handed to the callback: nothing escapes this thread
                r, ex = None, e
            self._results.put((n, r, ex))
            self.job_done.emit()

    def submit(self, fn, *a, then=None):
        """Queue fn(*a); then(result, exception) runs on the GUI thread when it is done.  Returns the job number."""
        self._n += 1
        n = self._n
        self._then[n] = then
        if self.stopping:                            # it would never run: cancelled from the event loop (only this job:
            QTimer.singleShot(0, lambda: self._cancel(n))    # one still running gets its own result)
        else:
            self._jobs.put((n, fn, a))
        return n

    def busy(self):
        return bool(self._then)

    def _deliver(self):
        while True:
            try:
                n, r, ex = self._results.get_nowait()
            except queue.Empty:
                return
            then = self._then.pop(n, None)
            if then is not None:
                then(r, ex)

    def _cancel(self, n):
        then = self._then.pop(n, None)
        if then is not None:
            then(None, IOCancelled("the device thread was stopped"))

    def _cancel_rest(self):
        for n in list(self._then):
            self._cancel(n)

    def call(self, fn, *a, held=None):
        """fn(*a) on this thread, waited for with the window live (wait_done; held as there).  Returns (result,
        exception)."""
        r = wait_done(lambda then: self.submit(fn, *a, then=lambda res, ex: then((res, ex))), held)
        return r if r is not None else (None, IOCancelled("the program is closing"))

    def stop(self, wait_s, deliver=True):
        """End the thread once the job it has is done (device timeouts bound it).  True when it has ended: then the
        results still due are delivered (deliver) and every job that never ran gets IOCancelled."""
        if not self.stopping:
            self.stopping = True
            self._jobs.put(None)
        if not self.wait(max(0, int(wait_s * 1000))):
            return False
        if deliver:
            self._deliver()
            self._cancel_rest()
        if self in _IO_WORKERS:
            _IO_WORKERS.remove(self)
        return True


def _stop_io_workers():
    """At exit: end every device thread first (Qt aborts the process when a running QThread is destroyed)."""
    for wk in list(_IO_WORKERS):
        if not wk.stop(30, deliver=False):
            sys.stderr.write(f"{APP_NAME}: the {wk.objectName()} thread did not end; exiting anyway\n")
            sys.stderr.flush()
            os._exit(1)


atexit.register(_stop_io_workers)


class GuiLink(core.PicoLink):
    """The timing Pico's link as the GUI uses it from two threads: the GUI thread's commands (Run, Stop, OE, upload, Query
    PICO, the switch-off's STOP and OE 0) and the poll thread's event reads and STATUS? (background_poll).  Every exchange
    holds one lock, so the two never interleave on the port.  gen changes on every open and close (a poll read on an
    earlier connection is not news); epoch counts the commands sent (a STATUS? read before a later command is out of
    date).  The protocol is PicoLink's, unchanged."""
    LOCK_WAIT = 5.0                     # s a GUI-thread command waits for the port (a poll holds it for POLL_TIMEOUT at most)
    POLL_LOCK_WAIT = 0.5                # s a poll waits for it (an upload holds it for seconds): then the next tick asks again

    def __init__(self, log=None):
        super().__init__(log=log)
        self.lock = threading.RLock()
        self.gen = self.epoch = 0

    @contextlib.contextmanager
    def held(self, wait=None):
        if not self.lock.acquire(timeout=self.LOCK_WAIT if wait is None else wait):
            raise core.LinkError("the link to the timing Pico is busy: a background poll has not let go of it")
        try:
            yield
        finally:
            self.lock.release()

    def open(self, port):
        with self.lock:
            return super().open(port)

    def close(self):
        with self.lock:
            super().close()
            self.gen += 1

    def cmd(self, line, timeout=2.0):
        with self.held():
            self.epoch += 1
            return super().cmd(line, timeout)

    def upload(self, comp, progress=None):
        with self.held():
            self.epoch += 1
            return super().upload(comp, progress)

    def poll_events(self):
        with self.held():
            return super().poll_events()

    def status(self, timeout=2.0):
        """STATUS? as PicoLink.status, but only a STATUS? reply counts.  PicoLink.cmd pairs the first OK line with the
        command, so after a command that timed out (the switch-off's STOP and OE 0 wait POLL_TIMEOUT only) its late
        reply, such as 'OK oe=0', can come first; taken as STATUS? it would show the Pico idle with its outputs off.  A
        reply without running= and oe= (every firmware sends both) is dropped and STATUS? asked once more; a second one
        raises LinkError (no reply this time)."""
        with self.held():
            for _ in range(2):
                r = self.cmd("STATUS?", timeout)
                st = dict(kv.split("=", 1) for kv in r.split() if "=" in kv)
                if {"running", "oe"} <= st.keys():
                    return st
                self.log(f"late reply dropped: OK {r} (it came in answer to STATUS?)")
        raise core.LinkError(f"no STATUS? reply (another command's late reply came instead: OK {r})")

    def take_faults(self):
        """The FAULT lines that have come in, taken out of the events; the other events stay queued for the poll, in
        order.  Used between an upload's W lines: the firmware never answers a W line, so whatever arrives then is an
        event (or a late reply, which _drain drops as always)."""
        with self.held():
            if self.ser is None:
                return []
            self._drain()
            faults = [e for e in self.events if e.startswith("FAULT")]
            if faults:
                self.events = [e for e in self.events if not e.startswith("FAULT")]
            return faults

    def write_line(self, line):
        """A line that gets no reply (Query PICO's W lines)."""
        with self.held():
            if self.ser is None:
                raise core.LinkError("not connected")
            self.epoch += 1
            self.ser.write((line + "\n").encode())

    def background_poll(self, gen, want_status):
        """On the poll thread; touches no widget.  The events that came in and, when want_status, STATUS? with the short
        core.POLL_TIMEOUT, as a dict; errors are returned, not raised.  busy: the port was not free within
        POLL_LOCK_WAIT, or the connection gen has gone (closed or opened again) - nothing was read."""
        out = {"gen": gen, "asked": want_status, "events": [], "status": None, "error": None, "epoch": None, "busy": False}
        if not self.lock.acquire(timeout=self.POLL_LOCK_WAIT):
            out["busy"] = True
            return out
        try:
            if gen != self.gen or self.ser is None:
                out["busy"] = True
                return out
            try:
                out["events"] = self.poll_events()
                if want_status:
                    out["status"] = self.status(core.POLL_TIMEOUT)
            except Exception as ex:             # OSError / LinkLost: the link is gone; LinkError: no reply this time
                out["error"] = ex
            out["epoch"] = self.epoch
        finally:
            self.lock.release()
        return out


# ---------------------------------------------------------------------------------------- small widget helpers
def mklabel(text, color=None, bold=False, size=None):
    w = QtWidgets.QLabel(text)
    style = []
    if color:
        style.append(f"color: {color}")
    if bold:
        style.append("font-weight: bold")
    if size:
        style.append(f"font-size: {size}pt")
    if style:
        set_css(w, "; ".join(style))
    return w


def mkcombo(values, current=None, editable=False, width=None):
    c = QtWidgets.QComboBox()
    c.addItems(list(values))
    c.setEditable(editable)
    if current is not None:
        c.setCurrentText(current)
    if width:
        c.setFixedWidth(width)
    return c


def mkedit(text="", width=None):
    e = QtWidgets.QLineEdit(text)
    if width:
        e.setFixedWidth(width)
    return e


def add_gap(lay, px):
    """Make the gap before the next item of a box layout px wide (the layout adds its own spacing to a spacer)."""
    lay.addSpacing(max(0, px - lay.spacing()))


def hbox(*widgets, spacing=SP_S, stretch_last=False):
    """A QWidget with the given widgets in a row.  Strings become labels; None becomes a stretch; a number n
    makes the gap before the next widget n px wide (SP_L between groups of controls)."""
    w = QtWidgets.QWidget()
    lay = QtWidgets.QHBoxLayout(w)
    lay.setContentsMargins(0, 0, 0, 0)
    lay.setSpacing(spacing)
    for x in widgets:
        if x is None:
            lay.addStretch(1)
        elif isinstance(x, int):
            add_gap(lay, x)
        elif isinstance(x, str):
            lay.addWidget(QtWidgets.QLabel(x))
        else:
            lay.addWidget(x)
    if stretch_last:
        lay.addStretch(1)
    return w


def same_width(*buttons):
    """Buttons of one row or group as wide as the widest of them, so the group reads as one set (never narrower)."""
    for b in buttons:
        b.ensurePolished()
    wd = max(b.sizeHint().width() for b in buttons)
    for b in buttons:
        b.setMinimumWidth(max(wd, b.minimumWidth()))


def big_button(b):
    """Run / Stop: BTN_H_BIG tall.  A style sheet height, since the app style sheet's min-height wins over
    setFixedHeight when the button is polished."""
    set_css(b, f"min-height: {BTN_H_BIG - 2 * SP_XS - 2}px;")


def set_text_quiet(widget, text):
    """Change a widget's text without emitting edit signals."""
    widget.blockSignals(True)
    try:
        if isinstance(widget, QtWidgets.QComboBox):
            widget.setCurrentText(text)
        else:
            widget.setText(text)
    finally:
        widget.blockSignals(False)


class ElideLabel(QtWidgets.QLabel):
    """One-line label that shortens its text with '…' when space is short instead of widening the window
    past the screen; hovering shows the whole text."""
    def __init__(self, text=""):
        super().__init__()
        self._full = ""
        self.setText(text)

    def setText(self, text):
        self._full = text
        self.setToolTip(text)
        self._elide()
        self.updateGeometry()

    def text(self):
        return self._full

    def sizeHint(self):
        return QtCore.QSize(self.fontMetrics().horizontalAdvance(self._full) + 6, super().sizeHint().height())

    def minimumSizeHint(self):
        return QtCore.QSize(40, super().minimumSizeHint().height())

    def resizeEvent(self, ev):
        super().resizeEvent(ev)
        self._elide()

    def _elide(self):
        super().setText(self.fontMetrics().elidedText(self._full, Qt.TextElideMode.ElideRight, self.width()))


class TickCombo(QtWidgets.QComboBox):
    """A step's Outputs box when the board has more lines than one list of combinations shows well (VER 2.0: TX1, TX2,
    RX1, TRIG, RX2 make 32; owner 2026-10-16): its list has a tick per line and stays open while you tick.  Closed it
    shows the ticked lines as 'TX1 + RX1' ('—' for none; shortened with '…' when narrow).  currentText() and
    setCurrentText() use that text, so set_text_quiet and the table's get() treat it as the plain box, and
    currentTextChanged fires on each tick as the plain box's does on a pick.  Lines are matched by name."""

    def __init__(self, keys, text="—", width=None):
        super().__init__()
        self._text, self._bulk = "—", False
        model = QtGui.QStandardItemModel(self)
        for k in keys:
            it = QtGui.QStandardItem(core.NAME[k])
            it.setFlags(Qt.ItemFlag.ItemIsEnabled | Qt.ItemFlag.ItemIsUserCheckable)
            it.setCheckState(Qt.CheckState.Unchecked)
            model.appendRow(it)
        self.setModel(model)
        self.setItemDelegate(QtWidgets.QStyledItemDelegate(self))     # draws the ticks (the combo's own menu look does not)
        model.itemChanged.connect(self._ticked)
        self.view().viewport().installEventFilter(self)
        if width:
            self.setFixedWidth(width)
        self.setCurrentText(text)

    def eventFilter(self, obj, ev):
        """A click on a line ticks or unticks it and keeps the list open (the plain box would pick it and close)."""
        if obj is self.view().viewport() and ev.type() == QtCore.QEvent.Type.MouseButtonRelease:
            idx = self.view().indexAt(ev.position().toPoint())
            if idx.isValid():
                it = self.model().itemFromIndex(idx)
                it.setCheckState(Qt.CheckState.Unchecked if it.checkState() == Qt.CheckState.Checked
                                 else Qt.CheckState.Checked)
            return True
        return super().eventFilter(obj, ev)

    def wheelEvent(self, ev):
        ev.ignore()                              # the wheel scrolls the step table, not this box

    def _ticked(self, *a):
        if self._bulk:
            return
        m = self.model()
        text = " + ".join(m.item(r).text() for r in range(m.rowCount())
                          if m.item(r).checkState() == Qt.CheckState.Checked) or "—"
        if text != self._text:
            self._text = text
            self.update()
            self.currentTextChanged.emit(text)

    def currentText(self):
        return self._text

    def setCurrentText(self, text):
        """Tick the lines text names ('TX1 + RX1'; '—' or '' for none) and untick the others."""
        want = {t.strip() for t in str(text).split("+")}
        m = self.model()
        self._bulk = True
        try:
            for r in range(m.rowCount()):
                m.item(r).setCheckState(Qt.CheckState.Checked if m.item(r).text() in want else Qt.CheckState.Unchecked)
        finally:
            self._bulk = False
        self._ticked()

    def paintEvent(self, ev):
        p = QtWidgets.QStylePainter(self)
        opt = QtWidgets.QStyleOptionComboBox()
        self.initStyleOption(opt)
        field = self.style().subControlRect(QtWidgets.QStyle.ComplexControl.CC_ComboBox, opt,
                                            QtWidgets.QStyle.SubControl.SC_ComboBoxEditField, self)
        opt.currentText = self.fontMetrics().elidedText(self._text, Qt.TextElideMode.ElideRight, field.width())
        p.drawComplexControl(QtWidgets.QStyle.ComplexControl.CC_ComboBox, opt)
        p.drawControl(QtWidgets.QStyle.ControlElement.CE_ComboBoxLabel, opt)


class StatusChip(QtWidgets.QLabel):
    """A rounded badge in the title bar; set() restyles only when the text or colour changes (it runs every tick)."""
    STYLES = {"ok": ("#ffffff", "#2ca02c"), "off": ("#ffffff", "#8a8a8a"), "on": ("#1a1a1a", ORANGE),
              "warn": ("#1a1a1a", YELLOW), "live": ("#ffffff", "#d62728"),     # live: RF on
              "ready": ("#1a1a1a", "#ffe066")}                                 # ready: connected, output off

    def __init__(self):
        super().__init__()
        self._key = None
        self.setAlignment(Qt.AlignmentFlag.AlignCenter)
        self.setMinimumWidth(90)

    def set(self, text, style, tip=""):
        if (text, style, tip) == self._key:
            return
        self._key = (text, style, tip)
        fg, bg = self.STYLES[style]
        self.setText(text)
        self.setToolTip(tip)
        self.setStyleSheet(f"color: {fg}; background: {bg}; border-radius: {SP_S}px; padding: {SP_XS}px {SP_M}px; font-weight: bold;")


class GraphWindow(QtWidgets.QWidget):
    """The timing diagram in its own window, half the screen; closing it docks the diagram back.  A Dialog-type
    window floats over the fullscreen main window (a plain Window gets its own fullscreen Space on macOS)."""
    def __init__(self, app, panel):
        super().__init__(app, Qt.WindowType.Dialog | Qt.WindowType.WindowMinMaxButtonsHint
                         | Qt.WindowType.WindowCloseButtonHint)
        self.app = app
        self.setAttribute(Qt.WidgetAttribute.WA_DeleteOnClose)
        self.setWindowTitle(f"{APP_NAME}  -  timing diagram, all channels")
        lay = QtWidgets.QVBoxLayout(self)
        lay.setContentsMargins(*MARGINS)
        lay.addWidget(panel)
        QtGui.QShortcut(QtGui.QKeySequence("F5"), self, activated=app.run)
        QtGui.QShortcut(QtGui.QKeySequence("Escape"), self, activated=app.stop)

    def place(self):
        """Bottom half of the screen, full width, title bar included."""
        ag = self.screen().availableGeometry()
        fg, g = self.frameGeometry(), self.geometry()
        self.resize(ag.width() - (fg.width() - g.width()), ag.height() // 2 - (fg.height() - g.height()))
        self.move(ag.x(), ag.y() + ag.height() - ag.height() // 2)

    def closeEvent(self, ev):
        self.app.dock_graph()
        ev.accept()


def scroll_page(widget):
    """A tab page that scrolls when its pane is dragged smaller than the page, so the splitter can give the
    diagram the room instead of stopping at the page's minimum height."""
    sa = QtWidgets.QScrollArea()
    sa.setWidgetResizable(True)
    sa.setFrameShape(QtWidgets.QFrame.Shape.NoFrame)
    sa.setWidget(widget)
    return sa


class GripHandle(QtWidgets.QSplitterHandle):
    """A finger-sized splitter bar with a grip in the middle; darker while touched or hovered."""
    def __init__(self, orientation, parent):
        super().__init__(orientation, parent)
        self.setAttribute(Qt.WidgetAttribute.WA_Hover)
        self._down = False

    def mousePressEvent(self, ev):
        self._down = True
        self.update()
        super().mousePressEvent(ev)

    def mouseReleaseEvent(self, ev):
        self._down = False
        self.update()
        super().mouseReleaseEvent(ev)

    def event(self, ev):
        if ev.type() in (QtCore.QEvent.Type.HoverEnter, QtCore.QEvent.Type.HoverLeave):
            self.update()
        return super().event(ev)

    def paintEvent(self, ev):
        p = QtGui.QPainter(self)
        p.setRenderHint(QtGui.QPainter.RenderHint.Antialiasing)
        pal = self.palette()
        hot = self._down or self.underMouse()
        r = QtCore.QRectF(self.rect()).adjusted(SP_XXS, SP_S, -SP_XXS, -SP_S)
        p.setPen(Qt.PenStyle.NoPen)
        p.setBrush(pal.color(QtGui.QPalette.ColorRole.Mid if hot else QtGui.QPalette.ColorRole.Button))
        p.drawRoundedRect(r, SP_S, SP_S)
        pen = QtGui.QPen(pal.color(QtGui.QPalette.ColorRole.Highlight if hot else QtGui.QPalette.ColorRole.Dark), 2)
        pen.setCapStyle(Qt.PenCapStyle.RoundCap)
        p.setPen(pen)
        c = r.center()
        for dy in (-SP_XS, 0, SP_XS):
            p.drawLine(QtCore.QPointF(c.x() - 30, c.y() + dy), QtCore.QPointF(c.x() + 30, c.y() + dy))


class GripSplitter(QtWidgets.QSplitter):
    """QSplitter with GripHandle bars, wide enough to drag with a finger on the touch screen."""
    def __init__(self, orientation, parent=None):
        super().__init__(orientation, parent)
        self.setHandleWidth(SP_XL)

    def createHandle(self):
        return GripHandle(self.orientation(), self)


# ====================================================================================== per-tab run settings
class TabSettings(QtWidgets.QGroupBox):
    """Period, HP 8656B frequency / level, demodulator audio-filter corners and receiver attenuation that belong to ONE
    tab.  Run applies the RF, filter and receiver-attenuator settings of the active tab before starting."""

    def __init__(self, app, mode):
        """The settings stacked in a narrow column on the left of the tab, with the pulse graph (Manual) or the
        pulses (Pulse sequence) beside it."""
        super().__init__(f"Run settings of this tab ({'Manual' if mode == 'manual' else 'Pulse sequence'})")
        self.app = app
        lay = QtWidgets.QGridLayout(self)
        lay.setContentsMargins(*MARGINS)
        lay.setHorizontalSpacing(SP_M)
        lay.setVerticalSpacing(SP_XS)
        self.period = mkedit("3 s", 80)
        self.scans = mkedit("1", 55)
        self.r_int, self.r_ext = QtWidgets.QRadioButton("internal"), QtWidgets.QRadioButton("ext. trig GP17")
        self.r_int.setChecked(True)
        self.btn_up = QtWidgets.QPushButton("Upload")
        self.btn_up.clicked.connect(app.upload)
        self.btn_open = QtWidgets.QPushButton("Open…")
        self.btn_open.clicked.connect(app.open)
        self.scans.textChanged.connect(app.on_edit)
        self.r_int.toggled.connect(app.on_edit)
        self.freq, self.level = mkedit("", 90), mkedit("", 60)
        self.btn_rf = QtWidgets.QPushButton("Apply" if mode == "manual" else "Apply to HP 8656B")
        self.btn_rf.setToolTip("send this tab's frequency and level to the HP 8656B now (Run sends them too)")
        self.btn_rf.clicked.connect(self.apply_rf)
        self.aud_i, self.aud_q = mkcombo(AUDIO_LABELS, AUDIO_LABELS[2]), mkcombo(AUDIO_LABELS, AUDIO_LABELS[2])
        self.link = QtWidgets.QCheckBox("I and Q linked")
        self.link.setChecked(True)
        self.link.setMinimumWidth(self.link.sizeHint().width() + 12)   # the compact style's spacing clips the text otherwise
        self.btn_aud = QtWidgets.QPushButton("Apply filter")
        self.btn_aud.clicked.connect(self.apply_audio)
        self.aud_lbl = ElideLabel("")
        set_css(self.aud_lbl, "color: #888")
        for w in (self.period, self.freq, self.level):
            w.textChanged.connect(app.on_edit)
        self.freq.textChanged.connect(self.show_mirror)
        self.aud_i.currentTextChanged.connect(self._linked)
        self.aud_q.currentTextChanged.connect(app.on_edit)
        self.link.toggled.connect(self._linked)
        # receiver attenuators (a second ZFAT-124 + ZFAT-51020 pair on the audio filter's shift-register chain): one
        # setting for the whole run, like the filter; Apply sends it now, Run sends it when the Pico holds another
        self.rx_att = mkcombo(ATT_LABELS, ATT_LABELS[0])  # 0 dB, the firmware's boot value
        # narrower than its longest label, so Apply and the Pico readback share its row (one row: the Sequence tab's View
        # needs the height for its graph): the total dB leads every label, and the open list is as wide as the labels
        full_w = self.rx_att.sizeHint().width()
        self.rx_att.setSizeAdjustPolicy(QtWidgets.QComboBox.SizeAdjustPolicy.AdjustToMinimumContentsLengthWithIcon)
        self.rx_att.setMinimumContentsLength(6)           # about "15 dB (5+": the total dB always shows
        self.rx_att.view().setMinimumWidth(full_w)
        self.rx_att.currentTextChanged.connect(app.on_edit)
        self.rx_att.setToolTip("receiver attenuation for the whole run (Rx Att 1, 2, 4, 5, 10, 20 dB steps, 0-42 dB); "
                               "Run applies it with the audio filter")
        self.btn_rx = QtWidgets.QPushButton("Apply")
        self.btn_rx.setToolTip("send this tab's receiver attenuation to the Pico now (RXATT; Run sends it too)")
        self.btn_rx.clicked.connect(self.apply_rx_att)
        self.rx_lbl = ElideLabel("")
        set_css(self.rx_lbl, "color: #888")
        # LTC-20 temperature (the panel on the Experiment tab): this tab's set point and hold time; Run sends the set
        # point and waits until the reading has been within the tolerance for the hold time, then starts the pulses
        self.t_sp, self.t_tol, self.t_hold = mkedit("", 45), mkedit("", 34), mkedit("", 36)
        self.t_sp.setToolTip(f"LTC-20 set point in K ({ltc20.SETPOINT_MIN_K:g} - {ltc20.SETPOINT_MAX_K:g}) for this tab; "
                             f"empty: Run leaves the temperature as it is")
        self.t_tol.setToolTip("tolerance in K: the reading must stay within ± this of the set point for the hold time "
                              "before Run starts the pulses (empty: the Temperature panel's default ±)")
        self.t_tol.setPlaceholderText("±")
        self.t_hold.setToolTip("hold time: how long the reading must stay within ± the tolerance before Run starts the "
                               "pulses; a bare number is minutes, empty is 0")
        self.t_hold.setPlaceholderText("hold")
        for w in (self.t_sp, self.t_tol, self.t_hold):
            w.textChanged.connect(app.on_edit)
        self.btn_t = QtWidgets.QPushButton("Apply temp.")
        self.btn_t.setToolTip("send this tab's set point to the LTC-20 now (Run sends it too, then waits for it)")
        self.btn_t.clicked.connect(self.apply_temp)
        self.t_lbl = ElideLabel("")                       # the LTC-20 reading, coloured against this tab's set point
        set_css(self.t_lbl, "color: #888")
        self.t_lbl.setSizePolicy(QtWidgets.QSizePolicy.Policy.Ignored, QtWidgets.QSizePolicy.Policy.Preferred)
        # one low row (the attenuator lead's 19 px), its Apply beside the HP 8656B's: the Pulse sequence tab's graph needs
        # the height (test_qt: its page must not scroll)
        t_row = hbox(self.t_sp, "K  ±", self.t_tol, "K", self.t_hold, "min", self.t_lbl)
        t_row.layout().setStretchFactor(self.t_lbl, 1)
        t_row.setFixedHeight(19)
        # transmitter: idle attenuation (both tabs), attenuator lead and the TX / path gate trims (sequence tab)
        self.att_idle = mkcombo(ATT_LABELS, ATT_LABELS[0])
        self.att_idle.currentTextChanged.connect(app.on_edit)
        self.att_idle.setToolTip("transmitter attenuation between scans and when stopped")
        self.trims = {}
        self.period.setToolTip("period = scan repetition; with an external trigger the hold-off")
        # a long "(differs: …)" note elides instead of widening the column (and narrowing the graph beside it)
        self.aud_lbl.setSizePolicy(QtWidgets.QSizePolicy.Policy.Ignored, QtWidgets.QSizePolicy.Policy.Preferred)
        aud_row = hbox(self.btn_aud, self.aud_lbl)
        aud_row.layout().setStretchFactor(self.aud_lbl, 1)
        self.rx_lbl.setSizePolicy(QtWidgets.QSizePolicy.Policy.Ignored, QtWidgets.QSizePolicy.Policy.Preferred)
        rx_row = hbox(self.rx_att, self.btn_rx, self.rx_lbl)
        rx_row.layout().setStretchFactor(self.rx_lbl, 1)
        # Upload / Open… here on the Manual tab; the Pulse sequence tab has them in its Pulses toolbar (SequenceTab)
        up_row = hbox(self.btn_up, self.btn_open, stretch_last=True) if mode == "manual" else None
        if up_row:
            same_width(self.btn_up, self.btn_open)
        q_row = hbox(self.aud_q, stretch_last=True)
        rows = (("Period", hbox(self.period, SP_L, "Scans (0 = ∞)", self.scans, stretch_last=True)),
                ("Start", hbox(self.r_int, self.r_ext, stretch_last=True)),
                *((("", up_row),) if up_row else ()),
                ("HP 8656B", hbox(self.freq, "MHz", SP_L, self.level, "dBm", stretch_last=True)),
                ("Temperature", t_row),
                ("", hbox(self.btn_rf, self.btn_t, stretch_last=True)),
                ("Audio filter", hbox(self.link, stretch_last=True)),    # own row: keeps the column narrow for the pulse graph
                ("I", hbox(self.aud_i, stretch_last=True)),
                ("Q", q_row),
                ("", aud_row),
                ("Receiver att.", rx_row),
                ("Transmitter Idle", hbox(self.att_idle, stretch_last=True)))
        if mode == "sequence":                             # attenuator lead; the TX and FIX/VAR trims are per pulse, in the table
            e = mkedit(core.Setup.att_lead, 55)               # ppg_core's start value ("0")
            e.textChanged.connect(app.on_edit)
            trims = (f"{core.NAME[core.BOARD.tx_gate]} and FIX/VAR trims" if core.BOARD.paths
                     else f"{core.NAME[core.BOARD.tx_gate]} lead and lag")       # VER 2.0: MIX, no path gates
            e.setToolTip(f"a pulse's attenuation switches this long before it (ZFAT: 15 µs max, so 15 µs or more); {trims} are per pulse, in the table")
            self.trims["att_lead"] = e
            lead_row = hbox(e, stretch_last=True)
            lead_row.setFixedHeight(19)
            rows += (("Attenuator lead", lead_row),)
        else:                                              # the Graph window button's twin (the main one is in the diagram's header)
            g = self.btn_graph = QtWidgets.QPushButton(app.btn_graph.text())
            g.setCheckable(True)
            set_css(g, CHECKED_BTN)
            g.setToolTip(app.btn_graph.toolTip())
            g.setMinimumWidth(app.btn_graph.minimumWidth())
            g.toggled.connect(app.btn_graph.setChecked)
            app.btn_graph.toggled.connect(g.setChecked)
            rows += (("", hbox(g, stretch_last=True)),)
        label_w = {id(up_row): 64, id(q_row): 44, id(aud_row): 81}     # narrower labels beside Upload, Q and Apply filter
        for r, (label, w) in enumerate(rows):
            lbl = QtWidgets.QLabel(label)
            if id(w) in label_w:
                lbl.setFixedWidth(label_w[id(w)])
            lay.addWidget(lbl, r, 0)
            lay.addWidget(w, r, 1)
        lay.setRowStretch(len(rows), 1)                   # an empty row under the last one takes the slack
        self._linked()

    def _linked(self, *a):
        if self.link.isChecked():
            if self.aud_q.currentText() != self.aud_i.currentText():
                set_text_quiet(self.aud_q, self.aud_i.currentText())
            self.aud_q.setEnabled(False)
        else:
            self.aud_q.setEnabled(True)
        self.app.on_edit()

    # --- values --------------------------------------------------------------------------------
    def get_siggen(self):
        return {"frequency_mhz": self.freq.text(), "level_dbm": self.level.text(), "rf_on": self.app.siggen.rf_on()}

    def get_audio(self):
        return {"i": audio_key(self.aud_i.currentText()), "q": audio_key(self.aud_q.currentText()), "link": self.link.isChecked()}

    def audio_byte(self):
        a = self.get_audio()
        return core.audio_byte(a["i"], a["q"])

    def get_rx_att(self):
        """Setup text of the receiver attenuation ('1+4', '0')."""
        return att_value(self.rx_att.currentText()) or "0"

    def get_temp(self):
        return {"setpoint_k": self.t_sp.text().strip(), "tolerance_k": self.t_tol.text().strip(),
                "hold": self.t_hold.text().strip()}

    def temp_target(self):
        """(K, hold s, tolerance K or None for the panel's default) of this tab's temperature, None when it sets none;
        ValueError for a bad value (the set point is also checked against the LTC-20 range)."""
        k = core.parse_temperature(self.t_sp.text(), "set point")
        if k is None:
            return None
        return (ltc20.check_setpoint(k), core.parse_hold(self.t_hold.text(), "hold"),
                core.parse_tolerance(self.t_tol.text()))

    def rx_att_byte(self):
        return core.rx_att_byte(self.rx_att.currentText())

    def set_run(self, scans, trigger, att_idle, trims):
        set_text_quiet(self.scans, scans)
        (self.r_ext if str(trigger).startswith("ext") else self.r_int).setChecked(True)
        idle = att_display(att_idle)
        set_text_quiet(self.att_idle, idle if idle != "keep" else ATT_LABELS[0])
        for k, e in self.trims.items():
            set_text_quiet(e, str(trims.get(k, e.text())))

    def trigger(self):
        return "external" if self.r_ext.isChecked() else "internal"

    def set_values(self, period, siggen, audio, rx_att="0", temp=None):
        set_text_quiet(self.period, period)
        temp = temp or core.default_temp()
        set_text_quiet(self.t_sp, str(temp.get("setpoint_k", "")))
        set_text_quiet(self.t_tol, str(temp.get("tolerance_k", "")))
        set_text_quiet(self.t_hold, str(temp.get("hold", "")))
        try:
            rx = core.rx_att_label(core.rx_att_byte(rx_att))
        except ValueError:                                 # not a combination ('9'): 0 dB, never the value shown before
            rx = ATT_LABELS[0]
            self.app.log(f"receiver attenuation '{rx_att}' is not an attenuator combination (steps 1, 2, 4, 5, 10, 20): "
                         f"set to 0 dB", "warn")
        set_text_quiet(self.rx_att, rx)
        set_text_quiet(self.freq, str(siggen.get("frequency_mhz", "")))
        set_text_quiet(self.level, str(siggen.get("level_dbm", "")))
        self.show_mirror()
        self.link.blockSignals(True)
        self.link.setChecked(bool(audio.get("link", True)))
        self.link.blockSignals(False)
        for box, key in ((self.aud_i, audio.get("i")), (self.aud_q, audio.get("q"))):
            if key in core.AUDIO_KEYS:
                set_text_quiet(box, core.AUDIO_LABELS[key])
        self.aud_q.setEnabled(not self.link.isChecked())

    # --- actions -------------------------------------------------------------------------------
    def apply_rf(self):
        self.app.siggen.apply_values(self.freq.text(), self.level.text())

    def apply_audio(self, quiet=False):
        return self.app.apply_audio(self.audio_byte(), quiet)

    def apply_rx_att(self, quiet=False):
        return self.app.apply_rx_att(self.rx_att_byte(), quiet)

    def apply_temp(self):
        """Apply: this tab's set point to the LTC-20 now (no wait)."""
        temp = self.app.temp
        if not temp.connected:
            self.app.log("LTC-20 is not connected (Experiment tab, Temperature): set point not sent", "warn")
            return
        if self.app.exp["active"]:
            self.app.log("LTC-20: an experiment is running and sets the temperature itself: stop it first", "err")
            return
        try:
            target = self.temp_target()
        except ValueError as ex:
            self.app.log(f"LTC-20: {ex}", "err")
            return
        if target is None:
            self.app.log("LTC-20: this tab has no set point", "warn")
            return
        temp.set_setpoint(target[0])

    def show_mirror(self, *a):
        """The HP 8656B box amber while F is in an inner mirror zone of the Rx board's converter; its tooltip says why,
        also for the outer zone (mirror_text)."""
        text, inner = mirror_text(self.freq.text())
        self.freq.setToolTip(text or "HP 8656B frequency in MHz (F, the spectrometer frequency) for this tab")
        style = "QLineEdit { background: #ffe2a8; color: black; }" if inner else ""     # black text: dark look too
        if self.freq.styleSheet() != style:
            self.freq.setStyleSheet(style)

    def show_temp(self, text, color, tip=""):
        """The LTC-20 reading at the end of this tab's Temperature row (MainWindow._paint_tab_temps)."""
        if self.t_lbl.text() != text or self.t_lbl.toolTip() != tip:
            self.t_lbl.setText(text)
            self.t_lbl.setToolTip(tip)
        style = f"color: {color}"
        if self.t_lbl.styleSheet() != style:
            set_css(self.t_lbl, style)

    def show_pico_rx_att(self, byte, supported):
        """The receiver attenuation the Pico holds (STATUS? rxatt=), as show_pico_audio shows the filter: green when it is
        this tab's, orange when not.  supported False: the firmware has no RXATT (before 3.5)."""
        if supported is False:
            self.rx_lbl.setText("not supported")         # fits beside Apply; the tooltip says why
            self.rx_lbl.setToolTip("receiver attenuator: not supported by this firmware (RXATT needs firmware 3.5 or later)")
            set_css(self.rx_lbl, "color: #b36b00")
            return
        if byte is None:
            self.rx_lbl.setText("Pico: not connected" if supported is None else "Pico: unknown")
            set_css(self.rx_lbl, "color: #888")
            return
        same = byte == self.rx_att_byte()
        self.rx_lbl.setText(core.rx_att_label(byte) + ("" if same else "   (differs: Apply, or Run applies it)"))
        set_css(self.rx_lbl, "color: #1a7f1a" if same else "color: #b36b00")

    def show_pico_audio(self, byte):
        if byte is None:
            self.aud_lbl.setText("Pico: not connected")
            set_css(self.aud_lbl, "color: #888")
            return
        same = byte == self.audio_byte()
        self.aud_lbl.setText(describe_audio(byte) + ("" if same else "   (differs: Apply, or Run applies it)"))
        set_css(self.aud_lbl, "color: #1a7f1a" if same else "color: #b36b00")


# ====================================================================================== Manual tab
class ManualTab(QtWidgets.QWidget):
    FIELDS = ("delay", "width", "count", "interval")

    def __init__(self, app):
        super().__init__()
        self.app = app
        v = QtWidgets.QVBoxLayout(self)
        v.setContentsMargins(*MARGINS)
        v.setSpacing(SP_S)
        top = QtWidgets.QHBoxLayout()                # run settings | every pulse | pulse graph, side by side: all in view
        top.setSpacing(SP_M)
        self.settings = TabSettings(app, "manual")
        self.settings.setFixedWidth(362)            # fixed widths: a wider window doesn't move the boxes
        top.addWidget(self.settings, 0)
        pulses = QtWidgets.QGroupBox("Pulses: all ten outputs")
        pulses.setFixedWidth(563)
        pv = QtWidgets.QVBoxLayout(pulses)
        pv.setContentsMargins(*MARGINS)
        pv.setSpacing(SP_XS)
        top.addWidget(pulses, 0)
        self.graph_box = QtWidgets.QGroupBox("Pulse graph")    # MainWindow's timing diagram, while this tab shows
        self.graph_box.setMinimumWidth(240)          # its header and a readable time axis; the page still fits the narrowest window
        self.graph_box.setMaximumWidth(445)          # grows only up to 445; the stretch after it takes the rest
        gl = QtWidgets.QVBoxLayout(self.graph_box)
        gl.setContentsMargins(*MARGINS)
        gl.setSpacing(SP_XS)
        top.addWidget(self.graph_box, 1)
        top.addStretch(0)
        self.graph_box.hide()
        self.v, self.top, self.pulses = v, top, pulses
        grid = QtWidgets.QGridLayout()
        grid.setHorizontalSpacing(SP_M)
        grid.setVerticalSpacing(SP_XXS)                   # a table: rows closer than in a form
        for c, h in enumerate(("On", "Output", "Pico → buffer", "Delay", "Width", "Pulses", "Interval")):
            grid.addWidget(mklabel(h, "#444"), 0, c)
        self.rows = []
        for i, o in enumerate(POUT):
            r = i + 1
            en = QtWidgets.QCheckBox()
            grid.addWidget(en, r, 0)
            grid.addWidget(mklabel(o.name, o.color, bold=True), r, 1)
            grid.addWidget(mklabel(f"GP{o.gpio} → {o.chip} {o.y_pin.split()[0]}", "#777"), r, 2)
            fields = {}
            for c, k in enumerate(self.FIELDS):
                e = mkedit("", 60 if k == "count" else 90)
                grid.addWidget(e, r, 3 + c)
                e.textChanged.connect(app.on_edit)
                fields[k] = e
            en.toggled.connect(app.on_edit)
            self.rows.append((en, fields))
        grid.setColumnStretch(7, 1)                       # empty last column takes the slack: the table stays compact
        pv.addLayout(grid)
        self.att = mkcombo(ATT_LABELS, ATT_LABELS[0])  # default 0 dB (no attenuator steps: the list is sorted by dB)
        self.att.currentTextChanged.connect(app.on_edit)
        pv.addWidget(hbox("Transmitter attenuation during the scan", self.att, stretch_last=True))
        note = mklabel("Time Scale Default: µs, OPTIONS: ns, us, ms, s or min. ", "#666")
        note.setWordWrap(True)
        pv.addWidget(note)
        pv.addStretch(1)
        v.addLayout(top)
        sf = QtWidgets.QGroupBox("Static levels: held on the outputs while nothing is running")
        sl = QtWidgets.QHBoxLayout(sf)
        sl.setContentsMargins(*MARGINS)
        sl.setSpacing(SP_XXS)
        self.static = []
        for o in OUT:
            b = QtWidgets.QPushButton(o.name)
            b.setCheckable(True)
            b.setMinimumWidth(56)                    # share the row: wide enough for "Att 20 dB" on a laptop screen
            b.setSizePolicy(QtWidgets.QSizePolicy.Policy.Expanding, QtWidgets.QSizePolicy.Policy.Fixed)
            set_css(b, f"QPushButton:checked {{ background: {SEL_BG}; }}")
            sl.addWidget(b)
            self.static.append(b)
        ba, bl = QtWidgets.QPushButton("Apply"), QtWidgets.QPushButton("All low")
        same_width(ba, bl)
        ba.clicked.connect(app.apply_static)
        bl.clicked.connect(app.static_all_low)
        add_gap(sl, SP_L)
        sl.addWidget(ba)
        sl.addWidget(bl)
        v.addWidget(sf)
        v.addStretch(1)

    def hold_graph(self, panel):
        """Put MainWindow's diagram panel beside the pulses, or (None) hide the empty graph box and give the pulse
        table the slack again.  With the graph here the top row takes the page's spare height, so the View
        buttons (which size the page against the log on this tab) make the graph taller."""
        on = panel is not None
        if on:
            self.graph_box.layout().addWidget(panel)
        self.graph_box.setVisible(on)
        self.top.setStretchFactor(self.pulses, 0 if on else 1)
        self.v.setStretch(0, 1 if on else 0)                  # the top row ...
        self.v.setStretch(2, 0 if on else 1)                  # ... or the stretch under the static levels

    def get(self):
        return [core.ManualChannel(enabled=en.isChecked(), **{k: f[k].text() for k in self.FIELDS}) for en, f in self.rows]

    def set(self, chans):
        for (en, f), ch in zip(self.rows, chans):
            en.blockSignals(True)
            try:
                en.setChecked(bool(ch.enabled))
            finally:
                en.blockSignals(False)
            for k in self.FIELDS:
                set_text_quiet(f[k], str(getattr(ch, k)))

    def static_pattern(self):
        return sum(1 << o.gpio for o, b in zip(OUT, self.static) if b.isChecked())


# ====================================================================================== Pulse sequence tab
class SequenceTab(QtWidgets.QWidget):
    """Run settings on the left (the Manual tab's column) with the pulses beside them, one row per pulse: After (which
    pulse it is timed from), edge, Delay, Duration, Phase, Atten, outputs, × times and the Gap between those repeats;
    below a grip the pulse graph across the full width."""
    # The columns follow the board (set_board: run below for the default board, and by use_board): TRIMS (the four
    # trims with their column titles), SHOWN_TRIMS (those with a column), HEADS, NL (the column of the outputs menu,
    # RX / TRIG / AUX in one list box), OUT_CHOICES (the menu's entries: none, each line alone, then the pairs, then all
    # three, "RX + TRIG") and TICKS (the outputs box is a tick list instead: TickCombo).

    @classmethod
    def set_board(cls, board):
        """The columns for a board: its tx gate names the lead / lag columns (TX lead; VER 2.0: MIX lead), a board
        without path gates has no F/V columns (their boxes stay, unshown, so a file's values survive Save), and the
        Outputs box offers its lines (LINES): a list of every combination (rev1: RX, TRIG, AUX), or a tick list for
        more than three lines (VER 2.0: five, 32 combinations; owner 2026-10-16)."""
        tx = core.NAME[board.tx_gate]
        cls.TRIMS = (("tx_lead", f"{tx} lead"), ("tx_lag", f"{tx} lag"), ("path_lead", "F/V lead"), ("path_lag", "F/V Lag"))
        cls.SHOWN_TRIMS = cls.TRIMS if board.paths else cls.TRIMS[:2]
        cls.HEADS = (["#", "Label", "After", "edge", "Delay", "Duration", "Phase", "Atten"] + [t[1] for t in cls.SHOWN_TRIMS]
                     + ["Outputs"] + ["× times", "Gap"])
        cls.NL = cls.HEADS.index("Outputs")
        cls.OUT_CHOICES = ["—"] + [" + ".join(k for j, k in enumerate(LINES) if m >> j & 1)
                                   for m in sorted(range(1, 1 << len(LINES)), key=lambda m: bin(m).count("1"))]
        cls.TICKS = len(LINES) > 3

    def __init__(self, app):
        super().__init__()
        self.app, self.sel, self.rows = app, None, []
        self._att_marked = set()                   # steps whose Atten box is outlined (mark_atten)
        self._row_of = {}                          # a row's boxes -> its index, for selecting the row a box is in
        QtWidgets.QApplication.instance().focusChanged.connect(self._focus_moved)    # one hook, not a filter per box
        self._painted = None                       # the row whose number _paint coloured last
        self._view = None                          # MainWindow's View (Controls / Balanced / Graph) for the grip below
        self._dragged = None                       # the user's grip while the graph is away (another tab, Graph window)
        v = QtWidgets.QVBoxLayout(self)
        v.setContentsMargins(*MARGINS)
        v.setSpacing(SP_S)
        self.split = GripSplitter(Qt.Orientation.Vertical)     # run settings | pulses over the graph; View moves the grip
        self.split.splitterMoved.connect(app._split_dragged)
        v.addWidget(self.split, 1)
        top = self.top = QtWidgets.QWidget()
        th = QtWidgets.QHBoxLayout(top)
        th.setContentsMargins(0, 0, 0, 0)
        th.setSpacing(SP_M)
        self.settings = TabSettings(app, "sequence")
        self.settings.setFixedWidth(362)            # the Manual tab's column width: the boxes line up across the tabs
        th.addWidget(self.settings, 0)
        self.pulses = QtWidgets.QGroupBox("Pulses")
        pv = QtWidgets.QVBoxLayout(self.pulses)
        pv.setContentsMargins(*MARGINS)
        pv.setSpacing(SP_S)
        th.addWidget(self.pulses, 1)                # the pulses take the width right of the settings
        self.split.addWidget(top)
        self.graph_box = QtWidgets.QGroupBox("Pulse graph")    # MainWindow's timing diagram, while this tab shows
        gl = QtWidgets.QVBoxLayout(self.graph_box)
        gl.setContentsMargins(*MARGINS)
        gl.setSpacing(SP_XS)
        self.split.addWidget(self.graph_box)        # full width below the grip
        self.graph_box.hide()                       # a hidden pane hides its grip: settings and pulses get the height
        self.split.setCollapsible(0, False)
        self.split.setCollapsible(1, False)
        self.split.setStretchFactor(0, 0)
        self.split.setStretchFactor(1, 1)           # a dragged grip: a taller window grows the graph
        tb = QtWidgets.QHBoxLayout()
        tb.setSpacing(SP_S)
        btns = {}
        for text, cmd in (("+ Add step", self.add), ("Insert above", self.insert), ("Duplicate", self.duplicate),
                          ("Delete", self.delete), ("▲ Up", self.up), ("▼ Down", self.down)):
            b = btns[text] = QtWidgets.QPushButton(text)
            b.clicked.connect(cmd)
            tb.addWidget(b)
        tb.addStretch(1)
        bs = QtWidgets.QPushButton("Save…")             # the whole setup to a file (MainWindow.save)
        bs.clicked.connect(app.save)
        tb.addWidget(self.settings.btn_up)                # Upload, Save…, Open… of this tab's run settings
        tb.addWidget(bs)
        tb.addWidget(self.settings.btn_open)
        same_width(btns["Duplicate"], btns["Delete"])
        same_width(btns["▲ Up"], btns["▼ Down"])
        same_width(self.settings.btn_up, bs, self.settings.btn_open)
        pv.addLayout(tb)
        self.scroll = QtWidgets.QScrollArea()
        self.scroll.setWidgetResizable(True)
        self.body = QtWidgets.QWidget()
        self.grid = QtWidgets.QGridLayout(self.body)
        self.grid.setHorizontalSpacing(SP_S)             # S, not M: twenty columns
        self.grid.setVerticalSpacing(SP_XXS)
        self.grid.setContentsMargins(SP_S, SP_XS, SP_S, SP_XS)
        self.scroll.setWidget(self.body)
        pv.addWidget(self.scroll, 1)
        self._headers()

    def hold_graph(self, panel):
        """Put MainWindow's diagram panel in the graph pane below the grip, or (None) hide that pane, grip and all,
        so the run settings and pulses take the whole height.  A grip the user dragged comes back with the graph."""
        on = panel is not None
        if on:
            self.graph_box.layout().addWidget(panel)
        if on == (not self.graph_box.isHidden()):
            return
        if not on and self._view is None:
            self._dragged = self.split.sizes()
        self.graph_box.setVisible(on)
        if on and self._view is None and self._dragged:
            self.split.setSizes(self._dragged)
        elif on:
            self.show_view(self._view)

    def show_view(self, view):
        """Size the grip for MainWindow's View: Controls = the graph at its smallest, the run settings and pulses
        get the rest (at least their natural height); Graph = the graph as tall as it can be while they keep their
        minimum; Balanced = halfway.  None (the user dragged a grip) leaves it, and so does a hidden graph."""
        self._view = view
        total = self.split.height() - self.split.handleWidth()
        if view is None or self.graph_box.isHidden() or total <= 0:   # not laid out yet: resizeEvent comes back to it
            return
        low = self.top.minimumSizeHint().height()
        full = max(low, self.settings.sizeHint().height())
        most = max(full, total - self.graph_box.minimumSizeHint().height())   # the graph at its smallest
        top = {"controls": most, "balanced": (most + low) // 2, "graph": low}[view]
        self.split.setSizes([top, total - top])

    def resizeEvent(self, ev):
        super().resizeEvent(ev)
        if self._view is not None:
            QTimer.singleShot(0, lambda: self.show_view(self._view))

    def _headers(self):
        for c, h in enumerate(self.HEADS):
            col = "#444"
            if h == "Atten" or "lead" in h.lower() or "lag" in h.lower():
                col = ATT_COLOR if h == "Atten" else ("#8c564b" if "F/V" in h else "#1f4e9c")
            self.grid.addWidget(mklabel(h, col, bold=(c == self.NL)), 0, c, alignment=Qt.AlignmentFlag.AlignLeft)
        self.grid.setColumnStretch(len(self.HEADS), 1)
        self.grid.setRowStretch(9999, 1)

    def set(self, steps):
        """Show the steps.  The rows already there are updated in place (only a box whose value differs is changed,
        without edit signals; the caller recompiles), and rows are added or taken away at the end only: building a row
        of 17 widgets costs about 10 ms, so rebuilding every row on each Add / Up / Delete / Open froze the GUI for
        about 0.3 s at 30 steps."""
        self.mark_atten(())                       # the outlines belonged to the old step numbers
        while len(self.rows) > len(steps):
            r = self.rows.pop()
            for w in r["w"]:
                self._row_of.pop(w, None)
                self.grid.removeWidget(w)
                w.hide()                          # explicitly: a row taken away before the event loop showed it would
                w.setParent(None)                 # otherwise pop up as a window of its own (the layout's queued show)
                w.deleteLater()                   # gone from the scroll area at once, not only after deleteLater
        for i, st in enumerate(steps):
            if i < len(self.rows):
                self._fill(self.rows[i], i, st)
            else:
                self._row(i, st)
        if self.sel is not None and self.sel >= len(self.rows):
            self.sel = len(self.rows) - 1 if self.rows else None
        self._paint()

    @staticmethod
    def _refs(i):
        """What row i's After box offers: START, prev and the numbers of the steps above it."""
        return ["START"] + (["prev"] if i > 0 else []) + [str(k) for k in range(1, i + 1)]

    @staticmethod
    def _after_of(i, st):
        """Row i's After text for a step: START / prev / a step number, or the text as it is when it names no step."""
        af = str(st.after).strip()
        low, n_af = af.lower(), step_number(af)
        if low == "start" or n_af == 0 or (i == 0 and low in ("", "prev", "previous", "last")):
            return "START"
        if low in ("", "prev", "previous", "last"):
            return "prev"
        return af if n_af is None else str(n_af)

    @staticmethod
    def _values(st):
        """A step as the row's boxes show it: {box: text}; the outputs menu shows its RX / TRIG / AUX (others ignored)."""
        ph = str(st.phase).strip()
        vals = {"label": str(st.label), "edge": "start" if str(st.edge).strip().lower() == "start" else "end",
                "delay": str(st.delay), "duration": str(st.duration), "phase": "—" if ph in ("", "-", "—") else ph,
                "atten": att_display(st.atten), "loop_from": str(st.loop_from), "loop_times": str(st.loop_times),
                "loop_gap": str(st.loop_gap), "out": " + ".join(k for k in LINES if k in st.on) or "—"}
        for key, _ in SequenceTab.TRIMS:
            vals[key] = str(getattr(st, key))
        return vals

    def _fill(self, row, i, st):
        """Put a step into existing row i: each box that shows something else is set, quietly."""
        v = row["v"]
        after, refs = self._after_of(i, st), self._refs(i)
        items = refs + ([] if after in refs else [after])
        c = v["after"]
        if [c.itemText(k) for k in range(c.count())] != items:      # an odd After added its own entry: renew the list
            c.blockSignals(True)
            try:
                c.clear()
                c.addItems(items)
            finally:
                c.blockSignals(False)
        for key, text in [("after", after)] + list(self._values(st).items()):
            box = v[key]
            if isinstance(box, TickCombo):
                if box.currentText() != text:
                    set_text_quiet(box, text)
            elif isinstance(box, QtWidgets.QComboBox) and not box.isEditable():
                if box.currentText() != text:     # as a new box: a text it does not offer shows the first entry
                    box.blockSignals(True)
                    try:
                        box.setCurrentIndex(max(0, box.findText(text)))
                    finally:
                        box.blockSignals(False)
            elif (box.currentText() if isinstance(box, QtWidgets.QComboBox) else box.text()) != text:
                set_text_quiet(box, text)
        row["paint_ref"](v["after"].currentText())
        self._gap_state(v)                        # set_text_quiet sent no textChanged to do it

    def _row(self, i, st):
        r, app = i + 1, self.app
        w, v = [], {}
        vals = self._values(st)
        num = QtWidgets.QPushButton(str(r))
        num.setFixedWidth(34)
        set_css(num, f"background: {ROW_BG};")
        num.clicked.connect(lambda *a, i=i: self.select(i))
        w.append(num)
        v["label"] = mkedit(vals["label"], 75)
        w.append(v["label"])
        after, refs = self._after_of(i, st), self._refs(i)
        # a reference that is not an earlier step stays as it is, in red, so the compiler says what is wrong with it
        # (rewriting it to START would move the pulse without a word)
        v["after"] = mkcombo(refs + ([] if after in refs else [after]), after, width=70)
        paint_ref = lambda t, c=v["after"], ok=frozenset(refs): (
            set_css(c, "" if t in ok else "color: #c00000"),
            c.setToolTip("" if t in ok else "not an earlier step: choose START, prev or the number of a step above this one"))
        if after not in refs:
            paint_ref(after)
        v["after"].currentTextChanged.connect(paint_ref)
        w.append(v["after"])
        v["edge"] = mkcombo(("end", "start"), vals["edge"], width=62)
        w.append(v["edge"])
        v["delay"] = mkedit(vals["delay"], 47)
        v["duration"] = mkedit(vals["duration"], 50)
        w += [v["delay"], v["duration"]]
        v["phase"] = mkcombo(PHASE_CHOICES, vals["phase"], editable=True, width=54)
        w.append(v["phase"])
        v["atten"] = mkcombo(["keep"] + ATT_LABELS, vals["atten"], width=140)
        v["atten"].setToolTip("keep: this step leaves the attenuators as they are (the choice for steps without RF)")
        w.append(v["atten"])
        shown = {k for k, _ in self.SHOWN_TRIMS}
        for key, _ in self.TRIMS:
            v[key] = mkedit(vals[key], 46)
            if key in shown:                      # no path gates (VER 2.0): the F/V boxes stay, unshown, as Loop to # does
                w.append(v[key])
        tx, names = core.NAME[core.BOARD.tx_gate], ", ".join(core.NAME[k] for k in LINES)
        if self.TICKS:                            # wider than the list box: room for 'RX1 + TRIG + RX2' (no F/V columns)
            v["out"] = TickCombo(LINES, vals["out"], width=160)
            auto = "".join(f"; {core.NAME[k]} comes on with it by itself" for k in core.BOARD.rf_lines)
            v["out"].setToolTip(f"the outputs this step turns on: tick any of {names} ({tx} follows the phase{auto})")
        else:
            v["out"] = mkcombo(self.OUT_CHOICES, vals["out"], width=120)
            v["out"].setToolTip(f"the outputs this step turns on: {names} or a combination ({tx} follows the phase, "
                                "FIX / VAR the attenuation)")
        w.append(v["out"])
        # no "Loop to #" column: × times repeats this pulse.  The box stays, unshown and out of the grid, so a
        # sequence file's loop back to an earlier step survives Save and the renumbering on Up / Down / Delete
        v["loop_from"] = mkedit(vals["loop_from"], 44)
        v["loop_times"] = mkedit(vals["loop_times"], 44)
        v["loop_times"].setToolTip("how many times this pulse runs in a row (empty or 1 = once)")
        w.append(v["loop_times"])
        v["loop_gap"] = g = mkedit(vals["loop_gap"])
        g.setPlaceholderText("= Delay")
        g.setFixedWidth(max(50, g.fontMetrics().horizontalAdvance("= Delay") + 14))   # the hint uncut in the Pi's font too
        v["loop_gap"].setToolTip("Gap: the delay before each repeat after the first, in place of Delay (measured from "
                                 "the same edge); empty = Delay.  Used when × times is more than 1")
        v["loop_times"].textChanged.connect(lambda *a, v=v: self._gap_state(v))
        self._gap_state(v)
        w.append(v["loop_gap"])
        for c, x in enumerate(w):
            self.grid.addWidget(x, r, c)
        for x in w[1:]:
            self._row_of[x] = i                   # a row keeps its place: rows come and go at the end only
        for x in v.values():
            if isinstance(x, QtWidgets.QComboBox):
                x.currentTextChanged.connect(app.on_edit)
            else:
                x.textChanged.connect(app.on_edit)
        self.rows.append({"v": v, "w": w, "paint_ref": paint_ref, "hl": False})

    @staticmethod
    def _gap_state(v):
        """Grey out a row's Gap box while × times does not repeat the pulse (the compiler's test: empty or 1); its
        text stays, so it comes back with a count."""
        v["loop_gap"].setEnabled(v["loop_times"].text().strip() not in ("", "1"))

    def _focus_moved(self, old, now):
        """QApplication.focusChanged: clicking or tabbing into a row's box selects that row (a box's own inner
        widget counts as the box).  One connection for the whole table instead of an event filter on every box."""
        while now is not None:
            i = self._row_of.get(now)
            if i is not None:
                self.select(i)
                return
            now = now.parentWidget()

    def get(self):
        out = []
        for r in self.rows:
            v = r["v"]
            ph = v["phase"].currentText().strip()
            out.append(core.Step(label=v["label"].text(), after=v["after"].currentText(), edge=v["edge"].currentText(),
                                 delay=v["delay"].text(), duration=v["duration"].text(),
                                 phase="-" if ph in ("", "—", "-") else ph, atten=att_value(v["atten"].currentText()),
                                 tx_lead=v["tx_lead"].text(), tx_lag=v["tx_lag"].text(), path_lead=v["path_lead"].text(), path_lag=v["path_lag"].text(),
                                 on=[k for k in LINES if k in v["out"].currentText().split(" + ")],
                                 loop_from=v["loop_from"].text(), loop_times=v["loop_times"].text(),
                                 loop_gap=v["loop_gap"].text()))
        return out

    def select(self, i):
        self.sel = i
        self._paint()

    def _paint(self):
        """Colour the selected row's number: only the row painted last and the one selected now are restyled."""
        for j in {self._painted, self.sel} - {None}:
            if 0 <= j < len(self.rows) and self.rows[j]["hl"] != (j == self.sel):
                self.rows[j]["hl"] = j == self.sel
                set_css(self.rows[j]["w"][0], f"background: {SEL_BG}; color: black;" if j == self.sel else f"background: {ROW_BG};")
        self._painted = self.sel

    def mark_atten(self, steps):
        """Outline the Atten boxes of the steps (1-based) that an attenuator-change error names (only the boxes whose
        outline changes are restyled)."""
        steps = set(steps)
        if steps == self._att_marked:
            return
        for n in steps ^ self._att_marked:
            if 1 <= n <= len(self.rows):
                set_css(self.rows[n - 1]["v"]["atten"], "QComboBox { border: 2px solid #c00000; }" if n in steps else "")
        self._att_marked = steps

    @staticmethod
    def _shift_refs(steps, first, delta):
        """Keep 'Loop to #' and numeric 'After' references pointing at the same steps after a row moves."""
        for st in steps:
            for attr in ("loop_from", "after"):
                n = step_number(getattr(st, attr))
                if n is not None and n >= first:
                    setattr(st, attr, str(max(1, n + delta)))

    def _commit(self, steps, sel):
        self.set(steps)
        self.select(sel)
        self.app.on_edit()

    def add(self):
        steps = self.get()
        steps.append(core.Step(label=f"step {len(steps) + 1}") if steps else core.first_step())
        self._commit(steps, len(steps) - 1)

    def insert(self):
        steps = self.get()
        i = self.sel if self.sel is not None else 0
        self._shift_refs(steps, i + 1, +1)
        steps.insert(i, core.Step(label="new step") if i else dataclasses.replace(core.first_step(), label="new step"))
        self._commit(steps, i)

    def duplicate(self):
        if self.sel is None:
            return
        steps = self.get()
        i = self.sel
        dup = dataclasses.replace(steps[i], on=list(steps[i].on), loop_from="", loop_times="", loop_gap="", after="prev")
        self._shift_refs(steps, i + 2, +1)
        steps.insert(i + 1, dup)
        self._commit(steps, i + 1)

    def delete(self):
        if self.sel is None or not self.rows:
            return
        steps = self.get()
        i = self.sel
        del steps[i]
        for k, st in enumerate(steps):              # timed from the deleted step: now from the step above (Loop to # stays)
            if str(st.after).strip() == str(i + 1):
                st.after = "prev" if k else "START"
                self.app.log(f"Step {k + 1} was timed from the deleted step {i + 1}: it now follows the step above it "
                             f"(After = {st.after})", "warn")
        self._shift_refs(steps, i + 2, -1)
        if not steps:
            steps = [core.first_step()]
        self._commit(steps, min(i, len(steps) - 1))

    def _swap(self, i, j):
        steps = self.get()
        if not (0 <= i < len(steps) and 0 <= j < len(steps)):
            return
        steps[i], steps[j] = steps[j], steps[i]
        for st in steps:
            for attr in ("loop_from", "after"):
                f = str(getattr(st, attr)).strip()
                if f == str(i + 1):
                    setattr(st, attr, str(j + 1))
                elif f == str(j + 1):
                    setattr(st, attr, str(i + 1))
        for k, st in enumerate(steps, 1):           # the move can leave a step timed from one that now comes after it
            n = step_number(st.after)
            if n is not None and n >= k:
                self.app.log(f"Step {k} is now timed from step {n}, which comes after it: choose an earlier step in its "
                             f"After box", "warn")
        self._commit(steps, j)

    def up(self):
        if self.sel is not None:
            self._swap(self.sel, self.sel - 1)

    def down(self):
        if self.sel is not None:
            self._swap(self.sel, self.sel + 1)


SequenceTab.set_board(core.BOARD)          # the default board's columns until use_board picks one


def use_board(key):
    """Pick the timing board (ppg_core.use_board: rev1 or ver2) and rebind what the tabs are built from: OUT, POUT,
    LINES and the Pulse-sequence table's columns.  MainWindow calls it before it builds its tabs, so a window has one
    board (Engineer > System changes it for the next start).  Returns the Board; ValueError for an unknown one."""
    global OUT, POUT, LINES
    board = core.use_board(key)
    OUT, POUT, LINES = core.OUTPUTS, core.PULSE_OUTPUTS, core.SEQ_LINE_KEYS
    SequenceTab.set_board(board)
    return board


# ====================================================================================== Experiment tab
class ExperimentTab(QtWidgets.QWidget):
    """A list of saved setup files that run one after the other; each file brings its own mode, period,
    scans, RF and audio-filter settings.  A row may instead name a whole experiment list (.exp.json), whose files then
    run in its place, and may set a temperature: the LTC-20 (TempPanel, below the list) goes there and the reading must
    stay within the tolerance for the row's Equilibrate time before the row's programs start."""
    COLS = ("#", "File", "Mode", "Period", "Scans", "Repeat", "T (K)", "± (K)", "Equilibrate", "Status")
    COL_MODE, COL_REPEAT, COL_STATUS = COLS.index("Mode"), COLS.index("Repeat"), COLS.index("Status")
    COL_T, COL_TOL, COL_EQ = COLS.index("T (K)"), COLS.index("± (K)"), COLS.index("Equilibrate")
    EDITABLE = (COL_REPEAT, COL_T, COL_TOL, COL_EQ)

    def __init__(self, app):
        super().__init__()
        self.app = app
        self.items = []                      # [ExperimentItem]
        self.list_btns, self._locked = [], False     # what edits the list: off while an experiment runs (set_running)
        v = QtWidgets.QVBoxLayout(self)
        v.setContentsMargins(*MARGINS)
        v.setSpacing(SP_S)
        tb = QtWidgets.QHBoxLayout()
        tb.setSpacing(SP_S)
        for text, cmd in (("+ Add files…", self.add_files), ("Remove", self.remove), ("▲ Up", lambda: self.move(-1)),
                          ("▼ Down", lambda: self.move(+1)), ("Clear", self.clear), ("Open list…", self.open_list),
                          ("Save list…", self.save_list)):
            b = QtWidgets.QPushButton(text)
            b.clicked.connect(cmd)
            tb.addWidget(b)
            if text != "Save list…":
                self.list_btns.append(b)
        same_width(*self.list_btns[2:4])                # ▲ Up / ▼ Down
        same_width(self.list_btns[5], b)                # Open list… / Save list…
        add_gap(tb, SP_L)
        tb.addWidget(QtWidgets.QLabel("pause between programs"))
        self.settle = mkedit(core.Experiment.settle, 60)    # ppg_core's start value ("1 s")
        self.settle.setToolTip("after each program has finished (and its scope data is saved); a bare number is "
                               "seconds (2 = 2 s), ms, s or min may be written")
        tb.addWidget(self.settle)
        self.list_btns.append(self.settle)
        add_gap(tb, SP_L)
        bs = QtWidgets.QPushButton("Save…")             # the whole setup to a file (MainWindow.save), for this list
        bs.clicked.connect(app.save)
        tb.addWidget(bs)
        tb.addStretch(1)
        self.btn_run = QtWidgets.QPushButton("▶ Run experiment")
        self.btn_run.clicked.connect(app.exp_start)
        self.btn_stop = QtWidgets.QPushButton("■ Stop experiment")
        self.btn_stop.clicked.connect(lambda *a: app.exp_stop("stopped by the operator"))
        tb.addWidget(self.btn_run)
        tb.addWidget(self.btn_stop)
        same_width(self.btn_run, self.btn_stop)
        v.addLayout(tb)
        self.table = QtWidgets.QTableWidget(0, len(self.COLS))
        self.table.setHorizontalHeaderLabels(self.COLS)
        self.table.horizontalHeader().setSectionResizeMode(1, QtWidgets.QHeaderView.ResizeMode.Stretch)
        self.table.setSelectionBehavior(QtWidgets.QAbstractItemView.SelectionBehavior.SelectRows)
        self.table.setSelectionMode(QtWidgets.QAbstractItemView.SelectionMode.SingleSelection)
        self.table.verticalHeader().setVisible(False)
        self.table.cellChanged.connect(self._cell_changed)
        self._edit_triggers = self.table.editTriggers()
        v.addWidget(self.table, 1)
        self.lbl = mklabel("Add saved setup files (Save… makes them) or experiment lists; each runs with its own "
                           "settings. Scans must be finite in every file. T (K): the LTC-20 set point reached before "
                           "the row runs; ± (K): how close the reading must stay (empty: the default ± below); "
                           "Equilibrate: for how long, before the row runs (a bare number is minutes).", "#666")
        self.lbl.setWordWrap(True)
        v.addWidget(self.lbl)
        live = QtWidgets.QGroupBox("Live")
        ll = QtWidgets.QGridLayout(live)
        ll.setContentsMargins(*MARGINS)
        ll.setHorizontalSpacing(SP_M)
        ll.setVerticalSpacing(SP_XS)
        self.live = {}
        heads = (("file", "File"), ("pass", "Pass"), ("scan", "Scan"), ("temp", "Temperature"), ("elapsed", "Elapsed"),
                 ("remaining", "Remaining"), ("eta", "Finish at"))
        for c, (key, label) in enumerate(heads):
            ll.addWidget(mklabel(label, "#666"), 0, c, Qt.AlignmentFlag.AlignHCenter)
            self.live[key] = mklabel("—", "#000", bold=True)
            ll.addWidget(self.live[key], 1, c, Qt.AlignmentFlag.AlignHCenter)
            ll.setColumnStretch(c, 1)                   # equal columns
        self.live_bar = QtWidgets.QProgressBar()
        self.live_bar.setTextVisible(True)
        ll.addWidget(self.live_bar, 2, 0, 1, len(heads))
        self.temp = TempPanel(app)                      # the LTC-20, beside the live monitor (MainWindow.temp)
        self.list_btns.append(self.temp.band)           # the tolerance is part of the list: fixed while it runs
        bottom = QtWidgets.QHBoxLayout()
        bottom.setSpacing(SP_M)
        bottom.addWidget(self.temp)
        bottom.addWidget(live, 1)
        v.addLayout(bottom)

    def update_live(self, e, scans_done, scans_req):
        """e: the runner's state: e["items"] is the snapshot taken at the start, [(table row, path, repeat, temperature
        step, note)] with the temperature step (K, equilibrate s) or None, and e["per_item"] [(seconds per pass,
        passes)], one entry per file that runs (a list's files one by one)."""
        if not e["active"]:
            if e.get("t_end"):
                self.live["remaining"].setText("done")
            return
        reading = self.temp.reading()
        items, per_item, i = e["items"], e["per_item"], e["i"]
        if i >= len(items):
            return
        _, path, total, tstep, note = items[i]
        now = time.monotonic()
        self.live["file"].setText(f"{i + 1}/{len(items)}  {os.path.basename(path)}")
        hold_left = 0.0
        if e["phase"] == "temp":
            sp, hold = tstep[:2]
            since = e.get("t_in_since")
            hold_left = hold if since is None else max(0.0, hold - (now - since))
            self.live["pass"].setText(f"setting {sp:g} K" if not e.get("t_sent") else
                                      f"to {sp:g} K ±{tstep[3]:g}" if since is None else f"equilibrating, {hms(hold_left)} left")
        else:
            self.live["pass"].setText(f"{total - e['rep_left'] + 1} / {total}" + ("  (pausing)" if e["phase"] == "settle" else ""))
        self.live["scan"].setText(f"{scans_done} / {scans_req}" if scans_req else "—")
        target = e.get("t_target")
        self.live["temp"].setText("—" if reading is None else f"{reading[0]:.3f} K" + ("" if target is None else f" → {target:g}"))
        elapsed = now - e["t_start"]
        # remaining: the rest of this pass, the other passes of this file, then the other files, plus the pauses and
        # the equilibrate times still to come (the time to reach each temperature is not known: not counted)
        secs_pass, _ = per_item[i]
        frac = (scans_done / scans_req) if scans_req else 0.0
        rem = secs_pass * (1 - frac) if e["phase"] == "running" else secs_pass
        rem += hold_left + secs_pass * (e["rep_left"] - 1) + e["settle"] * max(0, e["rep_left"] - 1)
        for (sp, n), it in zip(per_item[i + 1:], items[i + 1:]):
            rem += sp * n + e["settle"] * n + (it[3][1] if it[3] else 0.0)
        done_total = sum(n for _, n in per_item)
        self.live["elapsed"].setText(hms(elapsed))
        self.live["remaining"].setText(hms(rem))
        self.live["eta"].setText(clock_at(time.time() + max(0, rem)))
        done_passes = e["done"] + (frac if e["phase"] == "running" else 0)
        self.live_bar.setValue(int(100 * done_passes / done_total) if done_total else 0)

    def set_running(self, active):
        """While an experiment runs its list cannot be edited: the runner works from the snapshot taken at the start."""
        if active == self._locked:
            return
        self._locked = active
        for w in self.list_btns:
            w.setEnabled(not active)
        self.table.setEditTriggers(QtWidgets.QAbstractItemView.EditTrigger.NoEditTriggers if active else self._edit_triggers)
        self.temp.paint()                               # its Set waits too: the experiment sets the temperature

    # --- list handling ---------------------------------------------------------------------------
    def add_files(self):
        fns, _ = QtWidgets.QFileDialog.getOpenFileNames(self, "Add setup files or experiment lists", "",
                                                        "Pulse program setup or experiment list (*.json);;All files (*)")
        for fn in fns:
            self.items.append(core.ExperimentItem(path=fn))
        self.refresh()

    def remove(self):
        r = self.table.currentRow()
        if 0 <= r < len(self.items):
            del self.items[r]
            self.refresh()

    def move(self, d):
        """▲ / ▼: the two rows trade places, cells and all ('#' stays with the position); nothing is read again."""
        r = self.table.currentRow()
        j = r + d
        if 0 <= r < len(self.items) and 0 <= j < len(self.items):
            self.items[r], self.items[j] = self.items[j], self.items[r]
            self.table.blockSignals(True)
            try:
                for c in range(1, len(self.COLS)):
                    a, b = self.table.takeItem(r, c), self.table.takeItem(j, c)
                    if a is None or b is None:           # not filled in yet: show both rows afresh
                        self._fill_row(r)
                        self._fill_row(j)
                        break
                    self.table.setItem(r, c, b)
                    self.table.setItem(j, c, a)
            finally:
                self.table.blockSignals(False)
            self.table.selectRow(j)

    def clear(self):
        self.items = []
        self.refresh()

    def _cell_changed(self, row, col):
        """The editable columns: Repeat, a whole number >= 1 (empty means 1); T (K), a set point the LTC-20 takes, or
        empty; ± (K), the row's tolerance, or empty (the Temperature panel's default); Equilibrate, a time (a bare number
        is minutes), or empty.  A bad value: the old one comes back."""
        if col not in self.EDITABLE or not 0 <= row < len(self.items):
            return
        cell = self.table.item(row, col)
        it = self.items[row]
        name = {self.COL_REPEAT: "repeat", self.COL_T: "temperature", self.COL_TOL: "tolerance", self.COL_EQ: "equilibrate"}[col]
        text = cell.text().strip() or ("1" if col == self.COL_REPEAT else "")
        try:
            if self._locked:
                raise ValueError(f"the experiment is running: change {self.COLS[col]} once it has finished")
            if col == self.COL_REPEAT:
                core.parse_count(text, "Repeat")
            elif col == self.COL_T:
                k = dataclasses.replace(it, temperature=text).setpoint_k()
                if k is not None:
                    ltc20.check_setpoint(k)
            elif col == self.COL_TOL:
                dataclasses.replace(it, tolerance=text).tolerance_k()
            else:
                dataclasses.replace(it, equilibrate=text).hold_s()
        except ValueError as ex:
            self.app.log(f"experiment: file {row + 1}: {ex}", "err")
            text = getattr(it, name)
        setattr(it, name, text)
        if cell.text() != text:                     # the cell shows what the run will use (1 for empty, the old value on error)
            self.table.blockSignals(True)
            try:
                cell.setText(text)
            finally:
                self.table.blockSignals(False)

    def get(self):
        return core.Experiment(items=list(self.items), settle=self.settle.text(), t_band=self.temp.band.text())

    def set(self, exp):
        self.items = list(exp.items)
        self.settle.setText(exp.settle)
        self.temp.band.setText(exp.t_band)
        self.refresh()

    def open_list(self):
        """A relative row path is found beside the list first, so a list sent with its programs in one folder (PICO
        Pulse Designer's Collect into folder: bare names) opens from any working folder; else from the working folder,
        as the bench lists' bench/setups/... (core.resolve_row_path)."""
        fn, _ = QtWidgets.QFileDialog.getOpenFileName(self, "Open experiment list", "", "Experiment list (*.exp.json);;All files (*)")
        if fn:
            try:
                with open(fn, encoding="utf-8") as f:
                    self.set(core.Experiment.from_json(f.read(), os.path.dirname(os.path.abspath(fn))))
                self.app.log(f"opened experiment list {fn}", "dim")
            except Exception as ex:
                QtWidgets.QMessageBox.critical(self, APP_NAME, f"Cannot read {fn}:\n{ex}")

    def save_list(self):
        """Files in the list's folder or below it are written relative to it (with /), so the folder can be moved or
        sent as it is; the others as they are (core.relative_row_path)."""
        fn, _ = QtWidgets.QFileDialog.getSaveFileName(self, "Save experiment list", "experiment.exp.json", "Experiment list (*.exp.json)")
        if fn:
            try:
                write_text(fn, self.get().to_json(os.path.dirname(os.path.abspath(fn))))
            except OSError as ex:
                self.app.log(f"cannot save the experiment list {fn}: {ex}", "err")
                QtWidgets.QMessageBox.critical(self, APP_NAME, f"Cannot save {fn}:\n{ex}")
                return
            self.app.log(f"saved experiment list {fn}", "dim")

    def refresh(self):
        """Show every file's mode / period / scans and mark files that cannot run.  exp_inspect compiles only a file
        that is new or has changed since it was last checked, so this is quick."""
        self.table.blockSignals(True)
        try:
            self.table.setRowCount(len(self.items))
            for r in range(len(self.items)):
                self._fill_row(r)
        finally:
            self.table.blockSignals(False)

    def refresh_path(self, path):
        """Check the rows of one file again (Save… has just written it); the other rows keep what they show."""
        want = os.path.normcase(os.path.abspath(path))
        self.table.blockSignals(True)
        try:
            for r, it in enumerate(self.items):
                if r < self.table.rowCount() and os.path.normcase(os.path.abspath(it.path)) == want:
                    self._fill_row(r)
        finally:
            self.table.blockSignals(False)

    def _fill_row(self, r):
        it = self.items[r]
        info = self.app.exp_inspect(it.path, it.repeat) if it.enabled else \
            {"mode": "", "period": "", "scans": "", "status": "skipped (disabled)"}
        vals = (str(r + 1), it.path, info["mode"], info["period"], info["scans"], it.repeat, it.temperature, it.tolerance,
                it.equilibrate, info["status"])
        for c, val in enumerate(vals):
            cell = QtWidgets.QTableWidgetItem(val)
            if c not in self.EDITABLE:
                cell.setFlags(cell.flags() & ~Qt.ItemFlag.ItemIsEditable)
            if c in (self.COL_T, self.COL_TOL, self.COL_EQ):
                cell.setToolTip({self.COL_T: "LTC-20 set point in K, reached before this row runs (empty: as it is)",
                                 self.COL_TOL: "this row's tolerance in K: the reading must stay within ± this of T for the "
                                               "Equilibrate time (empty: the Temperature panel's default ±)",
                                 self.COL_EQ: "how long the reading must stay within ± the tolerance first (bare number: "
                                              "minutes)"}[c])
            if c == self.COL_MODE and info.get("files"):
                cell.setToolTip("an experiment list: its files run in this row's place\n"
                                + "\n".join(f"{os.path.basename(p)}  ×{n}" for p, n, *_ in info["files"]))
            if c == self.COL_STATUS and info["status"] != "ready":
                cell.setForeground(QtGui.QBrush(QtGui.QColor(ink("#c00000" if it.enabled else "#888"))))
                cell.setToolTip(info["status"] if it.enabled else "enabled: false in the list file, so it does not run")
            self.table.setItem(r, c, cell)

    def set_status(self, row, text, color=None):
        if 0 <= row < self.table.rowCount():
            cell = QtWidgets.QTableWidgetItem(text)
            cell.setFlags(cell.flags() & ~Qt.ItemFlag.ItemIsEditable)
            if color:
                cell.setForeground(QtGui.QBrush(QtGui.QColor(ink(color))))
            self.table.blockSignals(True)
            self.table.setItem(row, self.COL_STATUS, cell)
            self.table.blockSignals(False)


# ====================================================================================== HP 8656B panel
class SigGenLabel(ElideLabel):
    """The HP 8656B panel's status text.  Shown whole up to the width of the longest short status, so connecting widens
    the window no more than that did; a longer one (with an NI adapter's name) elides, the whole text as its tooltip."""
    FLOOR = "connected, addr 30 (RF state unknown)"

    def minimumSizeHint(self):
        fm = self.fontMetrics()
        return QtCore.QSize(min(fm.horizontalAdvance(self._full), fm.horizontalAdvance(self.FLOOR)) + 2,
                            super().minimumSizeHint().height())


class SigGenPanel(QtWidgets.QGroupBox):
    """Connection to the HP 8656B through a USB-GPIB adapter, RF on/off and a raw command box.
    Frequency and level live in each tab's run settings and are sent through apply_values()."""
    ADAPTERS = (("Prologix (serial)", "prologix"), ("VISA (NI/Keysight)", "visa"), ("NI GPIB-USB-HS", "ni_usb"))
    ADAPTER_TIPS = {"prologix": "Prologix GPIB-USB or a clone (AR488): a serial port",
                    "visa": "through an installed VISA library and the adapter maker's GPIB driver (pip install pyvisa)",
                    "ni_usb": "NI GPIB-USB-HS straight over USB, no NI software (for Apple Silicon Macs, where NI has "
                              "no GPIB driver): the driver is built in (ni_usb_hs.py) and needs only pyusb + libusb "
                              "(pip install pyusb; brew install libusb)"}
    NI_FIRST = "first adapter"                        # ni_usb: whichever NI GPIB-USB-HS is found first at Connect

    def __init__(self, app):
        super().__init__("HP 8656B Signal Generator")
        self.app = app
        self.gen = hp8656b.HP8656B(log=lambda s: app.log_any(s, "dim"))     # any thread: the LTC-20's shares the bus
        self._ports = []
        self.rf_unknown = False                       # not connected, and its RF may still be on (an RF off failed)
        self.last_error = ""                          # what the last failed call said (_send)
        self._con_shown = False                       # gen.connected as the window's buttons last saw it (_paint)
        lay = QtWidgets.QVBoxLayout(self)
        lay.setContentsMargins(*MARGINS)
        lay.setSpacing(SP_XS)
        self.adapter = mkcombo([a[0] for a in self.ADAPTERS])
        for i, (_, b) in enumerate(self.ADAPTERS):
            self.adapter.setItemData(i, self.ADAPTER_TIPS[b], Qt.ItemDataRole.ToolTipRole)
        self.adapter.setCurrentIndex([a[1] for a in self.ADAPTERS].index("ni_usb"))     # the NI GPIB-USB-HS by default
        self.adapter.currentIndexChanged.connect(self.refresh_ports)
        self.port = QtWidgets.QComboBox()
        self.port.setMinimumWidth(170)
        rb = QtWidgets.QPushButton("↻")
        rb.setFixedWidth(43)
        rb.clicked.connect(self.refresh_ports)
        # the HP-IB address: a dropdown of 0-30 that takes a typed one too; self.addr is its text box
        addr_box = mkcombo([f"{a}" for a in range(31)], str(hp8656b.DEFAULT_ADDRESS), editable=True, width=55)
        addr_box.setToolTip(f"HP-IB address of the 8656B (factory {hp8656b.DEFAULT_ADDRESS})")
        self.addr = addr_box.lineEdit()
        self._auto_res = ""                           # the VISA resource refresh_ports built from addr (not typed in)
        self.addr.textChanged.connect(self._addr_changed)
        self.btn_conn = QtWidgets.QPushButton("Connect")
        self.btn_conn.clicked.connect(self.toggle_connect)
        self.lbl = SigGenLabel("not connected")
        set_css(self.lbl, "color: #888")
        lay.addWidget(hbox("Adapter", self.adapter, self.port, rb, addr_box, SP_L, self.btn_conn, self.lbl, stretch_last=True))
        self.btn_rf = QtWidgets.QPushButton("○ RF off")
        self.btn_rf.setCheckable(True)
        self.btn_rf.setEnabled(False)
        self.btn_rf.setFixedWidth(99)
        self.btn_rf.clicked.connect(self.toggle_rf)
        self.raw = mkedit("", 110)
        self.raw.returnPressed.connect(self.send_raw)
        self.btn_raw = QtWidgets.QPushButton("Send")
        self.btn_raw.setEnabled(False)
        self.btn_raw.clicked.connect(self.send_raw)
        lay.addWidget(hbox("Query HP-IB", self.raw, self.btn_raw, SP_L, self.btn_rf, stretch_last=True))
        self.refresh_ports()
        self._paint()

    def backend(self):
        return self.ADAPTERS[self.adapter.currentIndex()][1]

    def rf_on(self):
        return self.btn_rf.isChecked()

    def refresh_ports(self, *a):
        self.port.clear()
        self.port.setToolTip("")
        if self.backend() == "prologix":
            self._ports = hp8656b.HP8656B.serial_ports()
            self.port.setEditable(False)
            self.port.addItems([p[1] for p in self._ports])
        elif self.backend() == "ni_usb":                 # the adapters on USB by serial number, or the first one found
            found = [s for s in hp8656b.ni_adapters() if s]
            self._ports = [("", self.NI_FIRST)] + [(s, f"serial {s}") for s in found]
            self.port.setEditable(False)
            self.port.addItems([p[1] for p in self._ports])
            self.port.setCurrentIndex(1 if found else 0)
            self.port.setToolTip("NI GPIB-USB-HS adapters on USB (↻ looks again)" if found else
                                 "no NI GPIB-USB-HS seen on USB (or pyusb / libusb missing): plug it in and "
                                 "press ↻; Connect tries the first adapter found")
        else:
            self._ports = []
            self.port.setEditable(True)
            self._auto_res = self._resource_for(self.addr.text())
            self.port.addItem(self._auto_res)

    @staticmethod
    def _resource_for(addr_text):
        a = addr_text.strip()
        return f"GPIB0::{a if a.isdecimal() else hp8656b.DEFAULT_ADDRESS}::INSTR"

    def _addr_changed(self, *a):
        """VISA: the resource built from the address follows it; one the user typed in stays as it is."""
        if self.backend() == "visa" and self.port.currentText().strip() in ("", self._auto_res):
            self.refresh_ports()

    def toggle_connect(self):
        if self.gen.connected:
            self.disconnect()
            return
        try:
            addr = hp8656b.check_address(self.addr.text())
            if self.backend() == "prologix":
                if self.port.currentIndex() < 0 or not self._ports:
                    raise hp8656b.SigGenError("choose the adapter's serial port (press ↻ after plugging it in)")
                target = self._ports[self.port.currentIndex()][0]
            elif self.backend() == "ni_usb":                  # a serial number, or "" for the first adapter found
                i = self.port.currentIndex()
                target = self._ports[i][0] if 0 <= i < len(self._ports) else ""
            else:
                target = self.port.currentText().strip()
                if target in ("", self._auto_res):            # built from the address box now, so it names that address
                    target = self._resource_for(str(addr))
            with wait_cursor():                               # a Prologix port that does not answer '++ver' takes ~3 s
                used = self.gen.open(target, self.backend(), addr)
        except Exception as ex:
            self.app.log(f"HP 8656B: {ex}", "err")
            QtWidgets.QMessageBox.critical(self, "HP 8656B", str(ex))
            return
        ni = self.gen.backend == "ni_usb"                     # its label names the adapter, its tooltip the whole label
        self.lbl.setText(f"connected, addr {used}" + (f" via {self.gen.adapter}" if ni else "") + " (RF state unknown)")
        set_css(self.lbl, "color: #1a7f1a")
        self.lbl.setToolTip(self.lbl.text() if ni else self.gen.adapter or "")  # else the '++ver' reply or the VISA resource
        self.rf_unknown = False
        self._paint()

    def disconnect(self):
        """Disconnect.  R2 goes out first unless RF is known to be off (best effort), so the generator is not left
        emitting with nobody watching it; if that fails its RF state is shown as unknown.  The LTC-20 on the same bus is
        disconnected first (its front panel released)."""
        temp = getattr(self.app, "temp", None)
        if temp is not None and temp.connected:
            temp.disconnect()
        if self.gen.rf_on is not False:              # on, or unknown since Connect
            self.rf_off()
        self.gen.close()
        self.lbl.setText("not connected" + (" (RF state unknown)" if self.rf_unknown else ""))
        set_css(self.lbl, "color: #c00000" if self.rf_unknown else "color: #888")
        self.lbl.setToolTip("")
        self.btn_rf.setChecked(False)
        self._paint()

    def _paint(self):
        """The panel's buttons; after a Connect, a Disconnect or a lost link also the window's (the Manual and Sequence
        tabs' Apply), at once: update_buttons runs on the 100 ms tick only while the timing Pico is connected.  The panel
        is built before the tabs, so nothing is sent to the window until they exist (_build ends with update_buttons)."""
        con = self.gen.connected
        self.btn_rf.setEnabled(con)
        self.btn_raw.setEnabled(con)
        self.btn_conn.setText("Disconnect" if con else "Connect")
        if con != self._con_shown and getattr(self.app, "seq", None) is not None:
            self._con_shown = con
            self.app.update_buttons()
        on = self.btn_rf.isChecked()
        if self.rf_unknown:                           # also while connected: an NI adapter keeps the link when nobody answered
            self.btn_rf.setText("? RF unknown")
            self.btn_rf.setToolTip("the last RF off did not reach the generator: check its RF output on the front panel"
                                   + ("; pressing this sends RF off again" if con else ""))
            set_css(self.btn_rf, f"font-weight: bold; background: {YELLOW}; color: black;")
            return
        self.btn_rf.setToolTip("")
        self.btn_rf.setText("● RF ON" if on else "○ RF off")
        set_css(self.btn_rf, f"font-weight: bold; background: {ORANGE}; color: black;" if on else "font-weight: bold;")

    def _send(self, fn, *a):
        """One call to the generator; None when it failed.  Never raises (it runs on the RF-off paths: _make_safe,
        _rf_off_after).  A bad value or an instrument error is logged; a failure of the adapter or the bus (SigGenLinkError, any OSError,
        or anything unexpected, such as a VISA error the driver did not wrap) also closes the link and shows
        'connection lost'."""
        was = self.gen.rf_on                          # before the call: a failing write closes the driver, which forgets it
        try:
            return fn(*a)
        except ValueError as ex:
            self.last_error = str(ex)
            self.app.log(f"HP 8656B: {ex}", "err")
        except Exception as ex:
            self.last_error = str(ex) or type(ex).__name__
            lost = isinstance(ex, (hp8656b.SigGenLinkError, OSError)) or not isinstance(ex, hp8656b.SigGenError)
            self.app.log(f"HP 8656B: {self.last_error}" + ("" if isinstance(ex, hp8656b.SigGenError) else
                                                            f" ({type(ex).__name__}: treated as a lost link)"), "err")
            if lost:
                # the RF output is unknown from here on if it was on (or unknown), or if this call was an RF switch
                self.gen.close()
                if was is not False or fn in (self.gen.rf, self.gen.write):
                    self.rf_unknown = True
                self.lbl.setText("connection lost")
                set_css(self.lbl, "color: #c00000")
                self._paint()
        return None

    def bus_lost(self, why):
        """The adapter failed under the LTC-20 (its device thread): the driver has closed itself (hp8656b._bus).  Shown
        as a failed 8656B command is (_send): 'connection lost', RF unknown unless it was known to be off."""
        if self.gen.connected:
            return
        self.last_error = why
        if self.gen.rf_on_closed is not False:
            self.rf_unknown = True
        self.app.log(f"HP 8656B: the GPIB adapter failed (LTC-20 exchange): {why}", "err")
        self.lbl.setText("connection lost")
        set_css(self.lbl, "color: #c00000")
        self._paint()

    def apply_values(self, freq_text, level_text, quiet=False):
        """Send frequency (MHz) and level (dBm) from a tab's settings; returns True when everything went out."""
        if not self.gen.connected:
            if not quiet:
                self.app.log("HP 8656B is not connected: frequency / level not sent", "warn")
            return False
        try:
            f = float(freq_text) if freq_text.strip() else None
            lv = float(level_text) if level_text.strip() else None
        except ValueError:
            self.app.log("HP 8656B: frequency (MHz) and level (dBm) must be numbers", "err")
            return False
        sent, ok = [], True
        if f is not None:
            if self._send(self.gen.set_frequency, f * 1e6):
                sent.append(f"{f:g} MHz")
            else:
                ok = False
        if lv is not None:
            if self._send(self.gen.set_level, lv):
                sent.append(f"{lv:g} dBm")
            else:
                ok = False
        if sent:
            self.app.log("HP 8656B set to " + ", ".join(sent), "ok")
        return ok

    def toggle_rf(self):
        want = self.btn_rf.isChecked()
        if not self.gen.connected:
            self.btn_rf.setChecked(False)
            return
        if not want or self.rf_unknown:               # off goes through rf_off (a failure is shown as RF OFF FAILED); RF
            if self.rf_off():                         # unknown (an RF off failed, link still open): a click is RF off again
                self.app.log("HP 8656B RF off", "dim")
            return
        if self._send(self.gen.rf, True) is None:
            self.btn_rf.setChecked(False)
        else:
            self.app.log("HP 8656B RF ON", "warn")
        self._paint()

    def rf_off(self):
        """Switch the generator's RF off (R2) if it is connected; a FAULT or a lost link (_rf_off_after), the switch-off
        at Quit (_make_safe) and Disconnect use it.  True when R2 went out.  A failure is logged as RF OFF FAILED and the
        RF state is shown as unknown."""
        if not self.gen.connected:
            return False
        ok = self._send(self.gen.rf, False) is not None
        if ok:
            self.rf_unknown = False
        else:
            self.rf_unknown = True
            self.app.log(f"HP 8656B RF OFF FAILED: {self.last_error} - check the generator, its RF output may still be on",
                         "fault")
        self.btn_rf.setChecked(False)
        self._paint()
        return ok

    def send_raw(self):
        """Query HP-IB: one raw command; after an R2 / R3 the RF button shows the new state."""
        cmd = self.raw.text().strip()
        if not (cmd and self.gen.connected):
            return
        if self._send(self.gen.write, cmd) is not None:
            self.raw.setText("")
            codes = hp_rf_codes(cmd)
            if codes and codes[-1] is None:           # an R3 after a code the parser does not know: RF may be on
                self.gen.rf_on = None                 # shown as 'RF ?'; Disconnect and Quit send R2
                self.app.log(f"HP 8656B: '{cmd}' holds an R3 that may have switched RF on: RF state unknown "
                             f"(RF on or off sets it)", "warn")
                self._paint()
            elif codes:                               # the last R2 / R3 in the line decides
                self.gen.rf_on = codes[-1]
                self.rf_unknown = False
                self.btn_rf.setChecked(codes[-1])
                self._paint()


# ====================================================================================== LTC-20 panel
class TempPanel(QtWidgets.QGroupBox):
    """The Conductus LTC-20 temperature controller on the HP 8656B's GPIB bus (ltc20.py), on the Experiment tab:
    Connect, the live reading, a set point by hand, and the tolerance that Experiment rows and the program tabs' Run use.
    Every exchange runs on the 'temp' device thread (a reply can take a second); the reading is polled every POLL_S.
    hist: the recent good polls, (when, reading, set point); a Run whose set point the readings have already stayed
    within its tolerance of for its hold time starts at once (settled)."""
    POLL_S = 2.0
    STALE_S = 10.0                                   # a reading older than this is not used (polls are failing)
    LOST_AFTER = 3                                   # polls in a row with no reply: the LTC-20 counts as gone
    HIST_S = 4 * 3600                                # how far back settled() can look (holds longer than this always wait)

    def __init__(self, app):
        super().__init__("Temperature: Conductus LTC-20")
        self.app = app
        self.ltc = None                              # ltc20.LTC20 while connected
        self.last = None                             # the last good poll: read_all's dict and 'when' (time.monotonic())
        self._job, self._next = None, 0.0            # the poll under way (job number), when the next one is due
        self._fails, self._said = 0, set()           # polls in a row without a reply; reading errors already logged
        self._stale = False
        self.hist = collections.deque()
        lay = QtWidgets.QVBoxLayout(self)
        lay.setContentsMargins(*MARGINS)
        lay.setSpacing(SP_XS)
        addr_box = mkcombo([str(a) for a in range(ltc20.ADDRESS_MIN, ltc20.ADDRESS_MAX + 1)], str(ltc20.DEFAULT_ADDRESS),
                           editable=True, width=55)
        addr_box.setToolTip(f"GPIB address of the LTC-20 (factory {ltc20.DEFAULT_ADDRESS}; on its front panel Setup > "
                            f"Misc > Remote I/O).  It is on the HP 8656B's bus and adapter: connect that panel first")
        self.addr = addr_box.lineEdit()
        self.sensor = mkcombo(["1", "2"], "1", width=55)
        self.sensor.setToolTip("the input whose reading is the temperature (the set point is always the heater's)")
        self.sensor.currentIndexChanged.connect(self._sensor_changed)
        self.btn_conn = QtWidgets.QPushButton("Connect")
        self.btn_conn.clicked.connect(self.toggle_connect)
        self.lbl = ElideLabel("not connected")
        set_css(self.lbl, "color: #888")
        lay.addWidget(hbox("GPIB addr", addr_box, "Sensor", self.sensor, SP_L, self.btn_conn, self.lbl, stretch_last=True))
        self.read = mklabel("—", "#888", bold=True, size=FS_XL)
        self.info = mklabel("", "#555")
        lay.addWidget(hbox(self.read, SP_L, self.info, stretch_last=True))
        self.sp = mkedit("", 70)
        self.sp.setToolTip(f"heater set point in K ({ltc20.SETPOINT_MIN_K:g} - {ltc20.SETPOINT_MAX_K:g}); Set also puts "
                           f"the LTC-20 in CONTROL")
        self.sp.returnPressed.connect(self.set_by_hand)
        self.btn_set = QtWidgets.QPushButton("Set")
        self.btn_set.clicked.connect(self.set_by_hand)
        self.band = mkedit(core.Experiment.t_band, 50)
        self.band.setToolTip("the tolerance for an Experiment row or a program tab that leaves its own ± empty: the reading "
                             "must stay within ± this many K of the set point for the Equilibrate (hold) time; saved with "
                             "the experiment list")
        lay.addWidget(hbox("Set point", self.sp, "K", self.btn_set, SP_L, "default ±", self.band, "K",
                           stretch_last=True))
        self.paint()

    @property
    def connected(self):
        return self.ltc is not None

    def _bus(self):
        return self.app.siggen.gen

    def _sensor_changed(self, *a):
        if self.ltc is not None:
            self.ltc.sensor = int(self.sensor.currentText())     # the next poll reads it
            self.last = None
            self.paint()

    def toggle_connect(self):
        if self.ltc is not None:
            self.disconnect()
            return
        try:
            addr = ltc20.check_address(self.addr.text())
            if not self._bus().connected:
                raise hp8656b.SigGenError("connect the GPIB adapter in the HP 8656B panel first: the LTC-20 is on its bus")
            ltc = ltc20.LTC20(self._bus(), addr, int(self.sensor.currentText()), log=lambda s: self.app.log_any(s, "dim"))
            idn, ex = self.app.io("temp").call(ltc.identify)
            if ex is not None:
                raise ex
        except Exception as ex:
            if isinstance(ex, hp8656b.SigGenLinkError):
                self.app.siggen.bus_lost(str(ex))
            self.app.log(f"LTC-20: {ex}", "err")
            QtWidgets.QMessageBox.critical(self, "LTC-20", str(ex))
            return
        self.ltc, self.last, self._fails, self._said, self._next = ltc, None, 0, set(), 0.0
        self.hist.clear()
        self.app.log(f"LTC-20: connected at GPIB address {addr}: {idn}", "ok")
        self.lbl.setText(f"connected, addr {addr}")
        self.lbl.setToolTip(idn)
        set_css(self.lbl, "color: #1a7f1a")
        self.paint()

    def disconnect(self, why=None):
        """Disconnect: SLLOCK0 first, so its front panel works again (one short write on this thread; the bus lock
        waits for a poll under way).  why: the link went (shown and logged); nothing is sent then.  Either way the driver
        sends nothing more, so a poll still under way stops (ltc20.LTC20.closed)."""
        ltc, self.ltc = self.ltc, None
        if ltc is not None and why is None and self._bus().connected:
            try:
                ltc.release()
            except Exception as ex:
                self.app.log(f"LTC-20: front panel not released ({ex}): press LOCAL on it", "warn")
        if ltc is not None:
            ltc.closed = True
        self.last = None
        self.hist.clear()
        self.lbl.setText("not connected" if why is None else "connection lost")
        self.lbl.setToolTip(why or "")
        set_css(self.lbl, "color: #888" if why is None else "color: #c00000")
        if why is not None and ltc is not None:
            self.app.log(f"LTC-20 link lost: {why}", "err")
        self.paint()

    def tick(self):
        """MainWindow._tick (100 ms): the adapter closed under it ends the connection; a poll when one is due."""
        if self.ltc is None:
            return
        if not self._bus().connected:
            self.disconnect("the GPIB adapter was closed (HP 8656B panel)")
            return
        if self._job is None and time.monotonic() >= self._next:
            self.poll_now()
        stale = self.last is not None and time.monotonic() - self.last["when"] > self.STALE_S
        if stale != self._stale:
            self._stale = stale
            self.paint()

    def poll_now(self):
        if self.ltc is None or self._job is not None:
            return
        ltc = self.ltc
        self._job = self.app.io("temp").submit(ltc.read_all, then=lambda r, ex: self._on_poll(ltc, r, ex))

    def _on_poll(self, ltc, res, ex):
        self._job = None
        self._next = time.monotonic() + self.POLL_S
        if ltc is not self.ltc or isinstance(ex, IOCancelled):       # disconnected since, or the program is closing
            return
        if isinstance(ex, hp8656b.SigGenLinkError):                  # the adapter itself: the 8656B is gone too
            self.app.siggen.bus_lost(str(ex))
            self.disconnect(str(ex))
            return
        if ex is not None:                                           # no reply (SigGenError), or something unexpected
            self._fails += 1
            if self._fails >= self.LOST_AFTER:
                self.disconnect(f"no reply to {self._fails} polls in a row ({ex})")
                return
            self.lbl.setText(f"no reply ({self._fails})")
            self.lbl.setToolTip(str(ex))
            set_css(self.lbl, f"color: {YELLOW}")
            return
        if self._fails:
            self.lbl.setText(f"connected, addr {ltc.address}")
            self.lbl.setToolTip(ltc.idn)
            set_css(self.lbl, "color: #1a7f1a")
        self._fails = 0
        self.last = dict(res, when=time.monotonic())
        self.hist.append((self.last["when"], res.get("t"), res.get("sp")))
        while self.hist and self.hist[0][0] < self.last["when"] - self.HIST_S:
            self.hist.popleft()
        for err in res["errors"]:
            if err not in self._said:
                self.app.log(f"LTC-20: {err}", "warn")
        self._said = set(res["errors"])
        self._stale = False
        self.paint()

    def reading(self, since=None):
        """(temperature in K, when) of the last good poll, when it holds a temperature, is not stale and finished
        after since (time.monotonic()); None otherwise."""
        last = self.last
        if self.ltc is None or not last or last.get("t") is None:
            return None
        if (since is not None and last["when"] < since) or time.monotonic() - last["when"] > self.STALE_S:
            return None
        return last["t"], last["when"]

    def band_k(self):
        """The tolerance in K; ValueError for a bad one."""
        return core.Experiment(t_band=self.band.text()).band_k()

    def settled(self, k, hold, band):
        """True when the LTC-20 already holds set point k (K) and every poll of the last hold seconds (the newest one fresh)
        had it, with the reading within ± band K: a Run with that set point need not wait."""
        if self.reading() is None:
            return False
        since = time.monotonic() - hold
        for when, t, sp in reversed(self.hist):
            if t is None or sp is None or abs(sp - k) > ltc20.SETPOINT_MATCH_K or abs(t - k) > band:
                return False
            if when <= since:
                return True
        return False                                                 # the polls do not reach back that far

    def meta(self, end=False):
        """For a data file's header: the temperature (and the set point) of the last fresh reading; {} without one."""
        r = self.reading()
        if r is None:
            return {}
        if end:
            return {"temperature_end_K": f"{r[0]:.3f}"}
        out = {"temperature_K": f"{r[0]:.3f}"}
        if self.last.get("sp") is not None:
            out["setpoint_K"] = f"{self.last['sp']:.3f}"
        return out

    def set_setpoint(self, k, then=None):
        """Send set point k (K) on the device thread; then(ok, error text) on the GUI thread.  A poll follows at once."""
        ltc = self.ltc
        if ltc is None:
            if then:
                then(False, "the LTC-20 is not connected")
            return

        def done(r, ex):
            self._next = 0.0                                         # read it back at the next tick
            if ex is None:
                self.app.log(f"LTC-20: set point {r:.3f} K", "ok")
            elif isinstance(ex, hp8656b.SigGenLinkError):
                self.app.siggen.bus_lost(str(ex))
                self.disconnect(str(ex))
            elif not isinstance(ex, IOCancelled):
                self.app.log(f"LTC-20: set point {k:g} K not set: {ex}", "err")
            if then:
                then(ex is None, "" if ex is None else str(ex))
        self.app.io("temp").submit(ltc.set_setpoint, k, then=done)

    def set_by_hand(self):
        if self.ltc is None:
            return
        if self.app.exp["active"]:
            self.app.log("LTC-20: an experiment is running and sets the temperature itself: stop it first", "err")
            return
        try:
            k = ltc20.check_setpoint(re.sub(r"\s*[Kk]$", "", self.sp.text().strip()))
        except ValueError as ex:
            self.app.log(f"LTC-20: {ex}", "err")
            return
        self.set_setpoint(k)

    def paint(self):
        """The panel's buttons and reading; Set and its box only while connected and no experiment runs."""
        con = self.ltc is not None
        free = con and not self.app.exp["active"]
        self.btn_conn.setText("Disconnect" if con else "Connect")
        self.btn_set.setEnabled(free)
        self.sp.setEnabled(free)
        self.addr.setEnabled(not con)
        last = self.last if con else None
        if not last or last.get("t") is None:
            self.read.setText("—")
            set_css(self.read, f"color: #888; font-weight: bold; font-size: {FS_XL}pt")
        else:
            self.read.setText(f"{last['t']:.3f} K")
            set_css(self.read, f"color: {'#888' if self._stale else '#000'}; font-weight: bold; font-size: {FS_XL}pt")
        parts = []
        if last:
            if last.get("sp") is not None:
                parts.append(f"set point {last['sp']:.3f} K")
            if last.get("heater") is not None:
                parts.append(f"heater {last['heater']:.1f} %")
            if last.get("state") is not None:
                parts.append(ltc20.STATES.get(last["state"], f"state {last['state']}"))
            if self._stale:
                parts.append("(old reading)")
        self.info.setText("   ".join(parts))


# ====================================================================================== password
def ask_password(parent, cfg, role, what):
    """Password prompt for a role (only "engineer" now); three tries; True when accepted."""
    title = role.capitalize()
    hint = "   (the default password is still set: change it in the Engineer window)" if cfg.uses_default_password(role) else ""
    for attempt in range(3):
        pw, ok = QtWidgets.QInputDialog.getText(parent, title, f"{what}\nPassword:{hint}", QtWidgets.QLineEdit.EchoMode.Password)
        if not ok:
            return False
        if cfg.check_password(role, pw):
            return True
        QtWidgets.QMessageBox.warning(parent, title, "Wrong password." + ("" if attempt < 2 else " Giving up."))
    return False


class EngineerWindow(QtWidgets.QDialog):
    """Ctrl+Shift+E, behind the engineer password: the password, how the timing Pico is reached (USB or SPI), and
    system settings."""

    def __init__(self, app):
        super().__init__(app)
        self.app = app
        self.setWindowTitle("Engineer")
        lay = QtWidgets.QVBoxLayout(self)
        tabs = QtWidgets.QTabWidget()
        lay.addWidget(tabs, 1)
        # --- password
        pw = QtWidgets.QWidget()
        pl = QtWidgets.QFormLayout(pw)
        e1, e2 = QtWidgets.QLineEdit(), QtWidgets.QLineEdit()
        for e in (e1, e2):
            e.setEchoMode(QtWidgets.QLineEdit.EchoMode.Password)
        b = QtWidgets.QPushButton("Change")
        b.clicked.connect(lambda *a: self.change_pw("engineer"))
        pl.addRow("Engineer password", hbox(e1, "repeat", e2, b))
        self.pw_fields = {"engineer": (e1, e2)}
        pl.addRow("", mklabel("The password is stored as a salted SHA-256 hash in " + app.cfg.path, "#666"))
        tabs.addTab(pw, "Password")
        # --- link
        lk = QtWidgets.QWidget()
        ll = QtWidgets.QFormLayout(lk)
        spec = app.cfg["timing_link"]
        r_usb, r_spi = QtWidgets.QRadioButton("USB serial"), QtWidgets.QRadioButton("SPI")
        (r_spi if spec.get("type", "usb") == "spi" else r_usb).setChecked(True)
        bus, dev = QtWidgets.QSpinBox(), QtWidgets.QSpinBox()
        bus.setRange(0, 7)
        dev.setRange(0, 7)
        bus.setValue(int(spec.get("bus", 0)))
        dev.setValue(int(spec.get("device", 0)))
        ll.addRow("Timing Pico", hbox(r_usb, r_spi, SP_L, "SPI bus", bus, "device (CE)", dev))
        self.link_widgets = {"timing_link": (r_spi, bus, dev)}
        self.spi_speed = QtWidgets.QSpinBox()
        self.spi_speed.setRange(50000, 2000000)
        self.spi_speed.setSingleStep(50000)
        self.spi_speed.setValue(int(app.cfg["spi_speed"]))
        ll.addRow("SPI clock (Hz)", self.spi_speed)
        bad = getattr(app.link.ser, "bad_frames", None)          # SPI only: reply frames dropped for a bad checksum
        if bad is not None:
            ll.addRow("SPI frames dropped", mklabel(f"{bad} frame(s) from the timing Pico failed their checksum since it was "
                                                    "connected", "#666"))
        note = mklabel("SPI: Raspberry Pi SPI0 (MOSI GPIO10, MISO GPIO9, SCLK GPIO11), CE0 -> timing Pico; spidev must be "
                       "installed and the Pico runs with TRANSPORT = \"spi\" and spi_link.py.", "#666")
        note.setWordWrap(True)                   # the window keeps its size on a small screen
        ll.addRow("", note)
        bl = QtWidgets.QPushButton("Save link (reconnect afterwards)")
        bl.clicked.connect(self.save_links)
        ll.addRow("", bl)
        tabs.addTab(lk, "Link")
        # --- system (in a scroll area: the gate-delay table makes it taller than a small screen)
        sw = QtWidgets.QWidget()
        swl = QtWidgets.QFormLayout(sw)
        self.full = QtWidgets.QCheckBox("start in full screen (F11 toggles)")
        self.full.setChecked(bool(app.cfg["fullscreen"]))
        swl.addRow("Display", self.full)
        self.board = QtWidgets.QComboBox()                # the lane map: the firmware is the same on every board
        for b in core.BOARDS.values():
            self.board.addItem(f"{b.name}   ({', '.join(o.name for o in b.outputs[4:10])} on GP4..GP9)", b.key)
        self.board.setCurrentIndex(max(0, self.board.findData(app.cfg["board"])))
        swl.addRow("Timing board", hbox(self.board, stretch_last=True))
        note = mklabel(f"Which lane each GP pin drives; the GUI uses it from its next start (running now: {app.board.name}).",
                       "#666")
        note.setWordWrap(True)
        swl.addRow("", note)
        swl.addRow("Gate delays", self._gate_delays())
        info = f"timing Pico: {app.link.info.get('id', '-')} {app.link.info.get('version', '')}    Qt: {QT_LIB}    config: {app.cfg.path}"
        swl.addRow("Versions", mklabel(info, "#666"))
        bsys = QtWidgets.QPushButton("Save system settings")
        bsys.clicked.connect(self.save_system)
        swl.addRow("", hbox(bsys, stretch_last=True))
        sa = QtWidgets.QScrollArea()
        sa.setWidgetResizable(True)
        sa.setFrameShape(QtWidgets.QFrame.Shape.NoFrame)
        sa.setWidget(sw)
        tabs.addTab(sa, "System")
        bb = QtWidgets.QDialogButtonBox(QtWidgets.QDialogButtonBox.StandardButton.Close)
        bb.rejected.connect(self.reject)
        lay.addWidget(bb)
        self.resize(860, 560)

    def _gate_delays(self):
        """The gate-delay table (audit R-01): per driver lane of the board in use, the assert (tdA) and release (tdR)
        delay from the TRIG OUT edge to the RF switch, the -VSW it was measured at and the -VSW set now, the date, and a
        Test button per lane that loads the lane's fixed test sequence into the Manual tab (core.calibration_setup)."""
        cal = dict(core.default_gate_cal(), **(self.app.cfg["gate_cal"] or {}))
        lanes = {core.LEGACY_KEYS.get(k, k): v for k, v in dict(cal.get("lanes") or {}).items()}
        box = QtWidgets.QWidget()
        lay = QtWidgets.QVBoxLayout(box)
        lay.setContentsMargins(0, 0, 0, 0)
        lay.setSpacing(SP_S)
        self.cal_on = QtWidgets.QCheckBox("compensate (each driver-lane gate plays early by its delays)")
        self.cal_on.setToolTip("so each gate reaches its RF switch at the programmed time and width")
        self.cal_on.setChecked(bool(cal.get("on", True)))
        lay.addWidget(self.cal_on)
        grid = QtWidgets.QGridLayout()
        grid.setHorizontalSpacing(SP_L)
        grid.setVerticalSpacing(SP_XS)
        for col, text in enumerate(("Lane", "Assert tdA", "Release tdR", "")):
            grid.addWidget(mklabel(text, "#444", bold=True), 0, col)
        self.cal_rows = {}
        for row, key in enumerate(self.app.board.driver, 1):
            spins = []
            for col, v in ((1, 0), (2, 1)):
                sp = QtWidgets.QDoubleSpinBox()
                sp.setRange(0.0, core.CAL_MAX_NS)
                sp.setDecimals(1)
                sp.setSuffix(" ns")
                try:
                    sp.setValue(float((lanes.get(key) or (0, 0))[v]))
                except (TypeError, ValueError, IndexError):
                    sp.setValue(0.0)
                grid.addWidget(sp, row, col)
                spins.append(sp)
            grid.addWidget(QtWidgets.QLabel(core.NAME[key]), row, 0)
            bt = QtWidgets.QPushButton("Test sequence")
            bt.setToolTip(f"load the fixed test sequence for {core.NAME[key]} into the Manual tab (replaces its outputs)")
            bt.clicked.connect(lambda *a, k=key: self.load_test(k))
            grid.addWidget(bt, row, 3)
            self.cal_rows[key] = tuple(spins)
        grid.setColumnStretch(4, 1)
        lay.addLayout(grid)
        self.vsw_cal, self.vsw_now = QtWidgets.QDoubleSpinBox(), QtWidgets.QDoubleSpinBox()
        for sp, k in ((self.vsw_cal, "vsw"), (self.vsw_now, "vsw_now")):
            sp.setRange(-30.0, 0.0)
            sp.setDecimals(2)
            sp.setSingleStep(0.1)
            sp.setSuffix(" V")
            try:
                sp.setValue(float(cal.get(k, -7.5)))
            except (TypeError, ValueError):
                sp.setValue(-7.5)
        self.cal_date = QtWidgets.QLineEdit(str(cal.get("date") or ""))
        self.cal_date.setPlaceholderText("YYYY-MM-DD")
        self.cal_date.setFixedWidth(105)
        today = QtWidgets.QPushButton("Today")
        today.clicked.connect(lambda *a: self.cal_date.setText(time.strftime("%Y-%m-%d")))
        lay.addWidget(hbox("-VSW when measured", self.vsw_cal, "on", self.cal_date, today, SP_L,
                           "-VSW set now", self.vsw_now, stretch_last=True))
        note = mklabel(f"Measure with the cable and switch in use, compensation off: Test sequence plays TRIG 0-1 µs, the "
                       f"lane 2-4 µs ({core.NAME[self.app.board.tx_gate]} 1-5 µs around a phase lane, 0° around "
                       f"{core.NAME[self.app.board.tx_gate]}), every 20 µs until Stop. Trigger the scope on TRIG OUT; at the "
                       f"RF switch output take the 50 % points: tdA = rise - 2 µs, tdR = fall - 4 µs. A compensated gate "
                       f"must play at least {core.CAL_MIN_GATE} clocks; -VSW more than {core.VSW_TOLERANCE:g} V from the "
                       f"measurement is warned (4.5-4.8 ns per volt).", "#666")
        note.setWordWrap(True)
        lay.addWidget(note)
        return box

    def gate_cal(self):
        """The table as the widgets show it, in the config's form (core.default_gate_cal)."""
        return {"on": self.cal_on.isChecked(), "vsw": round(self.vsw_cal.value(), 2),
                "vsw_now": round(self.vsw_now.value(), 2), "date": self.cal_date.text().strip(),
                "lanes": {k: [a.value(), r.value()] for k, (a, r) in self.cal_rows.items() if a.value() or r.value()}}

    def load_test(self, key):
        """The calibration helper: lane `key`'s test sequence (core.calibration_setup) into the Manual tab, with the
        compensation switched off for the measurement (in force at once, saved with the next Save)."""
        app = self.app
        if app.running or app._busy:
            QtWidgets.QMessageBox.warning(self, "Engineer", "Stop the run first.")
            return
        if QtWidgets.QMessageBox.question(
                self, "Engineer", f"Load the test sequence for {core.NAME[key]} into the Manual tab?\n\nIt replaces the "
                f"Manual tab's outputs and settings (save the program first if you need it), and switches the gate-delay "
                f"compensation off so the scope measures the plain delays. Tick it again after typing them in."
                ) != QtWidgets.QMessageBox.StandardButton.Yes:
            return
        self.cal_on.setChecked(False)
        cal = self.gate_cal()
        try:
            core.use_gate_cal(cal)
        except ValueError as ex:
            QtWidgets.QMessageBox.warning(self, "Engineer", f"The gate-delay table is not valid: {ex}")
            return
        app.cfg["gate_cal"] = cal
        setup = dataclasses.replace(core.calibration_setup(app.get_setup(), key), scope={})
        app.load_setup(setup)
        app.log(f"test sequence for {core.NAME[key]} in the Manual tab (TRIG 0-1 µs, {core.NAME[key]} 2-4 µs, every "
                f"20 µs until Stop); gate-delay compensation OFF until it is ticked again (Engineer > System)", "warn")

    def change_pw(self, role):
        e1, e2 = self.pw_fields[role]
        if e1.text() != e2.text():
            QtWidgets.QMessageBox.warning(self, "Engineer", "The two entries differ.")
            return
        cfg, key = self.app.cfg, role + "_pw"
        old = cfg.data.get(key)
        try:
            cfg.set_password(role, e1.text())
        except ValueError as ex:
            QtWidgets.QMessageBox.warning(self, "Engineer", str(ex))
            return
        except OSError as ex:
            # set_password changes the hash before it saves: put the old one back, so the password in force is the one
            # on disk and the one the operator is told about (a new one only in memory would be gone after a restart)
            if old is None:
                cfg.data.pop(key, None)
            else:
                cfg.data[key] = old
            self.app.log(f"{role} password not changed: cannot save the settings to {cfg.path}: {ex}", "err")
            QtWidgets.QMessageBox.warning(self, "Engineer", f"The {role} password was not changed: the settings file "
                                                            f"could not be written ({ex}).")
            return
        e1.clear()
        e2.clear()
        self.app.log(f"{role} password changed", "ok")

    def save_links(self):
        for key, (r_spi, bus, dev) in self.link_widgets.items():
            spec = self.app.cfg[key]
            spec["type"] = "spi" if r_spi.isChecked() else "usb"
            spec["bus"], spec["device"] = bus.value(), dev.value()
        self.app.cfg["spi_speed"] = self.spi_speed.value()
        saved = self.app.save_config()
        self.app.refresh_ports()
        kinds = "timing " + self.app.cfg["timing_link"]["type"]
        if saved:
            self.app.log("link settings saved: " + kinds, "ok")
        else:
            self.app.log("link settings apply for this session but were not saved: " + kinds, "warn")
            QtWidgets.QMessageBox.warning(self, "Engineer", "The link settings apply now but could not be saved (see the log).")

    def save_system(self):
        """Display: full screen or not, and the timing board (its lanes), both at the next start (F11 toggles full
        screen meanwhile; the tabs were built for the board in use, so it changes only with a restart).  The gate-delay
        table applies at once (the program is compiled again)."""
        cfg = self.app.cfg
        cal = self.gate_cal()
        try:
            core.use_gate_cal(cal)                   # checked first: a bad table saves nothing
        except ValueError as ex:
            QtWidgets.QMessageBox.warning(self, "Engineer", f"The gate-delay table is not valid: {ex}")
            return
        cfg["fullscreen"] = self.full.isChecked()
        cfg["board"] = self.board.currentData()
        cfg["gate_cal"] = cal
        self.app.recompile()                         # the program on show with the table now in force
        self.app.log_gate_cal()
        if self.app.save_config():
            board = core.BOARDS[cfg["board"]]
            later = "" if board is self.app.board else f" (restart the GUI: the {self.app.board.name} lanes are in use until then)"
            self.app.log("system settings saved: " + ("full screen" if cfg["fullscreen"] else "a window")
                         + f", timing board {board.name} at the next start" + later, "ok" if not later else "warn")
        else:
            QtWidgets.QMessageBox.warning(self, "Engineer", "The system settings could not be saved (see the log).")


# ====================================================================================== timing diagram
def time_ticks(t0, t1, fsys, steps=8):
    """Ticks for a time axis over t0..t1 (clock cycles): (seconds, labelled) pairs, a labelled one about every
    1/steps of the view on a 1-2-5 scale and four small ones between."""
    raw = (t1 - t0) / fsys / steps
    mag = 10 ** math.floor(math.log10(raw)) if raw > 0 else 1
    step = next(m * mag for m in (1, 2, 5, 10) if m * mag >= raw)
    minor = step / 5
    n = math.ceil(t0 / fsys / minor)
    while n * minor <= t1 / fsys:
        yield n * minor, n % 5 == 0
        n += 1


def bar_segments(pl, t0, t1, X, left, right, starts=None):
    """Pixel spans [xs, xe] of the pulses (start, end) in pl that fall in the view, touching ones merged.  starts: the
    pulses' start times, when the caller keeps them (Diagram does, per program and scan)."""
    segs = []
    j = max(0, bisect.bisect_left(starts if starts is not None else [q[0] for q in pl], t0) - 1)
    while j < len(pl) and pl[j][0] <= t1:
        s, e = pl[j]
        j += 1
        if e < t0:
            continue
        xs, xe = max(X(s), left), min(X(e), right)
        xe = max(xe, xs + 1.5)
        if segs and xs <= segs[-1][1] + 1:
            segs[-1][1] = max(segs[-1][1], xe)
        else:
            segs.append([xs, xe])
    return segs


class Diagram(QtWidgets.QWidget):
    """Bars where an output is on, one lane per output, a combined attenuation lane in dB, and a time axis."""
    NARROW = 600              # narrower than this (beside the Manual tab's pulses) the lanes leave out their GPn labels

    def __init__(self, app):
        super().__init__()
        self.app = app
        self.comp, self.view, self.k, self.att_bits = None, None, 0, False
        self.note = ""                         # shown when there is no program to draw
        self._drag = None
        self._cache = None                     # (comp, k, Atten lane segments, their starts, {lane: pulse starts}): _lanes_of
        self.setMinimumHeight(220)
        self.setMouseTracking(False)
        self.setAutoFillBackground(True)
        pal = self.palette()
        pal.setColor(QtGui.QPalette.ColorRole.Window, QtGui.QColor("white"))
        self.setPalette(pal)

    def lanes(self):
        return list(POUT) + (list(OUT[10:]) if self.att_bits else [None])

    def set_data(self, comp, k, att_bits):
        if self._cache is not None and self._cache[0] is not comp:
            self._cache = None                 # another program: its segments are worked out at the next paint
        self.comp, self.k, self.att_bits = comp, k, att_bits
        self.refresh()

    def fit(self):
        c = self.comp
        if c:
            span = max(c.scan_cycles, 100)
            act = c.active_cycles
            end = span if (act == 0 or act > 0.25 * span) else min(span, int(act * 1.15) + 50)
            self.view = (-0.01 * end, 1.01 * end)
        self.refresh()

    def refresh(self):
        self.update()

    def zoom(self, t, f):
        """Zoom the view by f about time t (clock cycles), down to 20 cycles across."""
        t0, t1 = self.view
        if (t1 - t0) * f >= 20:
            self.view = (t - (t - t0) * f, t + (t1 - t) * f)
            self.refresh()

    def _geom(self):
        W, H = max(self.width(), 200), max(self.height(), 150)
        return (128 if W >= self.NARROW else 80), W - 16, 6, (H - 44) / len(self.lanes())

    def _x2t(self, x):
        left, right = self._geom()[:2]
        t0, t1 = self.view
        return t0 + (x - left) * (t1 - t0) / (right - left)

    @staticmethod
    def _att_segments(states):
        segs, t = [], 0
        for pat, dur in states:
            db = core.atten_db(pat & core.ATT_MASK)
            if segs and segs[-1][2] == db:
                segs[-1] = (segs[-1][0], t + dur, db)
            else:
                segs.append((t, t + dur, db))
            t += dur
        return segs

    def _lanes_of(self, comp, k):
        """Scan k's Atten lane segments, their start times and each output lane's pulse start times, worked out once
        per program and scan: a repaint (wheel notch, drag) then only bisects for the part in view instead of going
        over every state of a long looped program."""
        c = self._cache
        if c is None or c[0] is not comp or c[1] != k:
            segs = self._att_segments(comp.scan_states[k] if comp.scan_states else [])
            pulses = comp.scan_pulses[k] if comp.scan_pulses else {}
            c = self._cache = (comp, k, segs, [s for s, _, _ in segs], {key: [q[0] for q in pl] for key, pl in pulses.items()})
        return c[2], c[3], c[4]

    @staticmethod
    def _in_view(segs, starts, t0, t1):
        """The segments (start, end, dB) that reach into t0..t1 (touching counts), as a scan over all of them would give:
        from the one that ends at or after t0, found by bisection (the segments follow on from each other)."""
        j = max(0, bisect.bisect_left(starts, t0) - 1)
        while j < len(segs) and segs[j][0] <= t1:
            if segs[j][1] >= t0:
                yield segs[j]
            j += 1

    def paintEvent(self, ev):
        p = QtGui.QPainter(self)
        p.fillRect(self.rect(), QtGui.QColor(paper("#ffffff")))     # dark look: dark paper
        p.setRenderHint(QtGui.QPainter.RenderHint.Antialiasing, False)
        if not self.comp or not self.view:
            if self.note:
                p.setPen(QtGui.QColor(ink("#888")))
                p.drawText(QtCore.QRectF(0, 0, self.width(), self.height()), Qt.AlignmentFlag.AlignCenter, self.note)
            p.end()
            return
        comp, (t0, t1) = self.comp, self.view
        k = min(self.k, comp.cycle_len - 1)
        left, right, top, lane = self._geom()
        gp_col = self.width() >= self.NARROW          # narrow: the pulse table beside it already lists the GPn
        lanes = self.lanes()
        sx = (right - left) / (t1 - t0)
        X = lambda t: left + (t - t0) * sx
        axis_y = top + len(lanes) * lane + 4
        small = QtGui.QFont()
        small.setPointSize(FS_S)
        bold = QtGui.QFont()
        bold.setPointSize(FS_M)
        bold.setBold(True)
        small_bold = QtGui.QFont(small)
        small_bold.setBold(True)
        # axis scale
        p.setFont(small)
        for ts, major in time_ticks(t0, t1, comp.fsys, steps=max(2, min(8, int(right - left) // 64))):   # labels ≥ 64 px apart
            x = X(ts * comp.fsys)
            if major:
                p.setPen(QtGui.QColor(ink("#e8e8e8")))
                p.drawLine(QtCore.QPointF(x, top), QtCore.QPointF(x, axis_y))
                p.setPen(QtGui.QColor(ink("#333")))
                p.drawLine(QtCore.QPointF(x, axis_y), QtCore.QPointF(x, axis_y + 7))
                p.drawText(QtCore.QRectF(x - 60, axis_y + 8, 120, 14), Qt.AlignmentFlag.AlignHCenter | Qt.AlignmentFlag.AlignTop,
                           core.fmt_time(ts, 4))
            else:
                p.setPen(QtGui.QColor(ink("#666")))
                p.drawLine(QtCore.QPointF(x, axis_y), QtCore.QPointF(x, axis_y + 3))
        p.setPen(QtGui.QColor(ink("#333")))
        p.drawLine(QtCore.QPointF(left, axis_y), QtCore.QPointF(right, axis_y))
        p.setPen(QtGui.QColor(ink("#555")))
        p.drawText(QtCore.QRectF(right - 100, axis_y + 21, 100, 14), Qt.AlignmentFlag.AlignRight | Qt.AlignmentFlag.AlignTop, "time  →")
        if t0 <= comp.scan_cycles <= t1:
            x = X(comp.scan_cycles)
            pen = QtGui.QPen(QtGui.QColor(ink("#999")))
            pen.setStyle(Qt.PenStyle.DashLine)
            p.setPen(pen)
            p.drawLine(QtCore.QPointF(x, top), QtCore.QPointF(x, axis_y))
            p.drawText(QtCore.QRectF(x - 104, top + 2, 100, 14), Qt.AlignmentFlag.AlignRight | Qt.AlignmentFlag.AlignTop, "end of scan")
        if comp.external and t0 <= 0 <= t1:
            p.setPen(QtGui.QColor(ink("#b36b00")))
            p.drawText(QtCore.QRectF(X(0) + 3, axis_y - 16, 120, 14), Qt.AlignmentFlag.AlignLeft | Qt.AlignmentFlag.AlignBottom, "⚡ trigger")
        pulses = comp.scan_pulses[k] if comp.scan_pulses else {}
        att_segs, att_starts, starts = self._lanes_of(comp, k)
        base = QtGui.QColor(paper("#ffffff")).getRgb()[:3]      # the Atten bars shade from the paper
        for i, o in enumerate(lanes):
            y0 = top + i * lane
            hi, lo = y0 + lane * 0.18, y0 + lane * 0.82
            p.fillRect(QtCore.QRectF(0, y0, left - 6, lane), QtGui.QColor(paper("#f5f5f5" if i % 2 else "#ffffff")))
            if o is None:
                p.setFont(bold)
                p.setPen(QtGui.QColor(ink(ATT_COLOR)))
                p.drawText(QtCore.QRectF(8, y0, 70, lane), Qt.AlignmentFlag.AlignLeft | Qt.AlignmentFlag.AlignVCenter, "Atten")
                p.setFont(small)
                p.setPen(QtGui.QColor(ink("#999")))
                if gp_col:
                    p.drawText(QtCore.QRectF(left - 60, y0, 50, lane), Qt.AlignmentFlag.AlignRight | Qt.AlignmentFlag.AlignVCenter, "GP10-15")
                p.setPen(QtGui.QColor(ink("#dcdcdc")))
                p.drawLine(QtCore.QPointF(left, lo), QtCore.QPointF(right, lo))
                text_h = QtGui.QFontMetricsF(bold).height()
                if lo - hi < text_h:                  # a short graph: the bar takes the lane, so its dB label is not cut
                    hi, lo = y0 + 1, y0 + lane - 1
                att_font = bold if lo - hi >= text_h else small_bold
                for s, e, db in self._in_view(att_segs, att_starts, t0, t1):
                    xs, xe = max(X(s), left), min(X(e), right)
                    if xe - xs < 1:
                        continue
                    shade = 0.25 + 0.75 * db / 42
                    col = QtGui.QColor(*[int(b + (v - b) * shade) for v, b in zip(ATT_RGB, base)])   # paper -> ATT_COLOR
                    p.setPen(QtGui.QColor(ink(ATT_COLOR)))
                    p.setBrush(col)
                    p.drawRect(QtCore.QRectF(xs, hi, xe - xs, lo - hi))
                    if xe - xs > 30:
                        p.setPen(QtGui.QColor("#ffffff" if shade > 0.6 else ink("#223")))
                        p.setFont(att_font)
                        p.drawText(QtCore.QRectF(xs, hi, xe - xs, lo - hi), Qt.AlignmentFlag.AlignCenter, f"{db} dB")
                        p.setFont(small)
                p.setBrush(Qt.BrushStyle.NoBrush)
                continue
            pl = pulses.get(o.key, [])
            col = QtGui.QColor(ink(o.color if pl else "#c8c8c8"))
            p.setFont(bold)
            p.setPen(col)
            p.drawText(QtCore.QRectF(8, y0, 90, lane), Qt.AlignmentFlag.AlignLeft | Qt.AlignmentFlag.AlignVCenter, o.name)
            p.setFont(small)
            p.setPen(QtGui.QColor(ink("#999")))
            if gp_col:
                p.drawText(QtCore.QRectF(left - 60, y0, 50, lane), Qt.AlignmentFlag.AlignRight | Qt.AlignmentFlag.AlignVCenter, f"GP{o.gpio}")
            p.setPen(QtGui.QColor(ink("#dcdcdc")))
            p.drawLine(QtCore.QPointF(left, lo), QtCore.QPointF(right, lo))
            for xs, xe in bar_segments(pl, t0, t1, X, left, right, starts.get(o.key)):
                p.fillRect(QtCore.QRectF(xs, hi, xe - xs, lo - hi), col)
        if comp.cycle_len > 1:
            p.setPen(QtGui.QColor(ink("#555")))
            p.setFont(bold)
            p.drawText(QtCore.QRectF(right - 300, top + 2, 300, 14), Qt.AlignmentFlag.AlignRight | Qt.AlignmentFlag.AlignTop,
                       f"scan {k + 1} of the {comp.cycle_len}-scan phase cycle")
        p.end()

    def wheelEvent(self, ev):
        """Zoom about the pointer in proportion to the turn (one wheel notch = 1.25 x); sideways swipes and the empty
        begin / end events of a trackpad scroll are passed on instead of zooming out."""
        y = ev.angleDelta().y()
        if not self.view or y == 0:
            ev.ignore()
            return
        self.zoom(self._x2t(ev.position().x()), min(4.0, max(0.25, 0.8 ** (y / 120))))
        ev.accept()

    def mousePressEvent(self, ev):
        self._drag = (ev.position().x(), self.view)

    def mouseMoveEvent(self, ev):
        if not self._drag or not self.view:
            return
        left, right = self._geom()[:2]
        x0, (t0, t1) = self._drag
        dt = (ev.position().x() - x0) * (t1 - t0) / (right - left)
        self.view = (t0 - dt, t1 - dt)
        self.refresh()

    def mouseReleaseEvent(self, ev):
        self._drag = None

    def mouseDoubleClickEvent(self, ev):
        self.fit()


# ====================================================================================== scope / data tab
class TracePlot(QtWidgets.QWidget):
    """The last acquired traces, one colour per channel."""
    COLORS = {1: "#d62728", 2: "#1f77b4"}

    def __init__(self):
        super().__init__()
        self.traces = {}
        self.setMinimumHeight(120)
        self.setAutoFillBackground(True)
        pal = self.palette()
        pal.setColor(QtGui.QPalette.ColorRole.Window, QtGui.QColor("white"))
        self.setPalette(pal)

    def set_traces(self, traces):
        self.traces = traces
        self.update()

    def paintEvent(self, ev):
        p = QtGui.QPainter(self)
        p.fillRect(self.rect(), QtGui.QColor(paper("#ffffff")))     # dark look: dark paper
        W, H = self.width(), self.height()
        p.setPen(QtGui.QColor(ink("#ddd")))
        p.drawRect(0, 0, W - 1, H - 1)
        traces = {ch: tr for ch, tr in self.traces.items() if len(tr[1])}    # a channel without points is left out
        if not traces:
            p.setPen(QtGui.QColor(ink("#888")))
            p.drawText(QtCore.QRectF(0, 0, W, H), Qt.AlignmentFlag.AlignCenter, "no data" if self.traces else "no acquisition yet")
            p.end()
            return
        vs = [v for t, vv, _ in traces.values() for v in vv]
        vmin, vmax = min(vs), max(vs)
        if vmax - vmin < 1e-12:
            vmax = vmin + 1e-6
        for ch, (t, v, info) in traces.items():
            n = len(v)
            if n < 2:
                continue
            step = max(1, n // (W * 2))
            pen = QtGui.QPen(QtGui.QColor(ink(self.COLORS.get(ch, "#333"))))
            p.setPen(pen)
            pts = [QtCore.QPointF(4 + (W - 8) * i / (n - 1), 4 + (H - 8) * (1 - (v[i] - vmin) / (vmax - vmin))) for i in range(0, n, step)]
            p.drawPolyline(QtGui.QPolygonF(pts))
        p.setPen(QtGui.QColor(ink("#666")))
        p.drawText(6, 14, f"{vmin:.3g} .. {vmax:.3g} V   " + "  ".join(f"ch{ch}: {len(v)} pts" for ch, (t, v, _) in traces.items()))
        p.end()


class CountValidator(QtGui.QIntValidator):
    """Whole numbers bottom..top.  When editing ends on a value the box cannot take (1, 0, empty), fixup puts in what
    is used instead: the nearest allowed count, or the default for an empty box (a plain QIntValidator leaves the 1 on
    show while the scope gets 2)."""
    def fixup(self, text):
        try:
            return str(max(self.bottom(), min(int(text.strip()), self.top())))
        except ValueError:
            return str(dsox.DEFAULT_SETTINGS["acq_count"])


def run_averages(acq_type, scans):
    """The averages a Run asks the scope for (ScopeTab.on_run_start -> dsox.arm): AVER over more than one scan
    averages the run's scans (:RUN, at most dsox.ACQ_COUNT_MAX); None is a single shot (:SINGle): 1 scan, until Stop
    (scans 0), NORM or HRES.  The Averages box plays no part in it."""
    if str(acq_type).upper() != "AVER" or not scans or scans <= 1:
        return None
    return dsox.clamp_count(scans)


def show_value(v):
    """A scope setting for the log: on / off, a number without trailing zeros, or the text."""
    if isinstance(v, bool):
        return "on" if v else "off"
    return f"{v:.6g}" if isinstance(v, float) else str(v)


class ScopeTab(QtWidgets.QWidget):
    """Keysight DSOX2002A over USB: connection, channel / timebase / trigger / acquisition settings, where the
    data goes, and acquisition after each run (or on demand)."""

    def __init__(self, app):
        super().__init__()
        self.app = app
        self.scope = dsox.DSOX2002A(log=lambda s: app.log_any(s, "dim"))    # the driver runs on the scope's thread
        self.was_lost = False                  # the driver dropped the session (lost link); Connect / Disconnect clear it
        self._jobs = 0                         # scope jobs under way on its thread: Connect, Apply and Acquire now wait
        self.armed = None                      # (settings, averages) the run under way armed with, for its data file
        self.count_sent = None                 # the :ACQuire:COUNt last sent (AVER), for Acquire now's data file
        self._run_scans = None                 # the scans the next Run takes (show_run); None: no program to run
        cfg = app.cfg["scope"]
        v = QtWidgets.QVBoxLayout(self)
        v.setContentsMargins(*MARGINS)
        v.setSpacing(SP_S)
        # connection
        cg = QtWidgets.QGroupBox("Keysight DSOX2002A (USB)")
        cl = QtWidgets.QHBoxLayout(cg)
        self.res = QtWidgets.QComboBox()
        self.res.setEditable(True)
        self.res.setMinimumWidth(320)
        rb = QtWidgets.QPushButton("↻")
        rb.setFixedWidth(28)
        rb.clicked.connect(self.refresh)
        self.btn_conn = QtWidgets.QPushButton("Connect")
        self.btn_conn.clicked.connect(self.toggle_connect)
        self.lbl = mklabel("not connected", "#888")
        cl.addWidget(QtWidgets.QLabel("VISA resource"))
        cl.addWidget(self.res)
        cl.addWidget(rb)
        cl.addWidget(self.btn_conn)
        cl.addWidget(self.lbl, 1)
        v.addWidget(cg)
        # settings
        sg = QtWidgets.QGroupBox("Channels, timebase, trigger, acquisition")
        sl = QtWidgets.QGridLayout(sg)
        sl.setHorizontalSpacing(SP_M)
        sl.setVerticalSpacing(SP_XS)
        st = dict(dsox.DEFAULT_SETTINGS)
        st.update(cfg.get("settings", {}))
        if isinstance(cfg.get("settings"), dict):      # "trig_out" (the TRIG OUT box, removed 2026-10-01: the scope's TRIG
            cfg["settings"].pop("trig_out", None)      # OUT is always on) from an older config: dropped, never saved again
        self.w = {}
        for r, ch in enumerate(dsox.CHANNELS):
            en = QtWidgets.QCheckBox(f"Channel {ch}")
            en.setChecked(bool(st[f"ch{ch}"]))
            sc, off = mkedit(str(st[f"ch{ch}_scale"]), 60), mkedit(str(st[f"ch{ch}_offset"]), 60)
            self.w[f"ch{ch}"], self.w[f"ch{ch}_scale"], self.w[f"ch{ch}_offset"] = en, sc, off
            sl.addWidget(en, r, 0)
            sl.addWidget(hbox("V/div", sc, "offset (V)", off, stretch_last=True), r, 1)
        self.w["coupling"] = mkcombo(("DC", "AC"), st["coupling"], width=60)
        self.w["timebase"] = mkedit(str(st["timebase"]), 70)
        self.w["delay"] = mkedit(str(st["delay"]), 70)
        sl.addWidget(QtWidgets.QLabel("Coupling"), 2, 0)
        sl.addWidget(hbox(self.w["coupling"], SP_L, "Timebase (s/div)", self.w["timebase"], SP_L, "delay (s)", self.w["delay"], stretch_last=True), 2, 1)
        self.w["trig_source"] = mkcombo(("EXT", "CH1", "CH2"), st["trig_source"], width=60)
        self.w["trig_slope"] = mkcombo(("POS", "NEG"), st["trig_slope"], width=60)
        self.w["trig_level"] = mkedit(str(st["trig_level"]), 60)
        sl.addWidget(QtWidgets.QLabel("Trigger"), 3, 0)
        sl.addWidget(hbox(self.w["trig_source"], "slope", self.w["trig_slope"], "level (V)", self.w["trig_level"],
                          SP_L, mklabel("(EXT = the Pico's TRIG output on J9)", "#666"), stretch_last=True), 3, 1)
        self.w["acq_type"] = mkcombo(("NORM", "AVER", "HRES"), st["acq_type"], width=70)
        self.w["acq_count"] = mkedit(str(st["acq_count"]), 50)
        self.w["acq_count"].setValidator(CountValidator(dsox.ACQ_COUNT_MIN, dsox.ACQ_COUNT_MAX, self))
        self.w["acq_count"].setToolTip(f"AVER: the count Apply to scope (and Connect) sends, {dsox.ACQ_COUNT_MIN} - "
                                       f"{dsox.ACQ_COUNT_MAX}; Acquire now fetches what the scope averaged with it.\n"
                                       f"A Run sets its own count: its scan count (shown on the left).")
        self.w["points"] = mkcombo([], width=80)           # only what the scope can deliver for the acquisition type
        self.w["points"].setToolTip("AVER: at most 1000 points; NORM and HRES: up to 100000 (the raw record)")
        self._fill_points(st["points"])
        self.w["acq_type"].currentTextChanged.connect(lambda *a: self._fill_points())
        self.btn_apply = QtWidgets.QPushButton("Apply to scope")
        self.btn_apply.clicked.connect(self.apply)
        sl.addWidget(QtWidgets.QLabel("Acquisition"), 4, 0)
        sl.addWidget(hbox(self.w["acq_type"], SP_L, "points", self.w["points"], SP_L, self.btn_apply, stretch_last=True), 4, 1)
        # the averages: a Run averages its own scans (run_averages), the box counts for Apply to scope / Acquire now only
        self.lbl_run = mklabel("", bold=True)
        self.lbl_count = mklabel("Apply to scope / Acquire now:", "#666")
        sl.addWidget(QtWidgets.QLabel("Averages"), 5, 0)
        sl.addWidget(hbox(self.lbl_run, SP_L, self.lbl_count, self.w["acq_count"], stretch_last=True), 5, 1)
        sl.setColumnStretch(1, 1)
        # data storage
        dg = QtWidgets.QGroupBox("Data storage")
        dl = QtWidgets.QGridLayout(dg)
        dl.setHorizontalSpacing(SP_M)
        dl.setVerticalSpacing(SP_XS)
        self.dir = QtWidgets.QLineEdit(cfg.get("data_dir") or os.path.join(os.path.expanduser("~"), "pico-ppg-software-data"))
        bd = QtWidgets.QPushButton("Browse…")
        bd.clicked.connect(self.browse)
        self.prefix = mkedit(cfg.get("prefix", "nmr"), 100)
        self.auto = QtWidgets.QCheckBox("acquire and save after every run (and after each program of an experiment)")
        self.auto.setChecked(bool(cfg.get("auto", True)))
        self.btn_acq = ba = QtWidgets.QPushButton("Acquire now")
        ba.clicked.connect(lambda: self.acquire("manual"))
        self.dir.setMinimumWidth(240)
        dl.addWidget(hbox("Folder", self.dir, bd, SP_L, "file prefix", self.prefix), 0, 0)
        dl.addWidget(hbox(self.auto, ba, stretch_last=True), 1, 0)
        files = mklabel("Files: <prefix>_<program>_<date>_<time>.csv with time and volts columns; a # header line carries "
                        "the scan count, period, scope settings and the program file.", "#666")
        files.setWordWrap(True)
        dl.addWidget(files, 2, 0)
        # the last traces beside the settings, as tall as they are (below them the page has only what the timing
        # diagram leaves: a few px at 1400 x 860)
        left = QtWidgets.QVBoxLayout()
        left.setSpacing(SP_S)
        left.addWidget(sg)
        left.addWidget(dg)
        left.addStretch(1)
        pg = QtWidgets.QGroupBox("Last acquisition")
        pl = QtWidgets.QVBoxLayout(pg)
        pl.setSpacing(SP_XS)
        self.plot = TracePlot()
        self.lbl_last = ElideLabel("last file: —")
        set_css(self.lbl_last, "color: #666")
        self.lbl_last.setSizePolicy(QtWidgets.QSizePolicy.Policy.Ignored, QtWidgets.QSizePolicy.Policy.Preferred)
        pl.addWidget(self.plot, 1)
        pl.addWidget(self.lbl_last)
        body = QtWidgets.QHBoxLayout()
        body.setSpacing(SP_M)
        body.addLayout(left)
        body.addWidget(pg, 1)
        v.addLayout(body, 1)
        for e in self.w.values():
            if isinstance(e, QtWidgets.QLineEdit):
                e.editingFinished.connect(self.save_cfg)
            elif isinstance(e, QtWidgets.QComboBox):
                e.currentTextChanged.connect(self.save_cfg)
            else:
                e.toggled.connect(self.save_cfg)
        for e in (self.dir, self.prefix):
            e.editingFinished.connect(self.save_cfg)
        self.auto.toggled.connect(self.save_cfg)
        self.auto.toggled.connect(self._paint_run)
        self.w["acq_type"].currentTextChanged.connect(self._paint_run)
        self.refresh()
        self._paint()
        self._paint_run()

    # --- settings ----------------------------------------------------------------------------
    def settings(self):
        """The settings on screen; a field that is not a finite number gives its default (the averages are fitted to
        what the scope accepts)."""
        s = {}
        for k, e in self.w.items():
            if isinstance(e, QtWidgets.QLineEdit):
                try:
                    v = float(e.text())
                    if not math.isfinite(v):
                        raise ValueError
                    s[k] = dsox.clamp_count(v) if k == "acq_count" else v
                except (ValueError, OverflowError):
                    s[k] = dsox.DEFAULT_SETTINGS[k]
            elif k == "points":
                try:
                    s[k] = int(e.currentText())
                except ValueError:
                    s[k] = dsox.DEFAULT_SETTINGS[k]
            elif isinstance(e, QtWidgets.QComboBox):
                s[k] = e.currentText()
            else:
                s[k] = e.isChecked()
        return s

    def _fill_points(self, want=None):
        """The points choices for the acquisition type (dsox.POINTS_NORMAL when averaging, POINTS_RAW otherwise); the
        choice is kept, rounded down to an allowed value."""
        box = self.w["points"]
        try:
            want = float(box.currentText() if want is None else want)
            if not math.isfinite(want):
                raise ValueError
        except (TypeError, ValueError):
            want = dsox.DEFAULT_SETTINGS["points"]
        typ = self.w["acq_type"].currentText()
        allowed = dsox.POINTS_NORMAL if typ == "AVER" else dsox.POINTS_RAW
        box.blockSignals(True)
        try:
            box.clear()
            box.addItems([str(p) for p in allowed])
            box.setCurrentText(str(dsox.points_setting(typ, want)[1]))
        finally:
            box.blockSignals(False)

    def save_cfg(self, *a):
        """Keep the scope settings in the config, written only when something changed."""
        cfg = self.app.cfg["scope"]
        new = {"settings": self.settings(), "data_dir": self.dir.text().strip(), "prefix": self.prefix.text().strip() or "nmr",
               "auto": self.auto.isChecked(), "resource": self.res.currentText().strip()}
        if all(cfg.get(k) == v for k, v in new.items()):
            return
        cfg.update(new)
        self.app.save_config()

    def put_settings(self, s):
        """Show a setup file's scope settings (Setup.scope) on the tab and keep them in the config, so the next Run
        applies and arms with them.  Each value is checked as a typed one is: a finite number (V/div and timebase above
        0), the averages fitted by clamp_count, the points by points_setting (_fill_points), a choice its box offers.
        A key the tab does not have is skipped; a value it cannot take leaves that box as it is.  Returns (changed,
        refused): {key: new value} and ["key 'value'", ...]."""
        val, refused = {}, []
        for k, raw in s.items():
            e = self.w.get(k)
            if e is None:
                continue                                  # not a setting of this tab (another version's)
            try:
                if isinstance(e, QtWidgets.QCheckBox):
                    val[k] = core._as_bool(raw, k)
                elif k == "points" or isinstance(e, QtWidgets.QLineEdit):
                    x = float(raw)
                    if isinstance(raw, bool) or not math.isfinite(x) or (k in ("ch1_scale", "ch2_scale", "timebase") and x <= 0):
                        raise ValueError
                    val[k] = dsox.clamp_count(x) if k == "acq_count" else x
                else:
                    t = str(raw).strip().upper()
                    t = "CH" + t if k == "trig_source" and t in ("1", "2") else t
                    if isinstance(raw, bool) or e.findText(t) < 0:
                        raise ValueError
                    val[k] = t
            except (TypeError, ValueError, OverflowError):
                refused.append(f"{k} {raw!r}")
        before = self.settings()
        for e in self.w.values():
            e.blockSignals(True)
        try:
            for k, x in val.items():
                e = self.w[k]
                if isinstance(e, QtWidgets.QCheckBox):
                    e.setChecked(x)
                elif k == "acq_count":
                    e.setText(str(x))
                elif isinstance(e, QtWidgets.QLineEdit):
                    if before[k] != x:                    # the text as typed stays when the value is the same
                        e.setText(f"{x:.12g}")
                elif k != "points":
                    e.setCurrentText(x)
            self._fill_points(val.get("points"))         # after the acquisition type: its points list
        finally:
            for e in self.w.values():
                e.blockSignals(False)
        after = self.settings()
        self.save_cfg()
        self._paint_run()
        return {k: x for k, x in after.items() if before.get(k) != x}, refused

    def show_run(self, comp):
        """The program the next Run starts was compiled: show what that Run will average (_paint_run)."""
        self._run_scans = comp.passes * comp.cycle_len if comp is not None and comp.ok else None
        self._paint_run()

    def _paint_run(self, *a):
        """'Run: N scans → N averages': what a Run does with the scope (run_averages), next to the Averages box that
        only Apply to scope / Acquire now use (greyed unless AVER: the other types send no count)."""
        typ, scans = self.w["acq_type"].currentText(), self._run_scans
        if not self.auto.isChecked():
            text = "Run: does not arm the scope (acquire after every run is off)"
        elif scans is None:
            text = "Run: no program to run"
        elif typ != "AVER":
            text = f"Run: single shot, the first scan ({typ} does not average)"
        elif scans == 0:
            text = "Run: until Stop → single shot (the first scan)"
        elif scans == 1:
            text = "Run: 1 scan → single shot"
        else:
            n = run_averages(typ, scans)
            text = f"Run: {scans} scans → {n} averages" + (" (the scope's most)" if n < scans else "")
        self.lbl_run.setText(text)
        self.w["acq_count"].setEnabled(typ == "AVER")
        self.lbl_count.setEnabled(typ == "AVER")

    def browse(self):
        if self.app._busy:                            # a Run waiting for the scope to arm: a dialog would hold up its RUN
            self.app.log("wait: a Run is being prepared", "warn")
            return
        d = QtWidgets.QFileDialog.getExistingDirectory(self, "Data folder", self.dir.text())
        if d:
            self.dir.setText(d)
            self.save_cfg()

    # --- connection --------------------------------------------------------------------------
    def refresh(self):
        """List the USB instruments VISA sees; when there are none, the status says why (pyvisa or its USB backend
        missing, or no scope switched on and plugged in)."""
        cur = self.res.currentText() or self.app.cfg["scope"].get("resource", "")
        with wait_cursor():
            res, why = dsox.find_resources()
        self.res.clear()
        self.res.addItems(res)
        if cur:
            self.res.setCurrentText(cur)
        if not self.scope.connected:
            self.lbl.setText(f"not connected ({why})" if why else "not connected")
            set_css(self.lbl, "color: #888")

    def toggle_connect(self):
        if self.scope.connected:
            self._call(self.scope.close)
            self.was_lost = False
            self.lbl.setText("not connected")
            set_css(self.lbl, "color: #888")
            self._paint()
            return
        self.connect_to(self.res.currentText().strip())

    def connect_to(self, resource, dev=None):
        idn, ex = self._call(self.scope.open, resource, dev)    # a scope that does not answer *IDN? takes two 3-s tries
        if ex is not None:
            self.app.log(f"scope: {ex}", "err")
            if dev is None:
                QtWidgets.QMessageBox.critical(self, "Scope", str(ex))
            return False
        self.was_lost = False
        self.lbl.setText(idn)
        set_css(self.lbl, "color: #1a7f1a")
        self.save_cfg()
        self._paint()
        self.apply()
        return True

    def shutdown(self):
        """Quit: close the session on the scope's thread, after the job it has (MainWindow.stop_workers waits for it)."""
        if self.scope.connected:
            self._submit(self.scope.close, then=lambda r, ex: None)

    def _paint(self):
        con, idle = self.scope.connected, not self._jobs
        self.btn_conn.setText("Disconnect" if con else "Connect")
        self.btn_conn.setEnabled(idle)                # one scope job at a time from the buttons
        self.btn_apply.setEnabled(con and idle)
        self.btn_acq.setEnabled(idle)

    # --- scope I/O on its own thread (MainWindow.io('scope')): a slow or silent scope never holds up the window ---------
    def _call(self, fn, *a, held=None):
        """fn(*a) on the scope's thread, waited for with the window live (timers, polls and Stop go on; busy cursor;
        held as in wait_done).  Returns (result, exception)."""
        self._jobs += 1
        self._paint()
        try:
            return self.app.io("scope").call(fn, *a, held=held)
        finally:
            self._jobs -= 1
            self._paint()

    def _submit(self, fn, *a, then):
        """fn(*a) on the scope's thread without waiting; then(result, exception) runs on the GUI thread afterwards."""
        self._jobs += 1
        self._paint()

        def done(r, ex):
            self._jobs -= 1
            self._paint()
            then(r, ex)
        self.app.io("scope").submit(fn, *a, then=done)

    def _after(self, had, ex):
        """After a scope job: its error is logged.  The driver closes the session when the link is lost (or after
        dsox.MAX_TIMEOUTS failures in a row), even in a call that returned data, so the link is checked every time."""
        if ex is not None:
            self.app.log(f"scope: {ex}", "err")
        if had and not self.scope.connected:
            self._link_lost()

    def _guard(self, fn, *a):
        """One driver call on the scope's thread, waited for (_call); an error is logged; None on error."""
        had = self.scope.connected
        r, ex = self._call(fn, *a)
        self._after(had, ex)
        return None if ex is not None else r

    def _link_lost(self):
        self.was_lost = True
        self.lbl.setText("connection lost")
        set_css(self.lbl, "color: #c00000")
        self._paint()
        self.app.log("scope disconnected: the link was lost" + (" - runs are not acquired until it is connected again"
                                                                if self.auto.isChecked() else ""), "err")

    def apply(self):
        s = self.settings()
        if self.scope.connected and self._guard(self.scope.apply, s) is not None:
            self.armed = None                         # a run under way is fetched with these now
            self.count_sent = s["acq_count"] if s["acq_type"] == "AVER" else None
            self.app.log("scope settings applied", "ok")

    # --- acquisition ---------------------------------------------------------------------------
    def _lost_warning(self):
        """Auto-acquire is on but the scope went away: say so on every run instead of saving nothing in silence."""
        if self.was_lost:
            self.app.log("scope disconnected: this run's data is not saved (connect the scope on the Scope / Data tab)", "warn")

    def _arm_io(self, s, count):
        """On the scope's thread (no widget): the settings, then :SINGle or :RUN averaging count scans, then :AER? polled
        until the trigger system is armed (1 s at most).  Returns (errors, armed): armed None when it could not be
        armed, False when it did not report armed in time."""
        errs = []
        try:
            self.scope.apply(s)
        except Exception as ex:
            errs.append(ex)
        if not self.scope.connected:
            return errs, None
        try:
            self.scope.arm(count)
            return errs, self.scope.wait_armed(1.0)
        except Exception as ex:
            errs.append(ex)
            return errs, None

    def on_run_start(self, scans):
        """Set up and arm the scope for the run about to start.  MainWindow.run calls it BEFORE RUN, so the first
        scan's TRIG finds the scope waiting: the settings on screen are sent (so the data matches them), then :SINGle,
        or :RUN averaging over the run's scans, and :AER? is polled until the trigger system is armed.  That runs on
        the scope's thread and the window stays live meanwhile: a Stop, a FAULT or a lost link then keeps RUN from going
        out (MainWindow._run_blocked).  Returns the seconds the wait was held up after the arming was over (a modal dialog
        opened meanwhile: wait_done), 0.0 when there was nothing to wait for.  The settings and averages it armed with
        are kept (armed) for the run's data file."""
        self.armed = None
        if not self.auto.isChecked():
            return 0.0
        if not self.scope.connected:
            self._lost_warning()
            return 0.0
        s, held = self.settings(), {}
        avg = run_averages(s["acq_type"], scans)
        self.armed = (s, {"averages": avg or 1, "arm": "run" if avg else "single"})
        self.count_sent = avg or (s["acq_count"] if s["acq_type"] == "AVER" else None)
        r, ex = self._call(self._arm_io, s, scans if s["acq_type"] == "AVER" else None, held=held)
        errs, armed = r if ex is None else ([ex], None)
        for e in errs:
            self.app.log(f"scope: {e}", "err")
        self._after(True, None)
        if armed is False:
            self.app.log("scope: not armed after 1 s (:AER?): the first scans may be missed", "warn")
        return held.get("held", 0.0)

    def cancel_run(self):
        """RUN failed after on_run_start: stop the scope again (on its thread, not waited for)."""
        self.armed = None
        if self.scope.connected and self.auto.isChecked():
            self._submit(self.scope.stop, then=lambda r, ex: self._after(True, ex))

    @staticmethod
    def _header(s, chans, avg):
        """The scope settings a data file was taken with, for its # header, after the keys bench tools read by place
        (program .. period_s): each saved channel's V/div and offset, coupling, delay, trigger, the points asked for
        (as points_setting fits them) and avg (averages, arm)."""
        h = {}
        for ch in chans:
            h[f"ch{ch}_v_div"], h[f"ch{ch}_offset_v"] = s[f"ch{ch}_scale"], s[f"ch{ch}_offset"]
        h.update(coupling=s["coupling"], delay_s=s["delay"], trig_source=s["trig_source"], trig_slope=s["trig_slope"],
                 trig_level_v=s["trig_level"], points=dsox.points_setting(s["acq_type"], s["points"])[1])
        h.update(avg)
        return h

    def _fetch_io(self, s, require_trigger, base, stem, meta, avg=None):
        """On the scope's thread (no widget): fetch the enabled channels and write the CSV (the disk as well stays off
        the GUI thread).  Returns (traces, failed, path, write error); the fetch's own error is raised."""
        traces = self.scope.acquire(s, require_trigger)
        failed = dict(self.scope.failed)
        if not traces:
            return traces, failed, None, None
        fn, k = base + ".csv", 1
        while os.path.exists(fn):                                    # two runs within a second: number them
            fn, k = f"{base}_{k}.csv", k + 1
        info = next(iter(traces.values()))[2]                        # the acquisition type the data was taken with
        m = {"program": stem, "scope": self.scope.idn, "acq_type": info.get("acq_type", s["acq_type"]), "timebase_s_div": s["timebase"]}
        if failed:
            m["failed"] = " ".join(f"ch{c}" for c in sorted(failed))
        m.update(meta or {})
        m.update(self._header(s, sorted(traces), avg or {}))
        try:
            dsox.save_csv(fn, traces, m)
        except OSError as ex:
            return traces, failed, fn, ex
        return traces, failed, fn, None

    def acquire(self, stem, meta=None, require_trigger=False, then=None, run=None):
        """Fetch the enabled channels and save them, on the scope's thread.  then(path or None) runs on the GUI thread
        when that is over; without then, acquire waits for it (the window stays live) and returns the path or None.
        require_trigger (after a run): nothing is saved when the scope did not trigger during it.  A channel that
        failed is logged and left out, and the file's header names it (failed=ch2).  run: (settings, averages) the
        run was armed with (on_done), else the tab's settings and the count last sent."""
        if then is None:
            return wait_done(lambda done: self.acquire(stem, meta, require_trigger, then=done, run=run))
        if not self.scope.connected:
            self.app.log("scope is not connected", "warn")
            then(None)
            return None
        s, avg = run or (self.settings(), {} if self.count_sent is None else {"averages": self.count_sent})
        base = os.path.join(self.dir.text().strip() or ".", f"{self.prefix.text().strip() or 'nmr'}_{stem}_{time.strftime('%Y%m%d_%H%M%S')}")
        self._submit(self._fetch_io, s, require_trigger, base, stem, meta, avg, then=lambda r, ex: then(self._saved(r, ex)))
        return None

    def _saved(self, r, ex):
        """A fetch is over (GUI thread): say what was saved and show it; the path, or None."""
        self._after(True, ex)
        if ex is not None:
            return None
        traces, failed, fn, werr = r
        if not traces:
            return None
        for ch, why in sorted(failed.items()):
            self.app.log(f"scope: channel {ch} is not in the file: {why}", "warn")
        if werr is not None:
            self.app.log(f"scope: cannot write {fn}: {werr}", "err")
            return None
        self.plot.set_traces(traces)
        self.lbl_last.setText("last file: " + fn)
        self.app.log(f"scope data saved: {fn} ({', '.join(f'ch{c} {len(v)} pts' for c, (t, v, i) in traces.items())})", "ok")
        return fn

    def on_done(self, stem, meta=None, then=None):
        """A run finished: fetch and save its data (only if the scope triggered during it), on the scope's thread;
        then(path or None) runs once that is over, at once when there is nothing to fetch.  The data is fetched with
        the settings the run armed with, which its header records, whatever the tab shows by now."""
        then = then or (lambda path: None)
        run, self.armed = self.armed, None
        if not self.auto.isChecked():
            then(None)
        elif self.scope.connected:
            self.acquire(stem, meta, require_trigger=True, then=then, run=run)
        else:
            self._lost_warning()
            then(None)

# ====================================================================================== main window
class MainWindow(QtWidgets.QMainWindow):
    log_posted = Signal(str, str)                    # a log line from a device thread, shown on the GUI thread (log_any)

    def __init__(self, port=None, autorun=False, config_path=None, board=None):
        super().__init__()
        self.cfg = core.Config(config_path)
        # the timing board, before any tab is built from its lanes: board (--board) for this run, else the config's
        # (Engineer > System), else rev1.  An unknown one in the config falls back to rev1 (_config_notice says so)
        self._bad_board = None
        try:
            self.board = use_board(board or self.cfg["board"])
        except ValueError:
            self._bad_board = self.cfg["board"]
            self.board = use_board(core.BOARD_DEFAULT)
        # the gate-delay table (Engineer > System > Gate delays, audit R-01): every compile plays the driver lanes early
        # by it; a bad one in the config is not used (_config_notice says so)
        self._bad_cal = None
        try:
            core.use_gate_cal(self.cfg["gate_cal"])
        except ValueError as ex:
            self._bad_cal = str(ex)
            core.use_gate_cal(None)
        # the board the timing Pico reports (*IDN? board=, firmware 3.6) when it is not self.board: nothing that drives
        # the lines goes out then (_board_refused); restart: Yes to _offer_board_restart, main() starts the GUI again
        self.board_mismatch, self.restart = None, False
        self.setWindowTitle(f"{APP_NAME}  -  Pico 2, 16 outputs, 2 x SN74ACT244   [{QT_LIB}]")
        self.resize(1400, 860)
        # device threads (IOWorker, started when first needed): 'poll' reads the timing Pico's events and STATUS? in the
        # background, 'scope' does all the scope's I/O.  _poll: the job number of the poll under way, or None
        self._workers, self._poll = {}, None
        self.log_posted.connect(self._show_posted)
        self.link = GuiLink(log=self._link_log)          # stale events and dropped late replies go to the log
        self.extra_port = port
        self.comp = self.uploaded = None
        self.running, self.run_k = False, 1
        self.run_stem, self.run_meta = "run", {}     # name and header of the scope data of the run in progress
        self.scan_done = self.scan_req = 0
        self._program_mode = "manual"                # the program tab last in front (Save… on Experiment / Scope)
        self._loading, self._last_status, self._ports = False, 0.0, []
        # _busy: a Run or Upload is under way (run / upload / Query PICO wait, recompile is put off); _abort_run: Stop, a
        # FAULT, a switch-off or the experiment's end came during a Run, so it must not send RUN; _making_safe: _make_safe
        # is running
        self._busy = self._abort_run = self._making_safe = False
        self._run_gen = 0                            # link.gen when the Run began: a reconnect during it blocks RUN
        self._link_dev = self._lost_dev = None       # what the timing Pico was opened with; the same once its link was lost
        self.pico_left = None                        # ["running", "outputs on"] as the link went: unknown until it is back
        self._history, self._hist_pos = [], 0
        self.audio_pico = None
        self.rxatt_pico = None                       # the receiver-attenuator byte the Pico holds (STATUS? rxatt=), None unknown
        self.rxatt_ok = None                         # its firmware has RXATT: None not connected / unknown, False before 3.5
        self.exp = {"active": False, "i": 0, "rep_left": 0, "phase": "idle", "t_next": 0.0, "done": 0}
        # a Run waiting for its tab's temperature (_run_temp_first): k, hold, band, tab, sent / sent_at, since; or None
        self._twait = None
        self._inspected = {}                         # exp_inspect: path -> (file stamp, Pico), result
        self._log_last = None                        # ((text, tag), first time, count) of the log's last line
        self._debounce = QTimer(self)
        self._debounce.setSingleShot(True)
        self._debounce.timeout.connect(self.recompile)
        self._build()
        self.load_setup(core.Setup())
        self.refresh_ports()
        if not core.PicoLink.serial_available():
            self.log("pyserial is not installed: design and preview only.  Install it with:  pip install pyserial", "warn")
        QtGui.QShortcut(QtGui.QKeySequence("F5"), self, activated=self.run)
        QtGui.QShortcut(QtGui.QKeySequence("Escape"), self, activated=self.stop)
        QtGui.QShortcut(QtGui.QKeySequence("F11"), self, activated=self.toggle_fullscreen)
        QtGui.QShortcut(QtGui.QKeySequence("Ctrl+Shift+E"), self, activated=self.open_engineer)
        self._config_notice()
        if self.cfg.uses_default_password("engineer"):
            self.log("the default password is still set: change it in the Engineer window (Ctrl+Shift+E)", "warn")
        self._ticker = QTimer(self)
        self._ticker.timeout.connect(self._tick)
        self._ticker.start(100)
        if port:
            QTimer.singleShot(300, self.toggle_connect)
            if autorun:
                QTimer.singleShot(900, self.run)

    def toggle_fullscreen(self):
        if self.isFullScreen():
            self.showMaximized()
        else:
            self.showFullScreen()

    def open_engineer(self):
        if self._busy:                                   # a Run waiting for the scope to arm: a dialog would hold up its RUN
            self.log("wait: a Run is being prepared", "warn")
            return
        if ask_password(self, self.cfg, "engineer", "Engineer window: password, link, system settings."):
            dlg = EngineerWindow(self)
            dlg.setAttribute(Qt.WidgetAttribute.WA_DeleteOnClose)     # deleted when closed, not kept hidden
            dlg.exec()

    def _config_notice(self):
        """Say so when the config file could not be read (Config.load_status): its backup was used, or the defaults.
        Also name a timing board other than rev1 in the log, and an unknown board in the config (rev1 is used)."""
        if self._bad_board is not None:
            self.log(f"the settings name an unknown timing board ({self._bad_board!r}): the {self.board.name} lanes are "
                     f"in use (Engineer > System > Timing board)", "warn")
        elif self.board.key != core.BOARD_DEFAULT:
            self.log(f"timing board {self.board.name}: " + ", ".join(f"GP{o.gpio} {o.name}" for o in POUT[4:]), "ok")
        if self._bad_cal:
            self.log(f"the gate-delay table in the settings is not used ({self._bad_cal}): gates play uncompensated "
                     f"(Engineer > System > Gate delays)", "warn")
        else:
            self.log_gate_cal()
        if self.cfg.adopted_from:
            self.log(f"settings copied from {self.cfg.adopted_from} (the PPG-10 name) to {self.cfg.path}; the old folder "
                     f"is kept", "ok")
        elif self.cfg.adopt_error:
            self.log(f"{self.cfg.adopt_error}: the default settings are in use", "warn")
        st, why, name = self.cfg.load_status, self.cfg.load_error, os.path.basename(self.cfg.path)
        if st == "restored":
            text = f"{why}: the settings were restored from {name}.bak"
            self.log(text, "warn")
            QTimer.singleShot(0, lambda: QtWidgets.QMessageBox.warning(self, APP_NAME, text))
        elif st == "damaged":
            text = (f"{why}, and no backup could be read either: the default settings are in use, including the default "
                    f"password. The damaged file was kept as {name}.damaged.")
            self.log(text, "err")
            QTimer.singleShot(0, lambda: QtWidgets.QMessageBox.critical(self, APP_NAME, text))

    def log_gate_cal(self):
        """One log line on the gate-delay compensation in force (or none when it is off or empty)."""
        cal = core.gate_cal_active()
        if cal:
            when = f", measured {cal['date']}" if cal["date"] else ""
            self.log(f"gate delays compensated on {', '.join(core.NAME[k] for k in core.KEYS if k in cal['lanes'])} (table at "
                     f"{cal['vsw']:g} V{when}; -VSW set now {cal['vsw_now']:g} V)",
                     "warn" if abs(cal["vsw_now"] - cal["vsw"]) > core.VSW_TOLERANCE else "ok")

    def save_config(self):
        """cfg.save(); a failure (read-only or full disk) goes to the log instead of escaping.  True when saved."""
        try:
            self.cfg.save()
            return True
        except OSError as ex:
            self.log(f"cannot save the settings to {self.cfg.path}: {ex}", "err")
            return False

    def _link_log(self, text):
        """PicoLink's own lines: events left from before a reconnect (not acted on) and late replies it dropped (those
        can come from the poll thread: log_any).  A FAULT among them is shown in red."""
        if hasattr(self, "logw"):
            self.log_any("pico: " + text, "err" if "FAULT" in text else "warn")
        else:
            print("pico: " + text, file=sys.stderr)

    def log_any(self, msg, tag=None):
        """log() from any thread: a device thread's line is handed to the GUI thread (a queued signal) instead of
        touching the log widget there."""
        if on_gui_thread():
            self.log(msg, tag)
        else:
            self.log_posted.emit(msg, tag or "")

    def _show_posted(self, msg, tag):
        self.log(msg, tag or None)

    def io(self, name):
        """The device thread for name ('poll', 'scope'), started when first needed (again after stop_workers).  One
        stopped but still finishing a job (stop_workers ran out of time) is not replaced while it runs, so two threads
        never drive one device: it answers new jobs with IOCancelled."""
        wk = self._workers.get(name)
        if wk is not None and wk.stopping and wk.isFinished():
            wk.stop(0)                                   # ended since: what it still owes is handed over, then a new one
            wk = None
        if wk is None:
            wk = self._workers[name] = IOWorker(f"pico-ppg-{name}")
        return wk

    def stop_workers(self, wait_s=5.0):
        """End the device threads (Quit): each finishes the job it has, bounded by the device timeouts, then stops.
        True when all have ended; one still busy after wait_s is left to the exit handler."""
        ok = True
        for name, wk in list(self._workers.items()):
            if wk.stop(wait_s):
                self._workers.pop(name, None)
            else:
                ok = False
        self._poll = None
        return ok

    def report_error(self, where, etype, value, tb):
        """An unexpected exception: the traceback to stderr and to errors.log beside the config file, one line in the log."""
        text = "".join(traceback.format_exception(etype, value, tb))
        sys.stderr.write(text)
        path = os.path.join(os.path.dirname(os.path.abspath(self.cfg.path)), "errors.log")
        try:
            os.makedirs(os.path.dirname(path), exist_ok=True)     # a fresh install has no config folder until a save
            if os.path.exists(path) and os.path.getsize(path) > 1_000_000:
                os.replace(path, path + ".1")
            with open(path, "a", encoding="utf-8") as f:
                f.write(f"--- {time.strftime('%Y-%m-%d %H:%M:%S')}  {where}\n{text}")
        except OSError:
            path = None
        self.log(f"internal error ({where}): {etype.__name__}: {value}" + (f"   (traceback in {path})" if path else "")
                 + " - please report it", "err")

    # ------------------------------------------------------------------ layout
    def _build(self):
        central = QtWidgets.QWidget()
        self.setCentralWidget(central)
        root = QtWidgets.QVBoxLayout(central)
        root.setContentsMargins(*MARGINS)
        root.setSpacing(SP_S)

        # title, centred on its own line
        title = QtWidgets.QLabel(APP_NAME)
        set_css(title, f"font-size: {FS_XL}pt; font-weight: bold;")
        title.setToolTip("Raspberry Pi Pico 2 pulse programmer: 16 outputs through 2 x SN74ACT244 "
                         "(rev3 board: the 8 gates through the on-board -VSW switch driver)")
        root.addWidget(hbox(None, title, None))

        # Pico 2 panel, laid out like the HP 8656B one: connection on top, outputs on/off below
        pico = QtWidgets.QGroupBox("Pico-2 Microcontroller")
        pl = QtWidgets.QVBoxLayout(pico)
        pl.setContentsMargins(*MARGINS)
        pl.setSpacing(SP_XS)
        self.port = QtWidgets.QComboBox()
        self.port.setMinimumWidth(300)
        rb = QtWidgets.QPushButton("↻")
        rb.setFixedWidth(45)
        rb.clicked.connect(self.refresh_ports)
        self.btn_conn = QtWidgets.QPushButton("Connect")
        self.btn_conn.clicked.connect(self.toggle_connect)
        self.lbl_conn = mklabel("not connected", "#888")
        pl.addWidget(hbox("Port", self.port, rb, self.btn_conn, self.lbl_conn, stretch_last=True))
        self.btn_oe = QtWidgets.QPushButton()
        self.btn_oe.setCheckable(True)
        self.btn_oe.setFixedWidth(105)
        self.btn_oe.setFixedHeight(BTN_H)
        self.btn_oe.clicked.connect(self.toggle_oe)
        self._oe_tip = ("the 2 x SN74ACT244 drive the 16 lines only while the outputs are on; off = Hi-Z: pulse lines pulled "
                        "low, attenuator lines pulled high (42 dB)")
        self.btn_oe.setToolTip(self._oe_tip)
        self.cmd = QtWidgets.QLineEdit()
        set_css(self.cmd, "font-family: monospace;")
        self.cmd.setFixedWidth(107)
        self.cmd.setToolTip("a command straight to the Pico; the reply shows in the log on the Manual tab, ↑ / ↓ recall earlier ones\n"
                            "e.g. *IDN?   STATUS?   OE 1   SET ffff   AUDIO aa   RXATT 05   STOP")
        self.cmd.returnPressed.connect(self.send_command)
        self.cmd.installEventFilter(self)
        self.btn_send = QtWidgets.QPushButton("Send")
        self.btn_send.clicked.connect(self.send_command)
        q_pico = QtWidgets.QLabel("Query PICO")
        q_pico.setFixedWidth(77)
        pl.addWidget(hbox(q_pico, self.cmd, self.btn_send, SP_L, self.btn_oe, stretch_last=True))
        self.paint_oe()

        # Status panel beside the Pico 2 and HP 8656B panels, as tall as the two: the live state, readable from across
        # the room.  Its chips (SP_XL + SP_L = 34 px tall, the scale's next step) sit in one column in its middle.  Its
        # title names the timing board whose lanes the tabs drive (Engineer > System > Timing board)
        stat = self.stat_box = QtWidgets.QGroupBox()
        self._paint_board()
        stat.setFixedSize(220, 154)
        sl = QtWidgets.QGridLayout(stat)
        sl.setContentsMargins(*MARGINS)
        sl.setHorizontalSpacing(SP_S)
        sl.setVerticalSpacing(SP_S)
        self.chips = {k: StatusChip() for k in ("run", "oe", "rf")}
        for k, r in (("oe", 1), ("rf", 2), ("run", 3)):
            sl.addWidget(self.chips[k], r, 0, Qt.AlignmentFlag.AlignHCenter)
            self.chips[k].setFixedSize(173 if k == "run" else 114, SP_XL + SP_L)    # run is wider: "RUNNING  scan …"
        sl.setRowStretch(0, 1)                   # empty rows above and below take the slack
        sl.setRowStretch(4, 1)

        # Pico over HP 8656B, the Status panel beside the two, in one grid so the panels line up
        sec = QtWidgets.QGridLayout()
        sec.setHorizontalSpacing(SP_M)
        sec.setVerticalSpacing(SP_S)
        self.siggen = SigGenPanel(self)
        pico.setFixedWidth(625)
        self.siggen.setFixedWidth(622)
        sec.addWidget(pico, 0, 0, Qt.AlignmentFlag.AlignLeft)
        sec.addWidget(self.siggen, 1, 0, Qt.AlignmentFlag.AlignLeft)
        sec.addWidget(stat, 0, 3, 2, 1, Qt.AlignmentFlag.AlignLeft)    # right of the Run / Stop column (below)
        head = QtWidgets.QHBoxLayout()               # the whole block centred under the title: equal stretch each side
        head.setSpacing(0)
        head.addStretch(1)
        head.addLayout(sec)
        head.addStretch(1)
        root.addLayout(head)

        # Run / Stop beside the View column, right of the Status panel (Save… is on the Pulse sequence and Experiment tabs)
        self.btn_run = QtWidgets.QPushButton("▶ Run  (F5)")
        self.btn_run.clicked.connect(lambda *a: self.run())
        big_button(self.btn_run)
        self.btn_stop = QtWidgets.QPushButton("■ Stop  (Esc)")
        self.btn_stop.clicked.connect(self.stop)
        big_button(self.btn_stop)
        same_width(self.btn_run, self.btn_stop)
        self.lbl_state = mklabel("", "#888", bold=True)      # idle / RUNNING / scan n / N: not shown, the RUN chip reads it
        self.view_keys = []                          # the View dropdown's items, in order (set_view picks one)
        self.view_combo = QtWidgets.QComboBox()
        for key, text, tip in (("controls", "Controls", "tabs at full height, the diagram gets the rest\n"
                                                        "Manual tab: its graph as tall as the pulse table, the log gets the rest\n"
                                                        "Pulse sequence tab: its graph as tall as the run settings, the pulses get the rest"),
                               ("balanced", "Balanced", "tabs and diagram share the space\n"
                                                        "Manual tab: the page and its graph take half the log's room\n"
                                                        "Pulse sequence tab: its graph takes half the pulses' room"),
                               ("graph", "Graph", "diagram big, tabs small (they scroll)\n"
                                                  "Manual tab: its graph as tall as the window allows, the log small\n"
                                                  "Pulse sequence tab: its graph as tall as the window allows, the pulses small")):
            self.view_combo.addItem(text)
            self.view_combo.setItemData(len(self.view_keys), tip, Qt.ItemDataRole.ToolTipRole)
            self.view_keys.append(key)
        self.view_combo.setFixedWidth(100)
        self.view_combo.setToolTip("how the window is shared between the tabs and the timing diagram")
        self.view_combo.activated.connect(lambda i: self.set_view(self.view_keys[i]))
        self.btn_graph = QtWidgets.QPushButton("⧉ Graph window")
        self.btn_graph.setCheckable(True)
        set_css(self.btn_graph, CHECKED_BTN)
        self.btn_graph.setToolTip("move the timing diagram into its own half-screen window with all 16 lines; close it to put it back")
        self.btn_graph.toggled.connect(self.toggle_graph_window)
        for b in (self.btn_graph,):                            # checked text is bold (CHECKED_BTN): leave room for it
            b.ensurePolished()                                 # the style's own font first (macOS makes it larger)
            bold = QtGui.QFont(b.font())
            bold.setBold(True)
            extra = QtGui.QFontMetrics(bold).horizontalAdvance(b.text()) - b.fontMetrics().horizontalAdvance(b.text())
            b.setMinimumWidth(b.sizeHint().width() + max(0, extra))
        self.graph_win = None
        # Graph window sits right of Fit view in the diagram's header (_dia_header), and has a twin under the Manual
        # run settings; the View dropdown is kept for set_view but not shown
        top = Qt.AlignmentFlag.AlignLeft | Qt.AlignmentFlag.AlignTop
        rw = QtWidgets.QWidget()                     # Run with Stop right under it, between the panels and Status
        rl = QtWidgets.QVBoxLayout(rw)
        rl.setContentsMargins(0, 0, 0, 0)
        rl.setSpacing(SP_XS)
        ctl_lbl = QtWidgets.QLabel("Control")       # its heading, like the Status box title beside it
        set_css(ctl_lbl, HEADING)
        rl.addWidget(ctl_lbl)
        rl.addWidget(self.btn_run)
        rl.addWidget(self.btn_stop)
        sec.addWidget(rw, 0, 2, 2, 1, top)
        self.att_bits = QtWidgets.QCheckBox("Show Attenuators")
        self.att_bits.toggled.connect(self.redraw)
        self.att_bits.setFixedWidth(143)

        # tabs / diagram / log in a splitter
        split = GripSplitter(Qt.Orientation.Vertical)
        root.addWidget(split, 1)
        self.nb = QtWidgets.QTabWidget()
        self.nb.setMinimumHeight(110)
        self.manual = ManualTab(self)
        self.seq = SequenceTab(self)
        self.exp_tab = ExperimentTab(self)
        self.temp = self.exp_tab.temp                   # the LTC-20 panel, on the Experiment tab
        self.scope_tab = ScopeTab(self)
        self.tab_pages = {}                             # tab name -> its page: the code asks for a tab by name, not place
        for key, page, title in (("sequence", self.seq, "Pulse sequence"), ("experiment", self.exp_tab, "Experiment"),
                                 ("scope", self.scope_tab, "Scope / Data"), ("manual", self.manual, "Manual")):
            self.tab_pages[key] = scroll_page(page)
            self.nb.addTab(self.tab_pages[key], title)
        self.nb.currentChanged.connect(lambda *a: self.on_edit())
        self.nb.currentChanged.connect(self._note_program_tab)
        split.addWidget(self.nb)

        dia = self.dia_panel = QtWidgets.QWidget()      # below the tabs, or beside the Manual / Pulse sequence run settings (_place_graph)
        dl = QtWidgets.QVBoxLayout(dia)
        dl.setContentsMargins(0, 0, 0, 0)
        dl.setSpacing(SP_XS)
        self.lbl_issue = ElideLabel("")
        self.lbl_sum = ElideLabel("")
        set_css(self.lbl_sum, "color: #555")
        self.spin = QtWidgets.QSpinBox()
        self.spin.setRange(1, 1)
        self.spin.setEnabled(False)
        self.spin.valueChanged.connect(self.redraw)
        self.btn_fit = QtWidgets.QPushButton("Fit view")
        self.btn_fit.clicked.connect(self.fit)
        self._dia_hdr = None
        self._dia_header(narrow=False)
        self.diagram = Diagram(self)
        self.diagram.setMinimumHeight(170)
        dl.addWidget(self.diagram, 1)
        split.addWidget(dia)

        lw = self.log_pane = QtWidgets.QWidget()        # shows on the Manual tab only (_place_graph)
        ll = QtWidgets.QVBoxLayout(lw)
        ll.setContentsMargins(0, 0, 0, 0)
        ll.setSpacing(SP_XS)
        self.logw = QtWidgets.QTextEdit()
        self.logw.setReadOnly(True)
        self.logw.document().setMaximumBlockCount(LOG_LINES)    # the oldest lines go
        self.logw.setMinimumHeight(48)
        set_css(self.logw, f"font-family: monospace; font-size: {FS_M}pt; background: #fafafa;")
        ll.addWidget(self.logw, 1)
        split.addWidget(lw)
        split.setCollapsible(0, False)           # dragging too far stops at a minimum instead of hiding the pane
        split.setCollapsible(1, False)
        split.setStretchFactor(0, 0)
        split.setStretchFactor(1, 1)
        split.setStretchFactor(2, 0)
        # The view (Controls / Balanced / Graph) is re-applied on every window resize (the window reaches
        # fullscreen size after it is built) until the user drags a grip, which makes the split their own.
        self.split, self._view, self._att_bits_before = split, "controls", False
        self._tabs_h = self.nb.tabBar().sizeHint().height() + self.manual.minimumSizeHint().height() + 8
        self._graph_at, self._split_user = "below", {}    # where the diagram is (below | manual | sequence | window); dragged splits
        self.nb.currentChanged.connect(self._place_graph)
        self._place_graph()                                 # the graph follows the tab in front (load_setup opens Manual)
        split.splitterMoved.connect(self._split_dragged)
        self.set_view("controls")
        self.update_buttons()
        self.paint_header()

    # ------------------------------------------------------------------ views, graph window, title bar
    def set_view(self, view):
        """'controls' | 'balanced' | 'graph', or None once the user dragged a grip."""
        self._view = view
        self.view_combo.setCurrentIndex(self.view_keys.index(view) if view in self.view_keys else -1)   # None: blank
        self.seq.show_view(view)                  # the Pulse sequence page's own grip, between its graph and pulses
        self._apply_view()

    def _split_dragged(self, *a):
        if self._view is not None:
            self.set_view(None)

    def _apply_view(self, view=None):
        view = view or self._view
        if view is None:
            return
        total = sum(self.split.sizes()) or 600    # a hidden pane (the log off the Manual tab) counts 0
        log = 0 if self.log_pane.isHidden() else 90
        room = total - log
        if self.graph_win is not None or self._graph_at == "sequence":   # no diagram pane: the tabs take it all
            self.split.setSizes([room, log])
            return
        if self._graph_at == "manual":            # graph inside the Manual page: size the page against the log, and
            lmin = self.logw.minimumHeight()      # on a short screen shrink the log before the page has to scroll
            m = self.manual                       # the whole page at its present width (the note under the pulses wraps)
            full = self.nb.tabBar().sizeHint().height() + 8 + max(m.minimumSizeHint().height(),
                                                                  m.heightForWidth(self.tab_pages["manual"].viewport().width()))
            tabs = {"controls": full, "balanced": (full + room) // 2, "graph": room}[view]
            tabs = max(self.nb.minimumHeight(), min(max(tabs, full), total - lmin))
            self.split.setSizes([tabs, total - tabs])
            return
        tabs_min, dia_min = self.nb.minimumHeight(), self.dia_panel.minimumSizeHint().height()
        tabs = {"controls": self._tabs_h, "balanced": room // 2, "graph": room // 5}[view]
        tabs = max(tabs_min, min(tabs, room - dia_min))
        self.split.setSizes([tabs, room - tabs, log])

    def _dia_header(self, narrow, scan=True):
        """The diagram's header: one row below the tabs, across the Pulse sequence tab and in the Graph window; two
        rows beside the Manual run settings, so the program status and summary keep their room.  'show scan' only with
        scan (a manual program is always a single scan)."""
        if narrow:
            hdr = QtWidgets.QWidget()
            hl = QtWidgets.QVBoxLayout(hdr)
            hl.setContentsMargins(0, 0, 0, 0)
            hl.setSpacing(SP_XS)
            hl.addWidget(hbox(self.lbl_issue, None, self.btn_fit, self.btn_graph))   # hidden below: Manual has its twin
            hl.addWidget(hbox(self.lbl_sum, None, *(["show scan"] if scan else []), self.spin, SP_L, self.att_bits))
        else:
            hdr = hbox(self.btn_fit, self.btn_graph, self.lbl_issue, None, "show scan", self.spin, SP_L, self.lbl_sum,
                       SP_L, self.att_bits)
        self.spin.setVisible(scan)
        self.btn_graph.setVisible(not narrow)
        lay, old = self.dia_panel.layout(), self._dia_hdr
        if old is not None:                       # its widgets live on in the new header; the old one goes
            lay.removeWidget(old)
            old.hide()
            old.deleteLater()
        lay.insertWidget(0, hdr)
        self._dia_hdr = hdr

    def _place_graph(self, *a):
        """Tab changed: the diagram goes beside the Manual run settings or below the Pulse sequence pulses, so its
        pane below the tabs is gone; on Experiment and Scope it is back in that pane.  The log shows on the Manual tab
        only.  In the Graph window the diagram stays put.  A split the user dragged is kept for each place (below,
        manual) and comes back with it; the Pulse sequence page keeps its own grip."""
        tab = self.tab()
        at = tab if tab in ("manual", "sequence") else "below"
        log_was = not self.log_pane.isHidden()
        if self._view is None and self._graph_at in ("below", "manual"):
            self._split_user[self._graph_at] = self.split.sizes()     # before the log comes or goes
        self.log_pane.setVisible(tab == "manual")
        self.split.refresh()                                          # count the log's grip now, before sizing against it
        if self.graph_win is not None or at == self._graph_at:
            if log_was != (tab == "manual"):                          # a shown log comes back at 0 px: size it
                self._apply_view(self._view or "controls")
            return
        self._graph_at = at
        self._dia_header(narrow=at == "manual", scan=at != "manual")    # full width on the Pulse sequence tab
        if at == "below":
            self.split.insertWidget(1, self.dia_panel)
            self.split.setCollapsible(1, False)
            self.split.setStretchFactor(1, 1)
            self.manual.hold_graph(None)
            self.seq.hold_graph(None)
        else:
            (self.seq if at == "manual" else self.manual).hold_graph(None)
            (self.manual if at == "manual" else self.seq).hold_graph(self.dia_panel)   # takes the panel out of the splitter
        self.dia_panel.show()
        if self._view is None and at in self._split_user:
            self.split.setSizes(self._split_user[at])
        else:
            self._apply_view(self._view or "controls")

    def resizeEvent(self, ev):
        super().resizeEvent(ev)
        if self._view is not None:
            QTimer.singleShot(0, self._apply_view)

    def toggle_graph_window(self, on):
        if on and self.graph_win is None:
            self._att_bits_before = self.att_bits.isChecked()
            self._dia_header(narrow=False)
            self.graph_win = GraphWindow(self, self.dia_panel)     # takes the panel out of the splitter or a tab
            self._graph_at = "window"
            self.manual.hold_graph(None)
            self.seq.hold_graph(None)
            self.seq.show_view("controls")                          # no graph below its pulses: they and the settings get the room
            self.dia_panel.show()
            self.graph_win.place()
            self.graph_win.show()
            self.graph_win.raise_()
            for ms in (100, 450):                   # again once the frame is known (macOS animates the opening)
                QTimer.singleShot(ms, lambda: self.graph_win and self.graph_win.place())
            self.att_bits.setChecked(True)                          # all 16 lines
            self.view_combo.setEnabled(False)
            if self._view is None:
                self._view = "controls"
            self._apply_view()
        elif not on and self.graph_win is not None:
            self.graph_win.close()                                  # closeEvent -> dock_graph()

    def dock_graph(self):
        win, self.graph_win = self.graph_win, None
        if win is None:
            return
        self._place_graph()                        # beside the Manual run settings, below the Pulse sequence pulses or below the tabs, per the open tab
        self.att_bits.setChecked(self._att_bits_before)
        self.view_combo.setEnabled(True)
        self.btn_graph.blockSignals(True)
        self.btn_graph.setChecked(False)
        self.btn_graph.blockSignals(False)
        self.manual.settings.btn_graph.setChecked(False)   # its twin (btn_graph is already off: no new toggle)
        self.set_view(self._view or "controls")

    def paint_header(self):
        c = self.chips
        con = self.link.connected
        left = (self.pico_left or []) if not con else []      # what the timing Pico was doing when its link went
        if self.running:
            st = self.lbl_state.text()
            c["run"].set("RUNNING" + (f"  {st}" if st.startswith("scan") else ""), "ok")
        elif self._twait is not None:
            c["run"].set(f"WAIT  {self._twait['k']:g} K", "ready", "Run waits for the LTC-20 to reach and hold this tab's "
                                                                    "temperature; Stop cancels")
        elif "running" in left:
            c["run"].set("RUN ?", "warn", "the timing Pico was running when it was disconnected: it may still be; "
                                          "connect to see its state (Stop connects and stops it after a lost link)")
        else:
            c["run"].set("IDLE", "off")
        oe = self.btn_oe.isChecked()
        if not oe and "outputs on" in left:
            c["oe"].set("TTL ?", "warn", "the outputs were on when the timing Pico was disconnected: they may still be")
        else:
            c["oe"].set("TTL ON" if oe else "TTL -","ok" if oe else ("ready" if con else "off"),
                        "74ACT244s driving the lines" if oe else "Hi-Z: pulse lines low, attenuators 42 dB")
        sg = self.siggen
        if sg.rf_unknown:
            c["rf"].set("RF ?", "warn", "the last RF off did not reach the HP 8656B: its RF output may still be on")
        elif not sg.gen.connected:
            c["rf"].set("RF  –", "off", "HP 8656B not connected")
        elif sg.gen.rf_on is None and not sg.rf_on():
            c["rf"].set("RF", "ready", "HP 8656B RF state unknown (since Connect, or after a raw R3): RF on or off sets it")
        else:
            rf = sg.rf_on()
            c["rf"].set("RF ON" if rf else "RF OFF", "ok" if rf else "ready", "HP 8656B RF output")

    def eventFilter(self, obj, ev):
        if obj is self.cmd and ev.type() == QtCore.QEvent.Type.KeyPress:
            if ev.key() == Qt.Key.Key_Up:
                self._cmd_history(-1)
                return True
            if ev.key() == Qt.Key.Key_Down:
                self._cmd_history(+1)
                return True
        return super().eventFilter(obj, ev)

    # ------------------------------------------------------------------ model <-> widgets
    def tab(self):
        """The tab in front, by name: "manual", "sequence", "experiment" or "scope"."""
        return next((k for k, p in self.tab_pages.items() if p is self.nb.currentWidget()), "")

    def show_tab(self, key):
        self.nb.setCurrentWidget(self.tab_pages[key])

    def mode(self):
        """The program mode, manual or sequence: the tab in front, or on Experiment / Scope the program tab that was
        in front last, so Save… there keeps the program's mode."""
        t = self.tab()
        return t if t in ("manual", "sequence") else self._program_mode

    def _note_program_tab(self, *a):
        t = self.tab()
        if t in ("manual", "sequence"):
            self._program_mode = t

    def program_tab(self):
        return self.manual if self.mode() == "manual" else self.seq

    def get_setup(self):
        """The widgets as a Setup.  Each tab's own settings go to that tab's Setup fields, named by core._TAB_FIELDS
        (the shared name is the Pulse-sequence tab's, the mapped one the Manual tab's); load_setup reads them back
        through Setup.tab(name, mode).  The Scope / Data tab's settings go with it (Setup.scope), so Save… keeps them
        with the program."""
        ss = self.seq.settings
        tr = {k: e.text() for k, e in ss.trims.items()}
        per_tab = {}
        for t in (self.seq, self.manual):
            st = t.settings
            own = {"period": st.period.text(), "scans": st.scans.text(), "trigger": st.trigger(),
                   "att_idle": att_value(st.att_idle.currentText()) or "0", "siggen": st.get_siggen(), "audio": st.get_audio(),
                   "rx_att": st.get_rx_att(), "temp": st.get_temp()}
            for name, manual_name in core._TAB_FIELDS.items():      # a per-tab field the GUI lacks fails loudly here
                per_tab[name if t is self.seq else manual_name] = own[name]
        return core.Setup(mode=self.mode(), manual=self.manual.get(), steps=self.seq.get(),
                          att_manual=att_value(self.manual.att.currentText()) or "0",
                          att_lead=tr.get("att_lead", core.Setup.att_lead), scope=self.scope_tab.settings(), **per_tab)

    def load_setup(self, s, source=None):
        """Show a Setup in the widgets.  Whatever happens half-way, editing works afterwards and the program is compiled
        from what the widgets show, so no stale program is left to run.  Its scope settings, when it has any, go onto
        the Scope / Data tab (_load_scope; source: the file's name for the log)."""
        self._loading = True
        try:
            self.manual.set(s.manual)
            for mode, t in (("manual", self.manual), ("sequence", self.seq)):     # each tab its own settings (Setup.tab)
                t.settings.set_values(s.tab("period", mode), s.tab("siggen", mode), s.tab("audio", mode), s.tab("rx_att", mode),
                                      s.tab("temp", mode))
                t.settings.set_run(s.tab("scans", mode), s.tab("trigger", mode), s.tab("att_idle", mode),
                                   {"att_lead": s.att_lead} if mode == "sequence" else {})
            man = att_display(s.att_manual)
            set_text_quiet(self.manual.att, man if man != "keep" else ATT_LABELS[0])
            self.seq.set(s.steps)
            self._load_scope(s.scope, source)
            self.show_tab("sequence" if s.mode == "sequence" else "manual")
        finally:
            self._loading = False
            self.diagram.view = None
            self.recompile()

    def _load_scope(self, scope, source):
        """A setup's scope settings onto the Scope / Data tab, before any Run applies and arms (an Experiment program
        records with its own timebase and range), said in the log.  A setup without any leaves the tab alone."""
        if not scope:
            return
        name = source or "the setup"
        changed, refused = self.scope_tab.put_settings(scope)
        if changed:
            self.log(f"scope settings from {name}: " + ", ".join(f"{k} {show_value(v)}" for k, v in changed.items()), "ok")
        else:
            self.log(f"scope settings from {name}: as on the Scope / Data tab already", "dim")
        if refused:
            self.log(f"{name}: scope setting{'s' if len(refused) > 1 else ''} {', '.join(refused)} ignored "
                     f"(the Scope / Data tab keeps its own)", "warn")

    def on_edit(self, *a):
        if self._loading:
            return
        self._debounce.start(250)

    def _flush_edits(self):
        if self._debounce.isActive():
            self._debounce.stop()
            self.recompile()

    def recompile(self):
        """Compile the active tab's program and show it.  An unexpected error is shown in place of the result and leaves
        no program to run (self.comp None) instead of escaping the timer slot.  During a Run or Upload it waits (the
        debounce timer asks again), so the program being sent is the one Run records as uploaded."""
        if self._busy:
            self._debounce.start(250)
            return
        try:
            self._recompile()
        except Exception:
            self.comp = None
            etype, ex, tb = sys.exc_info()
            self.report_error("compiling the program", etype, ex, tb)
            self.lbl_issue.setText(f"✖ internal error while compiling: {etype.__name__}: {ex}")
            set_css(self.lbl_issue, "color: #c00000")
            self.lbl_sum.setText("")
            try:
                self.redraw()
                self.update_buttons()
            except Exception:
                pass

    def _drawn(self):
        """The program the diagram shows: none for a failed compile with more states than the Pico could hold (drawing
        it would only stall the GUI on every paint, for a program that can never be uploaded)."""
        c = self.comp
        if c is not None and not c.ok and sum(len(s) for s in c.scan_states) > self.link.max_words // 2:
            return None
        return c

    def _compile(self, setup):
        """Compile for the Pico connected (its clock and memory), as the Experiment checks (exp_inspect) do, with the
        Combined Rx board's checks (rx_board_checks) added: warnings after the compiler's, the note first (Upload logs
        the first four notes)."""
        comp = core.compile_setup(setup, self.link.fsys, self.link.max_words)
        warn, notes = rx_board_checks(comp, setup)
        comp.warnings += warn
        comp.notes[:0] = notes
        return comp

    def _recompile(self):
        if self.tab() in ("experiment", "scope"):       # Experiment / Scope tabs: keep the last program's diagram
            self.update_buttons()
            return
        prev = self.comp.mode if self.comp else None
        comp = self._compile(self.get_setup())
        self.comp = comp
        self.scope_tab.show_run(comp)                   # 'Run: N scans → N averages' on the Scope / Data tab
        self.spin.setRange(1, max(1, comp.cycle_len))
        self.spin.setEnabled(comp.cycle_len > 1)
        if self.diagram.view is None or prev != comp.mode:
            self.diagram.comp = self._drawn()
            self.diagram.fit()
        self.redraw()
        self.lbl_sum.setText(comp.summary())
        set_css(self.lbl_sum, "color: #555" if comp.ok else "color: #c00000")
        clash = [m for m in map(ATT_CONFLICT.match, comp.errors) if m] if comp.mode == "sequence" else []
        self.seq.mark_atten({int(n) for m in clash for n in m.groups()})      # both steps of an attenuator clash
        if comp.errors:
            more = f"   (+{len(comp.errors) - 1} more)" if len(comp.errors) > 1 else ""
            m = ATT_CONFLICT.match(comp.errors[0])       # the message is long: say first what to look at and the usual fix
            hint = (f"Atten clash between steps {m.group(2)} and {m.group(1)} (outlined; a step without RF should have "
                    f"Atten = keep): " if m else "")
            self.lbl_issue.setText("✖ " + hint + comp.errors[0] + more)
            set_css(self.lbl_issue, "color: #c00000")
        elif comp.warnings:
            self.lbl_issue.setText("⚠ " + comp.warnings[0])
            set_css(self.lbl_issue, "color: #b36b00")
        else:
            self.lbl_issue.setText("✔ " + ("Manual" if comp.mode == "manual" else "Pulse sequence") + " program OK")
            set_css(self.lbl_issue, "color: #1a7f1a")
        self.update_buttons()

    def redraw(self, *a):
        c = self._drawn()
        self.diagram.note = "" if c is not None or self.comp is None else "too many states to draw: see the error above"
        self.diagram.set_data(c, self.spin.value() - 1, self.att_bits.isChecked())

    def fit(self):
        self.diagram.fit()

    # ------------------------------------------------------------------ log
    def log(self, msg, tag=None):
        """One line in the log panel.  The same line again straight after it is not added: the line already there is
        rewritten with the count and the time it first came ('(×3 since 12:00:01)'), so a message that keeps repeating
        (a device that keeps failing) cannot push everything else out of the panel (LOG_LINES)."""
        col = {"err": "#c00000", "warn": "#b36b00", "ok": "#1a7f1a", "dim": "#777", "tx": "#1f4e9c", "rx": "#333",
               "fault": "#ffffff"}.get(tag)
        col = f" color: {ink(col)};" if col else ""     # no colour: the palette's text, light or dark
        bg = " background-color: #c00000;" if tag == "fault" else ""    # fault: a FAULT, or RF that may still be on
        text = msg.replace("&", "&amp;").replace("<", "&lt;").replace(">", "&gt;")
        now, last = time.strftime("%H:%M:%S"), self._log_last
        if last is not None and last[0] == (msg, tag) and not self.logw.document().isEmpty():
            n = last[2] + 1
            self._log_last = (last[0], last[1], n)
            cur = QtGui.QTextCursor(self.logw.document())          # the last line, rewritten in place
            cur.movePosition(QtGui.QTextCursor.MoveOperation.End)
            cur.movePosition(QtGui.QTextCursor.MoveOperation.StartOfBlock, QtGui.QTextCursor.MoveMode.KeepAnchor)
            cur.insertHtml(f'<span style="{col}{bg}">{now}  {text} (×{n} since {last[1]})</span>')
        else:
            self._log_last = ((msg, tag), now, 1)
            self.logw.append(f'<span style="{col}{bg}">{now}  {text}</span>')
        self.logw.verticalScrollBar().setValue(self.logw.verticalScrollBar().maximum())

    # ------------------------------------------------------------------ hardware
    def refresh_ports(self):
        ports = core.PicoLink.ports()
        for dev in ("/dev/pico-ppg-timing", "/dev/ppg10-timing"):    # fixed name from pi/99-pico-ppg.rules (a Pi set
            if os.path.exists(dev):                                    # up before 2026-10-21: 99-ppg10.rules, old name)
                ports = [(dev, f"{dev}  (udev)", True)] + ports
                break
        if self.cfg["timing_link"].get("type", "usb") == "spi":
            spec = self.cfg["timing_link"]
            ports = [(f"spi{spec.get('bus', 0)}.{spec.get('device', 0)}", f"SPI bus {spec.get('bus', 0)} device {spec.get('device', 0)}  (Engineer > Link)", True)]
        if self.extra_port:
            ports = [(self.extra_port, f"{self.extra_port}  (command line)", True)] + \
                    [p for p in ports if p[0] != self.extra_port]
        self._ports = ports
        cur = self.port.currentText()
        self.port.clear()
        self.port.addItems([p[1] for p in ports])
        if cur in [p[1] for p in ports]:
            self.port.setCurrentText(cur)

    def toggle_connect(self):
        if self.link.connected:
            # Disconnect leaves a running program running (the owner's choice); the run and outputs then show as
            # unknown ("RUN ?", "TTL ?") until the next connect reads STATUS?
            if self.exp["active"]:
                self.exp_stop("disconnected from the timing Pico")    # its DONE would never arrive
            left = self._pico_doing()
            queued = self._take_events()          # read by a command of this window, not yet handed out by a poll
            self.link.close()
            self._lost_dev, self.pico_left = None, left or None
            self.running = False
            self.btn_oe.setChecked(False)
            self.audio_pico = self.rxatt_pico = self.rxatt_ok = None
            self.board_mismatch = None                # the next connect reads the board again
            self._paint_board()
            self.lbl_conn.setText("not connected")
            self.lbl_conn.setToolTip("")
            set_css(self.lbl_conn, "color: #888")
            self._show_pico_audio()
            if left:
                self.log(f"disconnected: the timing Pico was left as it was ({', '.join(left)}); it carries on without "
                         f"the GUI - connect again to see or stop it", "warn")
            else:
                self.log("disconnected", "dim")
            self._set_aside_all(queued)           # a FAULT among them still switches RF off
        else:
            spec = self.cfg["timing_link"]
            if spec.get("type", "usb") == "spi":
                dev = dict(spec, speed=self.cfg["spi_speed"])
            else:
                if not self._ports or self.port.currentIndex() < 0:
                    QtWidgets.QMessageBox.information(self, APP_NAME, "No serial port selected. Plug in the Pico and press ↻.")
                    return
                dev = self._ports[self.port.currentIndex()][0]
            self._connect(dev)
        self.paint_oe()
        self.update_buttons()

    def _pico_doing(self):
        """What the timing Pico was last seen doing that keeps the transmitter path live: running, outputs on.  What it
        was left doing before this connection (pico_left) counts too until a STATUS? reply or a switch-off that got
        through says otherwise, so a link lost or closed again before that does not forget it."""
        maybe = self.pico_left or []
        return [w for w, on in (("running", self.running), ("outputs on", self.btn_oe.isChecked())) if on or w in maybe]

    def _connect(self, dev, quiet=False):
        """Open the timing Pico (a port name or an SPI spec) and read its state.  quiet: errors go to the log only (no
        box).  True when connected."""
        try:
            idn = self.link.open(dev)
            name = self.link.ser.name
        except transport.PortBusyError as ex:               # its text says which programs to close
            self.log(str(ex), "err")
            if not quiet:
                QtWidgets.QMessageBox.warning(self, "Port busy", str(ex))
            return False
        except Exception as ex:
            self.log(str(ex), "err")
            if not quiet:
                QtWidgets.QMessageBox.critical(self, APP_NAME, str(ex))
            return False
        self._link_dev, self._lost_dev = dev, None
        i = self.link.info
        self.lbl_conn.setText("Connected")                  # the firmware, chip and clock in its tooltip
        ref = {"ext10MHz": "  10 MHz ref", "xtal": "  own crystal"}.get(i.get("ref"), "")
        self.lbl_conn.setToolTip(f"{i.get('id')} v{i.get('version')}  {i.get('chip', '')}  {self.link.fsys / 1e6:g} MHz{ref}")
        if i.get("ref") != "ext10MHz":
            self.log("the timing Pico runs on its own crystal, not the 10 MHz reference: pulse edges are not locked "
                     "to the signal generator or the IF", "warn")
        set_css(self.lbl_conn, "color: #1a7f1a")
        self.log(f"connected on {name}: {idn}", "ok")
        self._check_board()
        self.uploaded = None
        self._sync_status()
        self.recompile()
        return self.link.connected

    def _check_board(self):
        """Compare the board the timing Pico reports (*IDN? board=, firmware 3.6: its GP20 board-ID strap) with the
        lanes this window was built for.  On a mismatch nothing that drives the lines goes out (_board_refused) and
        the GUI offers to restart on the Pico's board; firmware before 3.6 reports none, so the setting stands."""
        got = self.link.info.get("board")
        self.board_mismatch = None if got in (None, self.board.key) else got
        self._paint_board()
        if got is None:
            self.log(f"this timing Pico's firmware ({self.link.info.get('version')}) does not report its board (3.6 "
                     f"does): the {self.board.name} lanes are used, as Engineer > System says", "warn")
        elif self.board_mismatch:
            known = core.BOARDS.get(got)
            self.log(f"the timing Pico reports a {known.name if known else repr(got)} board, but this window drives the "
                     f"{self.board.name} lanes: Run, Upload, TTL ON and static levels are refused until the GUI "
                     f"restarts on the Pico's board" + ("" if known else " (a board this GUI does not know: update it)"),
                     "err")
            if known is not None:
                QTimer.singleShot(0, lambda: self._offer_board_restart(known))

    def _paint_board(self):
        """The Status panel's title: the board in use, or in red that the timing Pico reports another one."""
        bad = self.board_mismatch
        lanes = ", ".join(f"GP{o.gpio} {o.name}" for o in POUT[4:])
        if bad:
            pico = core.BOARDS[bad].name if bad in core.BOARDS else repr(bad)
            self.stat_box.setTitle("Status  ·  board ≠ Pico")
            set_css(self.stat_box, "QGroupBox::title { color: #c00000; }")
            self.stat_box.setToolTip(f"the timing Pico reports a {pico} board; this window drives the {self.board.name} "
                                     f"lanes ({lanes}): nothing is sent to the outputs until the GUI restarts on its board")
        else:
            self.stat_box.setTitle(f"Status  ·  {self.board.name}")
            set_css(self.stat_box, "")
            self.stat_box.setToolTip(f"timing board {self.board.name}: {lanes} (Engineer > System > Timing board; "
                                     f"firmware 3.6 reports the board it sits on)")

    def _board_refused(self):
        """True, logged, while the timing Pico reports another board than the lanes in use (_check_board)."""
        if self.board_mismatch is None:
            return False
        self.log(f"refused: the timing Pico is on another board than the {self.board.name} lanes this window drives "
                 f"(restart the GUI on its board)", "err")
        return True

    def _offer_board_restart(self, board):
        """Ask to save the board the timing Pico reports and start the GUI again on its lanes (main() restarts it)."""
        if self.board_mismatch != board.key or not self.link.connected:
            return
        ans = QtWidgets.QMessageBox.question(
            self, APP_NAME, f"The timing Pico reports a {board.name} board (its GP20 board-ID strap), but this window "
                            f"drives the {self.board.name} lanes, so nothing will be sent to the outputs.\n\nSave "
                            f"{board.name} as the timing board and restart the GUI now?")
        if ans != QtWidgets.QMessageBox.StandardButton.Yes:
            return
        self.cfg["board"] = board.key
        if not self.save_config():
            return
        self.log(f"timing board {board.name} saved: restarting the GUI", "ok")
        self.restart = True
        self.close()
        if self.isVisible():                         # Quit was answered No: stay as we are
            self.restart = False

    def _lost(self, ex):
        """The link to the timing Pico failed.  A USB reset or a hung firmware does not stop its PIO, so whatever it was
        doing may go on: the HP 8656B's RF goes off at once and the experiment stops (_rf_off_after), and Stop stays
        enabled to connect again and stop it.  Nothing is latched."""
        left = self._pico_doing()
        self.log(f"connection lost: {ex}" + (f"; the timing Pico was left as it was ({', '.join(left)})" if left else ""), "err")
        self.link.close()
        self._lost_dev, self.pico_left = self._link_dev, left or None
        self.running = False
        self.btn_oe.setChecked(False)
        self.audio_pico = self.rxatt_pico = self.rxatt_ok = None
        self._show_pico_audio()
        self.lbl_conn.setText("timing Pico not answering (REPL?)" if isinstance(ex, core.LinkLost) else "connection lost")
        self.lbl_conn.setToolTip("")
        set_css(self.lbl_conn, "color: #c00000")
        if self.exp["active"]:
            self.exp_stop("connection lost")
        self.paint_oe()
        self.update_buttons()
        if not self._making_safe:                       # lost half-way through a switch-off: it has switched RF off first
            self._rf_off_after("timing Pico link lost")

    def _guard(self, fn, *a):
        try:
            return fn(*a)
        except OSError as ex:
            self._lost(ex)
        except Exception as ex:
            self.log(str(ex), "err")
        return None

    def _signature(self):
        return (tuple(self.comp.words), self.comp.idle) if self.comp else None

    def upload(self):
        """Upload button: send the program without running it.  Refused while a Run or Upload is under way, and while
        the timing Pico is on another board than the lanes in use (_board_refused)."""
        if self._busy or self._board_refused():
            return False
        self._flush_edits()
        self._busy = True
        try:
            return self._upload()
        finally:
            self._busy = False

    def _upload(self):
        """Send self.comp as it is now.  No general event is handled during the upload: an edit, a second Run or a CLEAR
        from the console cannot slip in between its lines.  A FAULT from the timing Pico is read all the same
        (_upload_watch): RF goes off at once and the upload ends before COMMIT.  The uploaded signature is taken
        from the program actually sent; a failed upload keeps none (its CLEAR has emptied the Pico)."""
        comp = self.comp
        if not (self.link.connected and comp and comp.ok):
            return False
        if self.running:
            self._guard(self.link.stop)
            self.running = False
        self.uploaded = None
        with wait_cursor():                    # a large program over SPI takes seconds
            r = self._guard(self.link.upload, comp, self._upload_watch())
        if r is None:
            return False
        self.uploaded = (tuple(comp.words), comp.idle)
        for n in comp.notes[:4]:
            self.log(n, "dim")
        for w in comp.warnings:
            self.log(w, "warn")
        what = "Manual" if comp.mode == "manual" else "Pulse sequence"
        self.log(f"uploaded {what}: {comp.summary()}  ({r})", "ok")
        return True

    def _upload_watch(self):
        """The upload's progress callback (after each W line of 32 words): no other event is handled meanwhile, but at
        the first call and then every 0.1 s it takes any FAULT the timing Pico has sent (_on_fault).  A FAULT switches
        the generator's RF off at once, as always (its R2 goes out between two W lines), and the upload ends there: no
        COMMIT, so no idle pattern goes on the pins."""
        due = [0.0]

        def watch(_fraction):
            now = time.monotonic()
            if now < due[0]:
                return
            due[0] = now + 0.1
            faults = self.link.take_faults() if self.link.connected else []
            for ev in faults:
                self._on_fault(ev)
            if not self.link.connected:
                raise core.LinkError("upload stopped before COMMIT: the link to the timing Pico was lost")
            if faults:
                raise core.LinkError("upload stopped before COMMIT: the timing Pico reported a FAULT during it")
        return watch

    def apply_audio(self, byte, quiet=False):
        """Load the audio-filter shift register; returns True when the Pico holds the wanted byte."""
        if not self.link.connected:
            return False
        if self._guard(self.link.set_audio, byte) is None:
            return False
        self.audio_pico = byte
        self._show_pico_audio()
        if not quiet:
            self.log(f"audio filter set: {describe_audio(byte)}  (allow ~1.5 ms to settle; change it between scans)", "ok")
        return True

    def _show_pico_audio(self):
        """Both readbacks of the shift-register chain: the audio filter and the receiver attenuators."""
        for t in (self.manual, self.seq):
            t.settings.show_pico_audio(self.audio_pico)
            t.settings.show_pico_rx_att(self.rxatt_pico, self.rxatt_ok)

    def apply_rx_att(self, byte, quiet=False):
        """Load the receiver attenuators (RXATT hh); True when the Pico holds the wanted byte.  Firmware before 3.5 answers
        ERR unknown command: then the readback says "not supported by this firmware" (rxatt_ok False), logged once per
        connection, and False is returned without an error; Run goes on without it.  A lost link is _lost's, as
        everywhere (_guard)."""
        if not self.link.connected:
            return False
        try:
            self.link.set_rx_att(byte)
        except OSError as ex:                       # LinkLost is one too
            self._lost(ex)
            return False
        except core.LinkError as ex:
            if "unknown command" in str(ex).lower():
                if self.rxatt_ok is not False or not quiet:     # Run: once per connection; Apply: each press
                    self.log("receiver attenuator: not supported by this firmware (RXATT needs firmware 3.5 or later); "
                             "the receiver attenuators are not set", "warn")
                self.rxatt_pico, self.rxatt_ok = None, False
                self._show_pico_audio()
            else:
                self.log(str(ex), "err")
            return False
        except Exception as ex:
            self.log(str(ex), "err")
            return False
        self.rxatt_pico, self.rxatt_ok = byte, True
        self._show_pico_audio()
        if not quiet:
            self.log(f"receiver attenuation set: {core.rx_att_label(byte)}", "ok")
        return True

    def run(self, *, stem=None, from_experiment=False, temp_done=False):
        """Apply the active tab's RF and filter settings, upload if needed, arm the scope, then RUN.  Returns True on
        start.  stem names the scope data file (an experiment passes its file's name).  While an experiment is active
        only its runner may start a program (from_experiment), so F5 during its pause cannot slip one in.  A tab whose run
        settings set a temperature first waits for it (_run_temp_first; temp_done: that wait is over); an experiment's
        programs never do (the experiment sets the temperature)."""
        self._flush_edits()
        if self.exp["active"] and not from_experiment:
            self.log("an experiment is running: stop it first (■ Stop experiment)", "err")
            return False
        if self.tab() == "experiment":
            self.exp_start()
            return False
        if self.tab() == "scope":
            return False
        if self._twait is not None:
            self.log(f"Run is waiting for {self._twait['k']:g} K: Stop cancels the wait", "warn")
            return False
        if not (self.link.connected and self.comp and self.comp.ok) or self.running or self._busy:
            return False
        if self._board_refused():                    # the program is for other lanes than the Pico's board has
            return False
        if not from_experiment and not temp_done and self._run_temp_first():
            return False
        self._busy, self._abort_run, self._run_gen = True, False, self.link.gen
        try:
            return self._run(stem)
        finally:
            self._busy = False

    def _run_temp_first(self):
        """Run on a program tab whose run settings set a temperature: unless the LTC-20 already holds it (TempPanel.
        settled), the set point goes out and Run waits (_temp_wait_check, from the tick) until the reading has stayed
        within the tolerance for the tab's hold time, then starts; Stop cancels.  True when Run must not go on now
        (waiting, or refused and logged)."""
        try:
            target = self.program_tab().settings.temp_target()
        except ValueError as ex:
            self.log(f"Run: temperature: {ex}", "err")
            return True
        if target is None:
            return False
        k, hold, tol = target
        if not self.temp.connected:
            self.log(f"Run: this tab sets {k:g} K: connect the LTC-20 (Experiment tab, Temperature) or clear the tab's "
                     f"temperature", "err")
            return True
        try:
            band = tol or self.temp.band_k()
        except ValueError as ex:
            self.log(f"Run: {ex}", "err")
            return True
        if self.temp.settled(k, hold, band):
            return False
        tw = self._twait = {"k": k, "hold": hold, "band": band, "tab": self.tab(), "sent": False, "sent_at": None,
                            "since": None}
        self.log(f"Run: LTC-20 to {k:g} K, then {hms(hold)} within ±{band:g} K before the pulses start (Stop cancels)", "ok")

        def sent(ok, err):
            if self._twait is not tw:                    # cancelled since
                return
            if not ok:
                self._twait = None
                self.log(f"Run cancelled: set point {k:g} K not set: {err}", "err")
                self.update_buttons()
                return
            tw["sent"], tw["sent_at"] = True, time.monotonic()
        self.temp.set_setpoint(k, then=sent)
        self.update_buttons()
        return True

    def _temp_wait_check(self):
        """From _tick while a Run waits for its temperature: a reading taken after the set point went out must come within
        the tolerance and stay there for the hold time (one outside starts the hold again); then the Run goes on, from
        its own timer.  The LTC-20 or the timing Pico gone, or another tab in front by then, cancels it."""
        tw = self._twait
        if not self.temp.connected or not self.link.connected:
            self._temp_wait_cancel("the LTC-20 is not connected" if not self.temp.connected else "the timing Pico is not connected")
            return
        r = self.temp.reading(since=tw["sent_at"]) if tw["sent"] else None
        if r is None:
            return
        t, when = r
        if abs(t - tw["k"]) <= tw["band"]:
            if tw["since"] is None:
                tw["since"] = when
                if tw["hold"]:
                    self.log(f"Run: {t:.3f} K is within ±{tw['band']:g} K of {tw['k']:g} K: holding {hms(tw['hold'])}", "ok")
            if time.monotonic() - tw["since"] >= tw["hold"]:
                self._twait = None
                if self.tab() != tw["tab"]:
                    self.log(f"Run: at {tw['k']:g} K, but another tab is in front now: press Run again", "warn")
                    self.update_buttons()
                    return
                self.log(f"Run: at {tw['k']:g} K ({t:.3f} K): starting", "ok")
                QTimer.singleShot(0, lambda: self.run(temp_done=True))
        elif tw["since"] is not None:
            tw["since"] = None
            self.log(f"Run: {t:.3f} K left ±{tw['band']:g} K of {tw['k']:g} K: the hold starts again once it is back", "warn")

    def _temp_wait_cancel(self, why):
        tw, self._twait = self._twait, None
        if tw is not None:
            self.log(f"Run: the wait for {tw['k']:g} K cancelled ({why})", "warn")
            self.update_buttons()

    def _paint_tab_temps(self):
        """Each program tab's LTC-20 reading, at the end of its Temperature row: green within the tolerance of that tab's
        set point, orange outside it (or while a Run waits), grey with no set point; the tooltip says more."""
        r = self.temp.reading()
        try:
            default = self.temp.band_k()
        except ValueError:
            default = None
        tw = self._twait
        for mode, t in (("manual", self.manual), ("sequence", self.seq)):
            st = t.settings
            try:
                target = st.temp_target()
            except ValueError as ex:
                st.show_temp("not valid", "#c00000", str(ex))
                continue
            band = (target[2] or default) if target else default
            if not self.temp.connected:
                st.show_temp("no LTC-20" if target else "", "#888", "the LTC-20 is not connected (Experiment tab, Temperature)")
            elif r is None:
                st.show_temp("no reading", "#888", "the LTC-20 gives no temperature at the moment")
            elif tw is not None and tw["tab"] == mode:
                if tw["since"] is None:
                    st.show_temp(f"{r[0]:.2f} K", "#b36b00", f"LTC-20 {r[0]:.3f} K: Run waits for {tw['k']:g} K ± {tw['band']:g} K")
                else:
                    left = max(0.0, tw["hold"] - (time.monotonic() - tw["since"]))
                    st.show_temp(f"hold {hms(left)[3:]}", "#1a7f1a", f"LTC-20 {r[0]:.3f} K: Run starts after {hms(left)} more "
                                                                      f"within ± {tw['band']:g} K")
            elif target is None:
                st.show_temp(f"{r[0]:.2f} K", "#888", f"LTC-20 {r[0]:.3f} K (this tab sets no temperature)")
            elif band is not None and abs(r[0] - target[0]) <= band:
                st.show_temp(f"{r[0]:.2f} K", "#1a7f1a", f"LTC-20 {r[0]:.3f} K: within ± {band:g} K of this tab's {target[0]:g} K")
            else:
                st.show_temp(f"{r[0]:.2f} K", "#b36b00", f"LTC-20 {r[0]:.3f} K: not at this tab's {target[0]:g} K "
                                                         f"(Apply temp., or Run sets it and waits)")

    def _run_blocked(self):
        """Why RUN must not go out now (Stop, a FAULT or the experiment's end came during the Run, which stays live
        while the scope arms, or the link went), or None."""
        if self._abort_run:
            return "stopped while it was being prepared"
        if not self.link.connected:
            return "the timing Pico is not connected"
        if self.link.gen != self._run_gen:
            return "the timing Pico was connected again meanwhile"
        return None

    def _run(self, stem):
        comp = self.comp                                 # the program this Run uploads and starts, whatever comes later
        if self.uploaded != (tuple(comp.words), comp.idle) and not self._upload():
            return False
        st = self.program_tab().settings
        if self.audio_pico is not None and self.audio_pico != st.audio_byte():
            if not self.apply_audio(st.audio_byte()):
                return False
        rx = st.rx_att_byte()                            # the receiver attenuators with the filter: one setting per run
        if self.rxatt_ok is not False and self.rxatt_pico != rx:
            if not self.apply_rx_att(rx) and self.rxatt_ok is not False:
                return False                             # a failed exchange; firmware without RXATT is not one
        if self.rxatt_ok is False and rx:
            self.log(f"note: receiver attenuator: not supported by this firmware - this run has no {core.rx_att_label(rx)} "
                     "in the receiver", "warn")
        if self.siggen.gen.connected and (st.freq.text().strip() or st.level.text().strip()):
            if not self.siggen.apply_values(st.freq.text(), st.level.text(), quiet=True):
                return False
        if not self.btn_oe.isChecked():
            self.log("note: outputs are off (Hi-Z, pulled low) - press the TTL button (○ TTL OFF) to drive the 74ACT244s", "warn")
        if comp.cycle_len > 1 and self.scope_tab.auto.isChecked() and self.scope_tab.settings()["acq_type"] == "AVER":
            self.log(f"note: the scope averages all {comp.cycle_len} scans of the phase cycle with the same sign: a cycle "
                     "that needs a receiver phase (e.g. 0 180 on the excitation pulse) cancels the signal and keeps "
                     "coherent spurs; use NORM and combine the scans in software", "warn")
        why = self._run_blocked()                        # checked again: the upload and the settings above take time
        if why is None:
            held = self.scope_tab.on_run_start(comp.passes * comp.cycle_len) or 0.0    # armed BEFORE RUN: the first scan's TRIG must find it waiting
            why = self._run_blocked()
            if why is None and held > RUN_HOLD_MAX_S:    # a dialog opened while the scope armed kept this wait from ending
                why = f"held up {held:.1f} s after the scope was armed (a dialog was open): press Run again"
            if why is not None:
                self.scope_tab.cancel_run()
        if why is not None:
            self.log(f"Run cancelled before RUN: {why}", "err")
            self.update_buttons()
            return False
        if self._guard(self.link.run, comp.passes) is None:
            self.scope_tab.cancel_run()
            self.update_buttons()
            return False
        self.running, self.run_k = True, comp.cycle_len
        self.run_stem = stem or ("manual" if comp.mode == "manual" else "sequence")
        self.run_meta = {"mode": comp.mode, "period_s": comp.scan_cycles / comp.fsys}   # of the program that runs, for the data file
        self.run_meta.update(self.temp.meta())          # the LTC-20's reading and set point as it starts, when connected
        what = "Manual" if comp.mode == "manual" else "Pulse sequence"
        self.log(f"run {what}: " + ("until Stop" if comp.passes == 0 else f"{comp.passes * comp.cycle_len} scan(s)"), "ok")
        self.update_buttons()
        return True

    def stop(self):
        """Stop / Esc.  After a lost link it first connects again to the same port, since the Pico may still be running,
        and switches everything off there (_make_safe: RF off, STOP, OE 0), since what it was doing is not known.  A Run
        waiting for its temperature is cancelled (the set point stays)."""
        self._abort_run = True
        self._temp_wait_cancel("Stop")
        if self.exp["active"]:
            self.exp_stop("stopped by the operator")
        if not self.link.connected and self._lost_dev is not None:
            self.log("Stop: connecting to the timing Pico again to stop it", "warn")
            if self._connect(self._lost_dev, quiet=True):
                done, failed = self._make_safe()
                self.log("Stop after the lost link: " + (", ".join(done) or "nothing got through")
                         + (f"; FAILED: {', '.join(failed)}" if failed else ""), "err" if failed else "warn")
            self.paint_oe()
        if self.link.connected:
            r = self._guard(self.link.stop)
            if r is not None:
                m = re.match(r"stopped after (\d+)", r)          # passes started; STATUS? scans reports the same from now on
                self.log(f"stopped after {int(m.group(1)) * self.run_k} scan(s)" if m else r, "dim")
        self.running = False
        self.update_buttons()

    def toggle_oe(self):
        want = self.btn_oe.isChecked()
        if not self.link.connected:
            self.btn_oe.setChecked(False)
            return
        if want and self._board_refused():           # off always goes out; on only on the Pico's own lanes
            self.btn_oe.setChecked(False)
            self.paint_oe()
            return
        try:                                         # OE 1 takes about 1 s: firmware 3.7 checks +5V on J4 first
            r = self.link.output_enable(want)
        except OSError as ex:
            self._lost(ex)
            r = None
        except Exception as ex:
            r = None
            if want and "+5V" in str(ex):
                self.log("TTL stays OFF: the timing board has no +5 V on J4 (the USB cable powers only the Pico; with J4 "
                         "off the gates would reach only about 2 V at the driver). Plug in the 5 V supply, then press "
                         "TTL again", "err")
            else:
                self.log(str(ex), "err")
        if r is None:
            self.btn_oe.setChecked(not want)
        else:
            self.log("outputs ON - the 74ACT244s are driving the lines" if want else
                     "outputs off (Hi-Z: pulse lines low, attenuators 42 dB)", "warn" if want else "dim")
        self.paint_oe()

    def paint_oe(self):
        on = self.btn_oe.isChecked()
        unknown = not on and not self.link.connected and "outputs on" in (self.pico_left or [])
        self.btn_oe.setText("● TTL ON" if on else ("?  outputs unknown" if unknown else "○  TTL OFF"))
        pad = f"font-weight: bold; padding: {SP_XS}px {SP_L}px;"
        set_css(self.btn_oe, f"{pad} background: {ORANGE}; color: black;" if on else
                (f"{pad} background: {YELLOW}; color: black;" if unknown else pad))

    # ------------------------------------------------------------------ switching everything off
    def _make_safe(self):
        """RF off first (the generator has no hardware path), then stop the run, then outputs off: each on its own,
        the Pico's two with a short timeout, so one that fails or hangs cannot hold up or cut short the others.  The
        one sequence for Quit and for a Stop after a lost link.  Returns (done, failed), lists of what was switched
        off and what could not be.  Only what got through is shown as off: a run or outputs that could not be
        switched off stay shown as they were, so the TTL button can still send OE 0, and a Disconnect, Quit or lost
        link after this still treats them as live.  A link lost half-way (_lost) finds this already under way, and
        records what the Pico may still be doing."""
        done, failed = [], []
        was = {"run stopped": "running", "outputs off": "outputs on"}
        self._abort_run = True                   # a Run half-way (upload, scope arming) does not send RUN after this
        self._making_safe = True
        try:
            try:
                if self.siggen.gen.connected:
                    if self.siggen.rf_off():
                        done.append("HP 8656B RF off")
                    else:
                        failed.append("HP 8656B RF OFF")
            except Exception:                    # rf_off never raises; this is the last line of defence
                failed.append("HP 8656B RF OFF")
                self.report_error("switching the HP 8656B RF off", *sys.exc_info())
            pico = self.link.connected
            for what, fn, a in (("run stopped", self.link.stop, ()), ("outputs off", self.link.output_enable, (False,))):
                if not pico:
                    break
                if not self.link.connected:          # lost on the command before
                    failed.append(what)
                    continue
                try:
                    fn(*a, timeout=core.POLL_TIMEOUT)
                except OSError as ex:                # LinkLost too: the timing Pico does not answer any more
                    failed.append(what)
                    self._lost(ex)
                    continue
                except Exception as ex:              # no reply this time, or ERR: shown as still live (see above)
                    failed.append(what)
                    self.log(f"{what}: {ex}", "err")
                    continue
                done.append(what)
                if what == "run stopped":
                    self.running = False
                else:
                    self.btn_oe.setChecked(False)
                if self.pico_left:                   # left from before this connection, and now known to be off
                    self.pico_left = [w for w in self.pico_left if w != was[what]] or None
            if not pico:
                self.running = False
                self.btn_oe.setChecked(False)
            self.paint_oe()
        finally:
            self._making_safe = False
        return done, failed

    def _rf_off_after(self, why):
        """After a FAULT from the timing Pico or a lost link: the HP 8656B's RF off at once (the Pico has switched its own
        outputs off, or cannot be reached: nothing is sent to it), then a Run being prepared is kept from sending RUN
        and the experiment is stopped.  A failed RF off is logged by rf_off (RF OFF FAILED).  Nothing is latched: Run,
        the outputs and RF can be switched on again straight away."""
        try:
            if self.siggen.gen.connected and self.siggen.rf_off():
                self.log(f"HP 8656B RF off ({why})", "warn")
        except Exception:                        # rf_off never raises; this is the last line of defence
            self.report_error("switching the HP 8656B RF off", *sys.exc_info())
        self._abort_run = True                   # a Run half-way (upload, scope arming) does not send RUN after this
        try:
            if self.exp["active"]:
                self.exp_stop(why)
            self.update_buttons()
        except Exception:
            self.report_error(f"after a {why}", *sys.exc_info())

    def _static_refused(self, pat):
        """Why static levels cannot go out now, logged (True), or False.  Asked again after the CW RF question: a lost
        link or a Run can come while it is open."""
        if not self.link.connected:
            self.log("connect to the Pico first", "warn")
        elif self.running:
            self.log("stop the running program first", "warn")
        elif self._busy:                                   # a Run waiting for the scope to arm: its RUN comes next
            self.log("wait: a Run is being prepared", "warn")
        else:
            return False
        return True

    def apply_static(self):
        pat = self.manual.static_pattern()
        if self._static_refused(pat) or (pat and self._board_refused()):     # all low is always allowed
            return
        if pat & core.RF_MASK:                   # the phase gates and the board's transmit lines (TX; VER 2.0: MIX, TX1)
            tx = ", ".join(core.NAME[k] for k in core.BOARD.tx)
            ans = QtWidgets.QMessageBox.question(self, APP_NAME,
                                                 f"{tx} or a phase gate would stay on continuously: that is CW RF from the "
                                                 "transmitter.\n\nOnly do this with the amplifier off, or at low power.\n\nApply these levels?")
            if ans != QtWidgets.QMessageBox.StandardButton.Yes or self._static_refused(pat):
                return
        if self._guard(self.link.set_static, pat) is not None:
            extra = "" if self.btn_oe.isChecked() or not pat else "   (outputs are off: press the TTL button to drive them)"
            self.log("static levels: " + (core.pattern_names(pat) or "all low") + extra, "warn" if pat else "dim")

    def static_all_low(self):
        for b in self.manual.static:
            b.setChecked(False)
        if self.link.connected and not self.running and self._guard(self.link.set_static, 0) is not None:
            self.log("static levels: all low", "dim")

    def send_command(self):
        line = self.cmd.text().strip()
        if not line or not self.link.connected:
            return
        if self._busy:
            self.log("wait: a Run or Upload is under way", "warn")
            return
        if any(ch < " " or ch == "\x7f" for ch in line):   # a pasted line break: the Pico ends a line at CR or LF, so
            self.cmd.setText("")                          # what follows it would run as a second command unseen
            self.log(">> " + "".join(repr(ch)[1:-1] if ch < " " or ch == "\x7f" else ch for ch in line), "tx")
            self.log("   not sent: one command per line (it holds a line break or another control character)", "err")
            return
        self._history.append(line)
        self._hist_pos = len(self._history)
        self.cmd.setText("")
        self.log(">> " + line, "tx")
        if line.split()[0].upper() == "W":
            self._guard(self.link.write_line, line)
            self.log("   (W lines get no reply; finish with COMMIT)", "dim")
            return
        try:
            r = self.link.cmd(line)
            self.log("<< OK " + r, "rx")
            if line.split()[0].upper() == "RUN":           # a console RUN: its scope data is not the tab's program
                self.run_stem, self.run_meta = "console", {"mode": "RUN typed in Query PICO"}
        except core.LinkLost as ex:                        # a LinkError too, so it is caught first: the link is gone
            self._lost(ex)
            return
        except core.LinkError as ex:
            self.log("<< ERR " + str(ex), "err")
        except OSError as ex:
            self._lost(ex)
            return
        self.uploaded = None
        self._sync_status()
        self.update_buttons()

    def _cmd_history(self, step):
        if not self._history:
            return
        self._hist_pos = max(0, min(len(self._history), self._hist_pos + step))
        self.cmd.setText(self._history[self._hist_pos] if self._hist_pos < len(self._history) else "")

    def _sync_status(self):
        """Read STATUS? now, on the GUI thread (after an operator's command and on connect; the periodic polls run on the
        poll thread), with the short timeout (a silent Pico holds the GUI 0.3 s, and the third silent command in a row
        is a lost link), and show it (_apply_status)."""
        st = self._guard(self.link.status, core.POLL_TIMEOUT)
        self._apply_status(st)
        return st

    def _apply_status(self, st, fresh=True):
        """Show a STATUS? reply: the run, the outputs, the audio and receiver-attenuator bytes (no rxatt=: firmware before
        3.5, rxatt_ok False).  A reply without running= and oe= is not a STATUS? reply (another command's late one) and
        changes nothing.  fresh False: a background poll's reply read before a command the GUI thread sent since, so out
        of date: it waits for the next poll."""
        if st and not fresh:
            return None
        if st and not {"running", "oe"} <= st.keys():     # not a STATUS? reply (GuiLink.status asks again)
            return None
        if st:
            self.running = st.get("running") == "1"
            self.btn_oe.setChecked(st.get("oe") == "1")
            self.pico_left = None                         # known again
            self.paint_oe()
            try:
                self.audio_pico = int(st.get("audio", ""), 16)
            except ValueError:
                self.audio_pico = None
            if "rxatt" in st:                             # firmware 3.5 and later
                try:
                    self.rxatt_pico, self.rxatt_ok = int(st["rxatt"], 16), True
                except ValueError:
                    self.rxatt_pico = None
            else:                                         # no rxatt=: the firmware has no RXATT either
                self.rxatt_pico, self.rxatt_ok = None, False
            self._show_pico_audio()
        return st

    def _on_fault(self, ev):
        """A FAULT line from the timing Pico.  Every FAULT means its firmware has already switched the outputs off (OE_N
        high), so nothing is sent to it; 'underrun after N of M passes' also means its run has ended, and 'firmware
        error' stops it.  Each one is logged in red, switches the HP 8656B's RF off and stops an experiment
        (_rf_off_after).  Nothing is latched."""
        text = ev[5:].strip() or "fault reported by the Pico"
        self.log(f"FAULT from the timing Pico: {text}", "fault")
        self.btn_oe.setChecked(False)
        self.paint_oe()
        m = FAULT_ENDED.search(text)
        if m or text.startswith("firmware error"):
            self.running = False
            if m:
                n, req = int(m.group(1)) * self.run_k, int(m.group(2)) * self.run_k
                self.log(f"the timing Pico ended the run after {n} scan(s) of {req} (it fell behind: under-run)", "err")
        self._rf_off_after("timing Pico FAULT")
        self.update_buttons()

    def _tick(self):
        """Every 100 ms, on the GUI thread, with no device I/O of its own: the timing Pico's events and STATUS? are read on
        the poll thread (_request_poll; _on_poll shows them), so a slow or silent Pico never holds up the window."""
        if self.link.connected:
            self._request_poll()
            self.update_buttons()
        self.temp.tick()                                 # the LTC-20's poll, on its own thread
        if self._twait is not None:
            self._temp_wait_check()
        self._paint_tab_temps()
        if self.exp["active"]:
            self.exp_tab.update_live(self.exp, self.scan_done, self.scan_req)
        if self.exp["active"] and self.exp["phase"] == "settle" and time.monotonic() >= self.exp["t_next"]:
            self.exp["phase"] = "launching"              # the next program starts outside this slot (_exp_next)
            QTimer.singleShot(0, self._exp_next)
        if self.exp["active"] and self.exp["phase"] in ("temp", "running"):
            self._exp_temp_check()
        self.paint_header()

    def _exp_next(self):
        """The experiment's next program, started from its own single-shot timer and not from _tick: its Run waits for
        the scope to arm with the event loop going, and Qt does not fire a timer again while that timer's slot is still
        running, so from inside _tick the polls (FAULT, lost link) and the live display would both stop meanwhile.  An
        exp_stop in between (phase idle) or a new experiment (phase running) starts nothing."""
        if self.exp["active"] and self.exp["phase"] == "launching":
            self.exp_launch()

    def _request_poll(self):
        """Ask the poll thread for the events and, when due, STATUS?: every 0.5 s while running, 1.5 s idle, and soon
        again after one went unanswered, so a Pico that has stopped answering is declared lost (core.LOST_AFTER silent
        polls) within about a second.  One poll at a time."""
        if self._poll is not None or not self.link.connected:
            return
        due = 0.1 if self.link.timeouts else (0.5 if self.running else 1.5)
        want = time.monotonic() - self._last_status > due
        self._poll = self.io("poll").submit(self.link.background_poll, self.link.gen, want, then=self._on_poll)

    def _set_aside(self, ev):
        """An event read on a connection that has closed since: logged and kept in stale_events, not acted on (as
        PicoLink.open does with events left from before a reconnect)."""
        self.link.stale_events = (self.link.stale_events + [ev])[-core.STALE_KEEP:]
        self._link_log(f"stale event from the previous connection (not acted on): {ev}")

    def _take_events(self):
        """The event lines this window's own commands read (or that have just come in) and no poll has handed out yet,
        taken before the link is closed: PicoLink.open would only log them, so a FAULT among them would switch nothing
        off."""
        if not self.link.connected:
            return []
        try:
            return self.link.poll_events()
        except Exception:                               # the port has gone, or a poll holds it: what was read is kept
            ev, self.link.events = self.link.events, []
            return ev

    def _set_aside_all(self, events):
        """Events read on a connection that has closed since (by a poll just before, or by this window's own commands
        before a Disconnect or Quit): logged and kept as stale, not acted on - except a FAULT: the Pico did report it,
        so the first one switches RF off (_stale_fault)."""
        for ev in events:
            self._set_aside(ev)
        faults = [ev for ev in events if ev.startswith("FAULT")]
        if faults:
            self._stale_fault(faults[0])

    def _stale_fault(self, ev):
        """A FAULT read just before the link closed: by the poll thread (Disconnect, a lost link, a reconnect), or by a
        command of this window and still queued at a Disconnect or Quit.  The Pico did report it, so it is logged in red
        and switches the HP 8656B's RF off as a live one would (_rf_off_after).  What it says about that connection's
        run is not acted on."""
        self.log(f"FAULT from the timing Pico (read as its link closed): {ev[5:].strip() or 'fault reported by the Pico'}",
                 "fault")
        if not self._making_safe:                       # read during a switch-off (Quit): that one has switched RF off
            self._rf_off_after("timing Pico FAULT")
        self.update_buttons()

    def _on_poll(self, res, ex):
        """A background poll's result, on the GUI thread, dealt with as the tick did before the poll left it: the events
        first (DONE, FAULT: it switches RF and the outputs off at once), then STATUS?; a run that finished hands its
        scope data to the scope's thread last."""
        self._poll = None
        if ex is not None:                              # the poll thread was stopped (Quit), or a bug in the poll itself
            if not isinstance(ex, IOCancelled):
                self.report_error("the timing Pico's background poll", type(ex), ex, ex.__traceback__)
            return
        if res["busy"]:                                 # nothing read: the port was busy, or that connection has gone
            return
        if res["gen"] != self.link.gen:                 # read just before a Disconnect or a lost link: not news, except
            self._set_aside_all(res["events"])          # a FAULT (it was read, so it switches RF off all the same)
            return
        finished = []                                   # (stem, header) of a run that ended here: its scope data comes last
        for ev in res["events"]:
            if ev.startswith("DONE"):
                self.running = False
                n = int(ev.split()[1]) * self.run_k if len(ev.split()) > 1 else 0
                self.log(f"finished: {n} scan(s)", "ok")
                finished.append((self.run_stem, {"scans": n, **self.run_meta, **self.temp.meta(end=True)}))
                if self.exp["active"]:
                    self.exp_done()
            elif ev.startswith("FAULT"):
                self._on_fault(ev)
            else:                                       # EVT link overflow (SPI): older lines, maybe a DONE, were dropped
                self.log("pico: " + ev, "warn" if ev.startswith("EVT link overflow") else "dim")
        err, st = res["error"], res["status"]
        if err is not None:
            if isinstance(err, OSError):                # unplugged, or core.LinkLost: LOST_AFTER polls in a row unanswered
                if self.link.connected and res["gen"] == self.link.gen:
                    self._lost(err)
            else:                                       # no reply this time: the next poll comes 0.1 s after this one
                self.log(str(err), "err")
            if res["asked"]:
                self._last_status = max(self._last_status, time.monotonic())
        elif st is not None and self.link.connected:
            fresh = res["epoch"] == self.link.epoch     # else a command went out since this reply: poll again at once
            if fresh:                                   # stamped after the reply: a slow one does not make the next due at once
                self._last_status = max(self._last_status, time.monotonic())
            self._apply_status(st, fresh)
            try:                                        # a reply without the counts (garbled, or paired with another
                done, req = int(st["scans"]) * self.run_k, int(st["req"]) * self.run_k    # command) must not cut this
            except (KeyError, ValueError):              # short: a finished run's scope data still goes below
                done = req = None
            if fresh and self.running and done is not None:
                self.scan_done, self.scan_req = done, req
                self.lbl_state.setText(f"scan {done}" + (f" / {req}" if req else ""))
        self.update_buttons()
        # the scope's data last, on the scope's thread: the window stays live while it comes in
        for stem, meta in finished:
            tag = self.exp.get("t_start") if self.exp["active"] else None
            if tag is not None and self.exp["phase"] == "settle":
                self.exp["t_next"] = math.inf           # the pause between programs starts once the data is saved
            self.scope_tab.on_done(stem, meta, then=lambda path, tag=tag: self._run_data_saved(tag))
        self.paint_header()

    def _run_data_saved(self, tag):
        """The scope data of a finished run is saved (or there was none to fetch): an experiment's pause starts now."""
        e = self.exp
        if tag is not None and e["active"] and e.get("t_start") == tag and e["phase"] == "settle" and e["t_next"] == math.inf:
            e["t_next"] = time.monotonic() + e["settle"]

    def update_buttons(self):
        con, ok = self.link.connected, bool(self.comp and self.comp.ok)
        exp = self.exp["active"]
        on_exp_tab = self.tab() in ("experiment", "scope")
        for t in (self.manual, self.seq):
            t.settings.btn_up.setEnabled(con and ok and not exp and not on_exp_tab)
        self.btn_run.setEnabled(con and ok and not self.running and not exp and not on_exp_tab and self._twait is None)
        self.btn_stop.setEnabled(con or self._lost_dev is not None)     # after a lost link Stop connects again first
        # TTL ON waits while a run plays: firmware 3.7 checks +5V on J4 at OE 1 with the lanes idle and refuses it during a
        # run.  TTL OFF always goes out
        wait_on = self.running and not self.btn_oe.isChecked()
        self.btn_oe.setEnabled(con and not wait_on)
        self.btn_oe.setToolTip(self._oe_tip + ("\n\nTTL ON waits until the run has stopped: the Pico first checks that "
                                               "+5 V is on J4, with the outputs idle" if wait_on else ""))
        self.btn_send.setEnabled(con)
        self.btn_conn.setText("Disconnect" if con else "Connect")
        self.exp_tab.btn_run.setEnabled(con and not exp and not self.running and self._twait is None)
        self.exp_tab.btn_stop.setEnabled(exp)
        self.exp_tab.set_running(exp)
        for t in (self.manual, self.seq):
            t.settings.btn_aud.setEnabled(con)
            t.settings.btn_rf.setEnabled(self.siggen.gen.connected)
        if not con and self.pico_left:
            self.lbl_state.setText("offline - Pico state unknown")
            set_css(self.lbl_state, "font-weight: bold; color: #b36b00")
        elif not con:
            self.lbl_state.setText("offline - preview only")
            set_css(self.lbl_state, "font-weight: bold; color: #888")
        elif self.running:
            set_css(self.lbl_state, "font-weight: bold; color: #1a7f1a")
            if not self.lbl_state.text().startswith("scan"):
                self.lbl_state.setText("RUNNING")
        else:
            self.lbl_state.setText("idle")
            set_css(self.lbl_state, "font-weight: bold; color: #555")

    # ------------------------------------------------------------------ experiment: files run one after the other
    def exp_inspect(self, path, repeat=None):
        """Read a setup file and say how it would run: mode, period, scans, pass_s (seconds per pass, for the
        experiment's time estimates) and 'ready' or the problem, checked as Run will check it; repeat: the item's
        Repeat text, checked too when given.  Each file is compiled once: the result is kept until the file (time
        stamp, size) or the Pico (clock, memory) changes, so refreshing the list, ▲ / ▼ and Save… cost no compile.
        Only the result is kept, not the compiled program (MBs for a long one); the program that runs is compiled again
        from the tab."""
        s = None
        try:
            st = os.stat(path)
            key = (st.st_mtime_ns, st.st_size, self.link.fsys, self.link.max_words)
            hit = self._inspected.get(path)
            if hit is None or hit[0] != key:
                if core.is_experiment_list(path):        # kept as a list; its files are looked at each time
                    self._inspected.pop(path, None)
                    hit = self._inspected[path] = (key, {"list": True})
                else:
                    with open(path, encoding="utf-8") as f:
                        s = core.Setup.from_json(f.read())
        except Exception as ex:                          # not kept: a file that could not be read is read again next time
            self._inspected.pop(path, None)
            return {"mode": "?", "period": "?", "scans": "?", "status": f"cannot read: {ex}", "pass_s": None}
        if s is None and hit[1].get("list"):
            return self._inspect_list(path, repeat)
        if s is not None:                                # new or changed since: compile it (once)
            comp, err = core.check_experiment_item(s, self.link.fsys, self.link.max_words)
            try:                                         # its own tab's temperature: used when its row sets none
                ftemp = s.temp_target()
                if ftemp:
                    ltc20.check_setpoint(ftemp[0])
            except ValueError as ex:
                ftemp, err = None, err or f"temperature: {ex}"
            info = {"mode": "Manual" if s.mode == "manual" else "Sequence", "period": s.tab_period(), "scans": s.tab_scans(),
                    "status": err or "ready", "pass_s": comp.pass_cycles * comp.passes / comp.fsys if not err else None,
                    "temp": ftemp}
            self._inspected.pop(path, None)
            while len(self._inspected) >= INSPECT_KEEP:                # the oldest go first
                self._inspected.pop(next(iter(self._inspected)))
            hit = self._inspected[path] = (key, info)
        info = dict(hit[1])
        if repeat is not None and info["status"] == "ready":     # as check_experiment_item: after the program's own checks
            try:
                core.parse_count(repeat, "Repeat")
            except ValueError as ex:
                info["status"] = str(ex)
        return info

    def _inspect_list(self, path, repeat=None):
        """exp_inspect for an experiment list that runs as one row: each of its files is inspected (and compiled once,
        as exp_inspect keeps them).  'files': [(path, passes, seconds per pass)] in order, for the runner; pass_s: the
        list once through, without the pauses."""
        info = {"mode": "List", "period": "", "scans": "", "pass_s": None, "files": []}
        try:
            rows = core.expand_list(path)
        except (OSError, ValueError) as ex:
            return dict(info, status=f"cannot read: {ex}" if isinstance(ex, OSError) else str(ex))
        files, total = [], 0.0
        for k, (p, rep) in enumerate(rows):
            sub = self.exp_inspect(p, rep)
            if sub["status"] != "ready":
                return dict(info, status=f"{os.path.basename(p)} (its row {k + 1}): {sub['status']}")
            n = core.parse_count(rep, "Repeat")
            files.append((p, n, sub["pass_s"], sub.get("temp")))
            total += sub["pass_s"] * n
        info.update(scans=f"{len(files)} file{'s' if len(files) > 1 else ''}", files=files, pass_s=total, status="ready")
        if repeat is not None:
            try:
                core.parse_count(repeat, "Repeat")
            except ValueError as ex:
                info["status"] = str(ex)
        return info

    def exp_start(self):
        rows = [(r, it) for r, it in enumerate(self.exp_tab.items) if it.enabled]
        if not rows:
            self.log("experiment: the list is empty", "warn")
            return
        if not self.link.connected:
            self.log("experiment: connect to the Pico first", "err")
            return
        if self._busy:                                   # a Run waiting for the scope to arm (the window stays live)
            self.log("experiment: wait, a Run is being prepared", "warn")
            return
        if self.running or self.exp["active"]:
            return
        if self._twait is not None:
            self.log(f"experiment: a Run is waiting for {self._twait['k']:g} K: Stop it first", "warn")
            return
        # the run works from this snapshot: (table row, path, repeat, temperature step, note) per file that runs; a
        # list row brings its files one by one (its Repeat runs the whole list again), and note says where in its list a
        # file is.  The temperature step (K, equilibrate s, "row" | "file", tolerance K): a row's T goes with its first
        # file only and then holds for all its files; a row with no T takes each file's own tab temperature (its hold as
        # Equilibrate, its ±); a step with no tolerance of its own gets the list's default (the panel's default ±)
        snap, per_item, band = [], [], None
        for r, it in rows:
            info = self.exp_inspect(it.path, it.repeat)
            if info["status"] != "ready":
                self.log(f"experiment: file {r + 1} cannot run: {info['status']}", "err")
                self.exp_tab.refresh()
                return
            try:
                times = it.times()
                k, hold, tol = it.setpoint_k(), it.hold_s(), it.tolerance_k()
                if k is not None:
                    ltc20.check_setpoint(k)
                elif hold or tol is not None:
                    raise ValueError("an Equilibrate time or a tolerance needs a temperature in T (K)")
            except ValueError as ex:
                self.log(f"experiment: file {r + 1}: {ex}", "err")
                return
            row_t = None if k is None else (k, hold, "row", tol)

            def own(ftemp):                              # (K, hold, tolerance) of the file's tab
                return None if row_t or not ftemp else (ftemp[0], ftemp[1], "file", ftemp[2])
            files = info.get("files")
            if files:
                for rnd in range(times):
                    for j, (p, n, secs, ftemp) in enumerate(files):
                        snap.append((r, p, n, row_t if row_t and rnd == j == 0 else own(ftemp),
                                     f"list {j + 1}/{len(files)}" + (f", round {rnd + 1}/{times}" if times > 1 else "")))
                        per_item.append((secs, n))
            else:
                snap.append((r, it.path, times, row_t or own(info.get("temp")), ""))
                per_item.append((info["pass_s"], times))     # from the one compile of the file (exp_inspect keeps it)
        if any(x[3] for x in snap):
            if any(x[3] and x[3][3] is None for x in snap):  # a step with no tolerance of its own: the panel's default
                try:
                    band = self.exp_tab.get().band_k()
                except ValueError as ex:
                    self.log(f"experiment: {ex}", "err")
                    return
                snap = [x if not x[3] or x[3][3] is not None else (*x[:3], (*x[3][:3], band), x[4]) for x in snap]
            if not self.temp.connected:
                self.log("experiment: rows or files set a temperature: connect the LTC-20 first (Experiment tab, "
                         "Temperature)", "err")
                return
        try:                                             # a bare number is seconds: a pause of 2 µs is never meant
            settle = core.parse_time(self.exp_tab.settle.text(), default_unit="s")
            if settle < 0:
                raise ValueError(f"'{self.exp_tab.settle.text()}' is negative")
            self.exp["settle"] = settle
        except ValueError as ex:
            self.log(f"experiment: pause between programs: {ex}", "err")
            return
        if not self.btn_oe.isChecked():
            ans = QtWidgets.QMessageBox.question(self, APP_NAME, "The outputs are off (Hi-Z). Switch them on and start the experiment?")
            if ans != QtWidgets.QMessageBox.StandardButton.Yes:
                return
            self.btn_oe.setChecked(True)
            self.toggle_oe()
            if not self.btn_oe.isChecked():
                return
        # temperature: t_target / t_band the last set point an experiment step asked for and its tolerance, t_done the
        # snapshot entry whose temperature step is over, t_sent / t_sent_at / t_in_since the step under way, t_warned the
        # entry already warned about a reading outside the band
        self.exp.update(active=True, i=0, rep_left=snap[0][2], phase="settle", t_next=0.0, done=0,
                        t_start=time.monotonic(), t_end=None, items=snap, per_item=per_item, band=band or 0.0,
                        t_target=None, t_band=None, t_done=-1, t_sent=False, t_sent_at=None, t_in_since=None, t_warned=-1)
        self.exp_tab.refresh()
        self.log(f"experiment started: {len(snap)} file(s)", "ok")
        self.exp_launch()

    def exp_launch(self):
        e = self.exp
        if not e["active"] or e["i"] >= len(e["items"]):
            return
        row, path, total, tstep, note = e["items"][e["i"]]
        if tstep is not None and e["t_done"] != e["i"]:  # its temperature first (_exp_temp_check starts it after)
            if tstep[2] == "file" and e.get("t_target") == tstep[0]:
                e["t_done"] = e["i"]                     # a file's own temperature, already set and held: no new wait
            else:
                self._exp_temp_begin(row, tstep)
                return
        n = total - e["rep_left"] + 1
        e["phase"] = "running"
        try:
            notes = []
            with open(path, encoding="utf-8") as f:
                s = core.Setup.from_json(f.read(), notes)
            self.exp_tab.set_status(row, f"running {n}/{total}" + (f" ({note}: {os.path.basename(path)})" if note else ""),
                                    "#1a7f1a")
            self.log(f"experiment: file {e['i'] + 1}/{len(e['items'])} {os.path.basename(path)} (pass {n} of {total})", "ok")
            if n == 1:
                for note in notes:                       # step outputs this version ignores
                    self.log(f"{os.path.basename(path)}: {note}", "warn")
            self.load_setup(s, os.path.basename(path))  # its scope settings too: on_run_start arms with them
        except Exception as ex:
            self.exp_stop(f"cannot load {os.path.basename(path)}: {ex}")
            return
        self.uploaded = None
        self.scan_done, self.scan_req = 0, 0
        ok = self.run(stem=os.path.splitext(os.path.basename(path))[0], from_experiment=True)
        self.show_tab("experiment")                      # back to the Experiment tab and its live monitor
        if not ok:
            self.exp_stop("the program could not be started (see the log on the Manual tab)")

    def _exp_temp_begin(self, row, tstep):
        """A row with a temperature (or a file with its own): the LTC-20 gets its set point (on its thread);
        _exp_temp_check then waits for the reading, and exp_launch runs the row once it has equilibrated."""
        e = self.exp
        k, hold, src, band = tstep
        e.update(phase="temp", t_target=k, t_band=band, t_sent=False, t_sent_at=None, t_in_since=None)
        self.exp_tab.set_status(row, f"setting {k:g} K", "#1a7f1a")
        whose = "" if src == "row" else f" ({os.path.basename(e['items'][e['i']][1])}'s own temperature)"
        self.log(f"experiment: row {row + 1}{whose}: LTC-20 to {k:g} K, then {hms(hold)} within ±{band:g} K", "ok")
        tag, i = e["t_start"], e["i"]

        def sent(ok, err):
            if not (e["active"] and e.get("t_start") == tag and e["i"] == i and e["phase"] == "temp"):
                return                                   # stopped (or a new experiment) since
            if not ok:
                self.exp_stop(f"temperature {k:g} K not set: {err}")
                return
            e["t_sent"], e["t_sent_at"] = True, time.monotonic()
            self.exp_tab.set_status(row, f"to {k:g} K", "#1a7f1a")
        self.temp.set_setpoint(k, then=sent)

    def _exp_temp_check(self):
        """From _tick.  Phase temp: once the set point has gone out, the reading must come within ±band of it and stay
        there for the row's Equilibrate time (a reading outside the band starts that time again); then the row runs.
        Phase running: a reading outside the band of the last set point is logged, once per file (nothing stops)."""
        e = self.exp
        if not self.temp.connected:
            if e["phase"] == "temp":
                self.exp_stop("the LTC-20 temperature controller is not connected")
            return
        if e["phase"] == "running":
            target = e.get("t_target")
            r = self.temp.reading()
            band = e.get("t_band")
            if target is not None and band and r is not None and e.get("t_warned") != e["i"] and abs(r[0] - target) > band:
                e["t_warned"] = e["i"]
                self.log(f"experiment: the temperature is {r[0]:.3f} K, outside {target:g} ± {band:g} K, while "
                         f"file {e['i'] + 1} runs", "warn")
            return
        r = self.temp.reading(since=e["t_sent_at"]) if e["t_sent"] else None
        if r is None:                                    # set point not out yet, or no reading taken since
            return
        t, when = r
        row, _, _, tstep, _ = e["items"][e["i"]]
        k, hold, _, band = tstep
        if abs(t - k) <= band:
            if e["t_in_since"] is None:
                e["t_in_since"] = when
                self.log(f"experiment: {t:.3f} K is within ±{band:g} K of {k:g} K"
                         + (f": equilibrating for {hms(hold)}" if hold else ""), "ok")
                self.exp_tab.set_status(row, "equilibrating", "#1a7f1a")      # the Live box says how long
            if time.monotonic() - e["t_in_since"] >= hold:
                e["t_done"], e["phase"] = e["i"], "launching"
                self.log(f"experiment: equilibrated at {k:g} K ({t:.3f} K): row {row + 1} starts", "ok")
                QTimer.singleShot(0, self._exp_next)
        elif e["t_in_since"] is not None:
            e["t_in_since"] = None
            self.log(f"experiment: {t:.3f} K left ±{band:g} K of {k:g} K: the equilibrate time starts again once "
                     f"it is back", "warn")
            self.exp_tab.set_status(row, f"to {k:g} K", "#1a7f1a")

    def exp_done(self):
        """A DONE arrived while the experiment is active: repeat, move on, or finish.  A row is done once its last file
        is (a list row runs several)."""
        e = self.exp
        e["done"] += 1
        e["rep_left"] -= 1
        if e["rep_left"] <= 0:
            row = e["items"][e["i"]][0]
            e["i"] += 1
            if e["i"] >= len(e["items"]) or e["items"][e["i"]][0] != row:
                self.exp_tab.set_status(row, "done", "#1a7f1a")
            if e["i"] >= len(e["items"]):
                e["active"], e["phase"], e["t_end"] = False, "idle", time.monotonic()
                self.log(f"experiment finished: {e['done']} program run(s) in {hms(e['t_end'] - e['t_start'])}", "ok")
                self.exp_tab.live["remaining"].setText("done")
                self.exp_tab.live_bar.setValue(100)
                self.update_buttons()
                return
            e["rep_left"] = e["items"][e["i"]][2]
        e["phase"], e["t_next"] = "settle", time.monotonic() + e["settle"]

    def exp_stop(self, why=""):
        e = self.exp
        if not e["active"]:
            return
        self._abort_run = True                           # a Run the runner has under way must not send RUN now
        e["active"], e["phase"] = False, "idle"
        items = e.get("items", [])
        if e["i"] < len(items):
            self.exp_tab.set_status(items[e["i"]][0], "stopped: " + why if why else "stopped", "#c00000")
        self.log(f"experiment stopped after {e['done']} program run(s)" + (f": {why}" if why else ""), "warn")
        self.update_buttons()

    # ------------------------------------------------------------------ files
    def save(self):
        if self._busy:                                   # a Run waiting for the scope to arm: a dialog would hold up its RUN
            self.log("wait: a Run is being prepared", "warn")
            return
        fn, _ = QtWidgets.QFileDialog.getSaveFileName(self, "Save setup", "setup.pico-ppg.json", "Pulse program setup (*.json)")
        if not fn:
            return
        try:
            write_text(fn, self.get_setup().to_json())
        except OSError as ex:
            self.log(f"cannot save {fn}: {ex}", "err")
            QtWidgets.QMessageBox.critical(self, APP_NAME, f"Cannot save {fn}:\n{ex}")
            return
        self.log(f"saved {fn}", "dim")
        if not self.exp["active"]:                       # while one runs the list stays as it is (statuses show progress)
            self.exp_tab.refresh_path(fn)                # only a row of the file just written can have changed

    def open(self):
        if self._busy:                                   # a Run being prepared: its dialog would hold up the RUN
            self.log("wait: a Run is being prepared", "warn")
            return
        fn, _ = QtWidgets.QFileDialog.getOpenFileName(self, "Open setup", "", "Pulse program setup (*.json);;All files (*)")
        if fn:
            try:
                notes = []
                with open(fn, encoding="utf-8") as f:
                    s = core.Setup.from_json(f.read(), notes)
                self.load_setup(s, os.path.basename(fn))
                self.log(f"opened {fn}", "dim")
                for n in notes:                          # step outputs this version ignores (the next Save drops them)
                    self.log(n, "warn")
            except Exception as ex:
                QtWidgets.QMessageBox.critical(self, APP_NAME, f"Cannot read {fn}:\n{ex}")

    def closeEvent(self, ev):
        """Quit.  While anything could still drive the transmitter (a run, the outputs on, a static level with TX or a
        phase gate, RF on) it asks first, and Yes switches everything off (_make_safe) before closing.  The HP 8656B
        gets R2 on the way out unless its RF is known to be off."""
        live = []
        if self.link.connected:
            live += self._pico_doing()
            if self.manual.static_pattern() & core.RF_MASK:
                live.append(f"a static level with {', '.join(core.NAME[k] for k in core.BOARD.tx)} or a phase gate is set")
        lost = not self.link.connected and self._lost_dev is not None and bool(self.pico_left)
        if lost:                                 # it may still be pulsing: Yes connects again to stop it
            live.append(f"the timing Pico's link was lost while it was {', '.join(self.pico_left)}")
        if self.siggen.gen.connected and self.siggen.rf_on():
            live.append("the HP 8656B RF is on")
        if live:
            ans = QtWidgets.QMessageBox.question(self, APP_NAME, f"Still live: {', '.join(live)}.\n\n"
                                                 "Switch everything off (RF off, stop, outputs off) and quit?"
                                                 + ("\n(Yes connects to the timing Pico again first.)" if lost else ""))
            if ans != QtWidgets.QMessageBox.StandardButton.Yes:
                ev.ignore()
                return
            back = not lost or self._connect(self._lost_dev, quiet=True)
            done, failed = self._make_safe()
            if not back:
                failed.insert(0, "the timing Pico (its link is lost and it could not be connected again)")
            self.log("quit: " + ", ".join(done) + (f"; FAILED: {', '.join(failed)}" if failed else ""), "err" if failed else "ok")
            if failed:
                QtWidgets.QMessageBox.warning(self, APP_NAME, "Could not switch off: " + ", ".join(failed)
                                              + ".\n\nCheck the instruments by hand.")
        self._abort_run = True                   # a Run waiting for the scope to arm does not send RUN after this
        queued = self._take_events()             # read by a command of this window, not yet handed out by a poll
        self.link.close()                        # a poll under way finishes first (the link's lock); its answer is dropped
        self._set_aside_all(queued)              # a FAULT among them still counts (logged, RF off)
        self.siggen.disconnect()
        self.scope_tab.shutdown()                # the scope's session is closed on its thread, after the job it has
        with wait_cursor():
            if not self.stop_workers(5.0):       # a slow scope transfer: main() waits for it after the window has gone
                sys.stderr.write(f"{APP_NAME}: a device thread is still finishing its job\n")
        ev.accept()


class GoldenStyle(QtWidgets.QProxyStyle):
    """The platform style with golden-ratio layout defaults, so the layouts that set no margins or spacing of
    their own (dialogs, toolbars, forms) follow the same scale as the rest."""
    PM = QtWidgets.QStyle.PixelMetric
    METRICS = {PM.PM_LayoutLeftMargin: SP_M, PM.PM_LayoutRightMargin: SP_M, PM.PM_LayoutTopMargin: SP_S,
               PM.PM_LayoutBottomMargin: SP_S, PM.PM_LayoutHorizontalSpacing: SP_S, PM.PM_LayoutVerticalSpacing: SP_S}

    def pixelMetric(self, metric, option=None, widget=None):
        v = self.METRICS.get(metric)
        return v if v is not None else super().pixelMetric(metric, option, widget)


def apply_compact_style(app):
    """Fit a 13-inch laptop screen (about 1440 x 900 points): 9 pt font, small widgets, golden-ratio spacing."""
    f = app.font()
    f.setPointSize(FS_M)
    app.setFont(f)
    app._golden = GoldenStyle()                      # a reference kept on the Python side as well
    app.setStyle(app._golden)
    app.setStyleSheet(f"""
        QGroupBox {{ margin-top: {SP_L}px; padding-top: 0px; {HEADING} }}
        QGroupBox::title {{ subcontrol-origin: margin; left: {SP_S}px; padding: 0 {SP_XS}px; }}
        QLineEdit, QComboBox, QSpinBox {{ padding: 0px {SP_XS}px; min-height: 18px; max-height: 20px; }}
        QPushButton {{ padding: {SP_XS}px {SP_M}px; min-height: {BTN_MIN_H}px; }}
        QCheckBox, QRadioButton {{ spacing: {SP_XS}px; }}
        QTabBar::tab {{ padding: {SP_XS}px {SP_L}px; }}
        QTabWidget::tab-bar {{ alignment: center; }}
        QHeaderView::section {{ padding: {SP_XXS}px {SP_S}px; }}
    """)


def install_excepthook(window):
    """Log an exception that escapes a Qt slot instead of letting PyQt6 abort the whole program (qFatal) while the
    Pico may be pulsing: the traceback goes to stderr and errors.log, one line to the log panel, and the GUI goes on."""
    def hook(etype, value, tb):
        if issubclass(etype, KeyboardInterrupt):
            sys.__excepthook__(etype, value, tb)
            return
        try:
            window.report_error("unexpected error", etype, value, tb)
        except Exception:
            sys.__excepthook__(etype, value, tb)
    sys.excepthook = hook
    return hook


def main():
    import argparse
    ap = argparse.ArgumentParser(description=f"{APP_NAME} GUI (Qt)")
    ap.add_argument("--port", help="serial port of the Pico (e.g. COM5 or /dev/cu.usbmodem1101); connects at start")
    ap.add_argument("--run", action="store_true", help="press Run after connecting")
    ap.add_argument("--board", choices=list(core.BOARDS), help="the timing board for this run: rev1 (rev1 and VER 1.1) or "
                    "ver2 (VER 2.0: MIX, TX1, TX2, RX1, TRIG, RX2 on GP4..GP9); default: Engineer > System > Timing board")
    a = ap.parse_args()
    app = QtWidgets.QApplication(sys.argv)
    apply_compact_style(app)
    if hasattr(app.styleHints(), "colorSchemeChanged"):     # Qt 6.5+: the Mac's appearance switched while running
        app.styleHints().colorSchemeChanged.connect(lambda *_: QtCore.QTimer.singleShot(0, lambda: restyle(app)))
    w = MainWindow(port=a.port, autorun=a.run, board=a.board)
    install_excepthook(w)
    if w.cfg["fullscreen"]:
        w.showFullScreen()
    else:
        w.showMaximized()
    rc = app.exec()
    if not w.stop_workers(60):                   # the device threads end before Python tears Qt down
        sys.stderr.write(f"{APP_NAME}: a device thread did not end; exiting anyway\n")
        sys.stderr.flush()
        os._exit(rc)
    if w.restart:                                # the timing Pico's board was saved (_offer_board_restart): start again
        argv, skip = [], False                   # on its lanes, without a --board that would override it
        for x in sys.argv:
            if skip or x == "--board" or x.startswith("--board="):
                skip = x == "--board"
                continue
            argv.append(x)
        os.execv(sys.executable, [sys.executable] + argv)
    sys.exit(rc)


if __name__ == "__main__":
    main()
