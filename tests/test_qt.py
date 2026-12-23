"""Headless test of the Qt GUI against the emulated firmware:  python3 tests/test_qt.py
Starts tests/fw_host.py on a pty (the timing firmware), drives MainWindow with QT_QPA_PLATFORM=offscreen and checks
connection, per-tab settings, a run, the Scope / Data tab (fake DSOX2002A), the Experiment tab (two files, one
repeated), the password and the Engineer window, the layout, the device threads and the switch-off path (a FAULT or a
lost link: RF off first, then STOP and OE 0; Disconnect, Quit).  No real instrument is opened: pyvisa and pyusb are
hidden from the GUI (so the built-in NI GPIB-USB-HS driver cannot load either), so a scope or GPIB adapter plugged into
this machine is never searched for or touched.
Bindings: a plain run tests both PySide6 and PyQt6 (the binding the Pi runs), each in its own child process, side by
side, and shows their output one after the other; a binding that is not installed is reported and left out.
  --one                    one run in this process, with the binding pico_ppg_software.py picks (PySide6 first) or PPG_QT's
  --pyside6 / --pyqt6      one run with that binding (PPG_QT=pyside6 / pyqt6 in the environment does the same)
  --both                   the default (kept for older scripts); --sequential runs the two bindings one after the other;
                           either tests both bindings even when PPG_QT is set in the environment
Emulator dumps, the emulator's stderr log and other scratch files go in a per-run temporary directory, removed at
exit, so overlapping runs do not clobber each other. Writes screenshots to
/tmp/qt_*.png when SHOTS=1.
A run that hangs fails after TEST_QT_TIMEOUT seconds (900) with every thread's stack and the end of the emulators'
logs; the emulated Picos are killed however the test ends (atexit, SIGTERM / SIGHUP, the watchdog, and they exit by
themselves once their pty closes).
A message box nobody expected is recorded (a question gets No) and fails the run at the end; any other modal dialog
still open after TEST_QT_MODAL_S seconds (10) fails at once with the stack that opened it and is closed.
Waits end as soon as what they wait for has happened (wait_for, settle); a fixed wait is left only where time itself
is the point, such as a check that something does NOT happen."""
import atexit, dataclasses, faulthandler, json, math, os, shutil, signal, subprocess, sys, tempfile, threading, time
os.environ.setdefault("QT_QPA_PLATFORM", "offscreen")
HERE = os.path.dirname(os.path.abspath(__file__))
ROOT = os.path.dirname(HERE)
sys.path.insert(0, ROOT)
import support

FLAGS = ("--one", "--pyside6", "--pyqt6", "--both", "--sequential")
ARGS = set(sys.argv[1:])
if ARGS - set(FLAGS):
    print(__doc__)
    sys.exit(0 if {"-h", "--help"} & ARGS else 2)
BOTH, ONE = ARGS & {"--both", "--sequential"}, ARGS & {"--one", "--pyside6", "--pyqt6"}
if BOTH and ONE or {"--pyside6", "--pyqt6"} <= ARGS:            # two bindings and one, or two single bindings
    print(__doc__)
    print(f"test_qt: {' and '.join(sorted(ARGS))} contradict each other")
    sys.exit(2)
for _flag in ("--pyside6", "--pyqt6"):
    if _flag in sys.argv[1:]:
        os.environ["PPG_QT"] = _flag[2:]


def run_bindings(sequential=False):
    """Each installed binding in its own child process (PPG_QT set, so each child runs once); the children run side
    by side unless sequential, and their output is shown one binding after the other.  Exits with the verdict."""
    import importlib.util
    libs = [lib for lib in ("PySide6", "PyQt6") if importlib.util.find_spec(lib) is not None]
    missing = [lib for lib in ("PySide6", "PyQt6") if lib not in libs]
    for lib in missing:
        print(f"== {lib} is not installed: its run is left out"
              + ("; the Pi runs PyQt6, so install it (pip install PyQt6) to test that binding here" if lib == "PyQt6" else ""),
              flush=True)
    if not libs:
        print("FAILURES: neither PySide6 nor PyQt6 is installed")
        sys.exit(1)
    logs = tempfile.mkdtemp(prefix="ppg_test_qt_bindings_")
    children = []

    def stop_children():
        for c in children:
            if c.poll() is None:
                c.terminate()
        for c in children:
            try:
                c.wait(15)
            except subprocess.TimeoutExpired:
                c.kill()
    atexit.register(shutil.rmtree, logs, ignore_errors=True)
    atexit.register(stop_children)
    support.install_cleanup(extra=stop_children)

    def spawn(lib):
        path = os.path.join(logs, lib + ".log")
        with open(path, "wb") as out:
            children.append(subprocess.Popen([sys.executable, os.path.abspath(__file__), "--one"], stdin=subprocess.DEVNULL,
                                             stdout=out, stderr=subprocess.STDOUT,
                                             env=dict(os.environ, PPG_QT=lib.lower(), PPG_TEST_QT_PART="1",
                                                      PPG_TEST_QT_LOGS=logs, PYTHONUNBUFFERED="1")))
        return children[-1], path

    started = {} if sequential else {lib: spawn(lib) for lib in libs}
    results = []
    for lib in libs:
        side = "" if sequential or len(libs) == 1 else " (the bindings run side by side; the output comes one after the other)"
        print(f"== test_qt under {lib}{side}", flush=True)
        child, path = started.get(lib) or spawn(lib)
        with open(path, "rb") as f:                  # show the child's output as it comes
            while True:
                chunk = f.read()
                if chunk:
                    sys.stdout.write(chunk.decode("utf-8", "replace"))
                    sys.stdout.flush()
                elif child.poll() is not None:
                    break
                else:
                    time.sleep(0.1)
        results.append((lib, child.wait()))
    failed = [f"{lib} (exit {rc})" for lib, rc in results if rc]
    if failed:
        print(f"FAILURES under {', '.join(failed)}")
        sys.exit(1)
    print(f"Qt GUI test passed under {' and '.join(lib for lib, _ in results)}"
          + (f" ({' and '.join(missing)} not installed)" if missing else ""))
    sys.exit(0)


# --both / --sequential test both bindings even with PPG_QT set in the environment (each child gets its own PPG_QT);
# without a flag, PPG_QT set means one run with that binding
if BOTH or not (ONE or os.environ.get("PPG_QT")):
    run_bindings(sequential="--sequential" in ARGS)

# No real instrument, ever: pyvisa and pyusb are hidden (as if not installed), so the Scope tab's resource list (it
# searches at start), a Connect and the HP 8656B's VISA and NI GPIB-USB-HS paths cannot reach a scope or GPIB adapter
# plugged into this machine (ni_usb_hs.py, the built-in NI driver, cannot load without pyusb).  The fake DSOX2002A, the
# stubbed HP driver and a fake ni_usb_hs (installed only for its own checks) stand in for them.
sys.modules["pyvisa"] = None
sys.modules["usb"] = None

import ppg_core as core
import pico_ppg_software as gui
from pico_ppg_software import QtWidgets, QtCore
from support import check, FirmwareProcess, TIMING_FW

RUN = tempfile.mkdtemp(prefix="ppg_test_qt_")
atexit.register(shutil.rmtree, RUN, ignore_errors=True)
atexit.register(support.kill_all)               # atexit runs last-in first-out: the emulated Picos go before RUN does

DEADLINE_S = float(os.environ.get("TEST_QT_TIMEOUT", "900"))    # the whole run: a hang fails instead of blocking
MODAL_S = float(os.environ.get("TEST_QT_MODAL_S", "10"))        # a modal dialog open this long: nothing will answer it
kill_emulators = support.kill_all               # the emulated Picos go with the test, however it ends
support.install_cleanup()                       # SIGTERM / SIGHUP: emulators first, then finally and atexit run

def leave(logs=True):
    """What the finally and atexit would do, for the exits that skip them (os._exit from the watchdog, or when the
    two-binding parent has gone): the end of each emulator's log (a hang is when it matters), the emulators, RUN."""
    if logs:
        try:
            support.show_logs()
        except Exception as ex:                 # a half-written log must not stop the cleanup
            print(f"   (emulator logs not shown: {ex!r})", flush=True)
    kill_emulators()
    shutil.rmtree(RUN, ignore_errors=True)

def start_watchdog(seconds, what, rc, logs=True):
    """After seconds: print what, every thread's stack and (logs) the end of the emulators' logs, kill the emulators,
    remove RUN and exit with rc (a daemon timer)."""
    def fire():
        code = rc() if callable(rc) else rc
        print(f"   {'FAIL' if code else 'WARN'}: {what}; the stack of every thread:", flush=True)     # WARN: exits 0
        faulthandler.dump_traceback(all_threads=True)
        leave(logs=logs and bool(code))
        os._exit(code)
    t = threading.Timer(seconds, fire)
    t.daemon = True
    t.start()
    return t
watchdog = start_watchdog(DEADLINE_S, f"test_qt did not finish within {DEADLINE_S:g} s (TEST_QT_TIMEOUT)", 2)
if os.environ.get("PPG_TEST_QT_PART"):           # one binding of a two-binding run: it goes when that run goes
    def _parent_watch(parent=os.getppid()):
        while os.getppid() == parent:
            time.sleep(1)
        print("   the two-binding test_qt run that started this one has gone: stopping", flush=True)
        leave(logs=False)                        # nobody reads this output any more: the emulators and RUN go
        logs = os.environ.get("PPG_TEST_QT_LOGS", "")          # and the parent's output folder, which it cannot remove now
        if os.path.basename(logs).startswith("ppg_test_qt_bindings_"):
            shutil.rmtree(logs, ignore_errors=True)
        os._exit(3)
    threading.Thread(target=_parent_watch, daemon=True).start()

fw = w = None                                      # set as each starts: the finally below cleans up what did
completed = False                                  # set at the end of the checks: an exception leaves it False
try:
    dump = os.path.join(RUN, "qt_dump.json")
    fw = FirmwareProcess(TIMING_FW, RUN, name="timing", dump=dump)
    fw.start()                                                  # returns at 'EVT ready'; stderr kept in RUN
    app = QtWidgets.QApplication.instance() or QtWidgets.QApplication([])
    # a modal message box would wait offscreen for ever: every box is recorded instead (a question gets No).  The sections
    # that expect boxes put their own recorder in place and restore this one; any box that lands here fails at the end.
    stray_boxes = []
    def stray_box(kind, *a, **kw):
        text = a[2] if len(a) > 2 else kw.get("text", "")
        stray_boxes.append((kind, text))
        print(f"   unexpected QMessageBox.{kind} (answered {'No' if kind == 'question' else 'OK'}, fails at the end): "
              f"{' '.join(str(text).split())[:160]}", flush=True)
        return QtWidgets.QMessageBox.StandardButton.No if kind == "question" else QtWidgets.QMessageBox.StandardButton.Ok
    for _k in ("critical", "warning", "information", "question"):
        setattr(QtWidgets.QMessageBox, _k, lambda *a, _k=_k, **kw: stray_box(_k, *a, **kw))
    # any other modal dialog (a file or password dialog, an exec()'d box) would also wait for ever: after MODAL_S
    # seconds it fails at once, with the GUI thread's stack (which shows who opened it), and is closed so the run goes on
    # The dialog itself is held while it is open, not its id(): PySide6 hands out a new short-lived wrapper on each call
    # for a dialog made in C++ (QInputDialog.getText, the QFileDialog getters), so an id() could change every tick and
    # the timer would never run out.  Holding the wrapper makes PySide6 return that same object on the next tick.
    modal = {"w": None, "t": 0.0}
    def modal_guard():
        d = app.activeModalWidget()
        if d is None:
            modal["w"] = None
            return
        if d is not modal["w"]:
            modal.update(w=d, t=time.monotonic())
            return
        if time.monotonic() - modal["t"] < MODAL_S:
            return
        modal["w"] = None
        texts = " | ".join(" ".join(x.text().split()) for x in d.findChildren(QtWidgets.QLabel) if x.text())
        check(False, f"a modal {type(d).__name__} '{d.windowTitle()}' was open {MODAL_S:g} s with nothing in the test to "
                     f"answer it ({texts[:200]}); the stack below shows who opened it; closed so the run goes on")
        faulthandler.dump_traceback(all_threads=False)
        d.reject() if hasattr(d, "reject") else d.close()
    modal_timer = QtCore.QTimer()
    modal_timer.timeout.connect(modal_guard)
    modal_timer.start(200)
    cfg_path = os.path.join(RUN, "config.json")
    with open(cfg_path, "w") as f:     # an older config: its scope settings still have "trig_out" (the TRIG OUT box, gone)
        json.dump({"scope": {"settings": {"trig_out": True}}}, f)
    w = gui.MainWindow(port=fw.port, config_path=cfg_path)
    w.show()
    gui.install_excepthook(w)       # as main() does: a slot exception becomes an 'internal error' log line (PyQt6 would abort)
    # before anything saves the Scope tab (a scope Connect does), so a save of the whole config is what is checked
    old_log = w.logw.toPlainText()
    check(w.cfg.load_status == "ok" and "trig_out" not in w.scope_tab.w and "trig_out" not in w.scope_tab.settings()
          and "trig_out" not in w.cfg["scope"]["settings"] and "trig_out" not in old_log and "TRIG OUT" not in old_log,
          "an older config with the scope's 'trig_out' loads without an error or a warning, and the key is dropped")
    check(w.save_config() and "trig_out" not in core.Config(cfg_path)["scope"]["settings"],
          "a save of the config does not write the old 'trig_out' back")
    check(w.cfg.adopted_from is None and not w.cfg.adopt_error and "PPG-10" not in old_log,
          "rename: a config named on the command line is never replaced by the PPG-10 one")
    w.cfg.adopted_from = "/home/pi/.ppg10/config.json"          # what Config() reports when it copied the PPG-10 settings
    w._config_notice()
    check(f"settings copied from /home/pi/.ppg10/config.json (the PPG-10 name) to {cfg_path}" in w.logw.toPlainText(),
          "rename: the log says when the PPG-10 settings were copied to ~/.pico-ppg-software")
    w.cfg.adopted_from = None

    # Waiting: wait_for(cond, s) for anything the test then checks (it ends as soon as cond() is true, and s only bounds
    # it on a slow machine); settle() after an action whose effect is not one condition (a tab change, a resize, a new
    # view: layouts and the 250 ms edit debounce); pump(s) only where a fixed time must pass: a check that something
    # does NOT happen, or time a process outside the window needs that nothing shows (a resumed emulator's backlog).
    def pump(seconds):
        """Run the event loop for a fixed time (see above: only where the time itself matters)."""
        t_end = time.monotonic() + seconds
        while time.monotonic() < t_end:
            app.processEvents(QtCore.QEventLoop.ProcessEventsFlag.AllEvents, 50)
            time.sleep(0.02)

    def wait_for(cond, seconds):
        """Pump until cond() is true or seconds have passed; cond()'s last value.  QTest.qWaitFor is a C++ template
        that neither PySide6 nor PyQt6 wraps, so this is its Python form: the event loop runs between the calls."""
        return support.wait_until(cond, seconds, step=0.02, pump=pump)

    def drained():
        """Handle the events already posted (layout requests, singleShot(0) jobs, queued signals) and the ones they
        post in turn; True (a condition for wait_for that always holds once the queue is empty)."""
        for _ in range(3):
            app.processEvents(QtCore.QEventLoop.ProcessEventsFlag.AllEvents, 50)
        return True

    def settle(seconds=3.0):
        """Let the GUI finish what an action set going, and no longer: the posted events and, when an edit or a tab
        change started it, the debounced recompile, run at once as Run and Upload do (_flush_edits) instead of after
        its 250 ms.  Ends as soon as both are done (not while a Run holds recompiles off); True if they were."""
        return wait_for(lambda: drained() and not (w._flush_edits() or w._debounce.isActive()) and drained(), seconds)

    def io_idle(name="scope"):
        """No job of that device thread is still waiting for its result (the scope's data fetched and saved, say)."""
        wk = w._workers.get(name)
        return wk is None or not wk.busy()

    def shot(name):
        if os.environ.get("SHOTS"):
            w.resize(1440, 980)
            app.processEvents()
            w.grab().save(f"/tmp/qt_{name}.png")

    print("== Qt GUI: connection and per-tab settings")
    wait_for(lambda: w.link.connected and w.audio_pico is not None, 10)     # the startup Connect and its first STATUS?
    settle()
    check([w.nb.tabText(i) for i in range(w.nb.count())] == ["Pulse sequence", "Experiment", "Scope / Data", "Manual"]
          and w.tab() == "manual" and w.mode() == "manual", "tabs in order, Manual last but in front at startup")
    check(w.link.connected and w.link.info.get("ch") == "16", "connected to the emulated Pico (16 channels)")
    check(w.audio_pico == 0xAA, f"audio byte read from STATUS?: {w.audio_pico}")
    check(w.rxatt_pico == 0 and w.rxatt_ok is True and all(t.settings.rx_att.currentText() == gui.ATT_LABELS[0] == "0 dB (none)"
                                                            for t in (w.manual, w.seq)),
          f"receiver attenuators read from STATUS? (rxatt=00, the boot value) and 0 dB in both tabs: {w.rxatt_pico} {w.rxatt_ok}")
    lead0, pause0 = w.seq.settings.trims["att_lead"].text(), w.exp_tab.settle.text()
    check(lead0 == core.Setup().att_lead == w.get_setup().att_lead and pause0 == core.Experiment().settle == w.exp_tab.get().settle,
          f"start values are ppg_core's: Attenuator lead '{lead0}' (Setup.att_lead), pause between programs '{pause0}' "
          f"(Experiment.settle)")
    trims = dict(tx_lead="1us", tx_lag="1us", path_lead="2us", path_lag="2us")   # TX / FIX-VAR gate trims these checks were
                                                                                  # written for (Step's defaults until 2026-10-07)
    seq = core.Setup(mode="sequence", period="4 s", period_manual="3 s", scans="2", att_lead="10us", att_idle="1+2+4+5+10+20",
                     siggen={"frequency_mhz": "141.518", "level_dbm": "-20", "rf_on": False},
                     siggen_manual={"frequency_mhz": "17.13", "level_dbm": "-30", "rf_on": False},
                     audio={"i": "3k", "q": "3k", "link": True}, audio_manual={"i": "10k", "q": "30k", "link": False},
                     rx_att="10+20", rx_att_manual="1+4", att_manual="5+10", steps=[
        core.Step(label="90x", after="START", delay="30us", duration="5us", phase="0 180", on=["TRIG"], atten="1+4", **trims),
        core.Step(label="180y", after="prev", delay="95us", duration="10us", phase="90", atten="0", **trims),
        core.Step(label="acquire", after="prev", delay="20us", duration="500us", phase="-", on=["RX"], atten="", **trims),
        core.Step(label="AUX", after="3", edge="start", delay="10us", duration="1us", phase="-", on=["AUX"], atten="", **trims),
        core.Step(label="echo 180y", after="2", delay="600us", duration="10us", phase="90", loop_from="2", loop_times="3", atten="2+10",
                  **trims)])
    seq.manual[0] = core.ManualChannel(enabled=True, delay="10us", width="5us")
    seq.manual[4] = core.ManualChannel(enabled=True, delay="8us", width="9us")
    w.load_setup(seq)
    wait_for(lambda: w.comp is not None and w.comp.ok, 3)      # load_setup compiles at once
    back = w.get_setup()
    check(dataclasses.replace(back, scope={}) == seq and back.scope == w.scope_tab.settings(),
          "load_setup / get_setup round trip (periods, RF, audio and receiver attenuation per tab, steps, attenuation; the Scope "
          "tab's settings with it)")
    check(w.seq.settings.rx_att_byte() == 0x30 and w.manual.settings.rx_att_byte() == 0x05
          and w.seq.settings.rx_att.currentText() == "30 dB (10+20)" and w.manual.settings.rx_att.currentText() == "5 dB (1+4)",
          "each tab shows its own receiver attenuation (Sequence 10+20, Manual 1+4)")
    check(w.comp.ok and w.comp.scan_pulses[0]["VAR"][:1] == [(4200, 5550)] and w.comp.scan_pulses[0]["FIX"][:1] == [(19200, 21300)]
          and w.comp.scan_pulses[0]["TX"][:1] == [(4350, 5400)],
          f"compiled: VAR (2 us trims) with the 5 dB pulse, FIX with the 0 dB pulse, TX (1 us trims): {w.comp.scan_pulses[0]['VAR'][:1]} {w.comp.scan_pulses[0]['FIX'][:1]} {w.comp.scan_pulses[0]['TX'][:1]}")
    w.show_tab("manual")
    settle()                                                    # the tab change's recompile
    check(w.comp.mode == "manual" and w.comp.pass_cycles == 3 * 150_000_000, "Manual tab compiles with its own 3 s period")
    check(w.program_tab().settings.audio_byte() == core.audio_byte("10k", "30k"), "Manual tab has its own audio setting")
    texts = (gui.describe_audio(core.audio_byte("10k", "30k")), gui.describe_audio(0x2A), gui.describe_audio(0x00))
    check(texts == ("I 10 kHz, Q 30 kHz", "I 10 kHz, Q 10 kHz (EN bit 0 on Q, ignored on D4 VER 1.0)",
                    "I 1 kHz, Q 1 kHz (EN bit 0 on I and Q, ignored on D4 VER 1.0)") and not any("off" in t for t in texts),
          f"audio label: a clear EN bit is not 'off' (D4 VER 1.0 ignores it): {texts}")
    w.show_tab("sequence")
    settle()
    check(w.comp.mode == "sequence" and w.comp.pass_cycles == 2 * 4 * 150_000_000, "Sequence tab compiles with its own 4 s period")
    print("   per-tab settings round-trip; FIX/VAR follow the attenuation")

    print("== Qt GUI: run with the active tab's audio setting")
    w.btn_oe.setChecked(True)
    w.toggle_oe()
    check(wait_for(lambda: w.btn_oe.isChecked() and w.link.status()["oe"] == "1", 3), "outputs on")
    check(json.load(open(dump)).get("oe_n") == 0, "outputs on: OE_N (GP16) low in the emulator")
    check(w.run(), "run started")
    check(wait_for(lambda: w.audio_pico == core.audio_byte("3k", "3k"), 3), f"Run applied the Sequence tab's audio setting: {w.audio_pico:02x}")
    d = json.load(open(dump))
    check(w.rxatt_pico == 0x30 and d.get("rxatt") == 0x30 and d.get("audio") == core.audio_byte("3k", "3k")
          and d.get("sr16") == 0x3000 | core.audio_byte("3k", "3k"),
          f"Run applied the Sequence tab's receiver attenuation with it (16-bit chain {d.get('sr16')})")
    check(wait_for(lambda: not w.running and "finished: 2 scan(s)" in w.logw.toPlainText(), 8),
          "DONE after 2 scans (one pass of the 2-scan cycle)")
    shot("sequence")

    print("== Qt GUI: scope / data tab with a fake DSOX2002A")
    import dsox
    fake = dsox.FakeScope()
    check(w.scope_tab.connect_to("USB0::FAKE::INSTR", dev=fake), "scope connected (fake)")
    check("DSO-X 2002A" in w.scope_tab.lbl.text() and any(c.startswith(":TRIGger:EDGE:SOURce EXT") for c in fake.cmds), "IDN shown, settings applied (EXT trigger)")
    check(not any(c.upper().startswith(":CAL") for c in fake.cmds), "Connect's apply leaves TRIG OUT alone (no :CALibrate:OUTPut)")
    datadir = tempfile.mkdtemp(dir=RUN)
    w.scope_tab.dir.setText(datadir)
    w.scope_tab.auto.setChecked(True)
    w.show_tab("sequence")
    settle()
    n0 = len(fake.cmds)
    check(w.run(), "run with the scope armed")
    check(any(c in (":RUN", ":SINGle") for c in fake.cmds[n0:]) and any(c.startswith(":ACQuire:COUNt 2") for c in fake.cmds[n0:]), f"scope armed for 2 averages: {fake.cmds[n0:n0 + 4]}")
    wait_for(lambda: not w.running and io_idle("scope"), 8)      # DONE, then the data fetched and saved on the scope's thread
    files = [f for f in os.listdir(datadir) if f.endswith(".csv")]
    check(len(files) == 1 and files[0].startswith("nmr_sequence_"), f"data saved after the run: {files}")
    rows = open(os.path.join(datadir, files[0])).read().splitlines()
    check(rows[0].startswith("# program=sequence") and rows[1] == "time_s,ch1_V,ch2_V" and len(rows) == 1002, f"CSV: header, 1000 points, two channels: {rows[:2]} {len(rows)}")
    check(abs(float(rows[2].split(",")[1]) - 2.0) < 1e-6, f"volts scaled by the preamble (first point 2.000 V): {rows[2]}")
    check(bool(w.scope_tab.plot.traces), "trace shown")
    print(f"   fake scope: settings, arming on Run, CSV after DONE ({files[0]}), plot")
    shot("scope")

    print("== Qt GUI: Experiment tab")
    tmp = tempfile.mkdtemp(dir=RUN)
    fa, fb = os.path.join(tmp, "a.json"), os.path.join(tmp, "b.json")
    man = core.Setup(mode="manual", period="3 s", period_manual="3 s", scans="3", scans_manual="3", att_idle="0", att_idle_manual="0",
                     audio_manual={"i": "1k", "q": "1k", "link": True})
    man.manual[4] = core.ManualChannel(enabled=True, delay="1us", width="2us")
    open(fa, "w").write(seq.to_json())
    open(fb, "w").write(man.to_json())
    w.exp_tab.items = [core.ExperimentItem(fa, "2"), core.ExperimentItem(fb, "1")]
    w.exp_tab.settle.setText("0.2 s")
    w.exp_tab.refresh()
    check([w.exp_tab.table.item(r, gui.ExperimentTab.COL_STATUS).text() for r in range(2)] == ["ready", "ready"], "both files inspected as ready")
    w.show_tab("experiment")
    settle()
    w.exp_start()
    live = w.exp_tab.live
    check(wait_for(lambda: ".json" in live["file"].text() and "/" in live["pass"].text() and live["eta"].text() != "—", 5),
          f"live monitor shows file, pass and finish estimate: {w.exp_tab.live['file'].text()} {w.exp_tab.live['pass'].text()} {w.exp_tab.live['eta'].text()}")
    shot("experiment_live")
    wait_for(lambda: not w.exp["active"] and io_idle("scope"), 30)     # the last program's data saved too
    check(w.exp_tab.live["remaining"].text() == "done" and w.exp_tab.live_bar.value() == 100, "live monitor: done, 100 %")
    log = w.logw.toPlainText()
    check(not w.exp["active"] and "experiment finished: 3 program run(s)" in log, "experiment: file a twice, file b once")
    check([w.exp_tab.table.item(r, gui.ExperimentTab.COL_STATUS).text() for r in range(2)] == ["done", "done"], "statuses done")
    files = sorted(f for f in os.listdir(datadir) if f.endswith(".csv"))
    check(sum(1 for f in files if "_a_" in f) == 2 and sum(1 for f in files if "_b_" in f) == 1, f"one scope file per program run, named after the file: {files}")
    w.scope_tab.auto.setChecked(False)
    check(w.audio_pico == core.audio_byte("1k", "1k"), f"the last file's audio setting was applied: {w.audio_pico:02x}")
    run_log = log[log.rindex("experiment started"):]        # this experiment's lines only, not the runs before it
    check(run_log.count("finished: 2 scan(s)") == 2 and run_log.count("finished: 3 scan(s)") == 1,
          "each program ran to its own scan count (file a twice with 2 scans, file b once with 3)")
    w.show_tab("experiment")
    settle()
    shot("experiment")
    bad = core.Setup(mode="manual", scans="0", scans_manual="0")
    bad.manual[4] = core.ManualChannel(enabled=True, delay="1us", width="2us")
    fc = os.path.join(tmp, "c.json")
    open(fc, "w").write(bad.to_json())
    w.exp_tab.items.append(core.ExperimentItem(fc))
    w.exp_tab.refresh()
    check("Scans is 0" in w.exp_tab.table.item(2, gui.ExperimentTab.COL_STATUS).text(), "a file with Scans = 0 is refused")
    w.exp_start()
    check(wait_for(lambda: "cannot run" in w.logw.toPlainText(), 3) and not w.exp["active"], "experiment refuses to start with a bad file")

    print("== Qt GUI: the dark look (the Mac's Dark mode): the GUI's own colours take their dark twins, and back")
    from pico_ppg_software import QtGui
    light_pal, live, probe = app.palette(), w.exp_tab.live["file"], gui.mklabel("probe", "#888")
    paper_px = lambda: w.diagram.grab().toImage().pixelColor(w.diagram.width() - 3, 3).name()
    light_css = (live.styleSheet(), probe.styleSheet(), w.logw.styleSheet())
    check(not gui.dark_look() and light_css[0] == "color: #000; font-weight: bold" and paper_px() == "#ffffff",
          f"the light look as it always was: {light_css[0]!r} {paper_px()}")
    try:
        app.setPalette(QtGui.QPalette(QtGui.QColor("#323232"), QtGui.QColor("#1e1e1e")))   # as macOS gives Qt in Dark mode
        gui.restyle(app)
        w.log("dark look probe", "err")
        check(gui.dark_look() and live.styleSheet() == "color: #e6e6e6; font-weight: bold"
              and probe.styleSheet() == "color: #8e8e8e" and "background: #1b1c1f" in w.logw.styleSheet()
              and "#ff6b6b" in w.logw.toHtml() and paper_px() == "#1b1c1f",
              f"dark: the Live values light, grey text lighter, the log and the graph on dark paper, an error line light red: "
              f"{live.styleSheet()!r} {probe.styleSheet()!r} {paper_px()}")
    finally:
        app.setPalette(light_pal)
        gui.restyle(app)
    check((live.styleSheet(), probe.styleSheet(), w.logw.styleSheet()) == light_css and paper_px() == "#ffffff",
          "back to the light look: every style sheet as it was written")

    print("== Qt GUI: the password and the Engineer window")
    check(w.cfg.check_password("engineer", "admin") and not w.cfg.check_password("engineer", "x"), "default engineer password")
    w.cfg.set_password("engineer", "secret7")
    check(w.cfg.check_password("engineer", "secret7") and core.Config(cfg_path).check_password("engineer", "secret7"),
          "password change persists as a hash")
    check("secret7" not in open(cfg_path).read(), "password not stored in clear")
    w.cfg.set_password("engineer", "admin")
    settle()
    eng = gui.EngineerWindow(w)
    tabs = eng.findChild(QtWidgets.QTabWidget)
    check([tabs.tabText(i) for i in range(tabs.count())] == ["Password", "Link", "System"] and list(eng.pw_fields) == ["engineer"]
          and list(eng.link_widgets) == ["timing_link"],
          f"Engineer window: the password, the timing Pico's link and the system settings only: "
          f"{[tabs.tabText(i) for i in range(tabs.count())]}")
    eng.full.setChecked(False)
    eng.save_system()
    check(w.cfg["fullscreen"] is False and core.Config(cfg_path)["fullscreen"] is False, "engineer: system settings saved")
    eng.full.setChecked(True)
    eng.save_system()
    r_spi, bus, dev = eng.link_widgets["timing_link"]
    r_spi.setChecked(True)
    dev.setValue(1)
    eng.save_links()
    check(w.cfg["timing_link"]["type"] == "spi" and core.Config(cfg_path)["timing_link"]["device"] == 1,
          "engineer: timing link set to SPI and saved")
    r_usb = next(x for x in r_spi.parent().findChildren(QtWidgets.QRadioButton) if x.text() == "USB serial")
    r_usb.setChecked(True)                     # (the two are exclusive: r_spi.setChecked(False) alone would keep SPI)
    dev.setValue(0)
    eng.save_links()
    check(w.cfg["timing_link"]["type"] == "usb" and core.Config(cfg_path)["timing_link"]["type"] == "usb" and w.link.connected,
          "and back to USB (the link stays as it is)")
    eng.close()
    print("   password hashed and changeable; the Engineer window saves the system and link settings")

    print("== Qt GUI: a FAULT switches the generator's RF off; nothing is sent to the Pico and nothing is latched")
    w.show_tab("sequence")
    settle()

    class SentGen:                                   # a VISA session to the HP 8656B that records what it is sent
        def __init__(self):
            self.sent = []

        def write(self, cmd):
            self.sent.append(cmd)

        def close(self):
            pass

    sg = w.siggen
    gen0 = SentGen()
    sg.gen._inst, sg.gen.backend, sg.gen.rf_on, sg.rf_unknown = gen0, "visa", None, False
    sg._paint()
    sg.btn_rf.setChecked(True)
    sg.toggle_rf()
    w.btn_oe.setChecked(True)
    w.toggle_oe()
    check(sg.rf_on() and gen0.sent[-1:] == ["R3"] and w.link.status()["oe"] == "1", "RF on (fake HP 8656B) and outputs on")
    w._last_status = time.monotonic() + 30          # no STATUS? meanwhile: the FAULT below is the test's, not the emulator's
    wait_for(lambda: w._poll is None, 2)
    pico_cmds, real_cmd0 = [], w.link.cmd
    w.link.cmd = lambda line, timeout=2.0: (pico_cmds.append(line), real_cmd0(line, timeout))[1]
    with w.link.lock:                               # as if the Pico had sent it: the next poll (100 ms) hands it out
        w.link.events.append("FAULT firmware error RuntimeError: test (injected)")
    wait_for(lambda: not sg.rf_on() and not w.btn_oe.isChecked(), 3)
    del w.link.cmd
    log = w.logw.toPlainText()
    check(gen0.sent[-1:] == ["R2"] and not sg.rf_on() and not w.btn_oe.isChecked() and not w.running
          and "FAULT from the timing Pico: firmware error RuntimeError: test (injected)" in log
          and "HP 8656B RF off (timing Pico FAULT)" in log and not [c for c in pico_cmds if c != "STATUS?"],
          f"FAULT: logged, RF off (R2 on the generator), outputs shown off, nothing sent to the Pico: {gen0.sent[-2:]} {pico_cmds}")
    w._last_status = 0
    wait_for(lambda: w.btn_oe.isChecked(), 3)       # the next STATUS? shows the emulator's outputs as they are: still on
    w.update_buttons()
    sg.btn_rf.setChecked(True)
    sg.toggle_rf()
    check(w.btn_run.isEnabled() and w.btn_oe.isEnabled() and sg.rf_on() and gen0.sent[-1:] == ["R3"],
          "nothing is latched: Run is enabled and RF goes on again at once, with no Reset")
    shot("fault")
    sg.btn_rf.setChecked(False)
    sg.toggle_rf()
    w.btn_oe.setChecked(False)
    w.toggle_oe()

    class NoListener(Exception):                     # not an OSError, like pyvisa's VisaIOError
        error_code = -1073807265                     # VI_ERROR_NLISTENERS: the 8656B is switched off

    class DeadGpib:
        def write(self, cmd):
            raise NoListener("VI_ERROR_NLISTENERS (-1073807265): No listeners condition is detected")

        def close(self):
            pass

    sg.gen._inst, sg.gen.backend = DeadGpib(), "visa"
    sg._paint()
    try:
        check(sg.rf_off() is False and not sg.gen.connected and sg.lbl.text() == "connection lost",
              f"HP 8656B: a VISA error on RF off is caught, '{sg.lbl.text()}' shown")
    except Exception as ex:
        check(False, f"HP 8656B: a VISA error on RF off escaped rf_off(): {ex!r}")
    sg.gen._inst = DeadGpib()
    n_failed = w.logw.toPlainText().count("HP 8656B RF OFF FAILED")
    try:
        with w.link.lock:
            w.link.events.append("FAULT firmware error RuntimeError: test, with the HP 8656B failing (injected)")
        wait_for(lambda: w.logw.toPlainText().count("HP 8656B RF OFF FAILED") > n_failed, 3)
        log = w.logw.toPlainText()
        check(not sg.gen.connected and sg.rf_unknown and log.count("HP 8656B RF OFF FAILED") == n_failed + 1
              and "with the HP 8656B failing (injected)" in log and w.logw.toPlainText().count("internal error") == 0,
              "a FAULT with a VISA error on its RF off: caught, RF OFF FAILED logged, the RF state shown as unknown")
    except Exception as ex:
        check(False, f"a VISA error on RF off escaped the FAULT's handling: {ex!r}")
    print("   a FAULT: RF off on the generator, nothing sent to the Pico, nothing latched; a VISA error (not an OSError) on "
          "its RF off is caught")

    print("== Qt GUI: pulse graph beside the Manual tab's pulses")
    m, page = w.manual, w.tab_pages["manual"]
    def chips_unclipped():                       # every status chip as wide as its bold text and padding
        return all(c.width() >= c.fontMetrics().horizontalAdvance(c.text()) + 2 * gui.SP_M for c in w.chips.values())
    w.resize(1400, 860)
    w.set_view("controls")
    w.show_tab("manual")
    settle()
    check(w.dia_panel.parent() is m.graph_box and w.split.count() == 2 and not m.graph_box.isHidden() and w.spin.isHidden(),
          f"Manual tab: diagram beside the pulses, no diagram pane below the tabs ({w.split.count()} panes)")
    check(page.verticalScrollBar().maximum() == 0, f"Controls shows the whole Manual page (scrolls {page.verticalScrollBar().maximum()} px)")
    m.rows[0][0].setChecked(True)
    for k, t in zip(m.FIELDS, ("10us", "5us", "1", "10us")):
        m.rows[0][1][k].setText(t)
    wait_for(lambda: not w._debounce.isActive() and w.diagram.comp is w.comp and w.comp.mode == "manual"
             and w.comp.scan_pulses[0].get(gui.POUT[0].key), 3)              # the edits' debounced recompile has run
    check(w.diagram.comp is w.comp and w.comp.mode == "manual" and w.comp.scan_pulses[0].get(gui.POUT[0].key),
          "the Manual tab's graph redraws on an edit")
    tall = {}
    for v in ("controls", "balanced", "graph"):
        w.set_view(v)
        settle()
        tall[v] = m.graph_box.height()
    check(tall["controls"] < tall["balanced"] < tall["graph"], f"Manual tab: View makes its graph taller: {tall}")
    w.set_view("controls")
    w.resize(w.minimumSizeHint().width(), 860)
    settle()
    narrow, g_narrow, chips_fit = w.width(), m.graph_box.width(), chips_unclipped()
    w.resize(narrow + page.horizontalScrollBar().maximum(), 860)     # as wide as the page needs, if the narrowest is not
    settle()
    check(chips_fit and g_narrow >= 240 and page.horizontalScrollBar().maximum() == 0 and m.graph_box.width() >= 240,
          f"at the narrowest window ({narrow} px) the status chips fit and the graph keeps {g_narrow} px (the page scrolls "
          f"sideways); from {w.width()} px the Manual page fits beside its {m.graph_box.width()} px graph")
    w.resize(1400, 860)
    w.show_tab("scope")
    settle()
    pl = w.scope_tab.plot
    seen_h = pl.visibleRegion().boundingRect().height()
    check(seen_h >= 200 and pl.width() >= 400,
          f"Scope / Data tab at 1400 x 860: the last traces beside the settings, {pl.width()} x {seen_h} px in sight")
    w.show_tab("experiment")
    settle()
    check(w.split.indexOf(w.dia_panel) == 1 and w.split.count() == 3 and m.graph_box.isHidden() and w.seq.graph_box.isHidden()
          and not w.spin.isHidden(), "Experiment tab: the diagram is back in its pane below the tabs")
    s = w.split.sizes()
    w.split.setSizes([s[0] + 40, s[1] - 40, s[2]])       # the user drags a grip
    w._split_dragged()
    mine = w.split.sizes()
    w.show_tab("manual")
    settle()
    w.show_tab("experiment")
    settle()
    check(w._view is None and all(abs(a - b) <= 2 for a, b in zip(w.split.sizes(), mine)),
          f"a dragged split comes back after a visit to the Manual tab: {mine} -> {w.split.sizes()}")
    w.show_tab("manual")
    settle()
    w.btn_graph.setChecked(True)
    settle()
    check(w.graph_win is not None and w.dia_panel.window() is w.graph_win and m.graph_box.isHidden() and w.split.count() == 2,
          "Graph window takes the diagram from the Manual tab")
    w.show_tab("experiment")
    settle()
    w.show_tab("manual")
    settle()
    check(w.dia_panel.window() is w.graph_win and w.split.count() == 2, "switching tabs leaves the diagram in the Graph window")
    w.btn_graph.setChecked(False)
    settle()
    check(w.graph_win is None and w.dia_panel.parent() is m.graph_box and w.split.count() == 2,
          "closing the Graph window puts the diagram back beside the Manual tab's pulses")
    w.set_view("controls")
    print("   Manual tab: graph beside the pulses, View sizes it, chips fit the narrowest window; Experiment: below; Graph window keeps it")

    print("== Qt GUI: Pulse sequence tab: settings | pulses over the graph; the log on the Manual tab only")
    sq, page = w.seq, w.tab_pages["sequence"]
    w.show_tab("sequence")
    settle()
    check(w.dia_panel.parent() is sq.graph_box and w.split.count() == 2 and not sq.graph_box.isHidden() and m.graph_box.isHidden()
          and not w.spin.isHidden(), f"Pulse sequence tab: diagram beside its run settings, no diagram pane below the tabs ({w.split.count()} panes)")
    at = {k: x.mapTo(sq, QtCore.QPoint(0, 0)) for k, x in (("settings", sq.settings), ("pulses", sq.pulses), ("graph", sq.graph_box))}
    check(at["settings"].x() + sq.settings.width() <= at["pulses"].x() and abs(at["pulses"].y() - at["settings"].y()) <= 2
          and at["graph"].y() >= max(at["settings"].y() + sq.settings.height(), at["pulses"].y() + sq.pulses.height())
          and sq.split.indexOf(sq.graph_box) == 1 and sq.graph_box.width() == sq.split.width(),
          f"Pulse sequence tab: run settings on the left, the pulses right of them, the graph below at full width: "
          f"{[(k, p.x(), p.y()) for k, p in at.items()]}, graph {sq.graph_box.width()} of {sq.split.width()} px")
    check(sq.settings.width() == m.settings.width() and sq.settings.trims["att_lead"].isVisibleTo(sq),
          "Pulse sequence run settings: the Manual column's width, with the attenuator lead")
    shown = {}
    for t in ("experiment", "scope", "sequence", "manual"):
        w.show_tab(t)
        settle()
        shown[t] = not w.log_pane.isHidden() and w.log_pane.height() > 0
    check(shown == {"experiment": False, "scope": False, "sequence": False, "manual": True}, f"the log shows on the Manual tab only: {shown}")
    w.show_tab("sequence")
    settle()
    check(page.verticalScrollBar().maximum() == 0 and w.split.sizes()[0] == sum(w.split.sizes()),
          f"Pulse sequence tab: the page takes all the height below the run bar (scrolls {page.verticalScrollBar().maximum()} px)")
    tall = {}
    for v in ("controls", "balanced", "graph"):
        w.set_view(v)
        settle()
        tall[v] = sq.graph_box.height()
    check(tall["controls"] < tall["balanced"] < tall["graph"], f"Pulse sequence tab: View makes its graph taller: {tall}")
    w.set_view("controls")
    settle()
    check(sq.top.height() >= sq.settings.sizeHint().height() and sq.scroll.height() > 100,
          f"Controls: the whole run settings column shows, the pulses get the rest ({sq.top.height()} / {sq.scroll.height()} px)")
    s = sq.split.sizes()
    sq.split.setSizes([s[0] + 40, s[1] - 40])            # the user drags the Pulse sequence grip
    w._split_dragged()
    mine = sq.split.sizes()
    w.show_tab("manual")
    settle()
    w.show_tab("sequence")
    settle()
    check(w._view is None and all(abs(a - b) <= 2 for a, b in zip(sq.split.sizes(), mine)),
          f"a dragged Pulse sequence grip stays after a visit to the Manual tab: {mine} -> {sq.split.sizes()}")
    w.show_tab("manual")
    settle()
    check(not w.log_pane.isHidden() and w.log_pane.height() > 0, f"back on Manual the log has room again ({w.log_pane.height()} px)")
    w.set_view("controls")
    for t in ("sequence", "manual"):
        w.show_tab(t)
        settle()
    mp = w.tab_pages["manual"]
    check(mp.verticalScrollBar().maximum() == 0,
          f"Controls: the whole Manual page shows again after the Pulse sequence tab (scrolls {mp.verticalScrollBar().maximum()} px)")
    w.resize(w.minimumSizeHint().width(), 860)
    w.show_tab("sequence")
    settle()
    narrow, p_narrow, p_min = w.width(), sq.pulses.width(), sq.pulses.minimumSizeHint().width()
    w.resize(narrow + page.horizontalScrollBar().maximum(), 860)     # as wide as the page needs, if the narrowest is not
    settle()
    check(p_narrow >= p_min and page.horizontalScrollBar().maximum() == 0 and sq.pulses.width() >= p_min
          and sq.graph_box.width() == sq.split.width(),
          f"at the narrowest window ({narrow} px) the pulses keep {p_narrow} px (the page scrolls sideways); from {w.width()} px "
          f"the Pulse sequence page fits: pulses {sq.pulses.width()} px beside the settings, graph {sq.graph_box.width()} px wide")
    w.resize(1400, 860)
    settle()
    w.btn_graph.setChecked(True)
    settle()
    check(w.graph_win is not None and w.dia_panel.window() is w.graph_win and sq.graph_box.isHidden() and w.log_pane.isHidden(),
          "Graph window takes the diagram from the Pulse sequence tab")
    check(sq.top.height() == sq.split.height() and sq.split.sizes()[1] == 0,
          f"no graph on the Pulse sequence tab: settings and pulses take the whole height, no gap or grip ({sq.top.height()} of {sq.split.height()} px)")
    w.show_tab("manual")
    settle()
    check(not w.log_pane.isHidden() and w.log_pane.height() > 0, "with the Graph window open, the log still comes back on Manual")
    w.show_tab("sequence")
    settle()
    w.btn_graph.setChecked(False)
    settle()
    check(w.graph_win is None and w.dia_panel.parent() is sq.graph_box and not sq.graph_box.isHidden() and w.log_pane.isHidden(),
          "closing the Graph window puts the diagram back beside the Pulse sequence run settings")
    w.set_view("controls")
    print("   Pulse sequence: settings left, pulses right, graph below at full width, View moves its grip, no gap without the graph; log on Manual only")
    shot("sequence")
    w.show_tab("manual")
    settle()
    shot("manual")

    print("== Qt GUI: review fixes (errors, saving, experiment runner, sequence references, scope, HP 8656B, Pico link)")
    import contextlib, io, re, transport
    from pico_ppg_software import QtGui
    Qt = QtCore.Qt
    logged = []                                    # (text, tag) of every log line from here on
    def rec_log(msg, tag=None, _real=w.log):
        logged.append((msg, tag))
        _real(msg, tag)
    w.log = rec_log
    def said(pred):
        return any(pred(m, t) for m, t in logged)
    mb, fd = QtWidgets.QMessageBox, QtWidgets.QFileDialog
    boxes, real = [], {k: getattr(mb, k) for k in ("critical", "warning", "information", "question")}
    for k in real:                                 # modal boxes would block the test: record them (a question gets No)
        setattr(mb, k, lambda *a, _k=k, **kw: boxes.append((_k, a[1] if len(a) > 1 else "", a[2] if len(a) > 2 else ""))
                or (mb.StandardButton.No if _k == "question" else mb.StandardButton.Ok))
    real_save_dlg, real_open_dlg = fd.getSaveFileName, fd.getOpenFileName
    def n_internal():
        return w.logw.toPlainText().count("internal error")
    n_int0, deliberate = n_internal(), 0
    try:
        # --- errors: a logging excepthook, recompile() never raises, a capped log
        def boom():
            raise RuntimeError("deliberate slot failure")
        with contextlib.redirect_stderr(io.StringIO()):
            QtCore.QTimer.singleShot(0, boom)
            wait_for(lambda: n_internal() == n_int0 + 1, 3)
        deliberate += 1
        errlog = os.path.join(RUN, "errors.log")
        check(n_internal() == n_int0 + 1 and os.path.exists(errlog) and "deliberate slot failure" in open(errlog).read(),
              "an exception in a slot is logged (log panel and errors.log) and the GUI carries on")
        w.show_tab("sequence")
        w.load_setup(seq)
        settle()
        def bad_setup():
            raise RuntimeError("deliberate compile failure")
        w.get_setup = bad_setup
        with contextlib.redirect_stderr(io.StringIO()):
            w.recompile()
        deliberate += 1
        del w.get_setup
        check(w.comp is None and w.lbl_issue.text().startswith("✖ internal error") and not w.btn_run.isEnabled(),
              f"recompile(): an error is shown in place of the result, no program left to run: {w.lbl_issue.text()[:60]}")
        w.recompile()
        check(w.comp is not None and w.comp.ok and w.btn_run.isEnabled(), "and compiles again once the cause is gone")
        check(w.logw.document().maximumBlockCount() == gui.LOG_LINES, f"the log panel keeps the last {gui.LOG_LINES} lines")

        # --- saving: failures shown, not raised; Save… on Experiment / Scope keeps the program's mode
        bad_path = os.path.join(RUN, "no_such_folder", "x.json")
        fd.getSaveFileName = lambda *a, **k: (bad_path, "")
        boxes.clear()
        w.save()
        w.exp_tab.save_list()
        check([b[0] for b in boxes] == ["critical", "critical"] and not os.path.exists(bad_path)
              and said(lambda m, t: t == "err" and m.startswith("cannot save")), f"Save… / Save list… to a bad place: message, no crash {boxes}")
        good = os.path.join(RUN, "saved.pico-ppg.json")
        fd.getSaveFileName = lambda *a, **k: (good, "")
        w.save()
        check(open(good).read() == w.get_setup().to_json() and not os.path.exists(good + ".tmp"), "Save… writes the whole file")
        w.load_setup(man)
        settle()
        w.show_tab("experiment")
        settle()
        check(w.get_setup().mode == "manual", "Save… on the Experiment tab keeps the Manual program's mode")
        w.show_tab("sequence")
        settle()
        w.show_tab("scope")
        settle()
        check(w.get_setup().mode == "sequence", "Save… on the Scope tab keeps the Pulse sequence program's mode")

        # --- load_setup: a bad value half-way leaves editing working
        broken = core.Setup(mode="sequence")
        broken.steps = [None]
        try:
            w.load_setup(broken)
            raised = False
        except Exception:
            raised = True
        w.on_edit()
        check(raised and not w._loading and w._debounce.isActive(), "load_setup: an error half-way leaves _loading off (edits recompile)")
        w.load_setup(seq)
        settle()

        # --- the diagram: no data for an oversized failed program, wheel zoom only on a vertical turn
        big = core.Setup(mode="manual")
        for i in range(4):
            big.manual[i] = core.ManualChannel(enabled=True, delay=f"{i + 1}us", width="1us", count="5000", interval="10us")
        w.load_setup(big)
        settle()
        check(not w.comp.ok and w.diagram.comp is None and "too many states" in w.diagram.note,
              f"an oversized failed program is not drawn: {w.comp.errors[:1]}")
        w.load_setup(seq)
        settle()
        d = w.diagram
        w.fit()
        v0 = d.view
        def wheel(dx, dy):
            pos = QtCore.QPointF(d.width() / 2, d.height() / 2)
            return QtGui.QWheelEvent(pos, d.mapToGlobal(pos), QtCore.QPoint(0, 0), QtCore.QPoint(dx, dy), Qt.MouseButton.NoButton,
                                     Qt.KeyboardModifier.NoModifier, Qt.ScrollPhase.NoScrollPhase, False)
        d.wheelEvent(wheel(0, 0))
        d.wheelEvent(wheel(120, 0))
        check(d.view == v0, "diagram: a zero or sideways wheel event does not zoom")
        d.wheelEvent(wheel(0, 120))
        check(d.view[1] - d.view[0] < 0.9 * (v0[1] - v0[0]), "diagram: a wheel notch up zooms in")
        w.fit()

        # --- sequence references: an invalid 'After' stays visible; Delete re-points; attenuator clash marked
        s2 = core.Setup(mode="sequence", steps=[
            core.Step(label="a", after="START", delay="10us", duration="5us", phase="0"),
            core.Step(label="b", after="prev", delay="20us", duration="5us", phase="0"),
            core.Step(label="c", after="2", delay="30us", duration="5us", on=["RX"], atten=""),
            core.Step(label="d", after="7", delay="1us", duration="1us", on=["AUX"], atten="")])
        w.load_setup(s2)
        settle()
        check(w.seq.rows[3]["v"]["after"].currentText() == "7" and not w.comp.ok and any("earlier step" in e for e in w.comp.errors),
              f"an invalid 'After' is kept (not rewritten to START) and flagged: {w.comp.errors[:1]}")
        w.seq.rows[3]["v"]["after"].setCurrentText("prev")
        w.recompile()
        check(w.comp.ok, "fixed by choosing prev")
        w.seq.select(1)
        w.seq.delete()
        w.recompile()
        st = w.seq.get()
        check(len(st) == 3 and st[1].label == "c" and st[1].after == "prev" and w.comp.ok
              and said(lambda m, t: t == "warn" and "deleted step 2" in m), f"Delete: a step timed from the deleted one follows the step above: {[x.after for x in st]}")
        s3 = core.Setup(mode="sequence", att_lead="10us", steps=[
            core.Step(label="90", after="START", delay="20us", duration="5us", phase="0", atten="1+4", **trims),
            core.Step(label="tau", after="prev", delay="1us", duration="5us", phase="-", on=["AUX"], atten="0", **trims)])
        w.load_setup(s3)
        settle()
        check(w.comp.ok and w.seq._att_marked == set() and w.comp.att_changes == [(round(10e-6 * core.FSYS_DEFAULT), core.parse_atten("1+4"))],
              f"a step without RF at 0 dB right after a 5 dB pulse keeps the level, nothing outlined: {w.comp.errors[:1]}")
        s3.steps[1].phase = "90"                   # now an RF pulse at 0 dB, 1 us after the 5 dB one: inside its 2 us gate lag
        w.load_setup(s3)
        settle()
        check(w.seq._att_marked == {1, 2} and "Atten = keep" in w.lbl_issue.text() and "border" in w.seq.rows[1]["v"]["atten"].styleSheet(),
              f"RF pulses with different attenuation too close: both steps' Atten outlined, hint shown ({w.seq._att_marked})")
        w.seq.rows[1]["v"]["atten"].setCurrentText("keep")
        w.recompile()
        check(w.comp.ok and w.seq._att_marked == set(), "Atten = keep clears it")

        # --- step table edits keep each step's place and its After / Loop to # references
        sq = w.seq
        w.load_setup(core.Setup(mode="sequence", steps=[
            core.Step(label="a", after="START", delay="10us", duration="5us", phase="0"),
            core.Step(label="b", after="prev", delay="10us", duration="5us", phase="0"),
            core.Step(label="c", after="1", delay="30us", duration="5us", on=["RX"], atten=""),
            core.Step(label="d", after="3", delay="1us", duration="1us", on=["AUX"], atten="", loop_from="2", loop_times="2")]))
        settle()
        placed = lambda: [(x.label, x.after, x.loop_from) for x in sq.get()]
        sq.add()
        check(placed() == [("a", "START", ""), ("b", "prev", ""), ("c", "1", ""), ("d", "3", "2"), ("step 5", "prev", "")]
              and sq.sel == 4, f"Add: a new last step after the others: {placed()}")
        sq.select(1)
        sq.insert()
        check(placed() == [("a", "START", ""), ("new step", "prev", ""), ("b", "prev", ""), ("c", "1", ""), ("d", "4", "3"),
                           ("step 5", "prev", "")] and sq.sel == 1, f"Insert: the steps below move down, references follow them: {placed()}")
        sq.select(3)
        sq.duplicate()
        check(placed() == [("a", "START", ""), ("new step", "prev", ""), ("b", "prev", ""), ("c", "1", ""), ("c", "prev", ""),
                           ("d", "4", "3"), ("step 5", "prev", "")] and sq.sel == 4, f"Duplicate: a copy after the step (After = prev, no loop): {placed()}")
        sq.select(5)
        sq.up()
        after_up = placed()
        check(after_up == [("a", "START", ""), ("new step", "prev", ""), ("b", "prev", ""), ("c", "1", ""), ("d", "4", "3"),
                           ("c", "prev", ""), ("step 5", "prev", "")] and sq.sel == 4, f"Up: the step moves one place, its references stay: {after_up}")
        logged.clear()
        sq.select(3)
        sq.down()
        check(placed()[3:5] == [("d", "5", "3"), ("c", "1", "")] and sq.sel == 4 and sq.rows[3]["v"]["after"].currentText() == "5"
              and said(lambda m, t: t == "warn" and m.startswith("Step 4 is now timed from step 5")),
              f"Down: a step now timed from a later one is kept and a warning logged: {placed()[3:5]}")
        sq.up()
        check(placed() == after_up and not said(lambda m, t: "Step 5 is now timed" in m), "Up again puts it back")
        try:
            w.load_setup(core.Setup(mode="sequence", steps=[
                core.Step(label="a", after="START", delay="10us", duration="5us", phase="0"),
                core.Step(label="b", after="²", delay="10us", duration="5us", phase="0")]))
            sq.select(0)
            sq.insert()
            sq.select(2)
            sq.up()
            odd = None
        except Exception as ex:                     # ValueError from int('²') before the fix
            odd = ex
        w.recompile()
        check(odd is None and sq.get()[1].after == "²" and "c00000" in sq.rows[1]["v"]["after"].styleSheet() and not w.comp.ok,
              f"an After such as '²' stays as text in red, and Insert / Up still work: {odd!r}")

        # --- no software minimum period any more: a Manual program with a 1 ms period compiles
        short = core.Setup(mode="manual", period_manual="1 ms", scans_manual="3")
        short.manual[0] = core.ManualChannel(enabled=True, delay="10us", width="5us")
        w.load_setup(short)
        settle()
        check(w.comp.ok and w.comp.mode == "manual" and w.comp.pass_cycles == round(1e-3 * w.link.fsys)
              and any(l.text() == "Period" for l in w.manual.settings.findChildren(QtWidgets.QLabel)),
              f"a 1 ms period compiles (no software minimum; the row reads 'Period'): {w.comp.errors[:1]}")
        w.load_setup(seq)
        settle()

        # --- config damaged / restored at start
        w.cfg.load_status, w.cfg.load_error = "damaged", "config.json could not be read (test)"
        boxes.clear()
        w._config_notice()                         # its box comes from a single-shot timer
        wait_for(lambda: len(boxes) >= 1, 3)
        w.cfg.load_status = "restored"
        w._config_notice()
        wait_for(lambda: len(boxes) >= 2, 3)
        w.cfg.load_status, w.cfg.load_error = "ok", ""
        check([b[0] for b in boxes] == ["critical", "warning"] and "default password" in boxes[0][2] and ".bak" in boxes[1][2]
              and said(lambda m, t: t == "err" and "default password" in m), "a damaged or restored config file is reported")

        # --- the Engineer window is deleted when closed
        seen, real_ask, real_exec = [], gui.ask_password, gui.EngineerWindow.exec
        def fake_exec(self):
            seen.append(self.testAttribute(Qt.WidgetAttribute.WA_DeleteOnClose))
            self.close()
            return 0
        gui.ask_password, gui.EngineerWindow.exec = (lambda *a: True), fake_exec
        try:
            w.open_engineer()
        finally:
            gui.ask_password, gui.EngineerWindow.exec = real_ask, real_exec
        check(seen == [True], "Engineer window: deleted on close")

        # --- Engineer settings that cannot be written: said so, and the password stays the one on disk
        def ro_save():
            raise OSError(30, "Read-only file system")
        eng = gui.EngineerWindow(w)
        w.cfg.save = ro_save
        try:
            logged.clear()
            boxes.clear()
            eng.save_links()
            check(boxes[-1:] and boxes[-1][0] == "warning" and said(lambda m, t: t == "warn" and "not saved" in m)
                  and not said(lambda m, t: m.startswith("link settings saved")), "Engineer > Links: a failed save is not reported as saved")
            pw_old = w.cfg.data["engineer_pw"]
            e1, e2 = eng.pw_fields["engineer"]
            e1.setText("new-pw-5678")
            e2.setText("new-pw-5678")
            boxes.clear()
            eng.change_pw("engineer")
            check(w.cfg.data["engineer_pw"] == pw_old and not w.cfg.check_password("engineer", "new-pw-5678")
                  and boxes[-1:] and "not changed" in boxes[-1][2], "a password change that cannot be saved leaves the old password in force")
            boxes.clear()
            logged.clear()
            eng.save_system()
            check(boxes[-1:] and boxes[-1][0] == "warning" and said(lambda m, t: t == "err" and m.startswith("cannot save the settings"))
                  and not said(lambda m, t: m.startswith("system settings saved")), "Engineer > System: a failed save is not reported as saved")
        finally:
            del w.cfg.save
            eng.close()
            eng.deleteLater()
        cfg_path_real = w.cfg.path
        w.cfg.path = os.path.join(RUN, "fresh_install", "config.json")      # a config folder nothing has created yet
        try:
            with contextlib.redirect_stderr(io.StringIO()):
                try:
                    raise RuntimeError("deliberate error on a fresh install")
                except RuntimeError as ex:
                    w.report_error("test", type(ex), ex, ex.__traceback__)
            deliberate += 1
        finally:
            w.cfg.path = cfg_path_real
        errlog2 = os.path.join(RUN, "fresh_install", "errors.log")
        check(os.path.exists(errlog2) and "deliberate error on a fresh install" in open(errlog2).read(),
              "errors.log is written even before the config folder exists")

        # --- small helpers and constants
        check(gui.hms(26 * 3600 + 61) == "26:01:01" and gui.hms(-5) == "00:00:00", "experiment times go past 24 h")
        check(gui.clock_at(time.time()).count(":") == 2 and len(gui.clock_at(time.time() + 3 * 86400)) > 8, "finish time gets its date when not today")
        check(gui.ExperimentTab.COL_REPEAT == 5 and gui.ExperimentTab.COL_T == 6 and gui.ExperimentTab.COL_TOL == 7
              and gui.ExperimentTab.COL_EQ == 8 and gui.ExperimentTab.COL_STATUS == 9 and gui.SequenceTab.NL == 12,
              "column constants")

        # --- the experiment runner: snapshot, locked list, Repeat checked, disabled rows, F5 refused in the pause
        et, CR, CS = w.exp_tab, gui.ExperimentTab.COL_REPEAT, gui.ExperimentTab.COL_STATUS
        et.items = [core.ExperimentItem(fb, "1", enabled=False), core.ExperimentItem(fa, "2")]
        et.settle.setText("1 s")
        et.refresh()
        check(et.table.item(0, CS).text().startswith("skipped"), "a disabled file is shown as skipped")
        for bad in ("2x", "2.5", "inf", "0"):
            et.table.item(1, CR).setText(bad)
        check(et.items[1].repeat == "2" and et.table.item(1, CR).text() == "2", "Repeat refuses 2x, 2.5, inf and 0 (the old value comes back)")
        et.table.item(1, CR).setText("")
        ok_empty = et.items[1].repeat == "1" and et.table.item(1, CR).text() == "1"
        et.table.item(1, CR).setText(" 2 ")
        check(ok_empty and et.items[1].repeat == "2" and et.table.item(1, CR).text() == "2", "an empty Repeat cell shows the 1 it means")
        w.btn_oe.setChecked(True)
        w.toggle_oe()
        w.show_tab("experiment")
        settle()
        w.exp_start()
        check(wait_for(lambda: w.exp["phase"] == "settle" and w.exp["done"] == 1, 5), "experiment: first pass done, pausing")
        check(et.table.item(1, CS).text().startswith("running") and et.table.item(0, CS).text().startswith("skipped")
              and et.live["file"].text().startswith("1/1"), "the status goes to the file's own row, not the disabled one")
        check(not any(b.isEnabled() for b in et.list_btns) and et.table.editTriggers() == QtWidgets.QAbstractItemView.EditTrigger.NoEditTriggers,
              "the list cannot be edited while the experiment runs")
        w.show_tab("manual")
        settle()
        check(not w.run() and said(lambda m, t: "an experiment is running" in m), "F5 during the experiment's pause is refused")
        w.show_tab("experiment")
        et.items.append(core.ExperimentItem(fb, "1"))           # changed behind the lock's back: the run keeps its snapshot
        check(wait_for(lambda: not w.exp["active"], 10) and said(lambda m, t: "experiment finished: 2 program run(s)" in m)
              and et.table.item(1, CS).text() == "done", "the experiment ran its snapshot (file 2 twice) and finished")
        check(all(b.isEnabled() for b in et.list_btns), "the list can be edited again")

        # --- Disconnect during an experiment, a busy port, a Pico that stops answering
        et.items = [core.ExperimentItem(fa, "3")]
        et.settle.setText("5 s")
        et.refresh()
        w.exp_start()
        check(wait_for(lambda: w.exp["phase"] == "settle", 5), "experiment pausing between passes")
        w.toggle_connect()
        check(not w.exp["active"] and not w.link.connected and "disconnected" in et.table.item(0, CS).text(),
              f"Disconnect stops the experiment: {et.table.item(0, CS).text()}")
        def busy(dev):
            raise transport.PortBusyError(f"{dev} is busy: another program has it open (test)")
        w.link.open = busy
        boxes.clear()
        w.toggle_connect()
        del w.link.open
        check(boxes[-1:] and boxes[-1][:2] == ("warning", "Port busy") and not w.link.connected, "a busy port gets its own message")
        w.toggle_connect()
        wait_for(lambda: w.link.connected, 5)            # _connect is synchronous: open, STATUS?, recompile
        check(w.link.connected, "reconnected")
        w.link.events.append("DONE 4")                  # queued just before the link goes: stale after a reconnect
        n_fin = w.logw.toPlainText().count("finished:")
        w.toggle_connect()
        w.toggle_connect()
        wait_for(lambda: w.link.connected and said(lambda m, t: t == "warn" and "stale event" in m and "DONE 4" in m), 3)
        pump(0.3)                                  # a few 100 ms ticks: the stale DONE must not be acted on (a check that nothing happens)
        check(w.link.connected and w.logw.toPlainText().count("finished:") == n_fin
              and said(lambda m, t: t == "warn" and "stale event" in m and "DONE 4" in m), "a DONE left from before a reconnect is logged, not acted on")
        w._lost(core.LinkLost("no reply to 'STATUS?' (3 commands in a row): the timing Pico is not answering"))
        check(not w.link.connected and "REPL?" in w.lbl_conn.text(), f"a Pico that stops answering: {w.lbl_conn.text()}")
        w.toggle_connect()
        wait_for(lambda: w.link.connected, 5)
        w.update_buttons()
        check(w.link.connected and w.btn_oe.isEnabled(), "reconnected again: nothing latched, the Outputs button works at once")

        # --- Pico console and link lines: ERR shown, STOP counts scans, stale FAULT in red, EVT link overflow as a warning
        w.cmd.setText("STATUS? " + "x" * 1100)
        w.send_command()
        check(said(lambda m, t: t == "err" and m.startswith("<< ERR") and "longer than 1024" in m), "an over-long console line: its ERR is shown")
        w.link.log("stale event from the previous connection (not acted on): FAULT underrun after 1 of 2 passes - outputs disabled")
        w.link.events.append("EVT link overflow")
        wait_for(lambda: said(lambda m, t: t == "err" and "stale event" in m and "FAULT" in m)
                 and said(lambda m, t: t == "warn" and m == "pico: EVT link overflow"), 3)
        check(said(lambda m, t: t == "err" and "stale event" in m and "FAULT" in m), "a stale FAULT from before a reconnect is logged in red")
        check(said(lambda m, t: t == "warn" and m == "pico: EVT link overflow"), "EVT link overflow is logged as a warning")
        w.show_tab("sequence")
        w.load_setup(seq)
        w.seq.settings.scans.setText("0")
        wait_for(lambda: not w._debounce.isActive(), 2)     # the edit's recompile (250 ms debounce) has run
        w.btn_oe.setChecked(True)
        w.toggle_oe()
        check(w.run(), "continuous run")
        settle()
        w.stop()
        check(said(lambda m, t: re.fullmatch(r"stopped after \d+ scan\(s\)", m) is not None) and not w.running, "Stop reports the scans played")
        w.seq.settings.scans.setText(seq.scans)
        wait_for(lambda: not w._debounce.isActive(), 2)     # the edit's recompile (250 ms debounce) has run

        # --- Open…: notes about step outputs this version ignores
        old = json.loads(seq.to_json())
        old["steps"][0]["on"] = ["TX", "TRIG"]
        fn_old = os.path.join(RUN, "old_steps.json")
        open(fn_old, "w").write(json.dumps(old))
        fd.getOpenFileName = lambda *a, **k: (fn_old, "")
        w.open()
        check(said(lambda m, t: t == "warn" and "Step 1" in m and "ignored" in m), "Open… logs the step outputs it ignores")
        w.load_setup(seq)
        settle()

        # --- scope: set up and armed before the Pico's RUN, data only when it triggered, a lost link repainted
        sc = w.scope_tab
        fake = dsox.FakeScope()
        check(sc.connect_to("USB0::FAKE::INSTR", dev=fake), "scope connected again (fake)")
        sc.auto.setChecked(True)
        at_run, real_run = [], w.link.run
        def counting_run(passes):
            at_run.append(len(fake.cmds))
            return real_run(passes)
        w.link.run = counting_run
        n0 = len(fake.cmds)
        check(w.run(), "run with the scope")
        wait_for(lambda: not w.running and io_idle("scope"), 8)       # DONE, then its data saved on the scope's thread
        k = at_run[0]
        armed = [i for i, c in enumerate(fake.cmds) if i >= n0 and c in (":SINGle", ":RUN")]
        check(armed and armed[0] < k and ":AER?" in fake.cmds[armed[0]:k] and any(c.startswith(":TIMebase:SCALe") for c in fake.cmds[n0:k]),
              f"scope set up, armed and :AER? polled before the Pico's RUN: {fake.cmds[n0:k][-4:]}")
        newest = lambda: max((os.path.join(datadir, f) for f in os.listdir(datadir) if f.endswith(".csv")), key=os.path.getmtime)
        head = open(newest()).readline()
        check("mode=sequence" in head and "period_s=4.0" in head and "acq_type=AVER" in head, f"data header records the program that ran: {head.strip()[:120]}")
        fake.fail = "notrig"
        files0 = set(os.listdir(datadir))
        check(w.run(), "run: the scope does not trigger")
        wait_for(lambda: not w.running and io_idle("scope"), 8)
        check(set(os.listdir(datadir)) == files0 and said(lambda m, t: t == "err" and "did not trigger" in m), "no trigger: nothing saved, an error logged")
        fake.fail = "lost_ch2"
        check(w.run(), "run: the scope link drops after channel 1")
        wait_for(lambda: not w.running and io_idle("scope"), 8)
        new = sorted(set(os.listdir(datadir)) - files0)   # this run's file (two runs within a second are numbered, _1)
        head = open(os.path.join(datadir, new[0])).readline() if len(new) == 1 else f"new files: {new}"
        check("failed=ch2" in head and not sc.scope.connected and sc.lbl.text() == "connection lost" and sc.btn_conn.text() == "Connect",
              f"channel 1 saved (failed=ch2), then shown as disconnected: '{sc.lbl.text()}'")
        logged.clear()
        check(w.run(), "run with auto-save on and the scope gone")
        wait_for(lambda: not w.running and io_idle("scope"), 8)
        check(said(lambda m, t: t == "warn" and "this run's data is not saved" in m), "a run while the scope is gone says its data is not saved")
        del w.link.run
        sc.auto.setChecked(False)
        sc.w["acq_type"].setCurrentText("AVER")
        pts = lambda: [sc.w["points"].itemText(i) for i in range(sc.w["points"].count())]
        ok_aver = pts() == [str(p) for p in dsox.POINTS_NORMAL]
        sc.w["acq_type"].setCurrentText("NORM")
        sc.w["points"].setCurrentText("100000")
        ok_norm = pts() == [str(p) for p in dsox.POINTS_RAW] and sc.settings()["points"] == 100000
        sc.w["acq_type"].setCurrentText("AVER")
        check(ok_aver and ok_norm and sc.w["points"].currentText() == "1000" and sc.settings()["points"] == 1000,
              "points: only what the scope delivers (AVER <= 1000, NORM up to 100000)")
        for key, text in (("timebase", "inf"), ("acq_count", "1e400"), ("ch1_scale", "nan")):
            sc.w[key].setText(text)
        s_ = sc.settings()
        check(s_["timebase"] == dsox.DEFAULT_SETTINGS["timebase"] and s_["acq_count"] == dsox.DEFAULT_SETTINGS["acq_count"]
              and s_["ch1_scale"] == dsox.DEFAULT_SETTINGS["ch1_scale"], "scope settings: inf / nan fall back to the defaults")
        sc.w["acq_count"].setText("100000")
        check(sc.settings()["acq_count"] == dsox.ACQ_COUNT_MAX, "averages clamped to the scope's range")
        for key in ("timebase", "acq_count", "ch1_scale"):
            sc.w[key].setText(str(dsox.DEFAULT_SETTINGS[key]))
        sc.plot.set_traces({1: ([], [], {}), 2: ([], [], {})})
        sc.plot.grab()
        check(n_internal() == n_int0 + deliberate, "a trace without points draws 'no data' (no error)")
        res, why = dsox.find_resources()
        sc.refresh()
        check(bool(res) or (why and why in sc.lbl.text()), f"an empty resource list says why: '{sc.lbl.text()[:70]}'")

        # --- scope settings saved with each setup file (Setup.scope): Save… writes the tab's; Open… and every Experiment
        #     program put theirs on the tab (and in the config) before the Run arms; a file without any leaves the tab
        #     alone; a bad value never stops a load
        with_scope = core.Setup(mode="sequence", scope=dict(dsox.DEFAULT_SETTINGS, timebase=0.002, ch2=False))
        plain_text, notes_ = core.Setup().to_json(), []
        old_plain = core.Setup.from_json(plain_text, notes_)
        check(core.Setup.from_json(with_scope.to_json()) == with_scope and json.loads(with_scope.to_json())["scope"]["timebase"] == 0.002
              and "scope" not in json.loads(plain_text) and old_plain == core.Setup() and old_plain.scope == {} and notes_ == [],
              "Setup.scope: saved and read back; a setup without scope settings is written and read exactly as before")
        n_obj, n_val = [], []
        d_obj = json.loads(with_scope.to_json())
        d_obj["scope"] = [1, 2]
        s_obj = core.Setup.from_json(json.dumps(d_obj), n_obj)
        d_obj["scope"] = {"timebase": [1], "ch1": None, "delay": 0.5, "x": "y"}
        s_val = core.Setup.from_json(json.dumps(d_obj), n_val)
        check(s_obj.scope == {} and len(n_obj) == 1 and "not an object" in n_obj[0]
              and s_val.scope == {"delay": 0.5, "x": "y"} and len(n_val) == 1 and "timebase, ch1" in n_val[0],
              f"Setup.scope from a hand-edited file: not an object, or a list / null value, is left out with a note: {n_obj} {n_val}")
        def type_in(vals):                                   # as the operator types them (gui_rehearsal.set_scope_tab)
            for k in ["acq_type"] + [k for k in vals if k != "acq_type"]:
                e, v = sc.w[k], vals[k]
                if isinstance(e, QtWidgets.QLineEdit):
                    e.setText(f"{v:g}" if isinstance(v, float) else str(v))
                elif isinstance(e, QtWidgets.QComboBox):
                    e.setCurrentText(str(v))
                else:
                    e.setChecked(bool(v))
            sc.save_cfg()
        def header(path):
            return dict(p.split("=", 1) for p in open(path).readline()[2:].strip().split(", ") if "=" in p)
        fast = {"ch1": True, "ch2": False, "ch1_scale": 0.2, "ch1_offset": 0.1, "coupling": "AC", "timebase": 2e-05,
                "delay": 1e-05, "trig_source": "CH1", "trig_slope": "NEG", "trig_level": 0.25, "acq_type": "NORM", "points": 5000}
        slow = {"ch1": True, "ch2": True, "ch1_scale": 1.0, "ch2_scale": 2.0, "ch2_offset": -0.5, "coupling": "DC",
                "timebase": 0.001, "delay": 0.0, "trig_source": "EXT", "trig_slope": "POS", "trig_level": 1.5,
                "acq_type": "AVER", "acq_count": 64, "points": 500}
        holds = lambda vals: all(sc.settings()[k] == v for k, v in vals.items())
        sdir = tempfile.mkdtemp(dir=RUN)
        quick = core.Setup(mode="sequence", period="10 ms", scans="3",
                           steps=[core.Step(label="t", after="START", delay="10us", duration="5us", phase="-", on=["TRIG"])])
        w.load_setup(quick)
        settle()
        type_in(fast)
        f_fast, f_slow = os.path.join(sdir, "a_fast.json"), os.path.join(sdir, "b_slow.json")
        fd.getSaveFileName = lambda *a, **k: (f_fast, "")
        w.save()
        in_file = json.load(open(f_fast)).get("scope")
        check(in_file == sc.settings() and all(in_file[k] == v for k, v in fast.items()),
              f"Save… writes the Scope tab's settings into the file: {in_file}")
        type_in(slow)
        fd.getSaveFileName = lambda *a, **k: (f_slow, "")
        w.save()
        logged.clear()
        fd.getOpenFileName = lambda *a, **k: (f_fast, "")
        w.open()
        settle()
        check(holds(fast) and w.cfg["scope"]["settings"]["timebase"] == 2e-05 and w.cfg["scope"]["settings"]["trig_source"] == "CH1"
              and said(lambda m, t: t == "ok" and m.startswith("scope settings from a_fast.json: ") and "timebase 2e-05" in m),
              f"Open… puts the file's scope settings on the tab and in the config, and says so: {[m for m, t in logged][:3]}")
        f_old = os.path.join(sdir, "c_old.json")
        open(f_old, "w").write(quick.to_json())
        type_in(slow)
        before = sc.settings()
        logged.clear()
        fd.getOpenFileName = lambda *a, **k: (f_old, "")
        w.open()
        settle()
        check("scope" not in json.load(open(f_old)) and sc.settings() == before and w.cfg["scope"]["settings"] == before
              and said(lambda m, t: m == f"opened {f_old}") and not said(lambda m, t: "scope" in m),
              "a file without scope settings opens as before: the Scope tab and the config stay as they are, nothing said")
        bad = json.loads(quick.to_json())
        bad["scope"] = {"timebase": "fast", "ch1_scale": -1, "trig_source": "LINE", "ch2": "maybe", "trig_level": "1e999",
                        "acq_count": 1e9, "acq_type": "aver", "points": 3333, "coupling": None, "brand_new": 5}
        f_bad = os.path.join(sdir, "d_bad.json")
        open(f_bad, "w").write(json.dumps(bad))
        type_in(fast)
        logged.clear()
        boxes.clear()
        fd.getOpenFileName = lambda *a, **k: (f_bad, "")
        w.open()
        settle()
        s_ = sc.settings()
        warned = [m for m, t in logged if t == "warn"]
        check(not boxes and said(lambda m, t: m == f"opened {f_bad}")
              and all(s_[k] == fast[k] for k in ("timebase", "ch1_scale", "trig_source", "ch2", "trig_level", "coupling"))
              and s_["acq_type"] == "AVER" and s_["acq_count"] == dsox.ACQ_COUNT_MAX and s_["points"] == 1000
              and any(m.startswith("d_bad.json: scope settings") and all(k in m for k in ("timebase", "ch1_scale", "trig_source", "ch2", "trig_level"))
                      for m in warned)
              and any("coupling" in m and "ignored" in m for m in warned) and not any("brand_new" in m for m in warned),
              f"bad scope values never stop a load: a box that cannot take its value keeps its own, the averages and points "
              f"are fitted, the log names the rest: {warned}")
        open(f_bad, "w").write(json.dumps({**bad, "scope": "junk"}))
        type_in(fast)
        logged.clear()
        w.open()
        settle()
        check(not boxes and said(lambda m, t: m == f"opened {f_bad}") and holds(fast)
              and said(lambda m, t: t == "warn" and "not an object" in m),
              "a scope entry that is not an object: the file opens, the tab is left alone, a note says so")

        # --- an Experiment: each program applies its own scope settings before the scope is armed for its RUN
        oe0 = w.btn_oe.isChecked()
        if not oe0:
            w.btn_oe.setChecked(True)
            w.toggle_oe()
        type_in(fast)
        sc.w["timebase"].setText("0.5")                      # the tab shows neither program's
        sc.save_cfg()
        fake = dsox.FakeScope()
        check(sc.connect_to("USB0::FAKE::INSTR", dev=fake), "scope connected for the Experiment (fake)")
        sc.auto.setChecked(True)
        dir0 = sc.dir.text()
        sc.dir.setText(sdir)
        at_run, real_run = [], w.link.run
        w.link.run = lambda passes: (at_run.append(len(fake.cmds)), real_run(passes))[1]
        w.exp_tab.items = [core.ExperimentItem(f_fast, "1"), core.ExperimentItem(f_slow, "1")]
        w.exp_tab.settle.setText("0.2 s")
        w.exp_tab.refresh()
        w.show_tab("experiment")
        settle()
        logged.clear()
        n0 = len(fake.cmds)
        w.exp_start()
        wait_for(lambda: not w.exp["active"] and io_idle("scope"), 30)
        del w.link.run
        def armed_with(k):                                   # what the scope last had when program k's RUN went out
            cmds = fake.cmds[n0:at_run[k]] if k < len(at_run) else []
            return ([c for c in cmds if c.startswith(":TIMebase:SCALe")][-1:], [c for c in cmds if c in (":SINGle", ":RUN")][-1:],
                    [c for c in cmds if c.startswith(":ACQuire:COUNt")][-1:])
        a_arm, b_arm = armed_with(0), armed_with(1)
        check(len(at_run) == 2 and a_arm == ([":TIMebase:SCALe 2e-05"], [":SINGle"], [])
              and b_arm == ([":TIMebase:SCALe 0.001"], [":RUN"], [":ACQuire:COUNt 3"])
              and said(lambda m, t: t == "ok" and m.startswith("scope settings from a_fast.json: "))
              and said(lambda m, t: t == "ok" and m.startswith("scope settings from b_slow.json: ")),
              f"Experiment: each program's own timebase and arming are sent before its RUN (a: NORM single shot, b: AVER over "
              f"its 3 scans): {a_arm} {b_arm}")
        check(holds(slow) and w.cfg["scope"]["settings"]["timebase"] == 0.001, "after the Experiment the tab and the config hold the last program's settings")
        csvs = {f.split("_")[1]: header(os.path.join(sdir, f)) for f in os.listdir(sdir) if f.endswith(".csv")}
        ha, hb = csvs.get("a", {}), csvs.get("b", {})
        want_a = {"timebase_s_div": "2e-05", "scans": "3", "mode": "sequence", "ch1_v_div": "0.2", "ch1_offset_v": "0.1",
                  "coupling": "AC", "delay_s": "1e-05", "trig_source": "CH1", "trig_slope": "NEG", "trig_level_v": "0.25",
                  "points": "5000", "averages": "1", "arm": "single"}
        want_b = {"timebase_s_div": "0.001", "ch1_v_div": "1.0", "ch2_v_div": "2.0", "ch2_offset_v": "-0.5", "coupling": "DC",
                  "trig_source": "EXT", "trig_level_v": "1.5", "points": "500", "averages": "3", "arm": "run"}
        check(all(ha.get(k) == v for k, v in want_a.items()) and "ch2_v_div" not in ha and all(hb.get(k) == v for k, v in want_b.items())
              and list(ha)[:7] == list(hb)[:7] == ["program", "scope", "acq_type", "timebase_s_div", "scans", "mode", "period_s"],
              f"CSV header: each channel's V/div and offset, coupling, delay, trigger, points and the averages the run used, "
              f"after the keys bench tools read by place: {ha} {hb}")
        sc.w["acq_count"].setText("64")
        sc.save_cfg()
        sc.apply()
        hn = header(sc.acquire("now") or "/dev/null")
        check(hn.get("averages") == "64" and "arm" not in hn, f"Acquire now's header: the averages Apply to scope sent: {hn}")

        # --- the Averages row: what the next Run averages; the box only for Apply to scope / Acquire now
        texts = {}
        for scans in ("3", "1", "0", "100000"):
            w.load_setup(dataclasses.replace(quick, scans=scans))
            settle()
            texts[scans] = sc.lbl_run.text()
        sc.w["acq_type"].setCurrentText("NORM")
        texts["NORM"], box_norm = sc.lbl_run.text(), sc.w["acq_count"].isEnabled()
        sc.w["acq_type"].setCurrentText("AVER")
        sc.auto.setChecked(False)
        texts["auto off"] = sc.lbl_run.text()
        check(texts == {"3": "Run: 3 scans → 3 averages", "1": "Run: 1 scan → single shot",
                        "0": "Run: until Stop → single shot (the first scan)",
                        "100000": "Run: 100000 scans → 65536 averages (the scope's most)",
                        "NORM": "Run: single shot, the first scan (NORM does not average)",
                        "auto off": "Run: does not arm the scope (acquire after every run is off)"}
              and not box_norm and sc.w["acq_count"].isEnabled() and "Apply to scope / Acquire now" in sc.lbl_count.text(),
              f"Averages: the count the next Run uses, the box greyed unless AVER: {texts}")
        check(gui.run_averages("AVER", 2) == 2 and gui.run_averages("AVER", 1) is None and gui.run_averages("AVER", 0) is None
              and gui.run_averages("HRES", 50) is None and gui.run_averages("AVER", 10 ** 6) == dsox.ACQ_COUNT_MAX,
              "run_averages: AVER over 2+ scans averages them (at most 65536), anything else is a single shot")
        sc.toggle_connect()
        sc.dir.setText(dir0)
        type_in(dict(dsox.DEFAULT_SETTINGS))
        if not oe0:
            w.btn_oe.setChecked(False)
            w.toggle_oe()
        w.load_setup(seq)
        settle()
        print("   scope settings per setup file: Save…, Open…, an older file, bad values, an Experiment's programs each armed "
              "with their own; the CSV header's scope settings; the Averages row")

        # --- HP 8656B over VISA: the resource follows the address box; the address used is shown
        sg = w.siggen
        sg.adapter.setCurrentIndex(1)
        sg.addr.setText("9")
        check(sg.port.currentText() == "GPIB0::9::INSTR", f"VISA resource follows the address: {sg.port.currentText()}")
        sg.addr.setText("²")
        check(sg.port.currentText() == f"GPIB0::{gui.hp8656b.DEFAULT_ADDRESS}::INSTR", f"a non-number address gives the default resource: {sg.port.currentText()}")
        sg.addr.setText("9")
        opened = []
        sg.gen.open = lambda target, backend, addr: opened.append((target, backend, addr)) or addr
        sg.toggle_connect()
        check(opened[-1:] == [("GPIB0::9::INSTR", "visa", 9)] and sg.lbl.text() == "connected, addr 9 (RF state unknown)",
              f"Connect opens the address in the box: {opened} '{sg.lbl.text()}'")
        sg.port.setEditText("GPIB1::5::INSTR")
        sg.addr.setText("5")
        check(sg.port.currentText() == "GPIB1::5::INSTR", "a resource typed in is kept")
        sg.toggle_connect()
        check(opened[-1] == ("GPIB1::5::INSTR", "visa", 5), f"and used: {opened[-1]}")
        del sg.gen.open

        # --- HP 8656B over the NI GPIB-USB-HS straight over USB (type ni_usb): a fake ni_usb_hs module (the built-in
        #     driver) stands in, with its adapter list; pyusb stays hidden, so no USB device can be opened
        import types

        class NIGpibError(IOError):                  # ni_usb_hs.GpibError: an OSError with the NI error number
            def __init__(self, msg, code=None, ibsta=None):
                super().__init__(msg)
                self.code, self.ibsta = code, ibsta

        class NIGpibTimeout(NIGpibError):            # ni_usb_hs.GpibTimeout
            pass

        class USBError(IOError):                     # usb.core.USBError (same name: the message carries it)
            pass

        class FakeGpib:                              # ni_usb_hs.GpibUsbHs as hp8656b's ni_usb backend uses it
            made = []

            def __init__(self, serial=None, pad=0, trace=None):
                self.asked, self.pad, self.ev, self.fail, self.ibsta, self.info, self.ren_state = serial, pad, [], None, 0, {}, False
                FakeGpib.made.append(self)

            def open(self, ifc=True):
                if self.asked not in (None, "01C3FC19"):
                    raise NIGpibError("no GPIB-USB-HS (3923:709b) found")
                self.ev.append(("open", ifc))
                self.ibsta, self.info = 0x0030, {"usb_serial": "01C3FC19"}       # CIC | ATN after IFC
                return self.info

            def remote_enable(self, on):
                self.ev.append(("ren", on))
                self.ren_state = on
                return self.ibsta

            def device_write(self, pad, data, eoi=True, timeout_s=1.0):
                if self.fail:
                    raise self.fail
                self.ev.append(("write", pad, data, eoi))
                return len(data)

            def close(self):                         # REN off, chip reset, release; REN stays on if the adapter is gone
                self.ev.append(("close",))
                self.ren_state = self.ren_state and isinstance(self.fail, USBError)

        def wr(cmd):                                 # one command as the adapter gets it: LF-terminated, EOI on
            return ("write", 7, cmd.encode() + b"\n", True)
        sys.modules["ni_usb_hs"] = types.SimpleNamespace(GpibUsbHs=FakeGpib, GpibError=NIGpibError, GpibTimeout=NIGpibTimeout,
                                                         CIC=0x20, find_adapters=lambda: ["01C3FC19"])
        ni_env = os.environ.pop("PPG_NO_VISA", None)  # the fakes are used even when the caller set PPG_NO_VISA
        try:
            sg.addr.setText("7")
            ni_i = [b for _, b in sg.ADAPTERS].index("ni_usb")
            sg.adapter.setCurrentIndex(ni_i)
            items = [sg.port.itemText(i) for i in range(sg.port.count())]
            ni_tip = sg.adapter.itemData(ni_i, Qt.ItemDataRole.ToolTipRole)
            check(sg.adapter.currentText() == "NI GPIB-USB-HS" and items == ["first adapter", "serial 01C3FC19"]
                  and sg.port.currentIndex() == 1 and not sg.port.isEditable()
                  and "built in (ni_usb_hs.py)" in ni_tip and "pip install pyusb" in ni_tip and "ni-gpib-usb-hs" not in ni_tip,
                  f"NI GPIB-USB-HS type: the adapters on USB by serial number, or the first one found; the tooltip says the "
                  f"driver is built in and needs pyusb + libusb: {items} '{ni_tip}'")
            sg.toggle_connect()
            nf = FakeGpib.made[-1]
            check(sg.gen.connected and sg.gen.backend == "ni_usb" and nf.asked == "01C3FC19" and sg.btn_conn.text() == "Disconnect"
                  and sg.lbl.text() == "connected, addr 7 via NI GPIB-USB-HS 01C3FC19 (RF state unknown)" and sg.btn_rf.isEnabled()
                  and w.manual.settings.btn_rf.isEnabled() and w.seq.settings.btn_rf.isEnabled()
                  and sg.lbl.toolTip() == sg.lbl.text() and sg.lbl.minimumSizeHint().width() <= sg.lbl.fontMetrics().horizontalAdvance(
                      "connected, addr 30 (RF state unknown)") + 2
                  and nf.ev == [("open", True), ("ren", True)]
                  and said(lambda m, t: m == "HP 8656B: connected via NI GPIB-USB-HS 01C3FC19 (IFC sent, REN on), GPIB address 7"),
                  f"NI Connect: open with IFC, then REN on; the adapter and the address shown, the tabs' Apply on at once: "
                  f"'{sg.lbl.text()}' {nf.ev}")
            check(sg.apply_values("10.5", "-30") and nf.ev[2:] == [wr("FR 10.5 MZ"), wr("AP -30 DM")]
                  and said(lambda m, t: m == "HP 8656B set to 10.5 MHz, -30 dBm"), f"NI: frequency and level to address 7: {nf.ev[2:]}")
            sg.btn_rf.setChecked(True)
            sg.toggle_rf()
            sg.raw.setText("AM 30 PC")
            sg.send_raw()
            w.paint_header()
            check(sg.rf_on() and nf.ev[-2:] == [wr("R3"), wr("AM 30 PC")] and sg.raw.text() == ""
                  and w.chips["rf"].text() == "RF ON", f"NI: RF on (R3) and a raw command: {nf.ev[-2:]}")
            nf.fail = NIGpibError("write: no listener", 8)     # nobody at address 7 (the generator switched off, say)
            sg.btn_rf.setChecked(False)
            sg.toggle_rf()
            w.paint_header()
            check(sg.gen.connected and sg.rf_unknown and sg.btn_conn.text() == "Disconnect" and w.chips["rf"].text() == "RF ?"
                  and sg.btn_rf.text() == "? RF unknown" and sg.btn_rf.isEnabled()
                  and said(lambda m, t: t == "fault" and m.startswith("HP 8656B RF OFF FAILED: no instrument answered at GPIB "
                                                                      "address 7 (R2 not delivered, NO_LISTENER): is the 8656B on")),
                  f"NI: nobody listening (error 8) on RF off: RF OFF FAILED, RF shown unknown on the chip and the button, the "
                  f"connection kept ({w.chips['rf'].text()}, '{sg.btn_rf.text()}')")
            nf.fail = None
            n_ev = len(nf.ev)
            sg.btn_rf.click()                            # the operator presses '? RF unknown': RF off again, never RF on
            check(nf.ev[n_ev:] == [wr("R2")] and not sg.rf_unknown and not sg.rf_on() and sg.btn_rf.text() == "○ RF off",
                  f"NI: '? RF unknown' pressed while connected sends R2 (not R3): {nf.ev[n_ev:]} '{sg.btn_rf.text()}'")
            sg.btn_rf.setChecked(True)
            sg.toggle_rf()                               # RF on again: Disconnect sends R2 first
            n_ev = len(nf.ev)
            sg.toggle_connect()                          # Disconnect
            check(not sg.gen.connected and sg.lbl.text() == "not connected" and sg.btn_conn.text() == "Connect" and not sg.rf_unknown
                  and not sg.btn_rf.isEnabled() and nf.ev[n_ev:] == [wr("R2"), ("close",)] and not nf.ren_state
                  and not w.manual.settings.btn_rf.isEnabled() and not w.seq.settings.btn_rf.isEnabled()
                  and said(lambda m, t: m == "HP 8656B: NI GPIB-USB-HS 01C3FC19 released, REN off: the 8656B is back in LOCAL"),
                  f"NI Disconnect: R2, then the driver's close (REN off: the 8656B back in LOCAL), the tabs' Apply off: {nf.ev[n_ev:]}")
            sg.port.setCurrentIndex(0)                   # "first adapter"
            sg.toggle_connect()
            nf = FakeGpib.made[-1]
            nf.fail = USBError(19, "No such device (it may have been disconnected)")        # the adapter unplugged
            check(sg.apply_values("", "-40") is False and not sg.gen.connected and sg.lbl.text() == "connection lost" and sg.rf_unknown
                  and nf.asked is None and nf.ev[-1] == ("close",)
                  and not w.manual.settings.btn_rf.isEnabled() and not w.seq.settings.btn_rf.isEnabled()
                  and said(lambda m, t: t == "err" and "NI GPIB-USB-HS 01C3FC19: USBError: [Errno 19] No such device" in m)
                  and said(lambda m, t: m.startswith("HP 8656B: NI GPIB-USB-HS 01C3FC19 released, REN not cleared")),
                  f"NI adapter unplugged: 'connection lost', RF shown unknown, the adapter released, the log says REN may "
                  f"still be on, the tabs' Apply off ('{sg.lbl.text()}')")
            sg.rf_unknown = False
            sys.modules.pop("ni_usb_hs", None)           # the real driver: it cannot load, pyusb is hidden
            boxes.clear()
            sg.toggle_connect()
            check(not sg.gen.connected and boxes[-1:] == [("critical", "HP 8656B", "pyusb is not installed: pip install pyusb "
                                                           "(needs libusb: brew install libusb)")],
                  f"NI without pyusb: a box says how to install it: {boxes[-1:]}")
            sg.refresh_ports()                           # no pyusb: nothing listed, the first adapter is tried
            check([sg.port.itemText(i) for i in range(sg.port.count())] == ["first adapter"]
                  and "no NI GPIB-USB-HS seen" in sg.port.toolTip() and "pyusb / libusb missing" in sg.port.toolTip(),
                  f"NI: none on USB (or no pyusb): 'first adapter' only, the tooltip says so")
        finally:
            sys.modules.pop("ni_usb_hs", None)
            sys.modules["usb"] = None                    # still hidden
            if ni_env is not None:
                os.environ["PPG_NO_VISA"] = ni_env
        sg.rf_unknown = False
        sg.btn_rf.setChecked(False)
        sg.adapter.setCurrentIndex(0)
        sg.addr.setText(str(gui.hp8656b.DEFAULT_ADDRESS))
        sg.lbl.setText("not connected")

        # --- with no timing Pico connected the tabs' Apply follows the generator's link at once (update_buttons runs on
        #     the 100 ms tick only while the Pico is connected: found on the real hardware, Apply stayed off after Connect)
        w.toggle_connect()                               # the timing Pico disconnected
        applies = [t.settings.btn_rf for t in (w.manual, w.seq)]
        check(not w.link.connected and not sg.gen.connected and not any(b.isEnabled() for b in applies),
              "no timing Pico, no generator: the tabs' Apply is off")
        gen1 = SentGen()

        def open_gen1(target, backend, addr):            # a VISA session that records what it is sent
            sg.gen._inst, sg.gen.backend, sg.gen.address = gen1, backend, addr
            return addr
        sg.gen.open = open_gen1
        sg.adapter.setCurrentIndex(1)                    # VISA: the resource comes from the address box
        freq0 = w.seq.settings.freq.text()
        gui.set_text_quiet(w.seq.settings.freq, "12.5")
        sg.toggle_connect()
        on = [b.isEnabled() for b in applies]
        w.seq.settings.btn_rf.click()
        check(sg.gen.connected and on == [True, True] and "FR 12.5 MZ" in gen1.sent,
              f"no timing Pico: the generator's Connect turns both tabs' Apply on at once, and Apply sends: {on} {gen1.sent}")
        sg.toggle_connect()                              # Disconnect (R2 first: its RF state is unknown since Connect)
        check(not sg.gen.connected and gen1.sent[-1:] == ["R2"] and not any(b.isEnabled() for b in applies),
              f"no timing Pico: Disconnect turns both tabs' Apply off at once: {[b.isEnabled() for b in applies]}")
        sg.toggle_connect()

        def unplugged(cmd):
            raise OSError(5, "Input/output error (test: adapter unplugged)")
        gen1.write = unplugged
        on = [b.isEnabled() for b in applies]
        w.seq.settings.btn_rf.click()
        check(on == [True, True] and not sg.gen.connected and sg.lbl.text() == "connection lost"
              and not any(b.isEnabled() for b in applies),
              f"no timing Pico: a lost link (Apply's write fails) turns both tabs' Apply off at once: "
              f"{[b.isEnabled() for b in applies]} '{sg.lbl.text()}'")
        del sg.gen.open
        gui.set_text_quiet(w.seq.settings.freq, freq0)
        sg.rf_unknown = False
        sg.adapter.setCurrentIndex(0)
        sg.lbl.setText("not connected")
        sg._paint()
        w.toggle_connect()
        check(wait_for(lambda: w.link.connected, 5), "the timing Pico connected again")
        check(n_internal() == n_int0 + deliberate, f"no unexpected internal errors ({n_internal() - n_int0 - deliberate})")
        print("   excepthook, recompile guard, log cap, safe saves, experiment snapshot / lock / rows, sequence references, "
              "attenuator clash marks, scope armed before RUN, HP address, Pico console and link lines")
    finally:
        for k, f in real.items():
            setattr(mb, k, f)
        fd.getSaveFileName, fd.getOpenFileName = real_save_dlg, real_open_dlg
        del w.log

    print("== Qt GUI: speed-ups (Experiment files compiled once, diagram segments kept, sequence rows in place) and scope data")
    from pico_ppg_software import QtGui
    Qt = QtCore.Qt
    fd = QtWidgets.QFileDialog
    real_save_dlg, real_check = fd.getSaveFileName, core.check_experiment_item
    real_att = gui.Diagram.__dict__["_att_segments"]
    compiles, att_calls = [], []
    try:
        # --- Experiment: each file is compiled once; ▲ / ▼ and Save… of another file compile nothing; a changed file does
        core.check_experiment_item = lambda *a, **k: compiles.append(1) or real_check(*a, **k)
        et = w.exp_tab
        fd_ = os.path.join(tmp, "d.json")
        open(fd_, "w").write(man.to_json())
        et.items = [core.ExperimentItem(fa, "2"), core.ExperimentItem(fb, "1"), core.ExperimentItem(fd_, "1")]
        w._inspected.clear()
        et.refresh()
        n1 = len(compiles)
        et.refresh()
        check(n1 == 3 and len(compiles) == 3, f"Experiment: each file compiled once, a second refresh compiles none ({n1}, {len(compiles)})")
        info = w.exp_inspect(fa)
        check(info["status"] == "ready" and abs(info["pass_s"] - 8.0) < 1e-9 and len(compiles) == 3,
              f"the kept result gives the seconds per pass for the time estimates (file a: 2 scans of 4 s): {info.get('pass_s')}")
        check("Repeat" in w.exp_inspect(fa, "2x")["status"] and w.exp_inspect(fa, "3")["status"] == "ready" and len(compiles) == 3,
              "the Repeat text is still checked on every call")
        col = lambda c: [et.table.item(r, c).text() for r in range(et.table.rowCount())]
        et.set_status(1, "done", "#1a7f1a")
        et.table.selectRow(2)
        et.move(-1)
        check(len(compiles) == 3 and col(1) == [fa, fd_, fb] and col(0) == ["1", "2", "3"] and col(et.COL_REPEAT) == ["2", "1", "1"]
              and col(et.COL_STATUS) == ["ready", "ready", "done"] and [it.path for it in et.items] == [fa, fd_, fb]
              and et.table.currentRow() == 1, f"▲ swaps the two rows, cells and all, without reading the files again: {col(et.COL_STATUS)}")
        fd.getSaveFileName = lambda *a, **k: (os.path.join(tmp, "not_listed.json"), "")
        w.save()
        check(len(compiles) == 3 and col(et.COL_STATUS)[2] == "done", "Save… of a file not in the list compiles nothing and keeps the statuses")
        w.load_setup(seq)                                    # a Pulse sequence program: 2 scans of 4 s
        settle()
        fd.getSaveFileName = lambda *a, **k: (fd_, "")
        w.save()
        check(len(compiles) == 4 and col(2)[1] == "Sequence" and col(4)[1] == seq.scans and col(et.COL_STATUS)[2] == "done",
              f"Save… over a listed file checks that row again, only that one: {col(2)} {col(4)}")
        s3 = core.Setup.from_json(seq.to_json())
        s3.scans = "6"
        open(fd_, "w").write(s3.to_json())
        os.utime(fd_, ns=(time.time_ns(), time.time_ns() + 10**9))   # a new time stamp even on a coarse clock
        et.refresh()
        check(len(compiles) == 5 and col(4)[1] == "6", f"a file changed on disk is compiled again (once): {col(4)}")
        os.rename(fd_, fd_ + ".away")
        gone = w.exp_inspect(fd_)["status"]
        os.rename(fd_ + ".away", fd_)
        check(gone.startswith("cannot read") and w.exp_inspect(fd_)["status"] == "ready",
              f"a file that cannot be read is not kept as such: it is read again once it is back ('{gone[:40]}')")
        core.check_experiment_item = real_check

        # --- timing diagram: the Atten lane's segments and pulse starts are worked out once per program and scan
        w.show_tab("sequence")
        w.load_setup(seq)                                    # a 2-scan phase cycle with attenuated pulses
        settle()
        d = w.diagram
        gui.Diagram._att_segments = staticmethod(lambda states: att_calls.append(1) or real_att.__func__(states))
        d._cache = None
        for _ in range(3):
            d.repaint()
        d.zoom(sum(d.view) / 2, 0.5)
        d.repaint()
        check(len(att_calls) == 1 and d._cache[0] is d.comp and d._cache[1] == 0,
              f"diagram: the Atten segments are worked out once for 4 repaints and a zoom ({len(att_calls)})")
        w.spin.setValue(2)
        settle()
        d.repaint()
        check(len(att_calls) == 2 and d._cache[1] == 1, "and once more for the other scan of the phase cycle")
        ref = gui.Diagram(w)
        ref.setFixedSize(d.size())                           # the window's diagram may sit below a new one's own minimum
        ref.set_data(d.comp, d.k, d.att_bits)
        ref.view = d.view
        check(d.grab().toImage() == ref.grab().toImage(), "the kept segments draw the same picture as a new diagram")
        ref.deleteLater()
        segs = [(0, 10, 0), (10, 25, 5), (25, 26, 0), (26, 60, 42), (60, 100, 3)]
        starts = [q[0] for q in segs]
        views = [(-5, 3), (0, 10), (10, 10), (12, 24), (25.5, 25.7), (30, 200), (100, 150), (101, 150), (-20, -1), (9.9, 60)]
        check(all(list(gui.Diagram._in_view(segs, starts, a, b)) == [q for q in segs if not (q[1] < a or q[0] > b)] for a, b in views),
              "the Atten segments found by bisection are exactly those in view")
        w.spin.setValue(1)
        gui.Diagram._att_segments = real_att
        w.fit()

        # --- Pulse sequence: rows are updated in place; Add / Up / Delete build or drop one row, at the end
        sq = w.seq
        steps6 = [core.Step(label=f"r{i}", after="START" if i == 0 else "prev", delay=f"{10 + i}us", duration="5us", phase="0",
                            atten="1+4" if i == 2 else "") for i in range(6)]
        w.load_setup(core.Setup(mode="sequence", period="4 s", scans="2", steps=steps6))
        settle()
        boxes6 = [r["w"][1] for r in sq.rows]               # each row's Label box
        sq.select(5)
        sq.add()
        check(len(sq.rows) == 7 and all(sq.rows[i]["w"][1] is boxes6[i] for i in range(6)) and sq.sel == 6,
              "+ Add step keeps the rows there and builds one new row")
        sq.select(3)
        sq.up()
        check(all(sq.rows[i]["w"][1] is boxes6[i] for i in range(6)) and [r["v"]["label"].text() for r in sq.rows[1:4]] == ["r1", "r3", "r2"]
              and sq.sel == 2, "▲ Up swaps the two rows' values in the same boxes")
        sq.select(6)
        sq.delete()
        check(len(sq.rows) == 6 and all(sq.rows[i]["w"][1] is boxes6[i] for i in range(6)), "Delete drops the last row only")
        w.recompile()
        check(w.comp.ok and w.get_setup().steps[2].label == "r3", "the program follows the rows")
        odd = [core.Step(label="a", after="START", delay="10us", duration="5us", phase="0 180", atten="1+4", on=["RX"]),
               core.Step(label="b", after="7", delay="1us", duration="1us", phase="45", atten="bogus"),
               core.Step(label="c", after="²", edge="start", delay="2us", duration="1us", atten="keep", on=["AUX", "RX"], loop_from="1", loop_times="3"),
               core.Step(label="d", after="prev", delay="3us", duration="2us", phase="", atten="0")]
        sq.set(odd)
        fresh = gui.SequenceTab(w)
        fresh.set(odd)
        look = lambda t: [([r["v"]["after"].itemText(k) for k in range(r["v"]["after"].count())], r["v"]["after"].styleSheet(),
                           r["v"]["atten"].currentText(), r["v"]["phase"].currentText(), r["v"]["edge"].currentText()) for r in t.rows]
        check(sq.get() == fresh.get() and look(sq) == look(fresh), f"rows filled in place show what new rows show (odd After / Atten too): {look(sq)[1]}")
        fresh.deleteLater()
        sq.mark_atten({2, 3})
        sq.set(odd)
        check(sq._att_marked == set() and not any(r["v"]["atten"].styleSheet() for r in sq.rows), "set() takes the Atten outlines away")
        sq.select(0)
        w.show_tab("sequence")
        w.activateWindow()                                  # focusChanged comes with the focus of the active window
        settle()
        pump(0.1)                                           # a check that no window pops up: a fixed wait
        strays = [type(x).__name__ for x in app.topLevelWidgets() if x.isVisible() and x is not w]
        check(not strays, f"a row taken away before it was shown (Add then Delete at once) does not pop up as windows: {strays}")
        sq.rows[2]["v"]["delay"].setFocus()
        check(wait_for(lambda: sq.sel == 2 and [r["hl"] for r in sq.rows] == [j == 2 for j in range(4)]
                       and gui.SEL_BG in sq.rows[2]["w"][0].styleSheet() and gui.ROW_BG in sq.rows[0]["w"][0].styleSheet(), 3),
              f"clicking into a row's box selects it; only the old and new number change colour (sel {sq.sel}, "
              f"active window {type(QtWidgets.QApplication.activeWindow()).__name__})")
        sq.rows[1]["v"]["after"].setFocus()                 # a list box
        wait_for(lambda: sq.sel == 1, 3)
        sel_combo = sq.sel
        sq._focus_moved(None, sq.rows[3]["v"]["phase"].lineEdit())     # a box's own inner widget: the Phase line edit
        sel_inner = sq.sel
        w.cmd.setFocus()                                    # a box outside the table: the selection stays
        wait_for(lambda: w.cmd.hasFocus(), 3)
        settle()
        check(sel_combo == 1 and sel_inner == 3 and sq.sel == 3 and [r["hl"] for r in sq.rows] == [j == 3 for j in range(4)],
              f"one focusChanged hook: a list box, a box's inner line edit, and focus outside the table: {sel_combo} {sel_inner} {sq.sel}")

        # --- Gap beside × times (Step.loop_gap): repeats 2..N use the Gap in place of Delay; saved; old files load
        gap_steps = lambda gap, times="3", frm="": [
            core.Step(label="p", after="START", delay="5us", duration="10us", phase="0"),
            core.Step(label="e", after="prev", delay="20us", duration="4us", phase="-", on=["RX"], loop_from=frm,
                      loop_times=times, loop_gap=gap),
            core.Step(label="t", after="prev", delay="7us", duration="3us", phase="-", on=["AUX"])]
        gap_setup = lambda *a, **k: core.Setup(mode="sequence", period="4 s", scans="2", steps=gap_steps(*a, **k))
        us = lambda c: [(i, round(a / c.fsys * 1e6, 3), round(b / c.fsys * 1e6, 3)) for i, a, b in c.placed]
        w.load_setup(gap_setup("50us"))
        settle()
        heads = {sq.grid.itemAtPosition(0, c).widget().text(): c for c in range(len(sq.HEADS))}
        g1, t1 = sq.rows[1]["v"]["loop_gap"], sq.rows[1]["v"]["loop_times"]
        check(heads.get("Gap") == heads.get("× times", -9) + 1 and sq.grid.itemAtPosition(2, heads["Gap"]).widget() is g1
              and sq.rows[1]["w"][heads["Gap"]] is g1 and g1.text() == "50us" and g1.placeholderText() == "= Delay"
              and g1.geometry().left() > t1.geometry().right() and g1.geometry().top() == t1.geometry().top(),
              f"a Gap box right beside × times in each row ({g1.geometry()} / {t1.geometry()})")
        check(g1.isEnabled() and not sq.rows[0]["v"]["loop_gap"].isEnabled() and not sq.rows[2]["v"]["loop_gap"].isEnabled(),
              "Gap is greyed out while × times is empty")
        t1.setText("1")
        off = g1.isEnabled()
        t1.setText("3")
        check(not off and g1.isEnabled() and g1.text() == "50us", "× times 1 greys Gap out, 3 brings it back with its text")
        w.recompile()
        check(w.comp.ok and us(w.comp) == [(0, 5.0, 15.0), (1, 35.0, 39.0), (1, 89.0, 93.0), (1, 143.0, 147.0), (2, 154.0, 157.0)],
              f"Gap 50 us: repeat 1 after Delay 20 us, repeats 2 and 3 after the Gap, the next step after its own Delay {us(w.comp)}")
        ref = core.compile_setup(gap_setup(""))
        check(ref.ok and us(ref) == [(0, 5.0, 15.0), (1, 35.0, 39.0), (1, 59.0, 63.0), (1, 83.0, 87.0), (2, 94.0, 97.0)]
              and core.compile_setup(gap_setup("20us")).words == ref.words, "empty Gap: every repeat uses Delay, as before")
        no_loop = core.compile_setup(gap_setup("50us", times=""))
        check(no_loop.words == core.compile_setup(gap_setup("", times="")).words
              and any("'Gap' is set but '× times' is empty" in x for x in no_loop.warnings), "Gap without × times: not used, a warning")
        bad = core.compile_setup(gap_setup("2 parsecs"))
        check(not bad.ok and any(x.startswith("Step 2 gap:") for x in bad.errors), f"a bad Gap is refused like a bad Delay {bad.errors}")
        blk = core.compile_setup(gap_setup("50us", times="2", frm="1"))
        check(blk.ok and us(blk) == [(0, 5.0, 15.0), (1, 35.0, 39.0), (0, 89.0, 99.0), (1, 119.0, 123.0), (2, 130.0, 133.0)],
              f"a loop over steps 1-2 (old files' Loop to #): pass 2 starts after the Gap {us(blk)}")
        saved = os.path.join(RUN, "gap.pico-ppg.json")
        fd_save, fd_open = fd.getSaveFileName, fd.getOpenFileName
        fd.getSaveFileName = lambda *a, **k: (saved, "")
        fd.getOpenFileName = lambda *a, **k: (saved, "")
        try:
            w.save()
            on_disk = json.loads(open(saved).read())
            w.load_setup(gap_setup(""))
            settle()
            w.open()
            settle()
            check([st.get("loop_gap") for st in on_disk["steps"]] == ["", "50us", ""] and sq.rows[1]["v"]["loop_gap"].text() == "50us"
                  and w.get_setup().steps[1].loop_gap == "50us", "Save… writes loop_gap, Open… brings the Gap back")
            for st in on_disk["steps"]:
                del st["loop_gap"]
            open(saved, "w").write(json.dumps(on_disk))
            w.open()
            settle()
            old_gap = core.Setup.from_json(json.dumps(on_disk))
            check([st.loop_gap for st in old_gap.steps] == ["", "", ""] and sq.rows[1]["v"]["loop_gap"].text() == ""
                  and w.comp.ok and w.comp.words == ref.words, "a file from before Gap opens with every Gap empty (= Delay)")
        finally:
            fd.getSaveFileName, fd.getOpenFileName = fd_save, fd_open
        sq.select(1)
        sq.duplicate()
        check(sq.rows[2]["v"]["loop_gap"].text() == "" and sq.rows[2]["v"]["loop_times"].text() == "", "Duplicate leaves the copy without × times and Gap")
        w.load_setup(seq)
        settle()

        # --- scope: a run's data is fetched after the poll's Pico events and STATUS?
        sc = w.scope_tab
        fake = dsox.FakeScope()
        check(sc.connect_to("USB0::FAKE::INSTR", dev=fake), "scope connected (fake)")
        order, evs = [], [["DONE 1", "FAULT test"]]
        w._ticker.stop()                                   # one poll, driven by hand
        wait_for(lambda: w._poll is None, 2)
        w.link.poll_events = lambda *a, **k: evs.pop() if evs else []
        w._on_fault = lambda ev: order.append("fault")
        sc.on_done = lambda stem, meta=None, then=None: order.append(("scope", stem, (meta or {}).get("scans")))
        w.run_stem, w.run_meta, w.run_k, w.running = "order", {"mode": "sequence"}, 1, True
        w._last_status = time.monotonic()
        w._tick()
        in_tick = list(order)
        wait_for(lambda: w._poll is None, 2)
        check(in_tick == [] and order == ["fault", ("scope", "order", 1)] and not w.running,
              f"the tick reads no device itself; the poll's FAULT is dealt with before the finished run's scope data: {order}")
        order.clear()
        evs.append(["DONE 1"])
        saved = []
        sc.on_done = lambda stem, meta=None, then=None: (order.append("scope"), saved.append(then))
        w.exp.update(active=True, i=0, rep_left=2, phase="running", done=0, settle=0.5, t_next=0.0, items=[(0, fa, 2, None, "")],
                     per_item=[(8.0, 2)], t_start=time.monotonic(), t_end=None)
        w._last_status = time.monotonic()
        w._tick()
        wait_for(lambda: w._poll is None, 2)
        waiting = w.exp["phase"] == "settle" and w.exp["rep_left"] == 1 and w.exp["t_next"] == math.inf
        pump(0.3)                                          # the pause must not start by itself: a fixed wait
        still = w.exp["t_next"] == math.inf
        t_saved = time.monotonic()
        saved[0]("a file")                                 # the scope's thread reports the data saved
        paused = w.exp["phase"] == "settle" and t_saved + 0.45 <= w.exp["t_next"] <= time.monotonic() + 0.5
        w.exp.update(active=False, phase="idle")
        w.update_buttons()
        w._ticker.start(100)
        check(order == ["scope"] and waiting and still and paused and len(saved) == 1,
              "an experiment's pause between programs starts once the data is saved (the fetch runs on the scope's thread)")
        del w._on_fault, sc.on_done, w.link.poll_events
        w._last_status = 0
        cursors, real_acq = [], sc.scope.acquire
        sc.scope.acquire = lambda *a, **k: (time.sleep(0.25), real_acq(*a, **k))[1]      # a slow scope, on its thread
        probe = QtCore.QTimer()
        probe.timeout.connect(lambda: cursors.append(QtWidgets.QApplication.overrideCursor() is not None))
        probe.start(20)
        dir0 = sc.dir.text()
        sc.dir.setText(tempfile.mkdtemp(dir=RUN))
        got = sc.acquire("cursor")
        probe.stop()
        check(got and len(cursors) >= 5 and all(cursors) and QtWidgets.QApplication.overrideCursor() is None,
              f"Acquire now: a busy cursor while the channels come in, and the window stays live (a timer fired {len(cursors)} times)")
        del sc.scope.acquire
        sc.dir.setText(dir0)
        e = sc.w["acq_count"]
        seen = []
        for txt in ("1", "", "7000"):
            e.setText(txt)
            QtWidgets.QApplication.sendEvent(e, QtGui.QFocusEvent(QtCore.QEvent.Type.FocusOut, Qt.FocusReason.OtherFocusReason))
            seen.append((e.text(), w.cfg["scope"]["settings"]["acq_count"]))
        check(seen == [("2", 2), (str(dsox.DEFAULT_SETTINGS["acq_count"]), dsox.DEFAULT_SETTINGS["acq_count"]), ("7000", 7000)],
              f"averages box: a count the scope cannot take shows the one used when editing ends: {seen}")
        e.setText(str(dsox.DEFAULT_SETTINGS["acq_count"]))
        sc.save_cfg()
        sc.toggle_connect()
        check(not sc.scope.connected, "scope disconnected again")
        print("   Experiment checks kept per file version (move / save compile nothing), diagram segments per program and scan, "
              "sequence rows in place, scope data on the scope's thread after the poll's safety work, busy cursor, averages box")
    finally:
        core.check_experiment_item = real_check
        gui.Diagram._att_segments = real_att
        fd.getSaveFileName = real_save_dlg
        for obj, attr in ((w, "_on_fault"), (w.scope_tab, "on_done"), (w.link, "poll_events"), (w.scope_tab.scope, "acquire")):
            obj.__dict__.pop(attr, None)

    print("== Qt GUI: device I/O off the GUI thread (the timing Pico's polls and the scope on their own threads)")
    import signal
    logged, log_on_gui = [], []                    # (text, tag) of every log line from here on; written on the GUI thread?
    def rec_log(msg, tag=None, _real=w.log):
        logged.append((msg, tag))
        log_on_gui.append(gui.on_gui_thread())
        _real(msg, tag)
    w.log = rec_log
    def said(pred):
        return any(pred(m, t) for m, t in logged)
    sg, sc = w.siggen, w.scope_tab
    def timer_probe():                             # a 20 ms timer on the GUI thread: its fire times show the window live
        fires, t = [], QtCore.QTimer()
        t.timeout.connect(lambda: fires.append(time.monotonic()))
        t.start(20)
        return t, fires
    hp_sent = []

    class RecGen:                                  # a VISA session to the HP 8656B that records what it is sent, and when
        def write(self, cmd):
            hp_sent.append((cmd, time.monotonic()))

        def close(self):
            pass
    try:
        w.show_tab("sequence")
        w.load_setup(seq)
        settle()
        # --- the polls run on the poll thread; one lock per link: the GUI thread's commands never overlap them
        where, real_pe = [], w.link.poll_events
        w.link.poll_events = lambda: where.append(gui.on_gui_thread()) or real_pe()
        wait_for(lambda: len(where) >= 3, 2)
        del w.link.poll_events
        wk = w._workers.get("poll")
        check(isinstance(w.link, gui.GuiLink) and where and not any(where) and wk is not None and wk.isRunning(),
              "the timing Pico's events and STATUS? are read on the poll thread (a QThread), not on the GUI thread")
        inside, peak, reads = [0], [0], {True: 0, False: 0}
        real_rl = w.link._readline
        def counting_readline(timeout):
            inside[0] += 1
            peak[0] = max(peak[0], inside[0])
            reads[gui.on_gui_thread()] += 1
            try:
                if not gui.on_gui_thread():
                    time.sleep(0.003)                # widen the poll's window
                return real_rl(timeout)
            finally:
                inside[0] -= 1
        w.link._readline = counting_readline
        t_end = time.monotonic() + 1.5
        while time.monotonic() < t_end:
            w._last_status = 0
            w._request_poll()                        # a STATUS? on the poll thread now ...
            w.link.status()                          # ... and the GUI thread's own commands at the same time
            w.link.cmd("STATUS?")
            pump(0.01)                               # the stress loop's own pace (1.5 s of overlapping commands)
        del w.link._readline
        check(peak[0] == 1 and reads[True] > 0 and reads[False] > 0,
              f"one lock per link: the GUI thread's commands and the poll thread's never read the port at the same time "
              f"(GUI {reads[True]} reads, poll thread {reads[False]}, most at once {peak[0]})")
        # --- a STATUS? read before a later command of the GUI thread is not shown over it (the Outputs button stays on)
        w.btn_oe.setChecked(False)
        w.toggle_oe()
        wait_for(lambda: w._poll is None, 2)       # no poll under way when background_poll is swapped
        read, real_bp, flips = [], w.link.background_poll, []
        def slow_poll(gen, want):
            r = real_bp(gen, want)
            read.append(r)
            time.sleep(0.4)                          # the answer reaches the GUI thread late
            return r
        w.link.background_poll = slow_poll
        w._last_status = 0
        wait_for(lambda: any(r["status"] for r in read), 2)
        w.btn_oe.toggled.connect(flips.append)
        w.btn_oe.setChecked(True)                    # the operator switches the outputs on before that answer is shown
        w.toggle_oe()
        wait_for(lambda: w._poll is None, 2)       # the slow poll's result has been dealt with (_on_poll, in one slot)
        w.btn_oe.toggled.disconnect(flips.append)
        del w.link.background_poll
        old = next(r["status"] for r in read if r["status"])
        check(old.get("oe") == "0" and flips == [True] and w.btn_oe.isChecked() and w.link.status()["oe"] == "1",
              f"a STATUS? read before a later command is out of date: not shown (Outputs button changes {flips})")
        w.btn_oe.setChecked(False)
        w.toggle_oe()
        w._busy = True                               # a Run waiting for the scope to arm: the window is live meanwhile
        logged.clear()
        quiet = next(b for b, o in zip(w.manual.static, gui.OUT) if not (1 << o.gpio) & core.RF_MASK)    # no CW RF question
        quiet.setChecked(True)
        w.apply_static()
        quiet.setChecked(False)
        w.exp_start()
        w._busy = False
        check(said(lambda m, t: m == "wait: a Run is being prepared") and said(lambda m, t: m.startswith("experiment: wait"))
              and not w.exp["active"], "while a Run is being prepared: static levels and Run experiment wait")
        dlgs, real_fd, real_pw = [], {k: getattr(QtWidgets.QFileDialog, k) for k in
                                      ("getOpenFileName", "getSaveFileName", "getExistingDirectory")}, gui.ask_password
        try:                                         # a dialog that does open is recorded (a real one would stop the test)
            for k in real_fd:
                setattr(QtWidgets.QFileDialog, k, lambda *a, _k=k, **kw: dlgs.append(_k) or ("" if _k == "getExistingDirectory" else ("", "")))
            gui.ask_password = lambda *a, **kw: dlgs.append("password") or False
            w._busy = True
            logged.clear()
            w.open()
            w.save()
            w.open_engineer()
            sc.browse()
            refused = list(dlgs)
            w._busy = False
            w.open()
            w.open_engineer()
        finally:
            for k, f in real_fd.items():
                setattr(QtWidgets.QFileDialog, k, f)
            gui.ask_password = real_pw
            w._busy = False
        check(not refused and sum(1 for m, t in logged if m == "wait: a Run is being prepared") == 4
              and dlgs == ["getOpenFileName", "password"],
              f"while a Run is being prepared, Open…, Save…, the Engineer window and the scope's Browse… open no dialog "
              f"(it would hold up the RUN); afterwards they do: {dlgs}")

        # --- a timing Pico that stops answering (SIGSTOP): the window keeps responding while the poll thread waits
        blocked, real_status = [], w.link.status     # (start, end) of each STATUS? on the poll thread
        def timed_status(timeout=2.0):
            t = time.monotonic()
            try:
                return real_status(timeout)
            finally:
                if not gui.on_gui_thread():
                    blocked.append((t, time.monotonic()))
        w.link.status = timed_status
        w._last_status = 0
        wait_for(lambda: blocked and w._poll is None, 3)     # a STATUS? through the patched status has come back
        probe, fires = timer_probe()
        stalls, t0 = [], time.monotonic()
        os.kill(fw.pid, signal.SIGSTOP)
        try:
            while w.link.connected and time.monotonic() - t0 < 8:
                t = time.monotonic()
                app.processEvents(QtCore.QEventLoop.ProcessEventsFlag.AllEvents, 50)
                stalls.append(time.monotonic() - t)
                time.sleep(0.01)
            lost_after = time.monotonic() - t0
        finally:
            os.kill(fw.pid, signal.SIGCONT)
        probe.stop()
        del w.link.status
        silent = [(a, b) for a, b in blocked if a >= t0 and b - a >= 0.25]
        inside_fires = [sum(1 for f in fires if a < f < b) for a, b in silent]
        gaps = [b - a for a, b in zip(fires, fires[1:]) if a >= t0]
        check(not w.link.connected and lost_after < 4.5 and silent and min(inside_fires) >= 5 and max(stalls) < 0.15 and max(gaps) < 0.25,
              f"a silent timing Pico: lost after {lost_after:.1f} s; while each of its {len(silent)} unanswered STATUS? waited on the "
              f"poll thread the GUI's timer fired {inside_fires} times; longest event-loop stall {max(stalls):.3f} s, timer gap {max(gaps):.3f} s")
        check("REPL?" in w.lbl_conn.text() and w.btn_stop.isEnabled() and said(lambda m, t: t == "err" and m.startswith("connection lost")),
              f"the lost link: logged, 'not answering' shown, Stop stays enabled to connect again ({w.lbl_conn.text()})")
        pump(0.3)                                    # the resumed emulator answers the commands it was sent while stopped
        w.stop()                                     # Esc: connects again and stops
        wait_for(lambda: w.link.connected, 3)
        check(w.link.connected and w.link.status()["oe"] == "0", "Stop after the lost link connects again")

        # --- Disconnect while a poll is under way: what it read is not acted on
        real_pe, ev_once = w.link.poll_events, [["DONE 7"]]
        def slow_events():
            evs = ev_once.pop() if ev_once else []
            time.sleep(0.3)                          # holding the port: the Disconnect waits for the lock
            return evs + real_pe()
        w.link.poll_events = slow_events
        wait_for(lambda: not ev_once, 2)
        n_fin = w.logw.toPlainText().count("finished:")
        w.toggle_connect()
        del w.link.poll_events
        wait_for(lambda: w._poll is None and said(lambda m, t: t == "warn" and "stale event" in m and "DONE 7" in m), 3)
        check(not w.link.connected and w.logw.toPlainText().count("finished:") == n_fin and "DONE 7" in w.link.stale_events
              and said(lambda m, t: t == "warn" and "stale event" in m and "DONE 7" in m),
              "Disconnect while a poll is under way: the events it read are logged as stale, not acted on")
        w.toggle_connect()
        wait_for(lambda: w.link.connected, 5)
        check(w.link.connected, "connected again")
        sg.gen._inst, sg.gen.backend, sg.gen.rf_on, sg.rf_unknown = RecGen(), "visa", None, False
        sg._paint()
        sg.btn_rf.setChecked(True)
        sg.toggle_rf()
        stale_fault = "FAULT firmware error RuntimeError: test, mid-poll"
        n_hp, ev_once = len(hp_sent), [[stale_fault]]
        w.link.poll_events = slow_events             # ... and a FAULT that poll read
        wait_for(lambda: not ev_once, 2)
        logged.clear()
        w.toggle_connect()
        del w.link.poll_events
        wait_for(lambda: w._poll is None and stale_fault in w.link.stale_events and any(c == "R2" for c, ts in hp_sent[n_hp:]), 3)
        check(not w.link.connected and said(lambda m, t: t == "fault" and "read as its link closed" in m and "test, mid-poll" in m)
              and any(c == "R2" for c, ts in hp_sent[n_hp:]) and not sg.btn_rf.isChecked() and stale_fault in w.link.stale_events,
              "Disconnect while a poll is under way: a FAULT it read still switches RF off, is logged, and kept as stale")
        n_hp = len(hp_sent)
        w._on_poll({"gen": w.link.gen - 1, "asked": False, "events": ["FAULT another one (test)"], "status": None,
                    "error": None, "epoch": None, "busy": False}, None)
        check(any(c == "R2" for c, ts in hp_sent[n_hp:]), "another FAULT read as the link closed: RF off again")
        sg.disconnect()
        w.toggle_connect()
        wait_for(lambda: w.link.connected, 5)
        check(w.link.connected, "connected again")

        # --- the scope: a run's data comes in on the scope's thread; a FAULT meanwhile acts at once
        fake = dsox.FakeScope()
        check(sc.connect_to("USB0::FAKE::INSTR", dev=fake), "scope connected (fake)")
        sc.auto.setChecked(True)
        dir0 = sc.dir.text()
        sc.dir.setText(tempfile.mkdtemp(dir=RUN))
        sg.gen._inst, sg.gen.backend, sg.gen.rf_on, sg.rf_unknown = RecGen(), "visa", None, False
        sg._paint()
        sg.btn_rf.setChecked(True)
        sg.toggle_rf()
        fetch, real_acq = [], sc.scope.acquire
        def slow_acq(*a, **k):
            fetch.append(time.monotonic())
            time.sleep(1.0)
            try:
                return real_acq(*a, **k)
            finally:
                fetch.append(time.monotonic())
        sc.scope.acquire = slow_acq
        fake.fail = "ch2"                            # the driver logs channel 2's failure, on the scope's thread
        saved = []
        probe, fires = timer_probe()
        t = time.monotonic()
        sc.on_done("slow", {"scans": 1}, then=saved.append)
        t_call = time.monotonic() - t
        wait_for(lambda: fetch, 1)
        n_hp = len(hp_sent)
        with w.link.lock:                            # as if the Pico had sent it: the next poll (100 ms) hands it out
            w.link.events.append("FAULT firmware error RuntimeError: test while the scope's data comes in")
        wait_for(lambda: any(c == "R2" for c, ts in hp_sent[n_hp:]), 1)
        r2 = next((ts for c, ts in hp_sent[n_hp:] if c == "R2"), None)
        wait_for(lambda: saved, 5)
        probe.stop()
        gaps = [b - a for a, b in zip(fires, fires[1:])]
        check(t_call < 0.05 and r2 is not None and len(fetch) == 2 and r2 < fetch[1] and saved and saved[0] and os.path.exists(saved[0])
              and max(gaps) < 0.25 and "failed=ch2" in open(saved[0]).readline(),
              f"a run's data on the scope's thread: on_done returns at once ({t_call * 1000:.0f} ms), a FAULT during the transfer "
              f"switches RF off {fetch[1] - r2 if r2 else 0:.2f} s before it ends, the window stays live (timer gap {max(gaps):.3f} s), "
              f"the file is saved afterwards")
        check(said(lambda m, t: "channel 2 not fetched" in m) and all(log_on_gui),
              "the driver's own lines from the scope's thread reach the log through the GUI thread")
        del sc.scope.acquire
        fake.fail = None
        settle()
        # --- Stop while the scope arms for a Run: the window is live, RUN does not go out, the scope is stopped again
        real_wait = sc.scope.wait_armed
        sc.scope.wait_armed = lambda timeout_s=1.0: (time.sleep(0.6), real_wait(timeout_s))[1]
        w.show_tab("sequence")
        settle()
        logged.clear()
        n0 = len(fake.cmds)
        QtCore.QTimer.singleShot(150, w.stop)       # Esc during the arming
        r = w.run()
        wait_for(lambda: not w._busy and io_idle("scope") and fake.cmds[-1:] == [":STOP"], 3)    # the scope stopped again
        del sc.scope.wait_armed
        st = w.link.status()
        check(not r and st["running"] == "0" and not w._busy
              and said(lambda m, t: "Run cancelled before RUN: stopped while it was being prepared" in m)
              and any(c in (":SINGle", ":RUN") for c in fake.cmds[n0:]) and fake.cmds[-1] == ":STOP",
              f"Stop while the scope arms (the window live): RUN not sent, the scope stopped again ({fake.cmds[n0:][-3:]})")
        sc.scope.wait_armed = lambda timeout_s=1.0: (time.sleep(0.6), real_wait(timeout_s))[1]
        logged.clear()
        QtCore.QTimer.singleShot(150, lambda: (w.toggle_connect(), w.toggle_connect()))    # Disconnect, Connect
        r = w.run()
        wait_for(lambda: w.link.connected and not w._busy and io_idle("scope"), 3)
        del sc.scope.wait_armed
        st = w.link.status()
        check(not r and w.link.connected and st["running"] == "0" and said(lambda m, t: "connected again meanwhile" in m),
              "Disconnect and Connect while the scope arms: RUN is not sent on the new connection")
        # --- a dialog opened while the scope arms holds that wait up (nested event loops end last-in first-out): the
        #     Run is cancelled instead of sending RUN whenever the dialog is closed
        def open_modal():
            box = QtWidgets.QDialog(w)
            QtCore.QTimer.singleShot(2000, box.accept)
            box.exec()
        sc.scope.wait_armed = lambda timeout_s=1.0: (time.sleep(0.3), real_wait(timeout_s))[1]
        logged.clear()
        n0 = len(fake.cmds)
        QtCore.QTimer.singleShot(100, open_modal)
        t = time.monotonic()
        r = w.run()
        t_run = time.monotonic() - t
        wait_for(lambda: not w._busy and io_idle("scope") and fake.cmds[-1:] == [":STOP"], 3)
        del sc.scope.wait_armed
        st = w.link.status()
        check(not r and t_run > 1.5 and st["running"] == "0" and not w.running
              and said(lambda m, t: "Run cancelled before RUN: held up" in m and "a dialog was open" in m)
              and any(c in (":SINGle", ":RUN") for c in fake.cmds[n0:]) and fake.cmds[-1] == ":STOP",
              f"a dialog open for 2 s while the scope armed: RUN not sent after it closed ({t_run:.1f} s), the scope stopped again")
        # --- an experiment's next program starts outside the 100 ms tick: while its scope arms, the polls and the live
        #     display go on, and a FAULT read then keeps its RUN from going out
        et = w.exp_tab
        et.items = [core.ExperimentItem(fa, "2")]
        et.settle.setText("0.2 s")
        et.refresh()
        w.btn_oe.setChecked(True)
        w.toggle_oe()
        arms, span, ticks, off_at = [], {}, [], []
        def slow_second_arm(timeout_s=1.0):
            arms.append(time.monotonic())
            if len(arms) == 2:                       # the second program: a slow scope, and the Pico reports a FAULT meanwhile
                with w.link.lock:
                    w.link.events.append("FAULT test fault while the scope arms")
                time.sleep(1.2)
                span["arm"] = (arms[-1], time.monotonic())
            return real_wait(timeout_s)
        sc.scope.wait_armed = slow_second_arm
        real_rp, real_off = w._request_poll, w._rf_off_after
        w._request_poll = lambda: (ticks.append(time.monotonic()), real_rp())[1]           # each tick while connected
        w._rf_off_after = lambda why: (off_at.append(time.monotonic()), real_off(why))[1]
        w.show_tab("experiment")
        settle()
        logged.clear()
        if check(w.btn_oe.isChecked(), "outputs on for the experiment (no question box)"):
            w.exp_start()
            wait_for(lambda: "arm" in span and not w.exp["active"] and not w._busy, 20)
        del sc.scope.wait_armed, w._request_poll, w._rf_off_after
        a, b = span.get("arm", (0, 0))
        n_ticks = sum(1 for x in ticks if a < x < b)
        check(len(arms) == 2 and n_ticks >= 5,
              f"the experiment's second program waits for the scope to arm with the 100 ms tick going ({n_ticks} ticks in {b - a:.1f} s)")
        n_runs = sum(1 for m, t in logged if m.startswith("run Pulse sequence"))
        check(off_at and a < off_at[0] < b and said(lambda m, t: t == "fault" and "test fault while the scope arms" in m)
              and not w.exp["active"] and n_runs == 1 and said(lambda m, t: m.startswith("Run cancelled before RUN"))
              and w.link.status()["running"] == "0",
              f"a FAULT read while the second program's scope arms is acted on at once ({(off_at[0] - a) if off_at else -1:.2f} s "
              f"into the wait): its RUN is not sent ({n_runs} RUN in all), the experiment stops")
        launched = []
        w.exp_launch = lambda: launched.append(w.exp["phase"])
        w.exp.update(active=True, i=0, rep_left=1, phase="settle", t_next=0.0, done=0, settle=0.0, items=[(0, fa, 1, None, "")],
                     per_item=[(8.0, 1)], t_start=time.monotonic(), t_end=None)
        wait_for(lambda: launched, 1)
        first = list(launched)
        w.exp.update(phase="settle", t_next=0.0)
        w._tick()                                    # hands the next launch to a single-shot timer ...
        w.exp["phase"] = "running"                   # ... but a program has started meanwhile (a new experiment's first)
        pump(0.3)                                    # nothing may start: a fixed wait
        w.exp.update(active=False, phase="idle")
        del w.exp_launch
        w.update_buttons()
        check(first == ["launching"] and launched == ["launching"],
              f"the tick hands an experiment's next program to its own single-shot timer, which starts nothing once another "
              f"program has started: {launched}")
        w.show_tab("sequence")
        settle()
        sc.dir.setText(dir0)
        sc.auto.setChecked(False)
        sc.toggle_connect()
        sg.disconnect()
        check(not sc.scope.connected and not sg.gen.connected, "scope and HP 8656B disconnected again")

        # --- a device thread told to stop but still in its job (Quit ran out of time) is not replaced while it runs, so
        #     two threads never drive one device: a new job is cancelled, the running one still gets its own result
        wk, gate, res = w.io("scope"), threading.Event(), []
        wk.submit(gate.wait, 5, then=lambda r, ex: res.append(("first", r, ex)))
        wait_for(lambda: wk._jobs.empty(), 2)       # the thread has taken the job: it is in it
        stopped = w.stop_workers(0.2)
        same = w.io("scope") is wk
        w.io("scope").submit(time.time, then=lambda r, ex: res.append(("second", r, ex)))
        wait_for(lambda: res, 2)                    # the new job cancelled (from the event loop) while the first still runs
        gate.set()
        wait_for(lambda: len(res) == 2 and wk.isFinished(), 3)
        wk2 = w.io("scope")
        check(not stopped and same and [x[0] for x in res] == ["second", "first"] and isinstance(res[0][2], gui.IOCancelled)
              and res[1][1:] == (True, None) and wk2 is not wk and wk2.isRunning() and wk not in gui._IO_WORKERS,
              f"a stopped device thread still in its job is not replaced: a new job is cancelled, the running one ends "
              f"with its own result, and only then does a new thread start ({[(x[0], x[2]) for x in res]})")
        # --- the device threads end cleanly and start again when needed; lines from another thread are handed over
        threads = list(w._workers.values())
        ok = w.stop_workers(5)
        check(ok and threads and not any(t.isRunning() for t in threads) and not w._workers and not gui._IO_WORKERS,
              f"stop_workers ends the device threads ({[t.objectName() for t in threads]})")
        w._last_status = 0
        t = time.monotonic()
        wait_for(lambda: w._last_status > t, 3)
        check("poll" in w._workers and w._workers["poll"].isRunning() and w._last_status > t, "the poll thread starts again on the next tick")
        th = threading.Thread(target=lambda: w.link.log("late reply dropped: OK (test, from another thread)"))
        th.start()
        th.join()
        check(wait_for(lambda: said(lambda m, t: "late reply dropped: OK (test, from another thread)" in m), 3) and all(log_on_gui),
              f"a PicoLink line from another thread is shown by the GUI thread ({len(log_on_gui)} log lines, all on the GUI thread)")
        print("   polls on their own thread under one lock, out-of-date STATUS? not shown, a silent Pico with the window live, "
              "Disconnect mid-poll (a FAULT read then still switches RF off), scope data and arming on the scope's thread (FAULT, Stop "
              "and a dialog meanwhile; an experiment's next program arms with the tick going), threads end and restart")
    finally:
        for obj, attr in ((w.link, "poll_events"), (w.link, "_readline"), (w.link, "background_poll"), (w.link, "status"),
                          (sc.scope, "acquire"), (sc.scope, "wait_armed"), (w, "_request_poll"), (w, "_rf_off_after"),
                          (w, "exp_launch")):
            obj.__dict__.pop(attr, None)
        w._last_status = 0
        del w.log

    print("== Qt GUI: review sweep (no hidden progress bar, repeated log lines, STATUS? without counts, "
          "FAULT during an experiment, CW static levels, experiment list files)")
    logged = []                                    # (text, tag) of every log line from here on
    def rec_log(msg, tag=None, _real=w.log):
        logged.append((msg, tag))
        _real(msg, tag)
    w.log = rec_log
    def said(pred):
        return any(pred(m, t) for m, t in logged)
    mb, fd = QtWidgets.QMessageBox, QtWidgets.QFileDialog
    boxes, answer = [], {"question": mb.StandardButton.No}
    real = {k: getattr(mb, k) for k in ("critical", "warning", "information", "question")}
    for k in real:                                 # modal boxes would block the test: record them (a question gets answer[])
        setattr(mb, k, lambda *a, _k=k, **kw: boxes.append((_k, a[1] if len(a) > 1 else "", a[2] if len(a) > 2 else ""))
                or (answer["question"] if _k == "question" else mb.StandardButton.Ok))
    real_fd = {k: getattr(fd, k) for k in ("getOpenFileName", "getSaveFileName")}
    et, CS = w.exp_tab, gui.ExperimentTab.COL_STATUS
    n_int0 = w.logw.toPlainText().count("internal error")
    try:
        w.show_tab("sequence")
        w.load_setup(seq)
        settle()
        # --- the hidden progress bar is gone (the run's progress is the scan count in the run bar)
        bars = w.findChildren(QtWidgets.QProgressBar)
        check(not hasattr(w, "prog") and bars == [et.live_bar], f"no hidden progress bar is left: {len(bars)} bar(s)")

        # --- a line that repeats straight after itself is counted on the line already there
        doc = w.logw.document()
        def tail(n):
            b, out = doc.lastBlock(), []
            for _ in range(n):
                out.insert(0, b.text())
                b = b.previous()
            return out
        for _ in range(3):
            w.log("sweep: the same line again (test)", "err")
        folded = tail(2)
        w.log("sweep: another line (test)", "dim")
        w.log("sweep: the same line again (test)", "err")
        last = tail(3)
        check(re.search(r"sweep: the same line again \(test\) \(×3 since \d\d:\d\d:\d\d\)$", folded[1])
              and "sweep: the same line again" not in folded[0]
              and last[1].endswith("sweep: another line (test)") and last[2].endswith("sweep: the same line again (test)"),
              f"a repeated line shows once with its count; after another line it starts again: {folded[1][-45:]!r} {last[2][-40:]!r}")

        # --- a STATUS? reply without the scan counts: shown as far as it goes, a finished run's data still handed on
        w._last_status = time.monotonic() + 30        # no background STATUS? meanwhile
        wait_for(lambda: w._poll is None, 2)
        st_real = {k: v for k, v in w.link.status().items() if k not in ("scans", "req")}
        handed = []
        w.scope_tab.on_done = lambda stem, meta=None, then=None: handed.append((stem, (meta or {}).get("scans")))
        w.running, w.run_k, w.run_stem, w.run_meta = True, 1, "sweep", {}
        w.lbl_state.setText("scan 1 / 9")
        base = {"gen": w.link.gen, "asked": True, "error": None, "epoch": w.link.epoch, "busy": False}
        still = lbl = raised = None
        try:                                       # called directly (no excepthook): an error would end the test here
            w._on_poll(dict(base, events=[], status=dict(st_real, running="1")), None)
            still, lbl = w.running, w.lbl_state.text()
            w._on_poll(dict(base, events=["DONE 3"], status=dict(st_real, running="0", scans="x")), None)
        except Exception as ex:
            raised = ex
        del w.scope_tab.on_done
        w._last_status = 0
        check(raised is None and still and lbl == "scan 1 / 9" and not w.running and handed == [("sweep", 3)]
              and w.logw.toPlainText().count("internal error") == n_int0,
              f"STATUS? without (or with a bad) scan count: no error, the run's end and its data handed on: {handed} {raised!r}")

        # --- the pause between programs: a bare number is seconds, a negative one is refused
        et.items = [core.ExperimentItem(fa, "3")]
        et.settle.setText("-2")
        et.refresh()
        w.btn_oe.setChecked(True)
        w.toggle_oe()
        w.show_tab("experiment")
        settle()
        logged.clear()
        w.exp_start()
        check(not w.exp["active"] and said(lambda m, t: t == "err" and m.startswith("experiment: pause between programs")
                                           and "negative" in m), "a negative pause between programs is refused")
        # --- a FAULT while an experiment pauses between programs stops the experiment
        et.settle.setText("5")
        w.exp_start()
        check(w.exp["settle"] == 5.0, f"a bare pause of 5 is 5 s, not 5 µs: {w.exp.get('settle')}")
        check(wait_for(lambda: w.exp["active"] and w.exp["phase"] == "settle" and w.exp["done"] == 1, 5),
              "experiment: its first program done, pausing")
        with w.link.lock:                          # as if the Pico had sent it: the next poll hands it out
            w.link.events.append("FAULT firmware error RuntimeError: test during the experiment's pause")
        wait_for(lambda: not w.exp["active"] and et.table.item(0, CS).text() == "stopped: timing Pico FAULT", 3)
        check(not w.exp["active"] and et.table.item(0, CS).text() == "stopped: timing Pico FAULT"
              and said(lambda m, t: t == "fault" and "test during the experiment's pause" in m)
              and said(lambda m, t: m == "experiment stopped after 1 program run(s): timing Pico FAULT"),
              f"a FAULT during an experiment stops it: {et.table.item(0, CS).text()}")
        w.btn_oe.setChecked(False)
        w.toggle_oe()

        # --- static levels with TX or a phase gate (CW RF): asked first; No sends nothing, Yes sends the pattern
        w.show_tab("manual")
        settle()
        rf_btn = next(b for o, b in zip(gui.OUT, w.manual.static) if (1 << o.gpio) & core.RF_MASK)
        rf_btn.setChecked(True)
        pat, sets, real_ss = w.manual.static_pattern(), [], w.link.set_static
        w.link.set_static = lambda p: sets.append(p) or real_ss(p)
        boxes.clear()
        answer["question"] = mb.StandardButton.No
        w.apply_static()
        sent_on_no = list(sets)
        answer["question"] = mb.StandardButton.Yes
        w.apply_static()
        rf_btn.setChecked(False)
        w.static_all_low()
        del w.link.set_static
        answer["question"] = mb.StandardButton.No
        check([b[0] for b in boxes] == ["question", "question"] and "CW RF" in boxes[0][2] and sent_on_no == []
              and sets == [pat, 0], f"CW static levels: asked each time; No sends nothing, Yes sends them (then all low): {sets}")

        # --- an experiment list saved and opened again
        lst = os.path.join(RUN, "sweep.exp.json")
        et.items = [core.ExperimentItem(fa, "2"), core.ExperimentItem(fb, "1")]
        et.settle.setText("0.7 s")
        et.refresh()
        boxes.clear()
        fd.getSaveFileName = lambda *a, **k: (lst, "")
        et.save_list()
        et.items = []
        et.settle.setText("1 s")
        et.refresh()
        fd.getOpenFileName = lambda *a, **k: (lst, "")
        et.open_list()
        check([(i.path, i.repeat, i.enabled) for i in et.items] == [(fa, "2", True), (fb, "1", True)]
              and et.settle.text() == "0.7 s" and et.table.rowCount() == 2 and not boxes,
              f"an experiment list saved and opened again gives the same files, repeats and pause: {et.items}")
        et.items = []
        et.refresh()

        # --- a list sent with its programs in one folder (PICO Pulse Designer's Collect into folder: bare names),
        # opened with the GUI in another working folder: found beside the list, ready, it runs, and saves back the same
        quick = core.Setup(mode="manual", period="20 ms", period_manual="20 ms", scans="2", scans_manual="2")
        quick.manual[4] = core.ManualChannel(enabled=True, delay="1us", width="2us")
        sent, cwd_dir, here = tempfile.mkdtemp(dir=RUN), tempfile.mkdtemp(dir=RUN), os.getcwd()
        os.makedirs(os.path.join(sent, "more"))
        for p in (os.path.join(sent, "echo.json"), os.path.join(sent, "more", "t2.json"), os.path.join(cwd_dir, "local.json")):
            open(p, "w").write(quick.to_json())
        open(os.path.join(cwd_dir, "echo.json"), "w").write(core.Setup(mode="manual", scans_manual="0").to_json())
        rows = ["echo.json", "more/t2.json", "local.json"]
        lst = os.path.join(sent, "sent.exp.json")
        open(lst, "w").write(json.dumps({"items": [{"path": p, "repeat": "1", "enabled": True} for p in rows],
                                         "settle": "0.1 s"}, indent=2))
        try:
            os.chdir(cwd_dir)                       # a decoy echo.json (Scans 0) here, and local.json that only it has
            boxes.clear()
            fd.getOpenFileName = lambda *a, **k: (lst, "")
            et.open_list()
            check([i.path for i in et.items] == [os.path.join(sent, "echo.json"), os.path.join(sent, "more", "t2.json"),
                                                 "local.json"]
                  and [et.table.item(r, CS).text() for r in range(3)] == ["ready"] * 3 and not boxes,
                  f"bare names beside the list, opened from another working folder: found there (not the decoy), "
                  f"ready; a file only the working folder has still found there: {[i.path for i in et.items]}")
            w.btn_oe.setChecked(True)
            w.toggle_oe()
            w.show_tab("experiment")
            settle()
            logged.clear()
            w.exp_start()
            check(wait_for(lambda: not w.exp["active"], 20) and said(lambda m, t: "experiment finished: 3 program run(s)" in m)
                  and [et.table.item(r, CS).text() for r in range(3)] == ["done"] * 3,
                  f"and it runs: {[m for m, t in logged if 'experiment' in m][-2:]}")
            shot("experiment_sent_folder")
            w.btn_oe.setChecked(False)
            w.toggle_oe()
            fd.getSaveFileName = lambda *a, **k: (os.path.join(sent, "again.exp.json"), "")
            et.save_list()
            saved = json.load(open(os.path.join(sent, "again.exp.json")))
            check([it["path"] for it in saved["items"]] == rows,
                  f"Save list in that folder writes bare names again (local.json, outside it, as it was): {saved['items']}")
        finally:
            os.chdir(here)
        et.items = []
        et.refresh()

        # --- every per-tab setting goes back to its own tab's field (get_setup through core's per-tab table)
        both = core.Setup(mode="sequence", period="5 s", period_manual="7 s", scans="4", scans_manual="6",
                          trigger="external", trigger_manual="internal", att_idle="1+4", att_idle_manual="2+10",
                          siggen={"frequency_mhz": "20.5", "level_dbm": "-12", "rf_on": False},
                          siggen_manual={"frequency_mhz": "30.25", "level_dbm": "-40", "rf_on": False},
                          audio={"i": "1k", "q": "3k", "link": False}, audio_manual={"i": "30k", "q": "10k", "link": False},
                          temp={"setpoint_k": "77.5", "tolerance_k": "0.2", "hold": "10"},
                          temp_manual={"setpoint_k": "300", "tolerance_k": "", "hold": ""})
        w.load_setup(both)
        settle()
        per_tab = list(core._TAB_FIELDS) + list(core._TAB_FIELDS.values())
        back = w.get_setup()
        check({f: getattr(back, f) for f in per_tab} == {f: getattr(both, f) for f in per_tab},
              f"each tab's own period, scans, trigger, idle attenuation, RF, audio and temperature come back in its own fields: "
              f"{[(f, getattr(back, f)) for f in per_tab if getattr(back, f) != getattr(both, f)]}")
        w.load_setup(seq)
        settle()

        # --- a setup file from before the interlock was removed (an "interlock" object in it) opens without a word,
        #     and the next Save… leaves that object out
        old_file = json.loads(seq.to_json())
        old_file["interlock"] = {"mode": "auto"}
        f_old = os.path.join(RUN, "with_interlock_key.json")
        open(f_old, "w").write(json.dumps(old_file))
        fd.getOpenFileName = lambda *a, **k: (f_old, "")
        logged.clear()
        boxes.clear()
        scope_before = w.scope_tab.settings()
        w.open()
        settle()
        check(said(lambda m, t: m == f"opened {f_old}") and not boxes and not said(lambda m, t: t in ("warn", "err"))
              and dataclasses.replace(w.get_setup(), scope={}) == seq and w.scope_tab.settings() == scope_before
              and "interlock" not in json.loads(w.get_setup().to_json()),
              f"an older file with an 'interlock' object opens as it was, without a message; saved again it has none: "
              f"{[m for m, t in logged]}")
        print("   no hidden progress bar, repeated log lines folded, STATUS? without counts, a FAULT during an experiment, "
              "CW static levels asked, experiment list round trip, per-tab fields of get_setup, an older file with an "
              "'interlock' object")
    finally:
        for k, f in real.items():
            setattr(mb, k, f)
        for k, f in real_fd.items():
            setattr(fd, k, f)
        for obj, attr in ((w.scope_tab, "on_done"), (w.link, "set_static")):
            obj.__dict__.pop(attr, None)
        w._last_status = 0
        del w.log

    print("== Qt GUI: receiver attenuators: Apply and Run send RXATT, the Pico readback, firmware without RXATT")
    logged = []
    def rec_log(msg, tag=None, _real=w.log):
        logged.append((msg, tag))
        _real(msg, tag)
    w.log = rec_log
    def said(pred):
        return any(pred(m, t) for m, t in logged)
    sent = []                                      # the timing Pico's commands, as they go out
    def rec_cmd(line, *a, _real=w.link.cmd, **k):
        sent.append(line)
        return _real(line, *a, **k)
    w.link.cmd = rec_cmd
    oldfw = None
    try:
        wait_for(lambda: not w.running, 10)
        quick = core.Setup(mode="manual", period_manual="20 ms", scans_manual="3", rx_att_manual="5+10", rx_att="20")
        quick.manual[4] = core.ManualChannel(enabled=True, delay="10us", width="5us")
        w.load_setup(quick)
        settle()
        ms, ss = w.manual.settings, w.seq.settings
        check(all([t.rx_att.itemText(i) for i in range(t.rx_att.count())] == gui.ATT_LABELS and len(gui.ATT_LABELS) == 64
                  and not t.btn_rx.isHidden() and not t.rx_lbl.isHidden() and t.rx_lbl.width() > 0
                  for t in (ms, ss)),
              "both program tabs have the receiver attenuation dropdown (64 settings), its Apply and the Pico readback")
        sent.clear()
        ms.btn_rx.click()
        d = json.load(open(dump))
        check(sent == ["RXATT 18"] and w.rxatt_pico == 0x18 and d["rxatt"] == 0x18 and d["audio"] == w.audio_pico
              and ms.rx_lbl.text() == "15 dB (5+10)" and "1a7f1a" in ms.rx_lbl.styleSheet()
              and said(lambda m, t: t == "ok" and m == "receiver attenuation set: 15 dB (5+10)"),
              f"Manual Apply sends RXATT 18; the emulator holds it, the audio byte is kept; readback in green: {sent} {ms.rx_lbl.text()!r}")
        check(ss.rx_lbl.text() == "15 dB (5+10)   (differs: Apply, or Run applies it)" and "b36b00" in ss.rx_lbl.styleSheet(),
              f"the Sequence tab (20 dB) shows the Pico's value as different: {ss.rx_lbl.text()!r}")
        set_text_quiet = gui.set_text_quiet
        set_text_quiet(ms.rx_att, core.rx_att_label(0x03))
        settle()
        run_cmd = f"RUN {w.comp.passes}"
        sent.clear()
        check(w.run(), "Manual run started")
        d = json.load(open(dump))
        check("RXATT 03" in sent and run_cmd in sent and sent.index("RXATT 03") < sent.index(run_cmd)
              and w.rxatt_pico == 0x03 and d["rxatt"] == 0x03 and d["audio"] == w.audio_pico,
              f"Run sends the tab's receiver attenuation (it differed) before RUN: {sent}")
        check(wait_for(lambda: not w.running, 5), "Manual run finished")
        sent.clear()
        check(w.run() and not any(c.startswith("RXATT") for c in sent), f"a second Run with the same value sends no RXATT: {sent}")
        wait_for(lambda: not w.running, 5)

        # firmware before 3.5: no rxatt= in STATUS?, ERR unknown command RXATT
        src = open(TIMING_FW, encoding="utf-8").read()
        old = (src.replace('    if c == "RXATT":\n        return write_rxatt(int(p[1], 16))\n', "")
                  .replace(' rxatt=%02x" % (', '" % (').replace(", audio, rxatt)", ", audio)"))
        check(old != src and 'c == "RXATT"' not in old and "audio=%02x rxatt=%02x" not in old and ", audio, rxatt)" not in old,
              "a firmware 3.4 stand-in (no RXATT command, no rxatt= in STATUS?) made from firmware/main.py")
        old_path = os.path.join(RUN, "fw_no_rxatt.py")
        open(old_path, "w", encoding="utf-8").write(old)
        oldfw = FirmwareProcess(old_path, RUN, name="fw_no_rxatt").start()
        w.toggle_connect()                                   # Disconnect from the current emulator
        check(w.rxatt_ok is None and ms.rx_lbl.text() == "Pico: not connected", f"disconnected: {ms.rx_lbl.text()!r}")
        check(w._connect(oldfw.port, quiet=True) and w.rxatt_ok is False and w.rxatt_pico is None
              and all(t.rx_lbl.text() == "not supported" and "not supported by this firmware" in t.rx_lbl.toolTip()
                      and "b36b00" in t.rx_lbl.styleSheet() for t in (ms, ss)),
              f"older firmware (STATUS? without rxatt=): both readbacks say not supported: {ms.rx_lbl.text()!r}")
        logged.clear()
        sent.clear()
        ms.btn_rx.click()
        check(sent == ["RXATT 03"] and w.link.connected and w.rxatt_ok is False
              and said(lambda m, t: t == "warn" and m.startswith("receiver attenuator: not supported by this firmware"))
              and not said(lambda m, t: t == "err"),
              f"Apply on older firmware: its ERR is shown as not supported, no error, the link stays: {logged}")
        logged.clear()
        sent.clear()
        check(w.run() and run_cmd in sent and not any(c.startswith("RXATT") for c in sent)
              and said(lambda m, t: t == "warn" and "not supported by this firmware" in m and "3 dB (1+2)" in m),
              f"Run on older firmware starts without RXATT and says the receiver setting is missing: {sent}")
        check(wait_for(lambda: not w.running, 5), "that run finished")
        w.rxatt_ok = None                                    # not known yet: Run tries RXATT, the ERR must not fail the Run
        logged.clear()
        sent.clear()
        check(w.run() and "RXATT 03" in sent and sent.index("RXATT 03") < sent.index(run_cmd) and w.rxatt_ok is False and not said(lambda m, t: t == "err")
              and said(lambda m, t: t == "warn" and m.startswith("receiver attenuator: not supported by this firmware")),
              f"older firmware's ERR to RXATT during Run: logged as not supported, the Run goes on: {sent}")
        check(wait_for(lambda: not w.running, 5), "and finished")
        w.toggle_connect()
        check(w._connect(fw.port, quiet=True) and wait_for(lambda: w.rxatt_ok is True, 3) and w.rxatt_pico == 0x03
              and ms.rx_lbl.text() == "3 dB (1+2)", f"back on firmware 3.5: supported again, rxatt=03 read: {ms.rx_lbl.text()!r}")
        print("   both tabs: dropdown + Apply + readback; Apply / Run send RXATT, the second Run none; firmware without RXATT: "
              "'not supported', Run goes on")
    finally:
        w.link.__dict__.pop("cmd", None)
        del w.log
        if oldfw is not None:
            oldfw.stop()
        if not w.link.connected:
            w._connect(fw.port, quiet=True)

    print("== Qt GUI: Combined Rx board warnings (Kirchhoff, OD-32 / OD-11): gate lead before TX, TRIG after RX, mirror zones")
    keep, tab0 = w.get_setup(), w.tab()
    try:
        S = core.Step
        def rx_prog(steps):
            """Load a one-scan Pulse-sequence program (F 17.5 MHz) and return its compile as the window shows it."""
            w.load_setup(core.Setup(mode="sequence", period="1 ms", scans="1", steps=steps,
                                    siggen={"frequency_mhz": "17.5", "level_dbm": "-30", "rf_on": False}))
            w.show_tab("sequence")
            settle()
            return w.comp
        acq = lambda on, **k: S(**{**dict(label="acq", after="START", delay="1us", duration="100us", phase="-", on=on), **k})
        rf = lambda delay: S(label="p90", after="prev", delay=delay, duration="10us", phase="0")
        c = rx_prog([acq(["RX"]), rf("100ns")])
        check(c.ok and c.warnings[:1] == ["RX goes low only 100 ns before TX opens (t = 101.1 µs): the Rx board's gate "
                                          "closes 130-160 ns after its edge, so take RX low at least 200 ns before transmit"]
              and w.lbl_issue.text().startswith("⚠ RX goes low only 100 ns before TX opens"),
              f"RX dropped 100 ns before the RF pulse: warned under the diagram: {c.warnings}")
        check(w.upload() and "RX goes low only 100 ns before TX opens" in w.logw.toPlainText(),
              "Upload logs the gate-lead warning with the program's other warnings")
        c = rx_prog([acq(["RX"]), rf("0us")])
        check(any(x.startswith("RX goes low just as TX opens (t = 101 µs)") for x in c.warnings),
              f"RX dropped on the very edge TX opens: warned (the compiler sees no overlap there): {c.warnings}")
        c = rx_prog([acq(["RX"]), rf("300ns")])
        check(c.ok and not any("Rx board" in x for x in c.warnings) and w.lbl_issue.text().startswith("✔"),
              f"RX dropped 300 ns before: no warning: {c.warnings} {w.lbl_issue.text()!r}")
        c = rx_prog([rf("1us"), acq(["RX", "TRIG"], after="prev", delay="5us")])
        check(any(x.startswith("TRIG goes high together with RX (t = 16 µs): the Rx board's gate opens 30-40 ns after its "
                               "edge, so start TRIG at least 50 ns later") for x in c.warnings),
              f"RX and TRIG in one step: TRIG warned (the gate opens 30-40 ns late): {c.warnings}")
        trig_at = lambda d: S(label="trig", after="2", edge="start", delay=d, duration="1us", phase="-", on=["TRIG"])
        c = rx_prog([rf("1us"), acq(["RX"], after="prev", delay="5us"), trig_at("40ns")])
        check(any(x.startswith("TRIG goes high only 40 ns after RX (t = 16.04 µs)") for x in c.warnings),
              f"TRIG 40 ns after RX: warned: {c.warnings}")
        c = rx_prog([rf("1us"), acq(["RX"], after="prev", delay="5us"), trig_at("60ns")])
        check(c.ok and not any("Rx board" in x for x in c.warnings), f"TRIG 60 ns after RX: no warning: {c.warnings}")
        # mirror zones of the converter (LO = 160 - F): the tab's HP 8656B box amber in an inner zone, a tooltip for both
        fq, fm = w.seq.settings.freq, w.manual.settings.freq
        amber = lambda e: "#ffe2a8" in e.styleSheet()
        fq.setText("80.02")
        settle()
        inner = ("F = 80.02 MHz is within ±50 kHz of 80 MHz: the Rx converter (LO = 160 - F) folds a mirror of the line into "
                 "the ±100 kHz baseband; move F out of it, or use 4-step phase cycling (0/90/180/270, CYCLOPS) with the "
                 "receiver following it")
        check(amber(fq) and fq.toolTip() == inner and inner in w.comp.warnings and w.lbl_issue.text() == "⚠ " + inner
              and not amber(fm), f"F 80.02 MHz (inner zone): the Sequence tab's box amber, its tooltip and the warning say "
                                 f"why; the Manual tab's box is its own: {w.comp.warnings}")
        fq.setText("80.1")
        settle()
        check(not amber(fq) and "within ±225 kHz of 80 MHz" in fq.toolTip() and w.comp.notes[:1] == [fq.toolTip()]
              and not any("80 MHz" in x for x in w.comp.warnings) and w.lbl_issue.text().startswith("✔"),
              f"F 80.1 MHz (outer zone): information only, a tooltip and the first note, no colour, no warning: "
              f"{w.comp.notes[:1]}")
        fq.setText("106.68")
        settle()
        check(amber(fq) and any(x.startswith("F = 106.68 MHz is within ±33 kHz of 106.667 MHz") for x in w.comp.warnings),
              "F 106.68 MHz: inside the 106.667 MHz zone (±33 kHz)")
        fq.setText("17.5")
        settle()
        check(not amber(fq) and fq.toolTip().startswith("HP 8656B frequency in MHz")
              and not any(x.startswith("F = ") for x in w.comp.warnings + w.comp.notes),
              "F 17.5 MHz: no zone, the plain tooltip")
        fm.setText("120.01")
        w.show_tab("manual")
        settle()
        check(amber(fm) and w.comp.mode == "manual" and any("within ±25 kHz of 120 MHz" in x for x in w.comp.warnings),
              f"the Manual tab's own F (120.01 MHz) is checked when it runs: {w.comp.warnings}")
        w.load_setup(core.Setup(mode="sequence", siggen={"frequency_mhz": "79.97", "level_dbm": "0", "rf_on": False}))
        check(amber(w.seq.settings.freq) and not amber(fm), "a setup opened with F in a zone marks its box at once (set "
                                                           "without edit signals); the Manual box follows its own F")
        print("   RX low < 200 ns before TX (and on the same edge) warned, 300 ns not; TRIG < 50 ns after RX warned, 60 ns "
              "not; Upload logs it; F in an inner zone: box amber + warning, outer zone: tooltip + note; per tab")
    finally:
        w.load_setup(keep)
        w.show_tab(tab0)
        settle()

    print("== Qt GUI: LTC-20 temperature controller on the HP 8656B's GPIB bus; Experiment rows with a temperature, lists as rows")
    import types
    logged = []                                    # (text, tag) of every log line from here on
    def rec_log(msg, tag=None, _real=w.log):
        logged.append((msg, tag))
        _real(msg, tag)
    w.log = rec_log
    def said(pred):
        return any(pred(m, t) for m, t in logged)
    mb = QtWidgets.QMessageBox
    boxes, real = [], {k: getattr(mb, k) for k in ("critical", "warning", "information", "question")}
    for k in real:                                 # modal boxes would block the test: record them (a question gets No)
        setattr(mb, k, lambda *a, _k=k, **kw: boxes.append((_k, a[1] if len(a) > 1 else "", a[2] if len(a) > 2 else ""))
                or (mb.StandardButton.No if _k == "question" else mb.StandardButton.Ok))

    class NIErr(IOError):                          # ni_usb_hs.GpibError
        def __init__(self, msg, code=None, ibsta=None):
            super().__init__(msg)
            self.code, self.ibsta = code, ibsta

    class NITimeout(NIErr):                        # ni_usb_hs.GpibTimeout
        pass
    bus = {}

    class LtcNI:                                   # an NI GPIB-USB-HS with the HP 8656B at 7 and an LTC-20 (FakeLTC20) at 15
        def __init__(self, serial=None, pad=0, trace=None):
            self.pad, self.ibsta, self.info, self.ren_state = pad, 0, {}, False
            self.ltc = gui.ltc20.FakeLTC20(address=15, t0=295.0, tau_s=0.3)
            self.hp, self.reply, self.fail, self.mute = [], None, None, False
            bus["ni"] = self

        def open(self, ifc=True):
            self.ibsta, self.info = 0x0030, {"usb_serial": "01C3FC19"}
            return self.info

        def remote_enable(self, on):
            self.ren_state = on
            return self.ibsta

        def device_write(self, pad, data, eoi=True, timeout_s=1.0):
            if self.fail:
                raise self.fail
            cmd = data.decode().strip()
            if pad == 7:
                self.hp.append(cmd)
            elif pad != self.ltc.address:
                raise NIErr("write: no listener", 8)
            elif "?" in cmd:
                self.reply = None if self.mute else self.ltc.bus_query(pad, cmd)
            else:
                self.ltc.bus_write(pad, cmd)
            return len(data)

        def device_read(self, pad, maxlen=4096, timeout_s=1.0):
            if self.fail:
                raise self.fail
            r, self.reply = self.reply, None
            if r is None:
                raise NITimeout("read timeout", 10)
            return r.encode(), True

        def close(self):
            self.ren_state = False
    sg, tp, et = w.siggen, w.temp, w.exp_tab
    CS, CT, CE = gui.ExperimentTab.COL_STATUS, gui.ExperimentTab.COL_T, gui.ExperimentTab.COL_EQ
    ni_env = os.environ.pop("PPG_NO_VISA", None)  # the fakes are used even when the caller set PPG_NO_VISA
    saved_ni, gap0, sgap0, oe0 = sys.modules.get("ni_usb_hs"), gui.ltc20.GAP_S, gui.ltc20.SET_GAP_S, w.btn_oe.isChecked()
    sys.modules["ni_usb_hs"] = types.SimpleNamespace(GpibUsbHs=LtcNI, GpibError=NIErr, GpibTimeout=NITimeout, CIC=0x20,
                                                     find_adapters=lambda: ["01C3FC19"])
    gui.ltc20.GAP_S = gui.ltc20.SET_GAP_S = 0.01
    tp.POLL_S = 0.2
    settle0 = et.settle.text()
    et.settle.setText("0.1 s")
    try:
        check(tp.title() == "Temperature: Conductus LTC-20" and tp.btn_conn.text() == "Connect" and not tp.btn_set.isEnabled()
              and tp.read.text() == "—" and tp.band.text() == "0.1" and tp.addr.text() == "15",
              "the LTC-20 panel on the Experiment tab: not connected, address 15, tolerance 0.1 K")
        tp.toggle_connect()
        check(not tp.connected and boxes[-1:] and boxes[-1][0] == "critical" and "HP 8656B panel first" in boxes[-1][2],
              f"LTC-20 Connect without the GPIB adapter: a box says to connect the HP 8656B panel first: {boxes[-1:]}")
        sg.adapter.setCurrentIndex([b for _, b in sg.ADAPTERS].index("ni_usb"))
        sg.addr.setText("7")
        sg.toggle_connect()
        ni = bus["ni"]
        tp.toggle_connect()
        check(sg.gen.connected and tp.connected and tp.btn_conn.text() == "Disconnect" and tp.lbl.text() == "connected, addr 15"
              and "Conductus LTC-20" in tp.lbl.toolTip() and ni.ltc.got[:1] == ["*IDN?;"]
              and said(lambda m, t: t == "ok" and m.startswith("LTC-20: connected at GPIB address 15: Conductus LTC-20")),
              f"LTC-20 Connect on the 8656B's adapter: *IDN? answered: '{tp.lbl.text()}' {ni.ltc.got[:2]}")
        check(wait_for(lambda: tp.reading() is not None and tp.read.text() == "295.000 K" and "MONITOR" in tp.info.text(), 5),
              f"the reading polled on the 'temp' thread and shown: '{tp.read.text()}' '{tp.info.text()}'")
        check(sg.apply_values("10", "-30") and ni.hp[-2:] == ["FR 10 MZ", "AP -30 DM"],
              f"the 8656B still gets its commands at address 7 between the LTC-20's polls: {ni.hp[-2:]}")
        for bad, why in (("abc", "not a number"), ("5000", "outside 1 - 400 K")):
            tp.sp.setText(bad)
            tp.set_by_hand()
            check(said(lambda m, t, why=why: t == "err" and m.startswith("LTC-20:") and why in m), f"set point {bad!r} refused")
        tp.sp.setText("80")
        tp.set_by_hand()
        check(wait_for(lambda: ni.ltc.sp == 80.0 and ni.ltc.istate == 1 and said(lambda m, t: m == "LTC-20: set point 80.000 K")
                       and tp.reading() is not None and abs(tp.reading()[0] - 80) < 0.2 and "CONTROL" in tp.info.text(), 8)
              and "SETP1,80.000;" in ni.ltc.got and "SCONT;" in ni.ltc.got,
              f"Set: SETP1,80.000, read back, CONTROL on; the reading follows: '{tp.read.text()}' '{tp.info.text()}'")
        meta = tp.meta()
        check(meta.get("setpoint_K") == "80.000" and abs(float(meta["temperature_K"]) - 80) < 0.2
              and set(tp.meta(end=True)) == {"temperature_end_K"}, f"the data file header gets the temperature: {meta}")

        # --- the Experiment table: T (K) and Equilibrate, checked as typed; a list as one row
        fast = core.Setup(mode="manual", period="20 ms", period_manual="20 ms", scans="2", scans_manual="2")
        fast.manual[4] = core.ManualChannel(enabled=True, delay="1us", width="2us")
        tdir = tempfile.mkdtemp(dir=RUN)
        f1, f2, inner = (os.path.join(tdir, n) for n in ("t1.json", "t2.json", "inner.exp.json"))
        for p in (f1, f2):
            open(p, "w").write(fast.to_json())
        open(inner, "w").write(core.Experiment(items=[core.ExperimentItem("t1.json", "1"),     # relative: its own folder
                                                      core.ExperimentItem("t2.json", "2")]).to_json())
        et.items = [core.ExperimentItem(inner, "1"), core.ExperimentItem(f1, "1")]
        et.refresh()
        check(et.table.item(0, et.COL_MODE).text() == "List" and et.table.item(0, et.COLS.index("Scans")).text() == "2 files"
              and [et.table.item(r, CS).text() for r in range(2)] == ["ready", "ready"]
              and "t2.json  ×2" in et.table.item(0, et.COL_MODE).toolTip(),
              f"a list as a row: 'List', its files counted and checked: {et.table.item(0, et.COLS.index('Scans')).text()}")
        for bad in ("5000", "abc", "-4"):
            et.table.item(0, CT).setText(bad)
        et.table.item(0, CE).setText("x")
        check(et.items[0].temperature == "" == et.table.item(0, CT).text() and et.items[0].equilibrate == ""
              and said(lambda m, t: t == "err" and "outside 1 - 400 K" in m), "T (K) and Equilibrate refuse bad values (the old one comes back)")
        et.table.item(0, CT).setText("100")
        et.table.item(0, CE).setText("0.5 s")
        tp.band.setText("0.5")
        check(et.items[0].temperature == "100" and et.items[0].equilibrate == "0.5 s" and et.get().t_band == "0.5",
              "T (K) 100, Equilibrate 0.5 s, tolerance 0.5 K taken")
        et.items[1].equilibrate = "1"
        w.exp_start()
        check(not w.exp["active"] and said(lambda m, t: "an Equilibrate time or a tolerance needs a temperature in T (K)" in m),
              "Equilibrate without a temperature: the experiment does not start")
        et.items[1].equilibrate = ""
        tp.disconnect()
        check(not tp.connected and ni.ltc.got[-1] == "SLLOCK0;" and tp.lbl.text() == "not connected",
              f"LTC-20 Disconnect frees its front panel (SLLOCK0): {ni.ltc.got[-1:]}")
        w.exp_start()
        check(not w.exp["active"] and said(lambda m, t: "rows or files set a temperature: connect the LTC-20 first" in m),
              "rows with a temperature and no LTC-20: the experiment does not start")
        tp.toggle_connect()
        check(tp.connected and wait_for(lambda: tp.reading() is not None, 5), "LTC-20 connected again")

        # --- the run: the row's temperature first (set, reached, held), then its list's files, then the next row
        if not w.btn_oe.isChecked():
            w.btn_oe.setChecked(True)
            w.toggle_oe()
        w.show_tab("experiment")
        settle()
        logged.clear()
        w.exp_start()
        check(wait_for(lambda: w.exp["phase"] == "temp" and "→ 100" in et.live["temp"].text(), 3)
              and et.table.item(0, CS).text() in ("setting 100 K", "to 100 K", "equilibrating")
              and not tp.btn_set.isEnabled() and not tp.band.isEnabled(),
              f"the row's temperature comes first (Set by hand and the tolerance wait): '{et.table.item(0, CS).text()}', "
              f"live '{et.live['temp'].text()}'")
        shot("experiment_temperature")
        check(wait_for(lambda: not w.exp["active"], 40) and said(lambda m, t: "experiment finished: 4 program run(s)" in m)
              and tp.btn_set.isEnabled() and tp.band.isEnabled(),
              f"the experiment ran: list (t1 once, t2 twice) at 100 K, then t1: {[m for m, t in logged if 'experiment' in m][-3:]}")
        order = [m for m, t in logged if m.startswith("experiment: ")]
        steps = ("experiment: row 1: LTC-20 to 100 K, then ", "within ±0.5 K of 100 K: equilibrating",
                 "experiment: equilibrated at 100 K", "experiment: file 1/3 t1.json", "experiment: file 2/3 t2.json",
                 "experiment: file 3/3 t1.json")
        at = [next((i for i, m in enumerate(order) if s in m), -1) for s in steps]
        check(-1 not in at and at == sorted(at) and "SETP1,100.000;" in ni.ltc.got
              and [et.table.item(r, CS).text() for r in range(2)] == ["done", "done"],
              f"set point, within the band, equilibrated, then the list's files and the next row, in that order: {at}")
        check(abs(float(w.run_meta.get("temperature_K", "0")) - 100) < 0.6 and w.run_meta.get("setpoint_K") == "100.000",
              f"each run's data header has the temperature: {w.run_meta}")

        # --- equilibrate: leaving the band starts the time again
        ni.ltc.tau_s, ni.ltc.t = 0, 150.0                # the temperature only moves when the test moves it
        et.items = [core.ExperimentItem(f1, "1", True, "150", "1 s")]
        et.refresh()
        logged.clear()
        w.exp_start()
        check(wait_for(lambda: said(lambda m, t: "within ±0.5 K of 150 K: equilibrating" in m), 5), "at 150 K: equilibrating")
        ni.ltc.t = 160.0
        check(wait_for(lambda: said(lambda m, t: t == "warn" and "160.000 K left ±0.5 K of 150 K" in m), 5)
              and w.exp["phase"] == "temp" and w.exp["t_in_since"] is None, "leaving the band: the equilibrate time starts again")
        ni.ltc.t = 150.2
        check(wait_for(lambda: not w.exp["active"], 15) and said(lambda m, t: "experiment finished: 1 program run(s)" in m)
              and sum(1 for m, t in logged if "equilibrating" in m) == 2, "back in the band: held again for 1 s, then the row ran")

        # --- a program tab's own temperature (run settings): Apply sends it; Run sends it, waits until the reading has
        #     stayed within the band for the hold, then starts; a Run at a temperature already held starts at once
        ms = w.manual.settings
        w.load_setup(fast)
        w.show_tab("manual")
        settle()
        check(wait_for(lambda: ms.t_lbl.text() == "150.20 K" and "sets no temperature" in ms.t_lbl.toolTip(), 3)
              and ms.t_sp.text() == "" and ms.btn_t.text() == "Apply temp." and ms.t_lbl.parent().height() == 19,
              f"the Manual tab's Temperature row (19 px): empty, the LTC-20 reading at its end: '{ms.t_lbl.text()}'")
        ms.t_sp.setText("abc")
        ms.apply_temp()
        check(said(lambda m, t: t == "err" and "set point 'abc' is not a number of K" in m)
              and wait_for(lambda: ms.t_lbl.text() == "not valid" and "is not a number of K" in ms.t_lbl.toolTip(), 2),
              "a bad tab set point is refused")
        ms.t_sp.setText("160")
        ms.t_hold.setText("1 s")
        ms.apply_temp()
        check(wait_for(lambda: ni.ltc.sp == 160.0 and "not at this tab's 160 K" in ms.t_lbl.toolTip()
                       and "b36b00" in ms.t_lbl.styleSheet(), 5),
              f"Apply temp. sends the tab's set point; the reading (150.2 K) shows orange, not there: '{ms.t_lbl.toolTip()}'")
        logged.clear()
        check(w.run() is False and w._twait is not None and wait_for(lambda: w.chips["run"].text() == "WAIT  160 K"
                                                                     and "Run waits for 160 K" in ms.t_lbl.toolTip(), 3)
              and not w.btn_run.isEnabled() and not w.running,
              f"Run with the tab at 160 K: the pulses wait; the RUN chip and the tab say so: '{w.chips['run'].text()}'")
        w.run()
        check(said(lambda m, t: m == "Run is waiting for 160 K: Stop cancels the wait"), "F5 again while it waits: refused, said")
        ni.ltc.t = 160.0
        check(wait_for(lambda: said(lambda m, t: "Run: 160.000 K is within ±0.5 K of 160 K: holding 00:00:01" in m), 5)
              and wait_for(lambda: said(lambda m, t: m.startswith("run Manual: 2 scan(s)")), 6)
              and w._twait is None, "at 160 K and held 1 s: the Run starts by itself")
        check(wait_for(lambda: not w.running, 5), "that run finished")
        logged.clear()
        check(w.run() and w._twait is None and not said(lambda m, t: m.startswith("Run: LTC-20 to")),
              "Run again at a temperature already held: no wait")
        wait_for(lambda: not w.running, 5)
        ms.t_sp.setText("170")
        ms.t_hold.setText("")
        logged.clear()
        check(w.run() is False and w._twait is not None, "Run at 170 K waits")
        w.stop()
        w.paint_header()
        check(w._twait is None and said(lambda m, t: m == "Run: the wait for 170 K cancelled (Stop)") and w.chips["run"].text() == "IDLE"
              and w.btn_run.isEnabled() and wait_for(lambda: ni.ltc.sp == 170.0, 3), "Stop cancels the wait (the set point stays)")
        ms.t_tol.setText("15")                           # the reading (160 K) is within ± 15 K of 170 K
        logged.clear()
        check(wait_for(lambda: "within ± 15 K of this tab's 170 K" in ms.t_lbl.toolTip() and tp.last and tp.last["sp"] == 170.0, 5)
              and w.run() and w._twait is None
              and not said(lambda m, t: m.startswith("Run: LTC-20 to")), f"the tab's own ± 15 K: 160 K counts as there, Run starts at "
              f"once: '{ms.t_lbl.toolTip()}' {w._twait} {list(tp.hist)[-2:]} {[m for m, t in logged][-4:]}")
        wait_for(lambda: not w.running, 5)
        ms.t_tol.setText("")
        tp.disconnect()
        check(w.run() is False and said(lambda m, t: "this tab sets 170 K: connect the LTC-20" in m) and wait_for(
              lambda: ms.t_lbl.text() == "no LTC-20", 2), "Run with a tab temperature and no LTC-20: refused")
        tp.toggle_connect()
        check(wait_for(lambda: tp.reading() is not None, 5), "LTC-20 connected again")
        ms.t_sp.setText("")

        # --- an experiment: a file's own (tab) temperature when its row sets none; a row's T wins; no new wait when the
        #     file's temperature is already the one set
        hot = core.Setup.from_json(fast.to_json())
        hot.temp_manual = {"setpoint_k": "120", "hold": "0.3 s"}
        fh = os.path.join(tdir, "hot.json")
        open(fh, "w").write(hot.to_json())
        ni.ltc.tau_s = 0.3
        et.items = [core.ExperimentItem(fh), core.ExperimentItem(fh, "1", True, "130"), core.ExperimentItem(fh),
                    core.ExperimentItem(fh)]
        et.refresh()
        n_got = len(ni.ltc.got)
        logged.clear()
        w.exp_start()
        check(wait_for(lambda: not w.exp["active"], 40) and said(lambda m, t: "experiment finished: 4 program run(s)" in m),
              "an experiment of four rows of a file with its own temperature")
        temps = [m for m, t in logged if "LTC-20 to" in m]
        sets = [c for c in ni.ltc.got[n_got:] if c.startswith("SETP")]
        check(len(temps) == 3 and "row 1 (hot.json's own temperature): LTC-20 to 120 K" in temps[0]
              and "row 2: LTC-20 to 130 K" in temps[1] and "row 3 (hot.json's own temperature): LTC-20 to 120 K" in temps[2]
              and sets == ["SETP1,120.000;", "SETP1,130.000;", "SETP1,120.000;"] and not said(lambda m, t: m.startswith("Run: LTC-20")),
              f"the file's own 120 K, the row's 130 K over it, 120 K again, then no new wait at 120 K: {temps} {sets}")

        # --- a row's own tolerance: ± 25 K around 170 K takes the frozen 150.2 K as there
        et.items = [core.ExperimentItem(f1, "1", True, "170", "0.3 s", "25")]
        et.refresh()
        logged.clear()
        w.exp_start()
        check(wait_for(lambda: not w.exp["active"], 15) and said(lambda m, t: "within ±25 K of 170 K: equilibrating" in m)
              and said(lambda m, t: "experiment finished: 1 program run(s)" in m) and et.table.item(0, gui.ExperimentTab.COL_TOL).text() == "25",
              "a row's ± (K): its own tolerance, not the default")
        et.table.item(0, gui.ExperimentTab.COL_TOL).setText("-1")
        check(et.items[0].tolerance == "25" and said(lambda m, t: t == "err" and "tolerance '-1' must be above 0 K" in m),
              "a bad ± (K) is refused (the old value comes back)")


        et.items = [core.ExperimentItem(f1, "1", True, "200", "10 s")]
        et.refresh()
        logged.clear()
        w.exp_start()
        check(wait_for(lambda: w.exp["phase"] == "temp" and w.exp["t_sent"], 5), "waiting for 200 K")
        ni.mute = True
        check(wait_for(lambda: not w.exp["active"], 10) and not tp.connected and tp.lbl.text() == "connection lost"
              and said(lambda m, t: t == "err" and m.startswith("LTC-20 link lost: no reply to 3 polls in a row"))
              and et.table.item(0, CS).text() == "stopped: the LTC-20 temperature controller is not connected" and sg.gen.connected,
              f"no reply to 3 polls: the LTC-20 lost, the experiment stopped, the 8656B kept: '{et.table.item(0, CS).text()}'")
        ni.mute = False

        # --- the adapter itself fails during an LTC-20 poll: both instruments are gone
        tp.toggle_connect()
        check(wait_for(lambda: tp.reading() is not None, 5), "LTC-20 connected again")
        ni.fail = OSError(19, "No such device (it may have been disconnected)")
        check(wait_for(lambda: not tp.connected and not sg.gen.connected, 5) and sg.lbl.text() == "connection lost" and sg.rf_unknown
              and said(lambda m, t: t == "err" and m.startswith("HP 8656B: the GPIB adapter failed (LTC-20 exchange)")),
              f"adapter failure under an LTC-20 poll: the 8656B shows 'connection lost', RF unknown; the LTC-20 lost: '{sg.lbl.text()}'")
        sg.rf_unknown = False
        sg._paint()

        # --- HP 8656B Disconnect: the LTC-20 goes first, its front panel freed
        sg.toggle_connect()
        ni = bus["ni"]
        tp.toggle_connect()
        check(tp.connected and wait_for(lambda: tp.reading() is not None, 5), "both connected again")
        sg.toggle_connect()
        check(not tp.connected and not sg.gen.connected and tp.lbl.text() == "not connected" and "SLLOCK0;" in ni.ltc.got[-2:]
              and ni.hp[-1] == "R2", f"HP 8656B Disconnect: the LTC-20 released first, then R2: {ni.ltc.got[-2:]} {ni.hp[-1:]}")
        check(not boxes[1:], f"no other message box: {boxes[1:]}")
        print("   LTC-20 on the NI adapter's bus: Connect (*IDN?), polled reading, Set (SETP, CONTROL); rows with T (K) / "
              "Equilibrate and a list as a row; equilibrate restarts outside the band; lost LTC-20 stops the experiment; "
              "adapter failure; Disconnect frees its front panel")
    finally:
        for k, f in real.items():
            setattr(mb, k, f)
        if w.exp["active"]:
            w.exp_stop("test cleanup")
        if tp.connected:
            tp.disconnect()
        if sg.gen.connected:
            sg.disconnect()
        sg.rf_unknown = False
        sg.adapter.setCurrentIndex(0)
        sg.addr.setText(str(gui.hp8656b.DEFAULT_ADDRESS))
        sg.lbl.setText("not connected")
        del tp.POLL_S
        tp.band.setText("0.1")
        et.settle.setText(settle0)
        gui.ltc20.GAP_S, gui.ltc20.SET_GAP_S = gap0, sgap0
        if saved_ni is None:
            sys.modules.pop("ni_usb_hs", None)
        else:
            sys.modules["ni_usb_hs"] = saved_ni
        if ni_env is not None:
            os.environ["PPG_NO_VISA"] = ni_env
        et.items = []
        et.refresh()
        for t in (w.manual, w.seq):
            t.settings.t_sp.setText("")
            t.settings.t_hold.setText("")
        if w._twait is not None:
            w._temp_wait_cancel("test cleanup")
        if w.btn_oe.isChecked() != oe0:
            w.btn_oe.setChecked(oe0)
            w.toggle_oe()
        del w.log

    print("== Qt GUI: switch-off path (a FAULT and a lost link: RF off; FAULT kinds, Stop, Disconnect, Quit; nothing latched)")
    import re, signal
    from pico_ppg_software import QtGui
    logged = []                                    # (text, tag) of every log line from here on
    def rec_log(msg, tag=None, _real=w.log):
        logged.append((msg, tag))
        _real(msg, tag)
    w.log = rec_log
    def said(pred):
        return any(pred(m, t) for m, t in logged)
    mb, fd = QtWidgets.QMessageBox, QtWidgets.QFileDialog
    boxes, answer = [], {"question": mb.StandardButton.No}
    real = {k: getattr(mb, k) for k in ("critical", "warning", "information", "question")}
    for k in real:                                 # modal boxes would block the test: record them (a question gets answer[])
        setattr(mb, k, lambda *a, _k=k, **kw: boxes.append((_k, a[1] if len(a) > 1 else "", a[2] if len(a) > 2 else ""))
                or (answer["question"] if _k == "question" else mb.StandardButton.Ok))
    real_open_dlg = fd.getOpenFileName
    order = []                                     # (device, command word, timeout) in the order they went out

    class RecGen:                                  # a VISA session to the HP 8656B that records what it is sent
        def __init__(self):
            self.fail = None

        def write(self, cmd):
            if self.fail:
                raise self.fail
            order.append(("hp", cmd, None))

        def close(self):
            pass
    sg = w.siggen
    def hp_connect(rf=False):
        sg.gen._inst, sg.gen.backend, sg.gen.rf_on, sg.rf_unknown = RecGen(), "visa", None, False
        sg._paint()
        if rf:
            sg.btn_rf.setChecked(True)
            sg.toggle_rf()
    real_cmd = w.link.cmd
    def rec_cmd(line, timeout=2.0):
        order.append(("pico", (line.split() or [line])[0], timeout))
        return real_cmd(line, timeout)
    w.link.cmd = rec_cmd
    def sent():
        return [(d, c) for d, c, _ in order if c != "STATUS?"]
    def hold_polls():                              # no background STATUS? now, and none still under way
        w._last_status = time.monotonic() + 30
        wait_for(lambda: w._poll is None, 2)
    def fault(line):                               # as if the timing Pico had sent it: the next poll (100 ms) hands it out
        with w.link.lock:
            w.link.events.append(line)
    n_int0 = w.logw.toPlainText().count("internal error")
    try:
        # --- a FAULT: the generator's RF off at once, nothing sent to the Pico (its firmware has switched its outputs off
        #     itself); every FAULT again; nothing latched
        w.show_tab("sequence")
        w.load_setup(seq)
        settle()
        hp_connect(rf=True)
        w.btn_oe.setChecked(True)
        w.toggle_oe()
        check(sg.rf_on() and w.link.status()["oe"] == "1", "RF on (fake HP 8656B) and outputs on")
        hold_polls()                                # the emulator's own STATUS? would show its outputs on again
        order.clear()
        logged.clear()
        fault("FAULT firmware error RuntimeError: test (first)")
        wait_for(lambda: sent(), 3)
        pump(0.3)                                   # anything else it would send goes out meanwhile (a check that none does)
        check(sent() == [("hp", "R2")] and not sg.rf_on() and not w.btn_oe.isChecked()
              and said(lambda m, t: t == "fault" and m == "FAULT from the timing Pico: firmware error RuntimeError: test (first)")
              and said(lambda m, t: t == "warn" and m == "HP 8656B RF off (timing Pico FAULT)"),
              f"FAULT: logged in red, RF off (R2), the outputs shown off, nothing sent to the Pico: {sent()}")
        order.clear()
        fault("FAULT firmware error RuntimeError: test (second)")
        wait_for(lambda: sent(), 3)
        check(sent() == [("hp", "R2")], f"every FAULT switches RF off again: {sent()}")
        w._last_status = 0
        wait_for(lambda: w.btn_oe.isChecked(), 3)   # STATUS? again: the emulator's outputs are on (its FAULT was the test's)
        order.clear()
        w.btn_oe.setChecked(True)
        w.toggle_oe()
        sg.btn_rf.setChecked(True)
        sg.toggle_rf()
        w.update_buttons()
        check(w.link.status()["oe"] == "1" and ("hp", "R3") in sent() and sg.rf_on() and w.btn_run.isEnabled() and w.btn_oe.isEnabled(),
              f"nothing is latched: the outputs, RF and Run can be switched on again at once, with no Reset: {sent()}")
        sg.btn_rf.setChecked(False)
        sg.toggle_rf()
        w.btn_oe.setChecked(False)
        w.toggle_oe()

        # --- Query PICO: a pasted line break or control character is refused (nothing sent, not kept in the history)
        order.clear()
        logged.clear()
        wrote = []                                  # W lines go out without a reply (write_line), not through cmd
        real_wl = w.link.write_line
        w.link.write_line = lambda line: wrote.append(line) or real_wl(line)
        hist0 = list(w._history)
        for line in ("W 0\nOE 1", "STOP\r\nOE 1", "W 0\rRUN 0", "PING\x03"):      # pasted: the Pico ends a line at CR or LF
            w.cmd.setText(line)
            w.send_command()
        del w.link.write_line
        st = w.link.status()
        check(not sent() and not wrote and st["oe"] == "0" and st["running"] == "0" and w._history == hist0
              and sum(1 for m, t in logged if t == "err" and "one command per line" in m) == 4,
              f"Query PICO: a pasted line break or control character is refused (nothing sent): {sent()} {wrote}")
        order.clear()
        for line in ("OE 1", "OE 0", "SET 0000"):
            w.cmd.setText(line)
            w.send_command()
        check([c for _, c in sent()] == ["OE", "OE", "SET"] and w._history[-1] == "SET 0000" and not w.btn_oe.isChecked(),
              f"Query PICO: the commands go as typed (OE 1 too): {sent()}")

        # --- a lost link while the CW RF question is open: Yes afterwards sends nothing (checked again after the question)
        tx = next(b for o, b in zip(gui.OUT, w.manual.static) if (1 << o.gpio) & core.RF_MASK)
        tx.setChecked(True)
        q_rec = mb.question
        def ask_then_lost(*a, **k):
            boxes.append(("question", "", a[2] if len(a) > 2 else ""))
            w._lost(core.LinkLost("no reply (test: the link went while the CW RF question was open)"))
            return mb.StandardButton.Yes
        mb.question = ask_then_lost
        boxes.clear()
        order.clear()
        logged.clear()
        w.apply_static()
        mb.question = q_rec
        tx.setChecked(False)
        check([b[0] for b in boxes] == ["question"] and ("pico", "SET") not in sent()
              and said(lambda m, t: t == "warn" and m == "connect to the Pico first"),
              f"a lost link while the CW RF question is open: Yes then sends no SET: {sent()}")
        w.toggle_connect()
        wait_for(lambda: w.link.connected, 3)
        check(w.link.connected, "connected again")

        # --- raw HP-IB: R3 / R2 go, and the RF button follows them
        order.clear()
        sg.raw.setText("R3")
        sg.send_raw()
        rf_on_shown = sg.btn_rf.isChecked() and sg.gen.rf_on is True
        sg.raw.setText("AP -20 DM R2")
        sg.send_raw()
        check(sent() == [("hp", "R3"), ("hp", "AP -20 DM R2")] and rf_on_shown and not sg.btn_rf.isChecked(),
              "raw R3 / R2 go, and the RF button follows them")
        check(gui.hp_rf_codes("AM 30 PC R3") == [True] and gui.hp_rf_codes("FR 300 MZ") == [] and gui.hp_rf_codes("FR 3 MZ R2") == [False]
              and gui.hp_rf_codes("XY 5 QQ R3") == [None] and gui.hp_rf_codes("XY R3 R2") == [None, False],
              "hp_rf_codes: R3 after PC is a code, FR 300 MZ holds none, an R3 it cannot place is None")
        sg.raw.setText("AM 30 PC R3")
        sg.send_raw()
        pc_on = sg.btn_rf.isChecked() and sg.gen.rf_on is True
        sg.raw.setText("R2")
        sg.send_raw()
        logged.clear()
        sg.raw.setText("XY 5 QQ R3")
        sg.send_raw()
        w.paint_header()
        check(pc_on and sg.gen.rf_on is None and w.chips["rf"].text() == "RF" and "unknown" in w.chips["rf"].toolTip()
              and said(lambda m, t: t == "warn" and "may have switched RF on" in m),
              f"raw R3 after PC turns the RF button on; an R3 after an unknown code shows RF as unknown ({w.chips['rf'].text()})")
        order.clear()
        sg.toggle_connect()
        check(sent() == [("hp", "R2")] and not sg.gen.connected, f"and Disconnect then sends R2: {sent()}")
        hp_connect()
        sg.raw.setText("R2")
        sg.send_raw()

        # --- firmware from before 2026-10-01 still says intlk= in STATUS?: ignored, nothing is switched off or said
        hold_polls()
        real_status = w.link.status
        w.link.status = lambda timeout=2.0: dict(real_status(timeout), intlk="open")
        order.clear()
        logged.clear()
        w._sync_status()
        del w.link.status
        w._last_status = 0
        check(not sent() and not [m for m, t in logged if t in ("warn", "err", "fault")],
              f"STATUS? with an old firmware's intlk=open is shown as usual: nothing switched off, no message: {sent()} {logged}")
        check("Repeat" in w.exp_inspect(fb, "2x")["status"] and w.exp_inspect(fb)["status"] == "ready",
              "Experiment checks: the Repeat given is checked too")

        # --- a late reply that STATUS? picks up instead of its own: asked again, never taken as the Pico's state
        hold_polls()
        late = ["oe=0"]                             # an OE 0 that timed out (the switch-off's short timeout) answers now
        def late_first(line, timeout=2.0):
            if line == "STATUS?" and late:
                return late.pop()
            return rec_cmd(line, timeout)
        w.link.cmd = late_first
        logged.clear()
        st = w.link.status()
        w.link.cmd = rec_cmd
        retried = {"running", "oe"} <= st.keys() and said(lambda m, t: "late reply dropped: OK oe=0" in m)
        w.btn_oe.setChecked(True)                   # shown on: a reply without running= must not change that
        ignored = w._apply_status({"oe": "0"}) is None and w.btn_oe.isChecked()
        w._sync_status()
        check(retried and ignored and not w.btn_oe.isChecked() and st["oe"] == "0",
              f"STATUS? answered by another command's late reply: dropped and asked again ({sorted(st)[:3]}...); a reply "
              f"without running= / oe= changes nothing")
        w._last_status = 0

        # --- FAULT kinds: an under-run ends the run; a FAULT during an experiment stops it
        w.seq.settings.scans.setText("0")
        wait_for(lambda: not w._debounce.isActive(), 2)     # the edit's recompile (250 ms debounce) has run
        w.btn_oe.setChecked(True)
        w.toggle_oe()
        check(w.run(), "continuous run")
        w._last_status = time.monotonic() + 30      # no STATUS?: the emulator plays on (the FAULTs below are the test's)
        logged.clear()
        fault("FAULT underrun after 7 of 9 passes - outputs disabled")
        wait_for(lambda: not w.running and said(lambda m, t: t == "err" and "ended the run after 14 scan(s) of 18" in m), 3)
        check(not w.running and not w.btn_oe.isChecked()
              and said(lambda m, t: t == "err" and "ended the run after 14 scan(s) of 18" in m),
              "FAULT underrun: the run counted as ended (N of M logged), the outputs shown off")
        w.running = True
        fault("FAULT underrun after 3 of 4 passes - outputs disabled")
        wait_for(lambda: not w.running, 3)
        check(not w.running, "a second FAULT counts the run as ended too")
        w._last_status = 0
        wait_for(lambda: w.running, 3)              # STATUS? again: the emulator's run is still going
        w.stop()
        w.seq.settings.scans.setText(seq.scans)
        wait_for(lambda: not w._debounce.isActive(), 2)     # the edit's recompile (250 ms debounce) has run
        et = w.exp_tab
        et.items = [core.ExperimentItem(fa, "3")]
        et.settle.setText("5 s")
        et.refresh()
        w.btn_oe.setChecked(True)
        w.toggle_oe()
        w.show_tab("experiment")
        settle()
        w.exp_start()
        check(wait_for(lambda: w.running, 3), "experiment: its first program running")
        w._last_status = time.monotonic() + 30      # no STATUS?: the emulator plays on (the FAULT below is the test's)
        fault("FAULT firmware error RuntimeError: test during an experiment's program")
        wait_for(lambda: not w.exp["active"] and not w.running
                 and et.table.item(0, gui.ExperimentTab.COL_STATUS).text() == "stopped: timing Pico FAULT", 3)
        check(not w.exp["active"] and not w.running and et.table.item(0, gui.ExperimentTab.COL_STATUS).text() == "stopped: timing Pico FAULT",
              "FAULT during an experiment: the experiment stops, the run counted as over")
        w._last_status = 0
        w.stop()

        # --- a lost link during an experiment: RF off, the experiment stopped; connected again, Run and RF on work at once
        hp_connect(rf=True)
        w.btn_oe.setChecked(True)
        w.toggle_oe()
        et.items = [core.ExperimentItem(fa, "3")]
        et.settle.setText("5 s")
        et.refresh()
        w.exp_start()
        check(wait_for(lambda: w.exp["active"] and w.exp["phase"] == "settle", 8), "experiment: pausing after its first program")
        order.clear()
        logged.clear()
        w._lost(core.LinkLost("no reply to 'STATUS?' (3 commands in a row): test, during an experiment"))
        check(sent() == [("hp", "R2")] and not sg.rf_on() and not w.exp["active"]
              and et.table.item(0, gui.ExperimentTab.COL_STATUS).text() == "stopped: connection lost"
              and said(lambda m, t: t == "warn" and m == "HP 8656B RF off (timing Pico link lost)"),
              f"a lost link during an experiment: RF off (R2), the experiment stopped: {sent()}")
        w.toggle_connect()
        wait_for(lambda: w.link.connected, 3)
        w.show_tab("sequence")
        settle()
        sg.btn_rf.setChecked(True)
        sg.toggle_rf()
        w.update_buttons()
        check(w.link.connected and w.btn_run.isEnabled() and sg.rf_on(), "connected again: Run and RF on work at once, with no Reset")
        sg.btn_rf.setChecked(False)
        sg.toggle_rf()

        # --- Run: busy flag; Stop or a FAULT during the upload cancel RUN; the uploaded program is the one sent
        w.show_tab("sequence")
        w.load_setup(seq)
        settle()
        w._busy = True
        busy_refused = not w.run() and not w.upload()
        w.recompile()
        deferred = w._debounce.isActive()
        w._busy = False
        w._debounce.stop()
        check(busy_refused and deferred, "while a Run or Upload is under way: Run and Upload refused, recompile put off")
        w.btn_oe.setChecked(True)
        w.toggle_oe()
        real_up = w.link.upload
        def up_then(action):
            def up(comp, progress=None):
                r = real_up(comp, progress)
                action(comp)
                return r
            return up
        logged.clear()
        w.uploaded = None
        w.link.upload = up_then(lambda c: w.stop())             # Esc while the words go out
        r1 = w.run()
        st1 = w.link.status()
        w.uploaded = None
        w.link.upload = up_then(lambda c: w._on_fault("FAULT firmware error RuntimeError: test during the upload"))
        r2 = w.run()
        st2 = w.link.status()
        check(not r1 and not r2 and st1["running"] == "0" and st2["running"] == "0"
              and sum(1 for m, t in logged if "Run cancelled before RUN" in m) == 2, "Stop or a FAULT during the upload: RUN is not sent")
        w.btn_oe.setChecked(True)
        w.toggle_oe()
        other = core.Setup.from_json(seq.to_json())
        other.period = "5 s"
        sent_comp = []
        def swap(c):
            sent_comp.append(c)
            w.comp = w._compile(other)                   # an edit recompiled while the words went out
        w.uploaded = None
        w.link.upload = up_then(swap)
        r3 = w.run()
        del w.link.upload
        check(r3 and w.uploaded == (tuple(sent_comp[0].words), sent_comp[0].idle) and w.uploaded != w._signature(),
              "the uploaded signature is the program actually sent, not one compiled during the upload")
        w.stop()
        w.recompile()

        # --- a FAULT read between an upload's W lines switches RF off at once and ends the upload before COMMIT
        real_tf = w.link.take_faults
        def fault_arrives():                         # the first look between the W lines finds a FAULT and another event
            w.link.take_faults = real_tf
            w.link.events.extend(["FAULT firmware error RuntimeError: test, during the upload", "EVT test (stays for the poll)"])
            return real_tf()
        w.link.take_faults = fault_arrives
        order.clear()
        logged.clear()
        r4 = w.upload()
        w.link.__dict__.pop("take_faults", None)
        check(not r4 and w.uploaded is None and sent()[:2] == [("pico", "CLEAR"), ("hp", "R2")]
              and not [c for d, c in sent()[2:] if d == "pico" and c != "W"]
              and said(lambda m, t: "upload stopped before COMMIT: the timing Pico reported a FAULT" in m)
              and not [e for e in w.link.events if e.startswith("FAULT")] and "EVT test (stays for the poll)" in w.link.events,
              f"a FAULT read during the upload: RF off between the W lines, no COMMIT; the FAULT taken out of the queue, "
              f"the other events left for the poll: {sent()} {r4} {w.link.events}")
        check(w.upload() and w.uploaded == w._signature(), "and the next upload goes through")

        # --- a timing Pico that stops answering (SIGSTOP): lost within seconds, no long stall, RF off at once
        hp_connect(rf=True)
        w.btn_oe.setChecked(True)
        w.toggle_oe()
        t_poll = time.monotonic()
        w._last_status = 0
        wait_for(lambda: w._last_status > t_poll and w._poll is None, 3)    # a fresh STATUS? has come back
        order.clear()
        logged.clear()
        stalls, t0 = [], time.monotonic()
        os.kill(fw.pid, signal.SIGSTOP)
        try:
            while w.link.connected and time.monotonic() - t0 < 8:
                t = time.monotonic()
                app.processEvents(QtCore.QEventLoop.ProcessEventsFlag.AllEvents, 50)
                stalls.append(time.monotonic() - t)
                time.sleep(0.02)
            lost_after = time.monotonic() - t0
        finally:
            os.kill(fw.pid, signal.SIGCONT)
        check(not w.link.connected and lost_after < 4.5 and max(stalls) < 0.6,
              f"a silent timing Pico is declared lost after {lost_after:.1f} s; the longest stall was {max(stalls):.2f} s")
        check(("hp", "R2") in sent() and not sg.rf_on() and "REPL?" in w.lbl_conn.text()
              and said(lambda m, t: t == "err" and m.startswith("connection lost") and "left as it was (outputs on)" in m)
              and said(lambda m, t: t == "warn" and m == "HP 8656B RF off (timing Pico link lost)"),
              f"lost link: RF off at once, logged with what the Pico was left doing: {sent()}")
        check(wait_for(lambda: w.btn_stop.isEnabled() and w.chips["oe"].text() == "TTL ?" and "unknown" in w.btn_oe.text(), 3),
              f"after the lost link: Stop enabled, the outputs shown as unknown ({w.chips['oe'].text()})")
        pump(0.3)                                    # the resumed emulator answers the commands it was sent while stopped
        logged.clear()
        w.stop()                                     # Esc: connects again and switches off there
        wait_for(lambda: w.link.connected and said(lambda m, t: "connecting to the timing Pico again" in m), 3)
        check(w.link.connected and said(lambda m, t: "connecting to the timing Pico again" in m) and w.link.status()["oe"] == "0"
              and said(lambda m, t: t == "warn" and m.startswith("Stop after the lost link: ") and m.endswith("run stopped, outputs off")),
              "Stop after a lost link connects again and switches off there (RF off, STOP, OE 0)")
        calls = []
        def lost_once(line, timeout=2.0):             # this command gets no reply; the Pico would answer the next one
            calls.append(line)
            if len(calls) == 1:
                raise core.LinkLost("no reply to 'PING' (3 commands in a row): test")
            return rec_cmd(line, timeout)
        hold_polls()                                # the first command after this is the PING
        w.link.cmd = lost_once
        logged.clear()
        w.cmd.setText("PING")
        w.send_command()
        w.link.cmd = rec_cmd
        check(not w.link.connected and "REPL?" in w.lbl_conn.text() and not said(lambda m, t: m.startswith("<< ERR")),
              "Query PICO: LinkLost is a lost link, not an ERR line")
        w.toggle_connect()
        wait_for(lambda: w.link.connected, 3)
        w._last_status = 0

        # --- a switch-off that does not get through is not shown as done: the Outputs button can still send OE 0, and
        # a link lost afterwards shows the outputs as unknown; Stop then connects again and switches them off
        w.btn_oe.setChecked(True)
        w.toggle_oe()
        hold_polls()
        def no_reply(*a, timeout=2.0):
            raise core.LinkError("no reply (test: a switch-off that does not get through)")
        w.link.stop = w.link.output_enable = no_reply
        logged.clear()
        done, failed = w._make_safe()
        w.update_buttons()
        kept = w.btn_oe.isChecked() and w.btn_oe.isEnabled() and "TTL ON" in w.btn_oe.text()
        told = failed == ["run stopped", "outputs off"] and said(lambda m, t: t == "err" and m.startswith("outputs off: no reply"))
        del w.link.stop, w.link.output_enable
        w._lost(core.LinkLost("no reply to 'STATUS?' (3 commands in a row): test"))
        check(kept and told and w.pico_left == ["outputs on"] and "unknown" in w.btn_oe.text(),
              f"STOP and OE 0 that do not get through: outputs still shown on (button enabled), then lost: unknown "
              f"({done} / {failed}, {w.pico_left}, {w.btn_oe.text()})")
        order.clear()
        w.stop()                                    # Esc after the lost link: connects again and switches off
        wait_for(lambda: w.link.connected, 3)
        w.pico_left = ["running", "outputs on"]     # as after a connect whose STATUS? has not come back yet
        unconfirmed = w._pico_doing()
        w.pico_left = None
        check(w.link.connected and ("pico", "OE") in sent() and w.link.status()["oe"] == "0" and not w.pico_left
              and unconfirmed == ["running", "outputs on"],
              f"Stop: connected again and switched off, the state known again; what it was left doing counts until confirmed "
              f"({unconfirmed})")
        w._last_status = 0

        # --- a FAULT that a command of this window read, still queued at Disconnect: it switches off all the same
        hold_polls()                                # no poll hands it out first (none is under way, none starts)
        queued_fault = "FAULT firmware error RuntimeError: test, read by a command"
        w.link.events.append(queued_fault)
        order.clear()
        logged.clear()
        w.toggle_connect()
        check(not w.link.connected and ("hp", "R2") in sent()
              and said(lambda m, t: t == "fault" and m == "FAULT from the timing Pico (read as its link closed): " + queued_fault[6:])
              and queued_fault in w.link.stale_events,
              f"Disconnect with a FAULT still queued: logged, RF off, kept as stale: {sent()}")
        w.toggle_connect()
        wait_for(lambda: w.link.connected, 3)
        w._last_status = 0

        # --- Disconnect leaves a run running: its state shows as unknown until connected again
        w.seq.settings.scans.setText("0")
        wait_for(lambda: not w._debounce.isActive(), 2)     # the edit's recompile (250 ms debounce) has run
        w.btn_oe.setChecked(True)
        w.toggle_oe()
        check(w.run(), "continuous run before Disconnect")
        logged.clear()
        w.toggle_connect()
        check(wait_for(lambda: w.chips["run"].text() == "RUN ?" and w.chips["oe"].text() == "TTL ?" and "unknown" in w.btn_oe.text()
                       and not w.btn_stop.isEnabled() and said(lambda m, t: t == "warn" and "left as it was (running, outputs on)" in m), 3),
              f"Disconnect while running: run and outputs shown as unknown, not IDLE / off ({w.chips['run'].text()}, {w.chips['oe'].text()})")
        w.toggle_connect()
        wait_for(lambda: w.running and w.btn_oe.isChecked() and w.chips["run"].text().startswith("RUNNING"), 3)
        check(w.running and w.btn_oe.isChecked() and w.chips["run"].text().startswith("RUNNING"), "connected again: still running (Disconnect left it so)")
        w.stop()
        w.seq.settings.scans.setText(seq.scans)
        wait_for(lambda: not w._debounce.isActive(), 2)     # the edit's recompile (250 ms debounce) has run

        # --- HP 8656B: R2 on Disconnect; a failed R2 shows RF as unknown; any driver error is caught
        hp_connect(rf=True)
        order.clear()
        sg.toggle_connect()
        check(sent() == [("hp", "R2")] and not sg.gen.connected and not sg.rf_unknown and sg.lbl.text() == "not connected",
              f"HP 8656B Disconnect with RF on: R2 first: {sent()}")
        hp_connect(rf=True)
        sg.gen._inst.fail = RuntimeError("VI_ERROR_TMO (-1073807339): timeout expired")
        logged.clear()
        sg.toggle_connect()
        check(wait_for(lambda: not sg.gen.connected and sg.rf_unknown and w.chips["rf"].text() == "RF ?" and sg.btn_rf.text() == "? RF unknown"
                       and said(lambda m, t: t == "fault" and m.startswith("HP 8656B RF OFF FAILED")), 3),
              f"R2 fails on Disconnect: RF OFF FAILED, the RF state shown as unknown ({w.chips['rf'].text()})")
        hp_connect(rf=True)
        sg.gen.rf = lambda on: {}["odd driver failure"]      # not a SigGenError: a last-resort catch, a lost link
        ok = sg.rf_off()
        del sg.gen.rf
        check(ok is False and not sg.gen.connected and sg.rf_unknown and said(lambda m, t: "treated as a lost link" in m),
              "an unexpected error from the driver on RF off is caught and taken as a lost link")
        check(w.logw.toPlainText().count("internal error") == n_int0, "no internal errors in the switch-off checks")

        # --- Quit: asks while outputs / RF are on; Yes switches everything off (RF first) before closing
        hp_connect(rf=True)
        w.btn_oe.setChecked(True)
        w.toggle_oe()
        boxes.clear()
        answer["question"] = mb.StandardButton.No
        ev = QtGui.QCloseEvent()
        w.closeEvent(ev)
        check(not ev.isAccepted() and boxes[-1:] and boxes[-1][0] == "question" and "outputs on" in boxes[-1][2]
              and "RF is on" in boxes[-1][2] and w.link.connected and sg.gen.connected, f"Quit with outputs and RF on asks first; No keeps everything: {boxes[-1:]}")
        answer["question"] = mb.StandardButton.Yes
        order.clear()
        logged.clear()
        wait_for(lambda: w._poll is None, 2)       # no poll hands the FAULT below out first
        quit_fault = "FAULT firmware error RuntimeError: test, queued at Quit"
        w.link.events.append(quit_fault)
        ev = QtGui.QCloseEvent()
        w.closeEvent(ev)
        wait_for(lambda: not w.link.connected and not sg.gen.connected, 3)
        check(ev.isAccepted() and sent()[:3] == [("hp", "R2"), ("pico", "STOP"), ("pico", "OE")] and not w.link.connected
              and not sg.gen.connected and json.load(open(dump)).get("oe_n") == 1, f"Quit, Yes: RF off, STOP, OE 0, then everything closed: {sent()}")
        check(said(lambda m, t: t == "fault" and m == "FAULT from the timing Pico (read as its link closed): " + quit_fault[6:])
              and quit_fault in w.link.stale_events, "Quit with a FAULT still queued: logged as a FAULT, kept as stale")
        check(not w._workers and not gui._IO_WORKERS, "Quit ends the device threads (poll, scope)")

        # --- Quit after the link was lost while running with the outputs on: asks; Yes connects again and stops it
        w.toggle_connect()
        wait_for(lambda: w.link.connected, 3)
        w.seq.settings.scans.setText("0")
        wait_for(lambda: not w._debounce.isActive(), 2)     # the edit's recompile (250 ms debounce) has run
        w.btn_oe.setChecked(True)
        w.toggle_oe()
        check(w.run(), "continuous run, outputs on, before the link is lost")
        w._lost(core.LinkLost("no reply to 'STATUS?' (3 commands in a row): test"))
        boxes.clear()
        answer["question"] = mb.StandardButton.No
        ev = QtGui.QCloseEvent()
        w.closeEvent(ev)
        check(not ev.isAccepted() and boxes[-1:] and boxes[-1][0] == "question"
              and "link was lost while it was running, outputs on" in boxes[-1][2] and not w.link.connected,
              f"Quit after a lost link (it was running, outputs on) asks; No leaves it: {boxes[-1:]}")
        answer["question"] = mb.StandardButton.Yes
        boxes.clear()
        order.clear()
        ev = QtGui.QCloseEvent()
        w.closeEvent(ev)
        wait_for(lambda: not w.link.connected, 3)
        check(ev.isAccepted() and [b[0] for b in boxes] == ["question"] and ("pico", "STOP") in sent() and ("pico", "OE") in sent()
              and not w.link.connected and json.load(open(dump)).get("oe_n") == 1,
              f"Quit, Yes, after a lost link: connected again, STOP and OE 0 (no failure box), then closed: {sent()} {boxes[1:]}")
        print("   a FAULT: RF off, nothing to the Pico, every time, nothing latched; Query PICO pasted lines; CW question; raw "
              "R3 / R2; old firmware's intlk= ignored; late STATUS? reply; FAULT kinds; Run and upload cancelled by Stop or a "
              "FAULT; lost link (RF off, Stop switches off); failed switch-off; queued FAULT at Disconnect / Quit; Disconnect; "
              "HP R2; Quit (after a lost link too)")
    finally:
        for k, f in real.items():
            setattr(mb, k, f)
        fd.getOpenFileName = real_open_dlg
        for attr in ("cmd", "status", "upload", "stop", "output_enable", "write_line", "take_faults"):
            w.link.__dict__.pop(attr, None)
        for attr in ("open", "rf"):
            sg.gen.__dict__.pop(attr, None)
        w._last_status = 0
        del w.log

    print("== Qt GUI: the VER 2.0 timing board (MIX, TX1, TX2, RX1, TRIG, RX2 on GP4..GP9; owner 2026-10-16)")
    import importlib
    QtTest = importlib.import_module(gui.QT_LIB + ".QtTest")
    Qt = QtCore.Qt
    cfg2 = os.path.join(RUN, "config_ver2.json")
    with open(cfg2, "w") as f:
        json.dump({"board": "ver2"}, f)               # as Engineer > System > Timing board saves it
    dump2 = os.path.join(RUN, "qt_dump_v2.json")    # a second emulated Pico on a VER 2.0 board: GP20 strapped low
    fw2 = FirmwareProcess(TIMING_FW, RUN, name="timing_v2", dump=dump2, env={"PPG_FW_GP20": "0"})
    fw2.start()
    w2 = gui.MainWindow(port=fw2.port, config_path=cfg2)
    w2.show()
    mb, fd = QtWidgets.QMessageBox, QtWidgets.QFileDialog
    real_q, real_open, asked = mb.question, fd.getOpenFileName, []
    mb.question = lambda *a, **kw: asked.append(a[2] if len(a) > 2 else kw.get("text", "")) or mb.StandardButton.Yes
    try:
        check(wait_for(lambda: w2.link.connected, 10), "VER 2.0 window: connected to the emulated Pico")
        check(w2.link.info.get("board") == "ver2" and w2.board_mismatch is None and not asked,
              f"the strapped Pico reports board=ver2, the same as the window's lanes: no question: {w2.link.info}")
        lanes = [(o.name, o.gpio) for o in gui.POUT]
        check(w2.board.key == "ver2" and lanes == [("0°", 0), ("90°", 1), ("180°", 2), ("270°", 3), ("MIX", 4), ("TX1", 5),
                                                   ("TX2", 6), ("RX1", 7), ("TRIG", 8), ("RX2", 9)],
              f"the board from the config: VER 2.0's ten pulse lanes on GP0..GP9: {lanes}")
        stat = next(g for g in w2.findChildren(QtWidgets.QGroupBox) if g.title().startswith("Status"))
        check(stat.title() == "Status  ·  VER 2.0" and "timing board VER 2.0: GP4 MIX, GP5 TX1, GP6 TX2, GP7 RX1, GP8 TRIG, "
              "GP9 RX2" in w2.logw.toPlainText(), f"the Status panel and the log name the board: {stat.title()!r}")
        def cell(g, r, c):
            it = g.itemAtPosition(r, c)
            return it.widget() if it is not None else None
        grid = next(g for g in w2.manual.findChildren(QtWidgets.QGridLayout)          # the pulse table (heading "Output")
                    if isinstance(cell(g, 0, 1), QtWidgets.QLabel) and cell(g, 0, 1).text() == "Output")
        rows = [(cell(grid, r, 1).text(), cell(grid, r, 2).text().split()[0]) for r in range(1, 11)]
        check(rows == [(n, f"GP{g}") for n, g in lanes] and [b.text() for b in w2.manual.static][:10] == [n for n, _ in lanes],
              f"Manual tab: the rows and the static level buttons name each lane and its Pico pin, in GP order: {rows}")
        pins = {}                                     # every lane name drives its own GP pin: a static level (SET hhhh)
        for o, b in list(zip(gui.OUT, w2.manual.static))[:10]:
            w2.static_all_low()
            b.setChecked(True)
            w2.apply_static()
            wait_for(lambda: json.load(open(dump2)).get("pins") == 1 << o.gpio, 3)
            pins[o.name] = json.load(open(dump2)).get("pins")
        w2.static_all_low()
        check(pins == {n: 1 << g for n, g in lanes} and wait_for(lambda: json.load(open(dump2)).get("pins") == 0, 3),
              f"on the emulated Pico each lane's static level raises its own GP pin and no other: {pins}")
        check(len(asked) == 6 and all(q.startswith("MIX, TX1 or a phase gate would stay on continuously") for q in asked),
              f"the CW-RF question comes for the four phases, MIX and TX1 (not TX2, RX1, TRIG, RX2) and names them: {asked[:1]}")
        sq = gui.SequenceTab
        check(sq.HEADS[8:10] == ["MIX lead", "MIX lag"] and not any("F/V" in h for h in sq.HEADS) and sq.NL == 10 and sq.TICKS,
              f"step table: MIX lead / lag, no F/V columns (no path gates), the Outputs box a tick list: {sq.HEADS}")
        w2.load_setup(core.Setup(mode="sequence", period="10 ms", scans="1", att_lead="15us", steps=[
            core.Step(label="p90", after="START", delay="20us", duration="5us", phase="0", tx_lead="1us", tx_lag="1us"),
            core.Step(label="acq", delay="5us", duration="50us", phase="-", on=["TX1", "RX2"], atten="")]))
        w2.show_tab("sequence")
        box = w2.seq.rows[1]["v"]["out"]
        check(isinstance(box, gui.TickCombo) and box.currentText() == "TX1 + RX2" and w2.seq.get()[1].on == ["TX1", "RX2"],
              f"a step's outputs show as ticks: {box.currentText()!r}")
        box.showPopup()
        view = box.view()
        wait_for(lambda: view.isVisible() and view.visualRect(box.model().index(2, 0)).height() > 0, 2)
        QtTest.QTest.mouseClick(view.viewport(), Qt.MouseButton.LeftButton, Qt.KeyboardModifier.NoModifier,
                                view.visualRect(box.model().index(2, 0)).center())      # the RX1 line
        check(view.isVisible() and box.currentText() == "TX1 + RX1 + RX2", f"a click ticks RX1 and the list stays open "
              f"for the next one: {box.currentText()!r}, open {view.isVisible()}")
        box.hidePopup()
        wait_for(lambda: drained() and not (w2._flush_edits() or w2._debounce.isActive()) and drained(), 3)
        fs, sp = w2.comp.fsys, w2.comp.scan_pulses[0]
        t = lambda us_: round(us_ * 1e-6 * fs)
        check(w2.comp.ok and w2.seq.get()[1].on == ["TX1", "RX1", "RX2"] and sp["MIX"] == [(t(19), t(26))]
              and sp["TX1"] == [(t(20), t(25)), (t(30), t(80))] and sp["RX1"] == sp["RX2"] == [(t(30), t(80))] and sp["TX2"] == []
              and any(x.startswith("RX1 is on while TX1 is on") for x in w2.comp.warnings),
              f"compiled: MIX around the RF pulse, TX1 with it by itself, the ticked lines over the step, RX1 with TX1 warned: "
              f"{w2.comp.warnings}")
        w2.seq.add()                                  # + Add step: a new row has what the transmit board needs
        new = w2.seq.get()[-1]
        check((new.tx_lead, new.tx_lag, new.on) == ("12us", "7us", []) and w2.seq.rows[-1]["v"]["tx_lead"].text() == "12us"
              and "TX1 comes on with it by itself" in w2.seq.rows[-1]["v"]["out"].toolTip(),
              f"+ Add step on VER 2.0: MIX lead 12us, MIX lag 7us, nothing ticked: {new}")
        w2.seq.delete()
        w2.seq.select(0)
        w2.seq.insert()
        new = w2.seq.get()[0]
        check((new.label, new.after, new.delay, new.tx_lead) == ("new step", "START", "12us", "12us"),
              f"Insert above the first row: its delay leaves room for the MIX lead: {new}")
        w2.seq.delete()
        check(w2.get_setup().to_json().startswith('{\n  "board": "ver2",'), "a setup saved on VER 2.0 says so")
        # the Combined Rx board on J5: RX1 (RX_EN) and RX2 (LO_EN) both gate it; MIX is the transmitter gate
        rxp = lambda steps: w2._compile(core.Setup(mode="sequence", period="1 ms", scans="1", steps=steps)).warnings
        cw = rxp([core.Step(label="acq", after="START", delay="1us", duration="100us", phase="-", on=["RX1", "RX2"]),
                  core.Step(label="p90", delay="150ns", duration="5us", phase="0", tx_lead="0us", tx_lag="0us")])
        check(any(x.startswith("RX1 goes low only 153.3 ns before MIX opens (t = 101.2 µs)") for x in cw),
              f"VER 2.0: RX1 and RX2 dropped 150 ns (23 clocks) before the RF pulse: warned, MIX named: {cw}")
        cw = rxp([core.Step(label="lo", after="START", delay="0us", duration="20us", phase="-", on=["RX2"]),
                  core.Step(label="p90", after="START", delay="5us", duration="2us", phase="0", tx_lead="0us", tx_lag="0us")])
        check(any(x.startswith("RX2 is still on when MIX opens (t = 5 µs): it gates the Rx board (LO_EN") for x in cw),
              f"VER 2.0: RX2 (LO_EN) still on when MIX opens: warned (the compiler's own check is RX1 only): {cw}")
        f1 = os.path.join(RUN, "rev1_setup.json")     # a rev1 file (no "board"): RX on GP5, AUX on GP9
        with open(f1, "w") as f:
            json.dump({"mode": "manual", "manual": [{}] * 5 + [{"enabled": True, "delay": "2us", "width": "3us"}] + [{}] * 4,
                       "steps": [{"label": "acq", "after": "START", "phase": "-", "on": ["RX", "AUX"]}]}, f)
        fd.getOpenFileName = lambda *a, **kw: (f1, "")
        w2.open()
        man = w2.manual.get()
        check(man[7].enabled and man[7].delay == "2us" and not man[5].enabled and w2.get_setup().steps[0].on == ["RX1", "RX2"]
              and "this file was saved for the rev1 / VER 1.1 board: its outputs are moved to this VER 2.0 board's lanes by "
                  "job" in w2.logw.toPlainText(),
              "a rev1 file opened on VER 2.0: RX's Manual settings on RX1 (GP7), the steps' RX / AUX as RX1 / RX2, and said so")
        eng = gui.EngineerWindow(w2)
        check(eng.board.count() == 2 and eng.board.currentData() == "ver2", "Engineer > System: the Timing board shows VER 2.0")
        eng.board.setCurrentIndex(eng.board.findData("rev1"))
        eng.save_system()
        check(core.Config(cfg2)["board"] == "rev1" and "timing board rev1 / VER 1.1 at the next start (restart the GUI"
              in w2.logw.toPlainText() and w2.board.key == "ver2" and gui.LINES[0] == "TX1",
              "Engineer > System: picking rev1 saves it for the next start; the running window keeps its VER 2.0 lanes")
        eng.deleteLater()
        # --- Engineer > System > Gate delays (audit R-01): the driver lanes' table, saved and in force at once; -VSW;
        # the Test sequence helper loads the lane's fixed sequence into the Manual tab with the compensation off
        eng = gui.EngineerWindow(w2)
        check(list(eng.cal_rows) == list(core.BOARDS["ver2"].driver) and core.gate_cal_active() is None
              and not core.Config(cfg2)["gate_cal"]["lanes"],
              f"Engineer > System > Gate delays: one row per VER 2.0 driver lane, empty, no compensation: {list(eng.cal_rows)}")
        for key, (a, r) in (("PH0", (112, 75)), ("MIX", (130, 80))):
            eng.cal_rows[key][0].setValue(a)
            eng.cal_rows[key][1].setValue(r)
        eng.vsw_cal.setValue(-7.5)
        eng.vsw_now.setValue(-7.5)
        eng.cal_date.setText("2026-10-19")
        eng.cal_on.setChecked(True)
        eng.save_system()
        saved = core.Config(cfg2)["gate_cal"]
        sm = w2.get_setup()
        sm.mode = "manual"
        sm.manual = [core.ManualChannel() for _ in gui.POUT]
        sm.manual[0] = core.ManualChannel(True, "2us", "1us")
        cm = w2._compile(sm)
        check(saved == {"on": True, "vsw": -7.5, "vsw_now": -7.5, "date": "2026-10-19",
                        "lanes": {"PH0": [112.0, 75.0], "MIX": [130.0, 80.0]}}
              and cm.ok and cm.scan_pulses[0]["PH0"] == [(283, 439)]
              and "gate delays compensated on 0°, MIX (table at -7.5 V, measured 2026-10-19" in w2.logw.toPlainText(),
              f"saved with the settings, in force at once: 0° at 2 us, 1 us plays 283..439 (17 clocks early, 6 longer): "
              f"{saved} {cm.scan_pulses[0]['PH0']}")
        eng.vsw_now.setValue(-7.8)
        eng.save_system()
        check(any(x.startswith("-VSW is set to -7.8 V") for x in w2._compile(sm).warnings),
              "-VSW set 0.3 V away from the measurement: the compile warns")
        n_asked = len(asked)
        eng.load_test("PH90")
        man = w2.manual.get()
        check(len(asked) == n_asked + 1 and "test sequence for 90°" in asked[-1] and not eng.cal_on.isChecked()
              and core.gate_cal_active() is None and w2.mode() == "manual"
              and [(m.enabled, m.delay, m.width) for m in (man[1], man[4], man[8])] == [(True, "2us", "2us"), (True, "1us", "4us"), (True, "0", "1us")]
              and sum(m.enabled for m in man) == 3 and w2.comp is not None and w2.comp.ok and w2.comp.scans == 0
              and "compensation OFF until it is ticked again" in w2.logw.toPlainText(),
              f"Test sequence (90°): asked first, then TRIG 0-1 us, 90° 2-4 us, MIX 1-5 us until Stop, compensation off: "
              f"{[(m.enabled, m.delay, m.width) for m in man]}")
        eng.deleteLater()
    finally:
        core.use_gate_cal(None)
        mb.question, fd.getOpenFileName = real_q, real_open
        w2.link.close()
        w2.close()
        fw2.stop()
    # --- TTL ON with the USB cable only (J4 off): firmware 3.7 refuses OE 1 after its +5V check; the button stays off and
    # the log says why
    dump6 = os.path.join(RUN, "qt_dump_no5v.json")
    fw6 = FirmwareProcess(TIMING_FW, RUN, name="timing_no5v", dump=dump6, env={"PPG_FW_GP20": "0", "PPG_FW_NO5V": "1"})
    fw6.start()
    cfg6 = os.path.join(RUN, "config_no5v.json")
    with open(cfg6, "w") as f:
        json.dump({"board": "ver2"}, f)
    w6 = gui.MainWindow(port=fw6.port, config_path=cfg6)
    w6.show()
    try:
        check(wait_for(lambda: w6.link.connected, 10), "J4 off: connected to the emulated Pico (USB powers the Pico)")
        t0 = time.monotonic()
        w6.btn_oe.click()
        dt = time.monotonic() - t0
        check(not w6.btn_oe.isChecked() and "TTL stays OFF: the timing board has no +5 V on J4" in w6.logw.toPlainText()
              and json.load(open(dump6)).get("oe_n") == 1 and "TTL OFF" in w6.btn_oe.text() and 0.9 < dt < 2.0,
              f"J4 off: TTL ON refused after the 1 s check ({dt:.2f} s), button off, OE_N high, the log says why")
        # TTL ON is greyed out while a run plays (the firmware refuses it then); TTL OFF stays clickable
        w6.running = True
        w6.update_buttons()
        grey = (w6.btn_oe.isEnabled(), "waits until the run has stopped" in w6.btn_oe.toolTip())
        w6.btn_oe.setChecked(True)
        w6.update_buttons()
        on_ok = w6.btn_oe.isEnabled() and "waits" not in w6.btn_oe.toolTip()
        w6.btn_oe.setChecked(False)
        w6.running = False
        w6.update_buttons()
        check(grey == (False, True) and on_ok and w6.btn_oe.isEnabled(),
              f"TTL ON greyed out during a run, with the reason in the tooltip; TTL OFF (button on) still clickable; "
              f"enabled again after the run: {grey} {on_ok}")
    finally:
        w6.link.close()
        w6.close()
        fw6.stop()
    # --- a VER 2.0 window on a Pico that reports rev1 (no strap): nothing that drives the lines goes out, and a restart
    # on the Pico's board is offered (No first, then Yes)
    cfg5 = os.path.join(RUN, "config_ver2_wrong_pico.json")
    with open(cfg5, "w") as f:
        json.dump({"board": "ver2"}, f)
    asked, answer = [], {"q": mb.StandardButton.No}
    mb.question = lambda *a, **kw: asked.append(a[2] if len(a) > 2 else kw.get("text", "")) or answer["q"]
    w5 = gui.MainWindow(port=fw.port, config_path=cfg5)
    w5.show()
    try:
        wait_for(lambda: w5.link.connected and asked, 10)
        check(w5.link.info.get("board") == "rev1" and w5.board_mismatch == "rev1" and len(asked) == 1
              and asked[0].startswith("The timing Pico reports a rev1 / VER 1.1 board (its GP20 board-ID strap), but this "
                                      "window drives the VER 2.0 lanes") and w5.stat_box.title() == "Status  ·  board ≠ Pico",
              f"a VER 2.0 window on an unstrapped Pico: mismatch shown and a restart offered: {w5.stat_box.title()!r} {asked[:1]}")
        before = json.load(open(dump))
        w5.manual.static[5].setChecked(True)                 # TX1 on VER 2.0, RX on that Pico's board
        w5.apply_static()
        w5.btn_oe.setChecked(True)
        w5.toggle_oe()
        up, ran = w5.upload(), w5.run()
        pump(0.3)                                             # a check that nothing happens: time for a SET / OE to arrive
        d = json.load(open(dump))
        check(d.get("pins") == before.get("pins") and d.get("oe_n") == 1 and not w5.btn_oe.isChecked() and up is False
              and ran is False and "refused: the timing Pico is on another board" in w5.logw.toPlainText(),
              f"on a mismatch the static level, TTL ON, Upload and Run are refused (logged; the log merges the repeats) and "
              f"nothing reaches the Pico: pins {before.get('pins')} -> {d.get('pins')}, oe_n {d.get('oe_n')}, upload {up}, "
              f"run {ran}")
        w5.manual.static[5].setChecked(False)
        w5.link.info.pop("board")                             # firmware before 3.6: no board= in its *IDN?
        w5._check_board()
        check(w5.board_mismatch is None and w5.stat_box.title() == "Status  ·  VER 2.0"
              and "does not report its board (3.6 does)" in w5.logw.toPlainText(),
              "firmware without board=: the setting stands, with a warning in the log")
        w5.link.info["board"] = "rev1"
        answer["q"], asked[:] = mb.StandardButton.Yes, []
        w5._check_board()
        check(wait_for(lambda: w5.restart, 3) and len(asked) == 1 and core.Config(cfg5)["board"] == "rev1"
              and not w5.isVisible(), "Yes: the Pico's board is saved and the window closes for main() to start the GUI "
                                      "again on its lanes")
    finally:
        mb.question = real_q
        w5.link.close()
        w5.close()
    bad = os.path.join(RUN, "config_bad_board.json")       # no port: these windows connect to nothing
    with open(bad, "w") as f:
        json.dump({"board": "ver9"}, f)
    w3 = gui.MainWindow(config_path=bad)
    check(w3.board.key == "rev1" and gui.LINES == ("RX", "TRIG", "AUX") and "unknown timing board ('ver9')"
          in w3.logw.toPlainText(), "an unknown board in the config: the rev1 lanes, and the log says so")
    w3.close()
    w4 = gui.MainWindow(config_path=bad, board="ver2")      # --board ver2 for this run
    check(w4.board.key == "ver2" and gui.LINES == ("TX1", "TX2", "RX1", "TRIG", "RX2"), "--board wins over the config")
    w4.close()
    gui.use_board("rev1")
    print("   VER 2.0 from the config: rows, static levels and pins GP0..GP9 on the emulated Pico, CW-RF question, MIX "
          "columns, the Outputs tick list (a click keeps it open), compile, save, a rev1 file moved by job, Engineer > "
          "System, an unknown board, --board")
    check(not stray_boxes, f"no message box came up that the test did not expect: {stray_boxes}")
    completed = True
finally:
    if w is not None:
        w.link.close()
    for p in (fw,):
        if p:
            if (check.failed or not completed) and p.tail():
                print(f"   the {p.name} emulator's stderr ({p.log_path}), last lines:\n{p.tail()}", flush=True)
            p.stop()
    watchdog.cancel()                            # tearing down (device threads, Qt) gets a minute of its own
    start_watchdog(60, "the test process did not exit within 60 s of its end (a teardown hang; the checks' result "
                       "is the exit status)", lambda: 0 if completed and not check.failed else 1,
                   logs=False)                   # the emulators' logs were shown just above when they mattered
if os.environ.get("PPG_TEST_QT_PART"):           # one binding of a two-binding run: the parent prints the verdict
    print(f"   {gui.QT_LIB}: {check.summary()}")
elif check.failed:
    print(f"FAILURES: {len(check.failed)} of {check.n} checks under {gui.QT_LIB}")
else:
    print(f"Qt GUI test passed under {gui.QT_LIB} ({check.n} checks)")
sys.exit(1 if check.failed else 0)
