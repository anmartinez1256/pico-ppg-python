"""Shared plumbing for the test scripts: tests/test_all.py, tests/test_qt.py and tests/fw_host.py.

install_micropython_time()  MicroPython's time.ticks_ms / ticks_diff / ticks_add / sleep_ms / sleep_us and
                            sys.implementation._machine on CPython (wrap=True: the ticks wrap at 2**30 ms as on the
                            rp2 port, crossing the wrap 5 s after the start)
check(cond, msg)            one counter per process: check.n checks so far, check.failed the failed messages
wait_until(cond, timeout)   call cond() until it is true or the time is up and return its last value (pump= a GUI
                            event pump used between the calls instead of time.sleep)
wait_event(link, prefix, t) the first event line starting with prefix (None after t seconds); every line read on the
                            way is kept in seen= so a later look loses nothing
read_until(fd, done, t)     the bytes a pty (or pipe) fd delivers until done(bytes so far) is true or t seconds pass
A fixed time.sleep is left only where the time itself is the point: a check that something does NOT happen, a delay
that is part of a simulated device, or a moment for a process to take in bytes that nothing outside it can see.
FirmwareProcess(fw, run_dir) an emulated Pico (tests/fw_host.py running fw on a raw pty) as a context manager: it waits
                            for the firmware's 'EVT ready' line instead of a fixed sleep, keeps the emulator's output in
                            <run_dir>/<name>_stderr.log, and it is killed on exit, at interpreter exit and on SIGTERM or
                            SIGHUP (install_cleanup()).  The emulator also exits by itself once its pty is closed.
show_logs() / show_logs_at_exit()  print the end of the emulators' logs (when a run failed)
Only the standard library: fw_host.py imports this module inside the emulator too."""
import atexit, os, select, signal, subprocess, sys, time, tty

HERE = os.path.dirname(os.path.abspath(__file__))
ROOT = os.path.dirname(HERE)
FW_HOST = os.path.join(HERE, "fw_host.py")
TIMING_FW = os.path.join(ROOT, "firmware", "main.py")
RP2350 = "Raspberry Pi Pico2 with RP2350"
TICKS_PERIOD = 1 << 30                  # MicroPython's ticks_ms wraps here on the rp2 port


def install_micropython_time(wrap=False, overwrite=True, machine=RP2350):
    """Add MicroPython's time functions to CPython's time module.  wrap=False: ticks_ms is plain monotonic
    milliseconds (the in-process firmware tests); wrap=True: it wraps at 2**30 ms and crosses the wrap 5 s after this
    call, so the firmware's ticks arithmetic is tested across it.  overwrite=False keeps functions already there."""
    if wrap:
        t0 = int(time.monotonic() * 1000)
        half = TICKS_PERIOD >> 1
        fns = {"ticks_ms": lambda: (int(time.monotonic() * 1000) - t0 + TICKS_PERIOD - 5000) & (TICKS_PERIOD - 1),
               "ticks_diff": lambda a, b: ((a - b + half) & (TICKS_PERIOD - 1)) - half,
               "ticks_add": lambda a, d: (a + d) & (TICKS_PERIOD - 1)}
    else:
        fns = {"ticks_ms": lambda: int(time.monotonic() * 1000), "ticks_diff": lambda a, b: a - b,
               "ticks_add": lambda a, d: a + d}
    fns.update(sleep_ms=lambda ms: time.sleep(ms / 1000), sleep_us=lambda us: time.sleep(us / 1e6))
    for name, fn in fns.items():
        if overwrite or not hasattr(time, name):
            setattr(time, name, fn)
    if machine and (overwrite or not hasattr(sys.implementation, "_machine")):
        sys.implementation._machine = machine


class Checks:
    """check(cond, msg): counts the check, prints and records msg when cond is false, returns cond."""
    def __init__(self):
        self.n, self.failed = 0, []

    def __call__(self, cond, msg):
        self.n += 1
        if not cond:
            self.failed.append(msg)
            print("   FAIL:", msg, flush=True)
        return cond

    def summary(self):
        return f"{self.n} checks, {len(self.failed)} failures"


check = Checks()


def wait_until(cond, timeout, step=0.01, pump=None):
    """Call cond() until it returns something true or timeout seconds have passed; return its last value.  Between
    calls: pump(step) when given (a GUI event pump), otherwise time.sleep(step).  For a check that something does
    NOT happen a fixed wait is still needed."""
    t_end = time.monotonic() + timeout
    while True:
        v = cond()
        if v or time.monotonic() >= t_end:
            return v
        (pump or time.sleep)(step)


def wait_event(link, prefix, timeout, seen=None, step=0.005):
    """Poll link.poll_events() until a line starting with prefix arrives; return that line (None after timeout).
    Every line read, the ones before it and any after it in the same batch, is appended to seen when a list is
    given: poll_events() hands each line out once, so a caller that looks again later must keep them."""
    t_end = time.monotonic() + timeout
    while True:
        found = None
        for ev in link.poll_events():
            if seen is not None:
                seen.append(ev)
            if found is None and ev.startswith(prefix):
                found = ev
        if found is not None or time.monotonic() >= t_end:
            return found
        time.sleep(step)


def read_until(fd, done, timeout, step=0.05):
    """Read from fd (a pty master, say) until done(bytes read so far) is true or timeout seconds have passed; the bytes.
    For a device that answers in its own time: the read ends as soon as the answer is complete, not after a sleep."""
    buf, t_end = bytearray(), time.monotonic() + timeout
    while not done(bytes(buf)):
        left = t_end - time.monotonic()
        if left <= 0:
            break
        if select.select([fd], [], [], min(left, step))[0]:
            buf += os.read(fd, 4096)
    return bytes(buf)


_LIVE = []                              # FirmwareProcess objects whose emulator may still be running
_STARTED = []                           # every FirmwareProcess started (show_logs)


def kill_all():
    """Stop every emulator this process started (atexit, the signal handlers and test_qt's watchdog call it)."""
    for fp in list(_LIVE):
        fp.stop()


atexit.register(kill_all)


def show_logs():
    """Print the end of each emulator log that has anything in it (a traceback, a warning); True if one had."""
    shown = False
    for fp in _STARTED:
        text = fp.tail()
        if text.strip():
            print(f"   the {fp.name} emulator's output ({fp.log_path}), last lines:\n{text}", flush=True)
            shown = True
    return shown


def show_logs_at_exit():
    """At interpreter exit, when a check failed or an exception ended the script: show_logs().  Call it after the
    per-run folder's rmtree is registered with atexit, so it runs before the logs are deleted."""
    def at_exit():
        if check.failed or getattr(sys, "last_value", None) is not None:
            show_logs()
    atexit.register(at_exit)


def install_cleanup(signals=(signal.SIGTERM, signal.SIGHUP), extra=None):
    """SIGTERM / SIGHUP: stop the emulators at once (extra() too, when given), then sys.exit(128 + signal) so that
    finally blocks and atexit run as well.  A signal that comes while the script is already exiting (atexit under
    way) only stops the emulators: a SystemExit raised there would cut short the cleanup it interrupts (the per-run
    folder's rmtree).  Call from the main thread, after the atexit cleanups are registered."""
    exiting = []

    def handler(signum, frame):
        kill_all()
        if extra:
            extra()
        if not exiting:
            sys.exit(128 + signum)
    for sig in signals:
        signal.signal(sig, handler)
    atexit.register(exiting.append, True)       # registered after the cleanups, so it runs before them (last in, first out)


class FirmwareProcess:
    """An emulated Pico: tests/fw_host.py running the firmware file fw (default firmware/main.py) on a new raw pty.

        with FirmwareProcess(TIMING_FW, RUN, name="timing") as tfw:
            link.open(tfw.port)

    start() (or entering the with block) opens the pty, starts the emulator with its stdout and stderr appended to
    <run_dir>/<name>_stderr.log and waits for the firmware's 'EVT ready' line (read here from the pty, so the link
    that opens the port does not see it; SerialTransport flushes its input on open anyway).  If the line does not
    come within ready_timeout seconds, or the emulator exits first, start() stops it and raises RuntimeError with the
    end of its log.  stop() (or leaving the block) kills the emulator and closes the pty; every emulator still running
    is also stopped at interpreter exit and by install_cleanup()'s signal handlers.  close_pty() closes only this
    process's ends of the pty: with no other program holding the port the emulator then exits by itself.
    dump: the emulator's JSON state file (default <run_dir>/<name>_dump.json); env: more environment variables;
    cwd: default a new folder in run_dir."""

    def __init__(self, fw=None, run_dir=None, name=None, dump=None, env=None, cwd=None, ready_timeout=15.0):
        if not run_dir:
            raise ValueError("FirmwareProcess needs a run_dir (the test's per-run temporary folder)")
        self.fw = os.path.abspath(fw or TIMING_FW)
        self.run_dir = run_dir
        self.name = name or ("timing" if self.fw == os.path.abspath(TIMING_FW)
                             else os.path.splitext(os.path.basename(self.fw))[0])
        self.dump = dump or os.path.join(run_dir, f"{self.name}_dump.json")
        self.log_path = os.path.join(run_dir, f"{self.name}_stderr.log")
        self.env, self.cwd = dict(env or {}), cwd
        self.ready_timeout = ready_timeout
        self.proc = self.master = self.slave = self.port = None
        self.boot = b""                 # what the firmware sent up to and including 'EVT ready'

    # --- the Popen-like part the tests use
    @property
    def pid(self):
        return self.proc.pid

    @property
    def returncode(self):
        return self.proc.returncode if self.proc else None

    def poll(self):
        return self.proc.poll()

    def wait(self, timeout=None):
        return self.proc.wait(timeout)

    def kill(self):
        self.stop()

    def start(self):
        m, s = os.openpty()
        tty.setraw(s)                   # before the emulator writes: no echo, no line discipline
        self.master, self.slave, self.port = m, s, os.ttyname(s)
        env = dict(os.environ, PYTHONUNBUFFERED="1")
        env.update(self.env)
        if self.cwd is None:
            self.cwd = os.path.join(self.run_dir, f"{self.name}_cwd")
            os.makedirs(self.cwd, exist_ok=True)
        args = [sys.executable, FW_HOST, str(m), self.dump]
        if self.fw != os.path.abspath(TIMING_FW):
            args.append(self.fw)
        with open(self.log_path, "ab") as log:
            self.proc = subprocess.Popen(args, pass_fds=[m], env=env, cwd=self.cwd, stdin=subprocess.DEVNULL,
                                         stdout=log, stderr=subprocess.STDOUT)
        _LIVE.append(self)
        _STARTED.append(self)
        try:
            self._wait_ready()
        except BaseException:
            self.stop()
            raise
        return self

    def _wait_ready(self):
        buf, line, t_end = bytearray(), bytearray(), time.monotonic() + self.ready_timeout
        while True:
            left = t_end - time.monotonic()
            if self.proc.poll() is not None or left <= 0:
                why = f"exited with status {self.proc.returncode}" if self.proc.poll() is not None else \
                      f"sent no 'EVT ready' within {self.ready_timeout:g} s"
                where = os.path.relpath(self.fw, ROOT)
                raise RuntimeError(f"the emulated {self.name} Pico ({self.fw if where.startswith('..') else where}) {why}; it sent "
                                   f"{bytes(buf[-200:])!r}; the end of {self.log_path}:\n{self.tail()}")
            if not select.select([self.slave], [], [], min(left, 0.2))[0]:
                continue
            b = os.read(self.slave, 1)          # one byte at a time: nothing after 'EVT ready' is taken
            buf += b
            line += b
            if b == b"\n":
                if b"EVT ready" in line:
                    self.boot = bytes(buf)
                    return
                line.clear()

    def tail(self, n=20):
        """The last n lines of the emulator's stdout / stderr log ('' when it wrote nothing)."""
        try:
            with open(self.log_path, "rb") as f:
                return b"\n".join(f.read().splitlines()[-n:]).decode("utf-8", "replace")
        except OSError:
            return ""

    def close_pty(self):
        """Close this process's ends of the pty (the port stays usable by nobody here)."""
        for attr in ("slave", "master"):
            fd = getattr(self, attr)
            if fd is not None:
                try:
                    os.close(fd)
                except OSError:
                    pass
                setattr(self, attr, None)

    def stop(self):
        """Kill the emulator (if it still runs), reap it and close the pty; safe to call twice."""
        p = self.proc
        if p is not None:
            if p.poll() is None:
                try:
                    p.kill()
                except OSError:
                    pass
            try:
                p.wait(5)
            except subprocess.TimeoutExpired:
                pass
        self.close_pty()
        if self in _LIVE:
            _LIVE.remove(self)

    def __enter__(self):
        if self.proc is None:
            self.start()
        return self

    def __exit__(self, *exc):
        self.stop()
        return False
