"""Pico-PPG-Software (formerly PPG-10) test suite:  python3 tests/test_all.py   (ends "N checks, 0 failures")
1. Manual programs and pulse sequences are compiled and played through the PIO program taken from
   firmware/main.py by a cycle-accurate emulator: every state word must show its pattern on the pins
   for exactly x + 4 clocks, and trigger words must wait for the trigger edge
2. every compiler error and warning, units, long holds, attenuators and gates, per-tab settings; the instrument
   drivers' failure paths (2b2), SPI framing and firmware/spi_link.py on a model (2f), bad numbers, the state
   budget, file loading, the config and PicoLink (2h)
3. fuzzing against independent reference implementations: per-output delay arithmetic for Manual, and a jump-back
   loop sequencer (like a hardware sequencer, with its own attenuator rules) for the step table
4. the real firmware (emulated hardware) driven over a pseudo-terminal by PicoLink; 4b its guards, halt() order,
   under-run, half-typed and endless lines, and Ctrl-C
5. the KiCad schematic generators in kicad/ and check_netlist.py (the netlist part needs kicad-cli)
6. the test scripts themselves: every fixed wait says why on its line
Waits poll for what they wait for (support.wait_until, wait_event, read_until) and end as soon as it has happened; the
fixed sleeps left are checks that something does NOT happen, a simulated device's own delay, and a moment for the
firmware to take in bytes that nothing outside it shows."""
import ast, atexit, bisect, copy, importlib.util, json, math, os, random, re, shutil, subprocess, sys, tempfile, time, tty

HERE = os.path.dirname(os.path.abspath(__file__))
RUN = tempfile.mkdtemp(prefix="ppg_test_all_")     # per-run scratch dir, so overlapping runs do not clobber each other
atexit.register(shutil.rmtree, RUN, ignore_errors=True)
ROOT = os.path.dirname(HERE)
sys.path.insert(0, ROOT)
sys.path.insert(0, os.path.join(HERE, "mocks"))
import ppg_core as core
import hw, support
from support import check, wait_until, wait_event

support.install_cleanup()               # SIGTERM / SIGHUP: the emulated Picos are stopped first, then finally and atexit run
support.show_logs_at_exit()             # a failed run shows the end of each emulator's stderr log before RUN goes
support.install_micropython_time()      # time.ticks_ms etc. for the firmware loaded in-process below (section 4b)
spec = importlib.util.spec_from_file_location("ppg_fw", os.path.join(ROOT, "firmware", "main.py"))
fw = importlib.util.module_from_spec(spec)
spec.loader.exec_module(fw)
PROG, FS, M = fw.PULSEGEN, core.FSYS_DEFAULT, 0xFFFF   # the program SM0 runs (pulsegen, or pulsegen_grid with IF_HZ)


ATT_CONFLICTS = [0]         # programs refused: an RF pulse starts before the attenuators may switch for it (reference agrees)
ATT_LATE, ATT_UNUSED = [0], [0]     # programs warned for a late attenuator switch / an unused Atten (reference agrees)
ATT_PATH = [0]              # of the programs refused, those refused only because both path gates would be open during an RF pulse


def pairs(words):
    """[(pattern, hold), ...] from the two-words-per-state FIFO stream."""
    assert len(words) % 2 == 0, "odd word count"
    return list(zip(words[0::2], words[1::2]))


def play(words, prog=None, grid=None, origin=2):
    H = hw.Hardware()
    H.grid, H.grid_origin = (grid if grid is not None else fw.GRID_CLOCKS) or None, origin
    sm = hw.SMEmu(prog or PROG, H)
    sm.fifo = list(words)
    rec = []
    sm.run(rec)
    return rec, H


def pio_check(comp, tag):
    rec, H = play(comp.words)
    st = pairs(comp.words)
    if not check(len(rec) == len(st), f"{tag}: {len(rec)} pin updates for {len(st)} states"):
        return
    rises = iter(H.trig_rises)
    for i, (pat, x) in enumerate(st):
        t_next = rec[i + 1][0] if i + 1 < len(rec) else H.cycle
        if rec[i][1] != pat & M:
            return check(False, f"{tag}: state {i} pattern got {rec[i][1]:04x} expected {pat & M:04x} (words {comp.words[:4]})")
        if x and t_next - rec[i][0] != x + 4:
            return check(False, f"{tag}: state {i} lasted {t_next - rec[i][0]} clocks, expected {x + 4}")
        # 2 clocks: the emulator samples GP17 directly; silicon adds a 2-flop synchroniser (about 4, MANUAL 8).  With the
        # start grid (IF_HZ) the scan starts 3 clocks after the first grid tick at least 1 clock after the edge
        if not x:
            lat = t_next - next(rises)
            G = fw.GRID_CLOCKS
            if not (lat == 2 if not G else 4 <= lat <= G + 3 and (t_next - H.grid_origin) % G == 3):
                return check(False, f"{tag}: state {i} trigger latency {lat}")
    body = sum(x + 4 for _, x in st if x)
    check(body == comp.pass_cycles, f"{tag}: pass length {body} != {comp.pass_cycles}")


def merged(states):
    out = []
    for p, d in states:
        if out and out[-1][0] == p:
            out[-1] = (p, out[-1][1] + d)
        else:
            out.append((p, d))
    return out


def ref_scan_len(setup, active):
    period = round(core.parse_time(setup.tab_period()) * FS)
    return max(period, active + 5) if setup.tab_trigger().startswith("ext") else period


def ref_union(lst):
    merged = []
    for s, e in sorted(lst):
        if merged and s <= merged[-1][1]:
            merged[-1] = (merged[-1][0], max(merged[-1][1], e))
        else:
            merged.append((s, e))
    return merged


def ref_att(levels, active, scan_len, idle):
    """levels: [(t, bits)] in time order -> {ATT key: intervals}; idle before the first level and after
    the active part until the end of the scan."""
    res = {k: [] for k in core.ATT_KEYS}
    seq = ([(0, idle)] if not levels or levels[0][0] > 0 else []) + list(levels) + [(active, idle), (scan_len, None)]
    for (t, bits), (t2, _) in zip(seq, seq[1:]):
        if t2 <= t:
            continue
        for k in core.ATT_KEYS:
            if bits & core.BIT[k]:
                res[k].append((t, t2))
    return {k: ref_union(v) for k, v in res.items()}


def ref_manual(setup):
    res = {k: [] for k in core.KEYS}
    for o, ch in zip(core.PULSE_OUTPUTS, setup.manual):
        if ch.enabled:
            d, w = round(core.parse_time(ch.delay) * FS), round(core.parse_time(ch.width) * FS)
            n = int(ch.count)
            iv = round(core.parse_time(ch.interval) * FS) if n > 1 else 0
            res[o.key] = [(d + i * iv, d + i * iv + w) for i in range(n)]
    active = max((e for lst in res.values() for _, e in lst), default=0)
    res.update(ref_att([(0, core.parse_atten(setup.att_manual))] if active else [], active,
                       ref_scan_len(setup, active), core.parse_atten(setup.att_idle_manual)))
    return res


REF_PH = {"-": None, "0": "PH0", "90": "PH90", "180": "PH180", "270": "PH270"}


def ref_sequence(setup):
    return ref_sequence_model(setup)["scans"]


def ref_sequence_model(setup):
    """Independent model: a program counter with loop counters gives the play order; each pulse is then
    placed at (end or start of its reference pulse) + delay, references resolving to the latest play.
    The attenuators follow the rules written out below, not the compiler's code.  Returns a dict: 'scans' (per-scan
    outputs), 'conflict' (an RF pulse cannot get its level in time, or plays while the other path's gate is open:
    the compiler must refuse the program), 'path' (the second reason alone), 'late' (an attenuated RF pulse gets
    less than the lead time to settle: the compiler must warn), 'unused' (steps without RF whose Atten is set to
    something other than 0 dB or keep: warned), 'moved' (RF steps set to keep that play at another level than they
    would if those settings were used: {step: (level, that level)} in play order, named in the same warning) and
    'rf' (every RF pulse as (step index, start, end, gate lag, programmed level), for the level property check).
    The board in use names the gates (core.BOARD): the tx gate (TX; VER 2.0: MIX) and the path gates (FIX, VAR).  A
    board without path gates (VER 2.0) has no path past the attenuators: every RF pulse, 0 dB too, is safe from a
    switch only once its gates have closed and needs the lead time to settle; no path gate, no path conflict, and
    path_lead / path_lag are not read."""
    paths = core.BOARD.paths
    steps, order, pc, counters = setup.steps, [], 0, {}
    while pc < len(steps):
        order.append(pc)
        st = steps[pc]
        if st.loop_times.strip() not in ("", "1"):
            back = int(st.loop_from) - 1 if st.loop_from.strip() else pc
            c = counters.get(pc, int(st.loop_times) - 1)
            if c > 0:
                counters[pc] = c - 1
                pc = back
                continue
            counters.pop(pc, None)
        pc += 1
    times, latest = [], {}
    for n, i in enumerate(order):
        st = steps[i]
        af = st.after.strip().lower()
        if af == "start" or (n == 0 and af in ("", "prev")):
            base = 0 if i not in latest else times[n - 1][1]
        else:
            m = n - 1 if af in ("", "prev") else latest[int(af) - 1]
            base = times[m][1] if st.edge == "end" else times[m][0]
        s = base + round(core.parse_time(st.delay) * FS)
        times.append((s, s + round(core.parse_time(st.duration) * FS)))
        latest[i] = n
    toks = [[REF_PH[t] for t in (s.phase.split() or ["-"])] for s in steps]
    K = 1
    for i in set(order):
        K = K * len(toks[i]) // math.gcd(K, len(toks[i]))
    lead = round(core.parse_time(setup.att_lead) * FS)
    def trims_of(st):
        return {k: round(core.parse_time(getattr(st, k)) * FS) if paths or k.startswith("tx") else 0
                for k in ("tx_lead", "tx_lag", "path_lead", "path_lag")}
    rf = [any(toks[i]) for i in order]                               # per pulse: a phase in some scan
    lag = [max(trims_of(steps[i])["tx_lag"], trims_of(steps[i])["path_lag"]) if rf[n] else 0 for n, i in enumerate(order)]
    active = max((e + lag[n] for n, (_, e) in enumerate(times)), default=0)

    # Attenuators.  They sit in the transmit path, so only RF pulses switch them; a step without RF keeps whatever
    # is set.  An RF pulse's programmed level is its own Atten, else that of the last RF pulse before it in play
    # order, else idle.  A pulse whose level differs from the one before it switches `lead` before it starts, but
    # not before t = 0 and not before every earlier RF pulse is safe: an attenuated one (VAR) once its gates have
    # closed, a 0 dB one (FIX, bypassing the attenuators) 5 clocks after its start, so that its start still sees
    # 0 dB and picks FIX.  A pulse that starts before that moment is a conflict; one switched after start - lead
    # (and after t = 0) gets less than the lead time to settle, which matters only on VAR.  The path of an RF pulse
    # is FIX at 0 dB and VAR otherwise; its gate is open from path_lead before it to path_lag after it.  While an RF
    # pulse plays, no RF pulse on the other path may have its gate open (a conflict too).
    keep = ("", "keep", "-", "—")
    idle_bits = core.parse_atten(setup.att_idle)
    prog, cur = {}, idle_bits
    for n, i in enumerate(order):
        if rf[n]:
            a = steps[i].atten.strip().lower()
            cur = cur if a in keep else core.parse_atten(a)
            prog[n] = cur
    def safe_from(n):
        return max([times[m][1] + lag[m] if prog[m] or not paths else times[m][0] + 5 for m in prog if m < n], default=0)
    levels, before, conflict, late = [], idle_bits, False, False
    for n in sorted(prog):
        if prog[n] != before:
            s0, safe = times[n][0], safe_from(n)
            conflict |= s0 < safe
            late |= (bool(prog[n]) or not paths) and max(s0 - lead, 0) < safe <= s0
            t = max(s0 - lead, 0, safe)
            if levels and levels[-1][0] >= t:
                levels[-1] = (levels[-1][0], prog[n])
            else:
                levels.append((t, prog[n]))
            before = prog[n]
    unused = sorted({i + 1 for n, i in enumerate(order) if not rf[n] and steps[i].atten.strip().lower() not in keep
                     and core.parse_atten(steps[i].atten)})
    on_path = {"FIX": [], "VAR": []}                                 # RF pulses as (RF start, RF end, gate open, gate close)
    for n in sorted(prog) if paths else ():
        tr = trims_of(steps[order[n]])
        s0, e0 = times[n]
        on_path["VAR" if prog[n] else "FIX"].append((s0, e0, max(0, s0 - tr["path_lead"]), e0 + tr["path_lag"]))
    path = any(g0 < e1 and s1 < g1 for _, _, g0, g1 in on_path["FIX"] for s1, e1, _, _ in on_path["VAR"]) or \
        any(g0 < e1 and s1 < g1 for _, _, g0, g1 in on_path["VAR"] for s1, e1, _, _ in on_path["FIX"])
    would, moved = idle_bits, {}                                     # the level if the unused settings were used
    for n, i in enumerate(order):
        a = steps[i].atten.strip().lower()
        if a in keep:
            if rf[n] and prog[n] != would and i + 1 not in moved:
                moved[i + 1] = (prog[n], would)
        elif rf[n] or core.parse_atten(a):
            would = core.parse_atten(a)
    att = ref_att(levels, active, ref_scan_len(setup, active), idle_bits)

    def att_at(t0):
        cur = idle_bits
        for tc, bits in levels:
            if tc <= t0:
                cur = bits
        return cur
    out = []
    for k in range(K):
        raw = {key: [] for key in core.KEYS}
        for n, i in enumerate(order):
            ph = toks[i][k % len(toks[i])]
            keys = (set(steps[i].on) & set(core.SEQ_LINE_KEYS)) | ({ph} if ph else set())
            for key in keys:
                raw[key].append(times[n])
            if ph:                                                   # RF pulse: TX and the FIX / VAR path gate around it
                s0, e0 = times[n]
                trims = trims_of(steps[i])
                if core.BOARD.key == "ver2":                         # TX1 (the TX board's TXON) with every RF pulse, ticked or not
                    raw["TX1"].append((s0, e0))
                raw[core.BOARD.tx_gate].append((max(0, s0 - trims["tx_lead"]), e0 + trims["tx_lag"]))
                if paths:                                            # (paths[0], paths[1]) = (FIX, VAR)
                    raw[paths[0] if att_at(s0) == 0 else paths[1]].append((max(0, s0 - trims["path_lead"]), e0 + trims["path_lag"]))
        res = {key: ref_union(lst) for key, lst in raw.items()}   # union of intervals (overlaps ORed)
        res.update(att)
        out.append(res)
    rf_pulses = [(order[n], times[n][0], times[n][1], lag[n], prog[n]) for n in sorted(prog)]
    return {"scans": out, "conflict": conflict or path, "path": path and not conflict, "late": late, "unused": unused,
            "moved": moved, "rf": rf_pulses, "toks": toks}


def att_over(res, a, b):
    """The attenuator bits the outputs `res` hold over [a, b), or None when they change inside it."""
    bits = 0
    for k in core.ATT_KEYS:
        lst = res[k]
        j = bisect.bisect_left(lst, (b, -1)) - 1                   # the last interval starting before b
        if j >= 0 and lst[j][1] > a:                                 # it reaches into [a, b)
            if lst[j][0] > a or lst[j][1] < b:
                return None
            bits |= core.BIT[k]
    return bits


def gate_over(lst, a, b):
    """True when the output with intervals `lst` is on all over [a, b)."""
    j = bisect.bisect_right(lst, (a, float("inf"))) - 1              # the last interval starting at or before a
    return j >= 0 and lst[j][1] >= b


RF_LEVELS = [0]             # RF pulses whose level and path the property check confirmed on compiled outputs


def any_over(lst, a, b):
    """True when the output with intervals `lst` is on anywhere in [a, b)."""
    j = bisect.bisect_left(lst, (b, -1)) - 1                        # the last interval starting before b
    return j >= 0 and lst[j][1] > a


def rf_level_check(comp, model, tag):
    """The guarantee, checked on the compiled outputs of every scan: an RF pulse plays at its programmed level.  An
    attenuated pulse has VAR open from its start to its end and the attenuator lines at its level from its start
    until its gates close; a 0 dB pulse has FIX open and the lines at 0 at its start (FIX bypasses the attenuators,
    so a later pulse may switch them during it).  And the other path's gate stays closed while it plays, or part of
    it would leave at the wrong attenuation.  On a board without path gates (VER 2.0) every RF pulse, 0 dB too, holds
    its level from its start until its gates close.  One check per program."""
    for k, res in enumerate(comp.scan_pulses):
        for i, s, e, lag, lvl in model["rf"]:
            if not model["toks"][i][k % len(model["toks"][i])]:
                continue                                              # no phase in this scan
            got = att_over(res, s, e + lag) if lvl or not core.BOARD.paths else att_over(res, s, s + 1)
            if not core.BOARD.paths:
                if got != lvl:
                    return check(False, f"{tag}: scan {k + 1}, the RF pulse of step {i + 1} at {s}: attenuators "
                                        f"{'changing' if got is None else core.atten_label(got)}, programmed "
                                        f"{core.atten_label(lvl)}")
                RF_LEVELS[0] += 1
                continue
            path, other = ("VAR", "FIX") if lvl else ("FIX", "VAR")
            if got != lvl or not gate_over(res[path], s, e) or any_over(res[other], s, e):
                return check(False, f"{tag}: scan {k + 1}, the RF pulse of step {i + 1} at {s}: attenuators "
                                    f"{'changing' if got is None else core.atten_label(got)}, {path} "
                                    f"{'open' if gate_over(res[path], s, e) else 'not open'}, {other} "
                                    f"{'open' if any_over(res[other], s, e) else 'closed'}, programmed {core.atten_label(lvl)}")
            RF_LEVELS[0] += 1
    check(True, "")


def manual(chans, period="1 ms", scans="1", trigger="internal", att="0", att_idle="0"):
    s = core.Setup(mode="manual", period=period, period_manual=period, scans=scans, scans_manual=scans, trigger=trigger,
                   trigger_manual=trigger, att_manual=att, att_idle=att_idle, att_idle_manual=att_idle)
    for key, kw in chans.items():
        s.manual[core.KEYS.index(key)] = core.ManualChannel(enabled=True, **kw)
    return s


def nz(warnings):
    """The warnings without the short-Attenuator-lead one (ZFAT 15 us), which these older cases with their 10 us lead
    all get; it has its own checks (section 1, attenuator plan)."""
    return [w for w in warnings if not w.startswith("Attenuator lead is ")]


def sequence(rows, period="10 ms", scans="1", trigger="internal", att_lead="10us", att_idle="0", trims="0"):
    if isinstance(trims, str):
        trims = (trims, trims, trims, trims)
    steps = []
    for i, r in enumerate(rows):
        extra = r[6] if len(r) > 6 else {}
        steps.append(core.Step(label=r[0], duration=r[1], phase=r[2], on=list(r[3]),
                               loop_from=r[4] if len(r) > 4 else "", loop_times=r[5] if len(r) > 5 else "",
                               after=extra.get("after", "START" if i == 0 else "prev"),
                               edge=extra.get("edge", "end"), delay=extra.get("delay", "0"),
                               atten=extra.get("atten", "0")))
    for st, r in zip(steps, rows):
        extra = r[6] if len(r) > 6 else {}
        for k, v in zip(("tx_lead", "tx_lag", "path_lead", "path_lag"), trims):
            setattr(st, k, extra.get(k, v))
    return core.Setup(mode="sequence", period=period, scans=scans, trigger=trigger, steps=steps,
                      att_lead=att_lead, att_idle=att_idle)


def full_check(setup, tag):
    comp = core.compile_setup(setup)
    att_err = any(e.startswith("The attenuator change for ") for e in comp.errors)
    model = None
    if setup.mode == "sequence" and (comp.ok or att_err or comp.placed):    # the attenuator plan was checked
        model = ref_sequence_model(setup)
        check(model["conflict"] == att_err, f"{tag}: attenuator conflict: compiler {att_err}, reference {model['conflict']} {comp.errors[:1]}")
        check(not any("internal attenuator check" in e for e in comp.errors), f"{tag}: {comp.errors}")
        late = any("switches its attenuators" in w for w in comp.warnings)
        check(model["late"] == late, f"{tag}: late attenuator switch: compiler {late}, reference {model['late']} {comp.warnings}")
        unused = [w for w in comp.warnings if "no RF pulse, so" in w]
        one, mv = len(model["unused"]) == 1, list(model["moved"].items())
        items = [f"step {i} (keep) plays at {core.atten_label(a)}, not {core.atten_label(b)}" for i, (a, b) in mv[:3]]
        items += [f"... and {len(mv) - 3} more"] if len(mv) > 3 else []
        want = [f"{'Step' if one else 'Steps'} {', '.join(map(str, model['unused']))} {'has' if one else 'have'} no RF "
                f"pulse, so {'its' if one else 'their'} attenuator setting is not used" + (": " + "; ".join(items) if items else "")
                ] if model["unused"] else []
        check(unused == want, f"{tag}: unused Atten warning {unused} != {want}")
        ATT_CONFLICTS[0] += att_err
        ATT_PATH[0] += att_err and model["path"]
        ATT_LATE[0] += late
        ATT_UNUSED[0] += bool(unused)
    check(not any("Internal compiler error" in e for e in comp.errors), f"{tag}: {comp.errors}")
    if not comp.ok:
        return comp
    pio_check(comp, tag)
    dec = merged([(p & M, x + 4) for p, x in pairs(comp.words) if x])
    check(dec == merged(comp.states), f"{tag}: words do not decode to the compiled states")
    ref = [ref_manual(setup)] if setup.mode == "manual" else model["scans"]
    check(len(ref) == comp.cycle_len, f"{tag}: phase cycle {comp.cycle_len} != reference {len(ref)}")
    for k, r in enumerate(ref):
        check(comp.scan_pulses[k] == r, f"{tag}: scan {k + 1} differs from the reference")
    if model:
        rf_level_check(comp, model, tag)
    return comp


print(f"== 1. PIO program from firmware/main.py: {len(PROG.instrs)} instructions, labels {PROG.labels}")
cpmg = sequence([("90x", "5us", "0 180", ["TX", "TRIG"]), ("tau", "95us", "-", []), ("180y", "10us", "90", ["TX"]),
                 ("tau1", "45us", "-", ["RX"]), ("adc", "10us", "-", ["RX", "AUX"]),
                 ("tau2", "45us", "-", ["RX"], "2", "16")], period="100 ms", scans="4")
comp = full_check(cpmg, "CPMG sequence")
us = lambda v: round(v * 150)
check(comp.ok and comp.cycle_len == 2 and comp.passes == 2, "CPMG: 2-scan phase cycle, 2 passes for 4 scans")
p1, p2 = comp.scan_pulses
check(p1["PH0"] == [(0, us(5))] and p1["PH180"] == [] and p2["PH180"] == [(0, us(5))] and p2["PH0"] == [], "phase cycle 0 180")
check(p1["PH90"] == [(us(100 + 205 * k), us(110 + 205 * k)) for k in range(16)], "CPMG 180y train")
check(p1["AUX"] == [(us(155 + 205 * k), us(165 + 205 * k)) for k in range(16)], "CPMG AUX triggers")
check(p1["RX"] == [(us(110 + 205 * k), us(210 + 205 * k)) for k in range(16)], "CPMG receiver windows")
check(p1["TX"] == [(0, us(5))] + [(us(100 + 205 * k), us(110 + 205 * k)) for k in range(16)], "CPMG TX gate")
print(f"   CPMG sequence (90° phase cycled 0/180, 16 echoes by one loop): {comp.summary()}")
m = manual({"PH0": dict(delay="10us", width="5us"), "TX": dict(delay="8us", width="9us"),
            "RX": dict(delay="40us", width="500us"), "AUX": dict(delay="50us", width="1us", count="4", interval="100us"),
            "TRIG": dict(delay="0", width="2us"), "VAR": dict(delay="1.23us", width="33.4ns")}, period="1 ms", scans="3")
comp = full_check(m, "Manual example")
check(comp.ok and comp.cycle_len == 1 and bool(comp.notes), f"manual example {comp.errors}")
print(f"   Manual example (6 outputs incl. a 33 ns pulse): {comp.summary()}")
print(f"      rounding note shown to the user: {comp.notes[0]}")
for trig in ("internal", "external"):
    for s in (copy.deepcopy(cpmg), copy.deepcopy(m)):
        s.trigger = trig
        c = full_check(s, f"{s.mode}/{trig}")
        check(c.ok and (not c.external or sum(1 for _, x in pairs(c.words) if x == 0) == c.cycle_len), f"{s.mode}/{trig}: one trigger word per scan")
print("   internal + external trigger versions of both: every word exact, one trigger wait per scan")
# the start grid (firmware IF_HZ, audit fix F1 as corrected by G6): the grid program played with its IRQ ticks.  Every
# triggered scan and every RUN start lands on one phase of the grid (3 clocks after a tick) whatever the trigger or
# start time, states still last x + 4 clocks, and grid_clocks() gives the grid of an IF and refuses one over 10 us.
check(fw.grid_clocks(150_000_000, 0) == 0 and fw.grid_clocks(150_000_000, 10_000_000) == 15
      and fw.grid_clocks(150_000_000, 10_700_000) == 1500 and fw.grid_clocks(150_000_000, 30_000_000) == 5
      and fw.grid_clocks(150_000_000, 75_000_000) == 4 and fw.grid_clocks(200_000_000, 10_000_000) == 20,
      "grid_clocks: whole clocks and whole IF periods (15 at 10 MHz, 1500 at 10.7 MHz), at least 3 clocks")
try:
    fw.grid_clocks(150_000_000, 10_700_001)
    check(False, "grid_clocks refuses a grid over 10 us")
except ValueError as ex:
    check("over 10 us" in str(ex), f"grid_clocks refuses a grid over 10 us: {ex}")
import rp2 as rp2_mock                                   # tests/mocks/rp2.py, as the firmware sees it
A_MODULE_CONSTANT = 1
try:
    @rp2_mock.asm_pio()
    def _uses_a_module_constant():
        if A_MODULE_CONSTANT:
            pull()
    check(False, "a PIO program body that reads a module constant must fail, as it does on MicroPython")
except NameError:
    check(True, "a PIO program body sees only the PIO names (MicroPython's asm_pio clears the globals meanwhile)")
P1, P2, IDLE_G = 0x0021, 0x0042, 0xFC00
gp = fw.pulsegen_grid
check(len(gp.instrs) == 11 and len(fw.grid.instrs) == 5 and gp.delays == {1: 1},
      "pulsegen_grid 11 instructions (+ grid 5 = 16 of PIO0's 32), one delay clock at the entry gate")
for G in (15, 1500):
    ph_t, ph_r, lats, dur_ok = set(), set(), [], True
    for k in range(3 * G if G < 100 else 60):
        H = hw.Hardware()
        H.grid, H.grid_origin = G, 7
        H.trig_phase = 5000 + k * (1 if G < 100 else 37)
        sm = hw.SMEmu(gp, H)
        sm.fifo = [IDLE_G, 0, P1, 16, P2, 1000]
        rec = []
        sm.run(rec)
        t = {p: c for c, p in rec}
        ph_t.add((t[P1] - H.grid_origin) % G)
        lats.append(t[P1] - H.trig_rises[0])
        dur_ok &= t[P2] - t[P1] == 20
        H2 = hw.Hardware()                              # a RUN: SM0 restarted at any cycle, FIFO primed
        H2.grid, H2.grid_origin, H2.cycle = G, 7, 9000 + k
        sm2 = hw.SMEmu(gp, H2)
        sm2.fifo = [P1, 16, P2, 1000]
        rec2 = []
        sm2.run(rec2)
        ph_r.add((rec2[0][0] - H2.grid_origin) % G)
    check(ph_t == {3} and ph_r == {3} and dur_ok and min(lats) >= 4 and max(lats) <= G + 3,
          f"start grid {G}: triggered starts {sorted(ph_t)}, RUN starts {sorted(ph_r)} (one phase, 3 clocks after a tick), "
          f"latency {min(lats)}..{max(lats)} clocks, x + 4 kept: {dur_ok}")
print(f"   start grid (IF_HZ): one start phase for triggered scans and RUN starts at a 15- and a 1500-clock grid; "
      f"trigger latency 4..G+3 emulator clocks (silicon: + 2 synchroniser clocks); grid_clocks() bounds (IF_HZ = "
      f"{fw.IF_HZ}, grid {fw.GRID_CLOCKS} in this firmware)")

print("== 2. errors and warnings")
cases = [
    ("interval <= width", manual({"TX": dict(width="10us", count="3", interval="5us")}), "interval"),
    ("width below 33 ns", manual({"TX": dict(width="20ns")}), "minimum"),
    ("edges 10 ns apart", manual({"PH0": dict(delay="10us", width="5us"), "TX": dict(delay="10.01us", width="5us")}), "apart"),
    ("longer than period", manual({"RX": dict(width="2ms")}), "period"),
    ("bad time", manual({"RX": dict(delay="soon")}), "not a time"),
    ("bad phase", sequence([("p", "5us", "45", [])]), "unknown phase"),
    ("step too short", sequence([("p", "20ns", "0", [])]), "minimum"),
    ("loop to later step", sequence([("a", "5us", "-", []), ("b", "5us", "-", [], "3", "2"), ("c", "5us", "-", [])]), "earlier"),
    ("overlapping loops", sequence([("a", "5us", "0", []), ("b", "5us", "-", [], "1", "2"), ("c", "5us", "-", [], "2", "2")]), "overlap"),
    ("loop count 0", sequence([("a", "5us", "0", [], "", "0")]), "whole number"),
    ("huge expansion", sequence([("a", "1us", "0", [], "", "1000"), ("b", "1us", "-", [], "1", "1000")], period="10 s"), "expand"),
    ("phase cycle too long", sequence([("a", "5us", "0 90 180", []), ("b", "5us", "0 90 180 270 0", []),
                                       ("c", "5us", "0 90 180 270 0 90 180", [])]), "cycle"),
]
for tag, s, key in cases:
    r = core.compile_setup(s)
    check(not r.ok and any(key in e for e in r.errors), f"{tag}: {r.errors}")
    print(f"   {tag:22s} -> {r.errors[0] if r.errors else 'NO ERROR'}")
warn = [
    ("TX and RX together", manual({"TX": dict(delay="10us", width="5us"), "RX": dict(delay="12us", width="50us")}), "receiver is open"),
    ("two phases at once", manual({"PH0": dict(delay="10us", width="5us"), "PH90": dict(delay="12us", width="5us")}), "Two phase"),
    ("scans not whole cycles", sequence([("a", "5us", "0 90 180 270", ["TX"])], scans="6"), "8 scans"),
]
for tag, s, key in warn:
    r = core.compile_setup(s)
    check(r.ok and any(key in w for w in r.warnings), f"{tag}: {r.warnings}")
    print(f"   {tag:22s} -> warning: {r.warnings[0] if r.warnings else 'NONE'}")
BAD_ATT = "is not an attenuator combination (steps 1, 2, 4, 5, 10, 20, e.g. 1+4)"
NOT_TIME = "is not a time (e.g. 5, 2.5us, 120 ns, 3 ms, 1 s, 2 min)"
one = lambda **kw: sequence([("a", "5us", "0", [], "", "", kw)], att_lead="0")          # one RF step, no attenuator lead
exact = [   # (tag, setup, compile_setup arguments, the complete error list): each message once, its field named once
    ("state budget (max_words=8)", manual({"TX": dict(delay="10us", width="1us", count="2", interval="3us")}), {"max_words": 8},
     ["The sequence needs 5 states; the Pico holds 4"]),
    ("sequence budget (max_words=8)", sequence([("a", "5us", "0", [], "", "", {"delay": "10us"}), ("b", "5us", "-", ["RX"], "", "", {"delay": "5us"})],
                                              att_lead="0"), {"max_words": 8}, ["The sequence needs 5 states; the Pico holds 4"]),
    ("too many pulses (max_words=8)", manual({"TX": dict(width="1us", count="3", interval="3us")}), {"max_words": 8},
     ["TX: 3 pulses need at least 5 states; the Pico holds 4 (at most 2 pulses per output)"]),
    ("loops past max_words=8", sequence([("a", "5us", "0", [], "", "9")], att_lead="0"), {"max_words": 8},
     ["The loops expand to more than 8 steps (the Pico holds 4 states)"]),
    ("Manual negative delay", manual({"RX": dict(delay="-1us", width="1us")}), {}, ["RX delay must not be negative"]),
    ("Manual negative width", manual({"TX": dict(width="-1us")}), {}, ["TX width must not be negative"]),
    ("Manual negative interval", manual({"TX": dict(width="1us", count="2", interval="-3us")}), {}, ["TX interval must not be negative"]),
    ("step negative duration", sequence([("a", "-1us", "0", [])], att_lead="0"), {}, ["Step 1 duration must not be negative"]),
    ("Manual pulse count 0", manual({"TX": dict(width="1us", count="0")}), {}, ["TX: pulse count must be a whole number >= 1"]),
    ("step negative delay", one(delay="-2us"), {}, ["Step 1 delay must not be negative"]),
    ("step negative TX lead", one(tx_lead="-1us"), {}, ["Step 1 TX lead must not be negative"]),
    ("step negative TX lag", one(tx_lag="-1us"), {}, ["Step 1 TX lag must not be negative"]),
    ("step negative path lead", one(path_lead="-1us"), {}, ["Step 1 FIX/VAR lead must not be negative"]),
    ("step negative path lag", one(path_lag="-1us"), {}, ["Step 1 FIX/VAR lag must not be negative"]),
    ("step trim not a time", one(tx_lag="soon"), {}, [f"Step 1 TX lag: 'soon' {NOT_TIME}"]),
    ("no steps", core.Setup(mode="sequence", steps=[]), {}, ["The pulse sequence has no steps"]),
    ("Scans -1", manual({"TX": dict(width="1us")}, scans="-1"), {}, ["Scans must be a whole number >= 0 (0 = run until Stop)"]),
    ("Scans 2.5", sequence([("a", "5us", "0", [])], scans="2.5", att_lead="0"), {}, ["Scans must be a whole number >= 0 (0 = run until Stop)"]),
    ("Period not a time", manual({"TX": dict(width="1us")}, period="soon"), {}, [f"Period: 'soon' {NOT_TIME}"]),
    ("Period '5m'", sequence([("a", "5us", "0", [])], period="5m", att_lead="0"), {}, ["Period: '5m': write ms for milliseconds or min for minutes"]),
    ("negative attenuator lead", sequence([("a", "5us", "0", [])], att_lead="-10us"), {}, ["Attenuator lead time must not be negative"]),
    ("bad idle attenuation (sequence)", sequence([("a", "5us", "0", [])], att_idle="3", att_lead="0"), {}, [f"Idle attenuation: '3' {BAD_ATT}"]),
    ("bad lead and idle", sequence([("a", "5us", "0", [])], att_idle="3", att_lead="-1us"), {},
     ["Attenuator lead time must not be negative", f"Idle attenuation: '3' {BAD_ATT}"]),
    ("bad idle attenuation (Manual)", manual({"TX": dict(width="1us")}, att_idle="3"), {}, [f"Idle attenuation: '3' {BAD_ATT}"]),
    ("bad Manual attenuation", manual({"TX": dict(width="1us")}, att="1+1"), {}, [f"Attenuation: '1+1' {BAD_ATT}"]),
    ("bad loop start", sequence([("a", "5us", "0", [], "x", "2")], att_lead="0"), {}, ["Step 1: loop start step must be a whole number >= 1"]),
]
for tag, s, kw, want in exact:
    r = core.compile_setup(s, **kw)
    check(not r.ok and r.errors == want and not r.words, f"{tag}: {r.errors} != {want}")
print(f"   {len(exact)} more refusals, each with its exact text (max_words=8 for the budget rows): e.g. {exact[0][3][0]!r}")
exact_warn = [   # (tag, setup, compile_setup arguments, the complete warning list); every program compiles
    ("no Manual output", manual({}), {}, ["No outputs are switched on in the Manual tab"]),
    ("no step output", sequence([("a", "5us", "-", [])], att_lead="0"), {}, ["No step switches any output on"]),
    ("loop to # without times", sequence([("a", "5us", "-", ["RX"], "1", "")], att_lead="0"), {},
     ["Step 1: 'Loop to #' is set but '× times' is empty, so it does not loop"]),
    ("attenuator lead clamped", sequence([("a", "5us", "0", [], "", "", {"delay": "2us", "atten": "10"})], att_lead="10us"), {},
     ["1 attenuator setting(s) would switch before the scan starts (lead time 10 µs): they are applied at t = 0 instead, "
      "so the first pulse may see the attenuators still settling"]),
    ("clamped lead, same level", sequence([("a", "5us", "0", [], "", "", {"delay": "2us", "atten": "10"})], att_lead="10us", att_idle="10"), {}, []),
    ("gates clamped", sequence([("a", "5us", "0", [], "", "", {"delay": "1us"})], trims="2us", att_lead="0"), {},
     ["1 TX / path gate(s) would open before the scan starts: they open at t = 0 (increase the first delay)"]),
    ("path lead < TX lead", one(delay="20us", tx_lead="5us", path_lead="2us"), {},
     ["Step 1: FIX/VAR lead is shorter than TX lead, so TX opens before the path is selected"]),
    ("TX and RX", manual({"TX": dict(delay="10us", width="5us"), "RX": dict(delay="12us", width="50us")}), {},
     ["RX is on while TX is on (t = 12 µs): the receiver is open during transmit"]),
    ("two phases", manual({"PH0": dict(delay="10us", width="5us"), "PH90": dict(delay="12us", width="5us")}), {},
     ["Two phase gates are on at the same time (t = 12 µs)"]),
    ("TX on 50 % of the time", manual({"TX": dict(delay="0", width="500us")}), {}, []),       # no TX-duty warning any more
    ("whole phase cycles", sequence([("a", "5us", "0 90 180 270", [], "", "", {"delay": "5us"})], scans="6", att_lead="0"), {},
     ["The phase cycle has 4 scans, so 8 scans will run (whole cycles only)"]),
    ("the default sequence", core.Setup(mode="sequence"), {}, []),         # one 10 us RF pulse at phase 0
]
# the scan ends at 20 dB, and the attenuators are back at idle (10 dB) only for the idle tail before step 1 of the next
# scan plays at idle: the clamped setting of step 1 switches nothing within the scan, but the tail is shorter than the lead
tail = lambda period="31us", scans="0", a1="10", d1="0", **kw: sequence(
    [("a", "5us", "0", [], "", "", {"delay": d1, "atten": a1}), ("b", "5us", "0", [], "", "", {"delay": "20us", "atten": "20"})],
    period=period, scans=scans, att_lead="10us", att_idle="10", **kw)
TAIL = ("The attenuators return to idle (10 dB (10)) only 1 µs before the next scan starts, less than the lead time 10 µs: "
        "the RF pulse of step 1 may see them still settling (lengthen the period or delay that pulse)")
exact_warn += [
    ("idle tail < lead (Scans 0)", tail(), {}, [TAIL]),
    ("idle tail < lead (Scans 2)", tail(scans="2"), {}, [TAIL]),
    ("idle tail, step 1 on keep", tail(a1="keep"), {}, [TAIL]),
    ("idle tail, external hold-off 0", tail(period="0", trigger="external"), {},
     ["The attenuators return to idle (10 dB (10)) only 33.3333 ns plus the trigger wait before the next scan starts, less "
      "than the lead time 10 µs: the RF pulse of step 1 may see them still settling (lengthen the hold-off or delay that pulse)"]),
    ("idle tail, one scan only", tail(scans="1"), {}, []),
    ("idle tail, 3 s period", tail(period="3 s"), {}, []),
    ("idle tail + first delay = lead", tail(period="40us", d1="9us"), {}, []),
    ("idle tail, step 1 switches itself", tail(a1="20"), {},          # warned once, as a clamped setting
     ["1 attenuator setting(s) would switch before the scan starts (lead time 10 µs): they are applied at t = 0 instead, "
      "so the first pulse may see the attenuators still settling"]),
    ("idle tail, scan ends at idle", sequence([("a", "5us", "0", [], "", "", {"delay": "0", "atten": "10"}),
                                              ("b", "5us", "0", [], "", "", {"delay": "15us", "atten": "20"}),
                                              ("c", "5us", "0", [], "", "", {"delay": "15us", "atten": "10"})],
                                             period="46us", scans="0", att_lead="10us", att_idle="10"), {}, []),
]
for tag, s, kw, want in exact_warn:
    r = core.compile_setup(s, **kw)
    check(r.ok and nz(r.warnings) == want, f"{tag}: {r.warnings} != {want} {r.errors}")
r = core.compile_setup(manual({"TX": dict(delay="1us", width="1us")}, period="1us", trigger="external"))
check(r.ok and r.notes[0] == "External trigger: the hold-off is shorter than the sequence, using the sequence length"
      and len(r.notes) == 2 and r.notes[1].startswith("External trigger: a trigger is taken only once the hold-off")
      and r.scan_cycles == us(2) + 5, f"external hold-off shorter than the sequence: {r.notes} {r.scan_cycles}")
print(f"   {len(exact_warn)} warning cases, each list exact (no TX-duty warning, a clamped lead that switches nothing is not "
      f"warned, an idle tail between scans shorter than the attenuator lead is)")
r = full_check(manual({"TX": dict(delay="1us", width="1us")}, period="10 s"), "10 s period")
check(r.ok and r.pass_cycles == 10 * FS, "10 s period")
print(f"   10 s period -> {len(r.words)} words, played length exactly 10 s")
for txt, val in (("5", 5e-6), ("2.5us", 2.5e-6), ("120 ns", 120e-9), ("3ms", 3e-3), ("1 s", 1.0), ("10µs", 1e-5), (".5 ms", 5e-4)):
    check(abs(core.parse_time(txt) - val) < 1e-15, f"parse_time {txt}")
for t in ("x", "-y", "y", "-x", "0°"):
    check(core.compile_setup(sequence([("p", "5us", t, ["TX"])])).ok, f"phase token {t}")
check(abs(core.parse_time("2 min") - 120.0) < 1e-9, "parse_time minutes")
try:
    core.parse_time("5m")
    check(False, "ambiguous unit m accepted")
except ValueError as ex:
    print(f"   ambiguous '5m'         -> {ex}")
r = core.compile_setup(sequence([("a", "5us", "0", ["TX"], "1", "")]))
check(r.ok and any("does not loop" in w for w in r.warnings), f"loop without count: {r.warnings}")
print(f"   loop-to without times  -> warning: {r.warnings[0]}")
r = full_check(manual({"TRIG": dict(delay="0", width="1us")}, period="2 min"), "2 min period")
check(r.ok and r.pass_cycles == 120 * FS, "2 min period exact")
print(f"   2 min period -> {len(r.words)} words, played length exactly 120 s")
check(core.Setup.from_json(cpmg.to_json()) == cpmg and core.Setup.from_json(m.to_json()) == m, "JSON round trip")

print("== 2b. referenced delays, overlapping pulses, no minimum period, HP 8656B commands")
ref = sequence([("90x", "5us", "0 180", ["TX"], "", "", {"after": "START"}),
                ("180y", "10us", "90", ["TX"], "", "", {"after": "prev", "delay": "95us"}),
                ("acq", "500us", "-", ["RX"], "", "", {"after": "prev", "delay": "20us"}),
                ("adc", "1us", "-", ["AUX"], "", "", {"after": "3", "edge": "start", "delay": "10us"}),
                ("late", "2us", "-", ["AUX"], "", "", {"after": "1", "edge": "end", "delay": "1ms"})],
               period="3 s", scans="2")
c = full_check(ref, "referenced delays")
check(c.ok and c.scan_pulses[0]["PH90"] == [(us(100), us(110))], "180 after 90 end + 95 us")
check(c.scan_pulses[0]["RX"] == [(us(130), us(630))] and c.scan_pulses[0]["AUX"][0] == (us(140), us(141)),
      "AUX pulse inside the RX window (overlap)")
check(c.scan_pulses[0]["AUX"][-1] == (us(1005), us(1007)), "pulse timed from step 1 end + 1 ms")
check(c.placed == [(0, 0, us(5)), (1, us(100), us(110)), (2, us(130), us(630)), (3, us(140), us(141)),
                   (4, us(1005), us(1007))], f"placed list {c.placed}")
print(f"   referenced delays: 180 at 100 us, RX 130-630 us with AUX inside at 140 us, AUX again at 1005 us: exact")
cp = sequence([("90x", "5us", "0 180", ["TX", "TRIG"], "", "", {"after": "START"}),
               ("180y", "10us", "90", ["TX"], "", "", {"after": "prev", "delay": "95us"}),
               ("acq", "10us", "-", ["RX", "AUX"], "2", "16", {"after": "prev", "delay": "95us"})],
              period="3 s", scans="4")
c = full_check(cp, "CPMG with delays and a loop")
check(c.ok and c.scan_pulses[0]["PH90"] == [(us(100 + 210 * k), us(110 + 210 * k)) for k in range(16)], "CPMG train by loop + prev")
print(f"   CPMG via loop with 'prev' references: 16 echoes at 210 us spacing, {c.summary()}")
lp = sequence([("a", "5us", "0", ["TX"], "", "", {"after": "START", "delay": "10us"}),
               ("b", "5us", "-", ["RX"], "1", "3", {"after": "prev", "delay": "20us"})], period="3 s")
c = full_check(lp, "loop from step 1")
check(c.ok and c.scan_pulses[0]["TX"] == [(us(10), us(15)), (us(50), us(55)), (us(90), us(95))], f"looped block from step 1 chains: {c.scan_pulses[0]['TX'] if c.ok else c.errors}")
print("   a loop over steps 1-2 x3: pass 2 and 3 start right after the previous pulse (10, 50, 90 us)")
for tag, s, key in (
        ("out of time order", sequence([("a", "5us", "-", ["AUX"], "", "", {"after": "START", "delay": "100us"}),
                                        ("b", "5us", "-", ["RX"], "", "", {"after": "START", "delay": "50us"})]), "time order"),
        ("reference to later step", sequence([("a", "5us", "-", ["AUX"]), ("b", "5us", "-", ["RX"], "", "", {"after": "3"})]), "earlier step"),
        ("bad edge", sequence([("a", "5us", "-", ["TX"], "", "", {"edge": "middle"})]), "edge"),
        ("bad After text", sequence([("a", "5us", "-", ["TX"], "", "", {"after": "next"})]), "After"),
        ("bad delay", sequence([("a", "5us", "-", ["TX"], "", "", {"delay": "soon"})]), "not a time")):
    r = core.compile_setup(s)
    check(not r.ok and any(key in e for e in r.errors), f"{tag}: {r.errors}")
    print(f"   {tag:24s} -> {r.errors[0] if r.errors else 'NO ERROR'}")
for per, cyc in (("3 s", 3 * FS), ("2.999 s", round(2.999 * FS)), ("1 s", FS), ("20us", us(20))):
    r = core.compile_setup(manual({"TX": dict(delay="1us", width="1us")}, period=per))
    check(r.ok and not r.warnings and r.pass_cycles == cyc, f"period {per}: accepted, exact (no minimum period): {r.errors} {r.warnings}")
print("   no minimum period: 3 s, 2.999 s, 1 s and 20 us all compile, each exact")
d = core.Setup(mode="sequence", period="3 s", steps=ref.steps, siggen={"frequency_mhz": "141.518", "level_dbm": "-20", "rf_on": False})
check(core.Setup.from_json(d.to_json()) == d and "interlock" not in json.loads(d.to_json()),
      "JSON round trip with After/edge/Delay and siggen; no interlock object written")
old_il, n_il, n_d = json.loads(d.to_json()), [], []
old_il["interlock"] = {"mode": "auto"}                  # files saved before 2026-10-01 carry the interlock's reset mode
check(core.Setup.from_json(json.dumps(old_il), n_il) == core.Setup.from_json(d.to_json(), n_d) == d and n_il == n_d,
      f"a setup file with an 'interlock' object still loads, the object ignored without a note of its own: {n_il}")
old = json.dumps({"mode": "sequence", "period": "3 s", "steps": [{"label": "a", "duration": "5us", "phase": "0", "on": ["TX"]},
                                                                {"label": "b", "duration": "7us", "phase": "-", "on": ["RX"]}]})
o = core.Setup.from_json(old)
check(o.steps[1].after == "prev" and o.steps[1].delay == "0us" and core.compile_setup(o).scan_pulses[0]["RX"] == [(us(5), us(12))],
      "a setup file from the previous version still loads as consecutive steps")
leg = core.Setup.from_json(json.dumps({"mode": "sequence", "steps": [{"duration": "5us", "on": ["VAR1", "VAR2", "ADC", "SCOPE"]}]}))
check(leg.steps[0].on == ["VAR", "FIX", "AUX", "TRIG"], f"old output names VAR1/VAR2/ADC/SCOPE map to VAR/FIX/AUX/TRIG: {leg.steps[0].on}")
print("   old output names in a setup file (VAR1, VAR2, ADC) load as VAR, FIX, AUX")
print("   old-format JSON (no After/Delay fields) loads as consecutive steps; new fields round-trip")
import hp8656b
check(hp8656b.freq_command(141.51803e6) == "FR 141.51803 MZ" and hp8656b.freq_command(500e3) == "FR 500 KZ"
      and hp8656b.freq_command(100e3) == "FR 100 KZ" and hp8656b.freq_command(999) == "FR 999 HZ", "frequency commands")
check(hp8656b.level_command(-20) == "AP -20 DM" and hp8656b.level_command(-3.5) == "AP -3.5 DM" and hp8656b.level_command(0) == "AP 0 DM", "level commands")
check(hp8656b.rf_command(True) == "R3" and hp8656b.rf_command(False) == "R2", "RF commands")
for bad in (50e3, 1e9):
    try:
        hp8656b.check_frequency(bad)
        check(False, f"frequency {bad} accepted")
    except ValueError:
        pass
import threading


def answer_ver(m, reply):
    """Answer the first '++ver' line on pty master m with reply; reads byte by byte so nothing after it is consumed."""
    buf = b""
    while not buf.endswith(b"++ver\n"):
        buf += os.read(m, 1)
    os.write(m, reply)


gm, gs = os.openpty()
tty.setraw(gs)
threading.Thread(target=answer_ver, args=(gm, b"Prologix GPIB-USB Controller version 6.107\r\n"), daemon=True).start()
gen = hp8656b.HP8656B()
gen.open(os.ttyname(gs), "prologix", 7)
gen.set_frequency(141.51803e6)
gen.set_level(-20)
gen.rf(True)
gen.write("AM 30 PC")
gen.rf(False)
got = support.read_until(gm, lambda b: b.endswith(b"R2\n"), 2).decode()      # the adapter's side, up to the last command
lines = got.strip().split("\n")
check(lines[:7] == ["++savecfg 0", "++mode 1", "++addr 7", "++auto 0", "++eoi 1", "++eos 2", "++ifc"], f"prologix setup {lines[:7]}")
check(lines[7:] == ["FR 141.51803 MZ", "AP -20 DM", "R3", "AM 30 PC", "R2"], f"instrument commands {lines[7:]}")
try:
    gen.write("++rst")
    check(False, "raw ++ command accepted")
except hp8656b.SigGenError:
    pass
gen.close()
os.close(gm)
print(f"   HP 8656B over an emulated Prologix adapter: {' | '.join(lines[7:])}")

print("== 2b2. instrument drivers: HP 8656B and DSOX2002A failure paths")
import types
import serial
import dsox
check(hp8656b.freq_command(100) == "FR 100 HZ" and hp8656b.freq_command(500) == "FR 500 HZ" and hp8656b.level_command(-0.04) == "AP 0 DM",
      f"HZ frequencies keep their zeros, -0.04 dBm is sent as 0: {hp8656b.freq_command(100)} {hp8656b.level_command(-0.04)}")
hp8656b.PROLOGIX_VER_TIMEOUT_S = 0.6


def adapter_pty(reply=None):
    """A pty; with reply, a thread answers its first '++ver' line with it and stops reading."""
    m, s = os.openpty()
    tty.setraw(s)
    vth = threading.Thread(target=answer_ver, args=(m, reply), daemon=True) if reply else None
    if vth:
        vth.start()
    return m, s, vth


t0 = time.time()
gm, gs, _ = adapter_pty()
try:
    gen.open(os.ttyname(gs), "prologix", 7)
    check(False, "a port where nothing answers ++ver was accepted")
except hp8656b.SigGenError as ex:
    check(not gen.connected and "no GPIB adapter answered" in str(ex) and time.time() - t0 < 2.5, f"silent port refused: {ex}")
    print(f"   silent port -> {ex}")
gm2, gs2, vth = adapter_pty(b"ERR unknown command\r\n")
try:
    gen.open(os.ttyname(gs2), "prologix", 7)
    check(False, "a port answering like the timing Pico was accepted")
except hp8656b.SigGenError as ex:
    check(not gen.connected and "not a GPIB adapter" in str(ex), f"a reply without GPIB refused: {ex}")
    print(f"   port answering 'ERR unknown command' -> {ex}")
vth.join(2)
hold = serial.Serial(os.ttyname(gs), 115200, exclusive=True)
try:
    gen.open(os.ttyname(gs), "prologix", 7)
    check(False, "a port another program holds was opened")
except hp8656b.SigGenError as ex:
    check(not gen.connected and "busy" in str(ex), f"busy port refused: {ex}")
    print(f"   port held by another program -> {ex}")
hold.close()
for bad in (31, -1, "x", 7.5):
    try:
        gen.open(os.ttyname(gs), "prologix", bad)
        check(False, f"GPIB address {bad!r} accepted")
    except ValueError:
        pass
gm3, gs3, vth = adapter_pty(b"AR488 GPIB controller, ver. 0.51.29\r\n")
check(gen.open(os.ttyname(gs3), "prologix", 9) == 9 and gen.connected and "AR488" in gen.adapter, "AR488 accepted, address returned")
vth.join(2)
for bad in ("R2\n++addr 5", "AM 30 PC\x1b", "FR 1 MZ\rR3", "AP -20 DM µ"):
    try:
        gen.write(bad)
        check(False, f"raw command {bad!r} accepted")
    except hp8656b.SigGenError:
        pass
gen.rf(False)
ggot = support.read_until(gm3, lambda b: b.endswith(b"R2\n"), 2).decode().split("\n")
check("++addr 9" in ggot and "++addr 5" not in ggot and ggot[-2:] == ["R2", ""] and gen.rf_on is False, f"embedded newline refused, nothing re-addressed: {ggot}")
gen.close()
check(gen.rf_on is None and gen.frequency_hz is None, "close() forgets the sent state")


def echo_ver(m, reply):
    """An adapter in verbose mode: echoes the '++ver' line, then answers it."""
    buf = b""
    while not buf.endswith(b"++ver\n"):
        buf += os.read(m, 1)
    os.write(m, b"> ++ver\r\n")
    time.sleep(0.05)                    # the adapter's own delay between the echo and the answer
    os.write(m, reply)


gm4, gs4 = os.openpty()
tty.setraw(gs4)
vth = threading.Thread(target=echo_ver, args=(gm4, b"Prologix GPIB-USB Controller version 6.107\r\n"), daemon=True)
vth.start()
try:
    gen.open(os.ttyname(gs4), "prologix", 7)
    check(gen.connected and "Prologix" in gen.adapter, f"an adapter that echoes '++ver' first is accepted: {gen.adapter!r}")
except hp8656b.SigGenError as ex:
    check(False, f"an adapter that echoes '++ver' first was refused: {ex}")
vth.join(2)
gen.close()
for fd in (gm, gs, gm2, gs2, gm3, gs3, gm4, gs4):
    os.close(fd)
print("   Prologix open: '++ver' checked first (silent port, 'ERR' reply, busy port refused), address 0-30, one command per line")


# --- HP 8656B over an NI GPIB-USB-HS driven straight over USB (backend ni_usb) through ni_usb_hs.py, this project's
#     port of the Linux kernel's ni_usb_gpib driver.  A fake pyusb (usb, usb.core, usb.util) stands in for the real one,
#     so no USB device is ever opened: FakeNIDev answers like the real adapter did on 2026-10-01 (the replies in
#     PICO_PPG/software/instruments-2026-10-01/gpib/probe_log.txt), with a small model of the bus behind it.  First the
#     driver's own packets, then hp8656b's ni_usb backend on top of it.
class USBError(IOError):                         # usb.core.USBError (pyusb 1.3: strerror, error_code, errno)
    def __init__(self, strerror, error_code=None, errno=None):
        IOError.__init__(self, errno, strerror)
        self.backend_error_code = error_code


class USBTimeoutError(USBError):                 # usb.core.USBTimeoutError
    pass


class NoBackendError(ValueError):                # usb.core.NoBackendError: pyusb found no libusb
    pass


def hx(s):
    return bytes.fromhex(s)


NI_TERM = hx("04 00 00 00")


class FakeNIDev:
    """A GPIB-USB-HS as pyusb shows it.  Each bulk OUT queues one reply that the next bulk IN reads; control requests
    answer at once.  The bus model: CIC after IFC, ATN, the board as talker / listener, the addresses told to listen,
    the instruments present (listeners) and what each data write delivered (got: [addresses], bytes, EOI)."""
    def __init__(self, sn="01C3FC19", listeners=(7,)):
        self.idVendor, self.idProduct, self.iSerialNumber, self.bcdDevice, self.sn = 0x3923, 0x709B, 3, 0x0101, sn
        self.listeners, self.got, self.lad = set(listeners), [], set()
        self.cic = self.atn = self.ta = self.la = self.ren = False
        self.out, self.ctrl, self.halts, self.replies, self.regs = [], [], [], [], []
        self.claimed, self.disposed, self.busy, self.gone, self.powered = False, 0, False, False, True
        self.not_ready, self.hang, self.hang_op, self.gpib_error, self.no_cic, self.ren_error = 0, 0, 0x0D, None, False, 0
        self.stall = 0                           # command replies that say "0 bytes taken" with no error

    @property
    def serial_number(self):                     # what pyusb's find(serial_number=...) compares
        return self.sn

    def _ibsta(self):
        return 0x20 * self.cic | 0x10 * self.atn | 0x08 * self.ta | 0x04 * self.la

    def _status(self, op, err=0, left=0):        # id, ibsta, error, count (bytes NOT sent, sent as -n), ff ff
        s, c = self._ibsta(), -left & 0xFFFF
        return bytes([op, s >> 8, s & 0xFF, err, c & 0xFF, c >> 8, 0xFF, 0xFF])

    def _check_gone(self):
        if self.gone:
            raise USBError("No such device (it may have been disconnected)", -4, 19)

    def ctrl_transfer(self, rtype, req, value=0, index=0, length=0, timeout=None):
        self.ctrl.append((rtype, req, value, index))       # also the attempts on an unplugged adapter
        self._check_gone()
        if req == 0x41:
            return hx("41 19 fc c3 01")
        if req == 0x40:                          # bytes 6, 7 and 10 all 0: not ready yet
            self.not_ready -= 1
            return hx("40 01 00 08 30 00 00 00 00 03 00" if self.not_ready >= 0 else "40 01 00 08 30 00 0f 00 00 03 00")
        if req == 0x20 and self.replies:         # STOP: the pending operation ends at once, ABORTED
            self.replies[0] = self.replies[0][:3] + b"\x01" + self.replies[0][4:]
        return self._status(req)

    def clear_halt(self, ep):
        self.halts.append(ep)

    def write(self, ep, data, timeout=None):
        d = bytes(data)
        self.out.append(d)                                 # also the attempts on an unplugged adapter
        self._check_gone()
        self.replies.append(self._answer(d))
        return len(d)

    def read(self, ep, size, timeout=None):
        self._check_gone()
        if not self.replies or (self.hang and self.replies[0][0] == self.hang_op):
            self.hang = max(0, self.hang - 1)
            raise USBTimeoutError("Operation timed out", -7, 60)
        return self.replies.pop(0)

    def _answer(self, d):
        op = d[0]
        if op == 0x09:                           # register writes: (subdevice, register, value) triples
            w = [tuple(d[3 + 3 * i:6 + 3 * i]) for i in range(d[1])]
            self.regs += w
            for dv, a, v in w:
                if (dv, a) == (1, 0x0A):         # TNT4882 AUXMR: REN on / off, chip reset
                    self.ren = {0x1F: True, 0x17: False}.get(v, self.ren)
                    if v == 0x02:
                        self.cic = self.atn = self.ta = self.la = False
            err = self.ren_error if w == [(1, 0x0A, 0x1F)] else 0
            return self._status(0x09, err) + bytes([len(w), 0, 0, 0]) + NI_TERM
        if op == 0x0F:                           # IFC: the system controller becomes CIC, nobody addressed
            self.cic, self.atn, self.ta, self.la, self.lad = not self.no_cic, True, False, False, set()
            return self._status(0x0F) + NI_TERM
        if op == 0x0C:                           # command bytes with ATN: [0c, ~(n-1), 0, tcode] + bytes
            cmd = d[4:4 + (~d[1] & 0xFF) + 1]
            if not self.powered:
                return self._status(0x0C, 5, len(cmd)) + NI_TERM
            if self.stall:
                self.stall -= 1
                return self._status(0x0C, 0, len(cmd)) + NI_TERM
            self.atn = True
            for c in cmd:
                if c == 0x3F:                    # UNL
                    self.lad.clear()
                    self.la = False
                elif c == 0x5F:                  # UNT
                    self.ta = False
                elif c & 0x60 == 0x20:           # LAD n (0: the board itself)
                    if c & 0x1F:
                        self.lad.add(c & 0x1F)
                    else:
                        self.la = True
                elif c & 0x60 == 0x40:           # TAD n
                    self.ta = c & 0x1F == 0
            return self._status(0x0C) + NI_TERM
        if op in (0x06, 0x01):                   # go to standby (ATN off) / take control (ATN on)
            self.atn = op == 0x01
            return self._status(op) + NI_TERM
        if op == 0x08:                           # register read: the BSR (bus lines) is the only one asked
            bsr = 0xA0 if self.atn else 0x20 if self.ta and self.lad & self.listeners else 0x00
            return bytes([0x34, bsr, 0, 0, 0x35, d[1], 0, 0]) + NI_TERM
        if op == 0x0D:                           # data bytes: [0d, ~(n-1) lo, hi, tcode, 0, 0, 08 = EOI, 0] + data
            n = (~(d[1] | d[2] << 8) & 0xFFFF) + 1
            if not self.lad & self.listeners:
                return self._status(0x0D, 8, n) + NI_TERM
            if self.gpib_error:
                return self._status(0x0D, self.gpib_error, n) + NI_TERM
            self.got.append((sorted(self.lad), d[8:8 + n], bool(d[6] & 0x08)))
            return self._status(0x0D) + NI_TERM
        if op == 0x0A:                           # a 1-byte read nobody answers: the serial poll in probe_log.txt
            return hx("36 00 00 00 00 00 00 00 00 00 00 00 00 00 00 00 38 00 24 0a ff ff ff ff 60 00 00 00 "
                      "09 00 24 00 ff ff ff ff 02 00 00 00 04 00 00 00")
        return self._status(op, 4) + NI_TERM


NI_BUS, NI_FIND, NI_NO_LIBUSB = [], {}, [False]     # the fake USB bus, the last find() arguments, libusb missing


def ni_find(find_all=False, **kw):
    NI_FIND.clear()
    NI_FIND.update(kw, find_all=find_all)
    if NI_NO_LIBUSB[0]:
        raise NoBackendError("No backend available")
    hits = [d for d in NI_BUS if all(getattr(d, k) == v for k, v in kw.items())]
    return iter(hits) if find_all else (hits[0] if hits else None)


def ni_get_string(d, i):
    if d.sn is None:
        raise USBError("Access denied (insufficient permissions)", -3, 13)
    return d.sn


def ni_claim(d, i):
    if d.busy:
        raise USBError("Resource busy", -6, 16)
    d.claimed = True


def ni_release(d, i):
    d._check_gone()
    d.claimed = False


def ni_dispose(d):
    d.disposed += 1
    d.claimed = False


usb_core = types.ModuleType("usb.core")
usb_core.find, usb_core.USBError, usb_core.USBTimeoutError, usb_core.NoBackendError = (ni_find, USBError,
                                                                                       USBTimeoutError, NoBackendError)
usb_util = types.ModuleType("usb.util")
usb_util.get_string, usb_util.claim_interface, usb_util.release_interface, usb_util.dispose_resources = (
    ni_get_string, ni_claim, ni_release, ni_dispose)
usb_pkg = types.ModuleType("usb")
usb_pkg.core, usb_pkg.util = usb_core, usb_util
NI_UNSET = object()
ni_saved = {m: sys.modules.get(m, NI_UNSET) for m in ("usb", "usb.core", "usb.util", "ni_usb_hs")}
ni_env = os.environ.pop("PPG_NO_VISA", None)    # the fakes are used even when the caller set PPG_NO_VISA
sys.modules.update({"usb": usb_pkg, "usb.core": usb_core, "usb.util": usb_util})
sys.modules.pop("ni_usb_hs", None)
try:
    import ni_usb_hs as nh                       # bound to the fake pyusb above
    if nh.usb is not usb_pkg:                    # never let these checks reach a real adapter
        raise SystemExit("ni_usb_hs is not bound to the fake pyusb: stopping before any USB access")
    IFC, IFC_REPLY = hx("0f 00 00 00 04 00 00 00"), hx("0f 00 30 00 00 00 ff ff 04 00 00 00")
    REN_ON, REN_OFF = hx("09 01 00 01 0a 1f 00 00 04 00 00 00"), hx("09 01 00 01 0a 17 00 00 04 00 00 00")
    GTS, CAC = hx("06 00 00 00 04 00 00 00"), hx("01 00 00 00 04 00 00 00")
    BSR_READ, UNL_UNT = hx("08 01 01 1f 04 00 00 00"), hx("0c fe 00 fb 3f 5f 00 00 04 00 00 00")
    CHIP_RESET = hx("09 02 00 01 0a 02 03 10 00 00 00 00 04 00 00 00")
    INIT = hx("09 1a 00 03 10 00 01 1c 22 01 0a 81 01 06 81 01 0d 01 01 0a 02 01 1d 80 01 02 00 01 04 00 01 12 00 01 0a "
              "51 01 0a e9 01 0a a4 01 17 00 01 0a 48 01 1c 03 01 0a 16 01 0c 00 02 00 00 01 0c e0 01 08 31 02 01 00 02 02 "
              "fd 01 0f 11 01 0a 00 01 0a 01 00 00 00 04 00 00 00")      # probe_log.txt, the 88-byte init
    # the pure parts: status blocks (real replies), timeout codes, names
    st = nh.Status(hx("0c 00 38 00 00 00 ff ff"))
    check((st.id, st.ibsta, st.error, st.count) == (0x0C, 0x38, 0, 0) and "CIC|ATN|TACS" in repr(st)
          and nh.Status(hx("0d 00 28 08 fd ff ff ff")).count == 3 and nh.Status(hx("01 00 34 00 ff ff ff ff")).count == 1
          and nh.Status(hx("38 00 24 0a ff ff ff ff")).error == 10, f"NI driver: status blocks parsed (id, ibsta, error, "
          f"count = bytes not sent): {st!r}")
    try:
        nh.Status(hx("0c 00"))
        check(False, "NI driver: a cut-off status block parsed")
    except nh.GpibError as ex:
        check("too short" in str(ex), f"NI driver: a cut-off reply is a GpibError, not an IndexError: {ex}")
    check([nh.timeout_code(t) for t in (0, 1e-5, 0.3, 1.0, 3.0, 100.0, 200.0, 1000.0)]
          == [0xF0, 0xF1, 0xFA, 0xFB, 0xFC, 0xFF, 0x01, 0x02] and nh.MLA(7) == 0x27 and nh.MTA(0) == 0x40
          and nh.ibsta_str(0x30) == "CIC|ATN" and nh.lines_str(0xA0) == "ATN NDAC" and nh.lines_str(0) == "(none asserted)"
          and issubclass(nh.GpibTimeout, nh.GpibError) and issubclass(nh.GpibError, OSError),
          "NI driver: timeout codes as ni_usb_timeout_code(), address bytes, names; GpibTimeout < GpibError < OSError")
    # open(): ready-wait, interrupt mask, the 26 init writes, IFC -> controller-in-charge
    dev = FakeNIDev()
    dev.not_ready = 1
    NI_BUS[:] = [dev]
    gp = nh.GpibUsbHs()
    info = gp.open()
    VND = 0xC0
    check(dev.ctrl == [(VND, 0x41, 0, 0), (VND, 0x40, 0, 0), (VND, 0x40, 0, 0), (VND, 0x21, 0x300, 0)]
          and dev.halts == [0x02, 0x84] and dev.claimed and dev.out == [INIT, IFC] and dev.regs[:2] == [(3, 0x10, 0), (1, 0x1C, 0x22)]
          and len(dev.regs) == 26 and gp.ibsta == 0x30 and info["usb_serial"] == "01C3FC19" and info["serial_number"] == "01C3FC19"
          and info["ready_after_polls"] == 2 and info["bcdDevice"] == "1.01" and not dev.ren and not gp.ren_state,
          f"NI driver open: serial request, ready poll until ready, interrupt mask 0, the 26 init writes (bytes as in "
          f"probe_log.txt), IFC -> CIC|ATN; REN untouched: {info} {[x.hex(' ') for x in dev.out]}")
    check(dev.replies == [] and nh.Status(IFC_REPLY).ibsta == gp.ibsta, "NI driver: every bulk OUT got its reply read")
    # find_listener: command bytes only, then NDAC / NRFD with ATN off (the scan in probe_log.txt)
    n = len(dev.out)
    found7 = gp.find_listener(7)
    found5 = gp.find_listener(5)
    check(found7 == (True, 0x20) and found5 == (False, 0x00) and dev.got == []
          and dev.out[n:] == [hx("0c fd 00 fb 3f 40 27 00 04 00 00 00"), GTS, BSR_READ,
                              CAC, hx("0c fd 00 fb 3f 40 25 00 04 00 00 00"), GTS, BSR_READ],
          f"NI driver find_listener: UNL MTA0 LADn, ATN off, BSR read; ATN taken back first when it was off; no data "
          f"bytes: {found7} {found5} {[x.hex(' ') for x in dev.out[n:]]}")
    # command(): 16 bytes per transfer; dangerous bytes refused before anything goes out
    n = len(dev.out)
    sent = gp.command(list(range(0x21, 0x35)))   # LAD 1-20: 20 bytes
    check(sent == 20 and dev.out[n:] == [CAC, hx("0c f0 00 fb") + bytes(range(0x21, 0x31)) + NI_TERM,
                                         hx("0c fc 00 fb 31 32 33 34") + NI_TERM],
          f"NI driver command: chunks of 16 command bytes, count as ~(n-1): {[x.hex(' ') for x in dev.out[n:]]}")
    n = len(dev.out)
    for bad, name in (([0x3F, 0x14], "DCL"), ([0x27, 0x04], "SDC"), ([0x88], "GET"), ([0x11], "LLO"), ([0x09], "TCT")):
        try:
            gp.command(bad)
            check(False, f"NI driver: command {name} sent")
        except nh.GpibError as ex:
            check(name in str(ex) and "allow_dangerous" in str(ex), f"NI driver: {name} refused: {ex}")
    check(len(dev.out) == n, "NI driver: nothing goes out for a refused command")
    dev.stall = 3                                # without the guard: resent until the adapter takes it (not forever here)
    try:
        gp.command([0x3F])
        nerr = None
    except nh.GpibError as ex:
        nerr = ex
    dev.stall = 0
    check(nerr is not None and "took none" in str(nerr) and len(dev.out) == n + 1,
          f"NI driver: a command reply with nothing taken and no error -> GpibError, not an endless resend: {nerr}")
    # device_write: UNL UNT LAD MTA, ATN off, the data with EOI on its last byte, then UNL UNT
    n = len(dev.out)
    check(gp.device_write(7, b"R2\n") == 3 and dev.got == [([7], b"R2\n", True)]
          and dev.out[n:] == [hx("0c fc 00 fb 3f 5f 27 40 04 00 00 00"), GTS, hx("0d fd ff fb 00 00 08 00 52 32 0a 00 04 00 00 00"),
                              CAC, UNL_UNT],
          f"NI driver device_write: [0d, ~(n-1) lo hi, timeout fb, 0, 0, 08 EOI, 0] + data, padded, + term: "
          f"{[x.hex(' ') for x in dev.out[n:]]}")
    gp.device_write(7, b"AP -20 DM\n", eoi=False)
    check(dev.got[-1] == ([7], b"AP -20 DM\n", False) and dev.out[-3] == hx("0d f6 ff fb 00 00 00 00") + b"AP -20 DM\n\x00\x00" + NI_TERM,
          f"NI driver: eoi=False leaves the EOI flag off; 10 bytes padded to 4: {dev.out[-3].hex(' ')}")
    # error 8 (nobody at the address): GpibError code 8, the bus addressed back to idle, and usable afterwards
    n = len(dev.out)
    try:
        gp.device_write(9, b"R2\n")
        nerr = None
    except nh.GpibError as ex:
        nerr = ex
    check(isinstance(nerr, nh.GpibError) and not isinstance(nerr, nh.GpibTimeout) and isinstance(nerr, OSError) and nerr.code == 8
          and "no listener" in str(nerr) and dev.out[-2:] == [CAC, UNL_UNT] and len(dev.got) == 2,
          f"NI driver: a write nobody takes -> GpibError code 8 (an OSError), then UNL UNT: {nerr!r}")
    gp.device_write(7, b"R3\n")
    check(dev.got[-1] == ([7], b"R3\n", True) and gp.ibsta & nh.CIC, "NI driver: the bus works after error 8")
    dev.powered = False                          # no instrument on the bus switched on: the command bytes fail (5)
    try:
        gp.device_write(7, b"R2\n")
        nerr = None
    except nh.GpibError as ex:
        nerr = ex
    dev.powered = True
    check(getattr(nerr, "code", None) == 5 and len(dev.got) == 3, f"NI driver: no bus -> GpibError code 5: {nerr!r}")
    dev.gpib_error = 10                          # the listener never takes the bytes: the adapter's GPIB timeout
    try:
        gp.device_write(7, b"R2\n")
        nerr = None
    except nh.GpibError as ex:
        nerr = ex
    dev.gpib_error = None
    check(isinstance(nerr, nh.GpibTimeout) and nerr.code == 10 and dev.out[-2:] == [CAC, UNL_UNT],
          f"NI driver: GPIB timeout -> GpibTimeout code 10: {nerr!r}")
    # no reply on USB: STOP request (control 0x20), then the aborted reply is read (error 1, ABORTED)
    dev.hang, n_ctrl = 1, len(dev.ctrl)
    try:
        gp.device_write(7, b"R2\n")
        nerr = None
    except nh.GpibError as ex:
        nerr = ex
    check(dev.ctrl[n_ctrl:] == [(VND, 0x20, 0, 0)] and getattr(nerr, "code", None) == 1 and not isinstance(nerr, nh.GpibTimeout)
          and dev.replies == [] and dev.out[-2:] == [CAC, UNL_UNT],
          f"NI driver: a USB read timeout sends the STOP request and reads the aborted reply (error 1): {nerr!r}")
    gp.device_write(7, b"R3\n")
    check(dev.got[-1] == ([7], b"R3\n", True), "NI driver: the bus works after a STOP")
    # serial poll of a device that never talks (the exact transfers in probe_log.txt), then GTL
    n = len(dev.out)
    check(gp.serial_poll(7) is None and gp.gtl(7) and dev.out[n:] == [
        hx("0c fd 00 fb 3f 20 18 00 04 00 00 00"), hx("0c ff 00 fb 47 00 00 00 04 00 00 00"), GTS,
        hx("0a 00 00 fa ff ff 00 00 09 02 00 01 0a 51 01 0a 55 00 00 00 04 00 00 00"), hx("01 01 00 00 04 00 00 00"),
        hx("0c fe 00 fb 19 5f 00 00 04 00 00 00"), hx("0c fc 00 fb 3f 27 01 3f 04 00 00 00")],
          f"NI driver: serial poll with no answer -> None (read reply parsed: one empty block, error 10); GTL: "
          f"{[x.hex(' ') for x in dev.out[n:]]}")
    # close: REN off, interrupt mask 0, chip reset, interface released; a second close does nothing
    gp.remote_enable(True)
    check(dev.ren and gp.ren_state and dev.out[-1] == REN_ON, "NI driver: REN on (AUXMR 0x1f)")
    n, n_ctrl = len(dev.out), len(dev.ctrl)
    gp.close()
    gp.close()
    check(dev.out[n:] == [REN_OFF, CHIP_RESET] and dev.ctrl[n_ctrl:] == [(VND, 0x21, 0x300, 0)] and not dev.ren
          and not gp.ren_state and not dev.claimed and dev.disposed == 1 and gp.dev is None,
          f"NI driver close: REN off, interrupt mask 0, chip reset (AUX_CR, dev3 0x10 = 0), released, once: "
          f"{[x.hex(' ') for x in dev.out[n:]]}")
    # an unplugged adapter: close stops at the first failed step and does not raise; an adapter chosen by serial
    dev, dev2 = FakeNIDev(), FakeNIDev("01D00002")
    NI_BUS[:] = [dev, dev2]
    gp = nh.GpibUsbHs("01D00002")
    gp.open()
    gp.remote_enable(True)
    check(dev.out == [] and dev2.out[-1] == REN_ON and gp.info["usb_serial"] == "01D00002", "NI driver: open(serial) takes that adapter")
    dev2.gone = True
    n_ctrl = len(dev2.ctrl)
    try:
        gp.close()
        nerr = None
    except Exception as ex:
        nerr = ex
    check(nerr is None and gp.dev is None and gp.ren_state and dev2.disposed == 1 and len(dev2.ctrl) == n_ctrl
          and dev2.out[-2:] == [REN_ON, REN_OFF],
          f"NI driver: close of an unplugged adapter stops after the failed REN off (no interrupt mask, no chip reset), "
          f"releases it, does not raise ({nerr!r})")
    # open failures release the device: busy, never ready, unknown serial, none plugged in
    dev = FakeNIDev()
    dev.busy = True
    NI_BUS[:] = [dev]
    gp = nh.GpibUsbHs()
    try:
        gp.open()
        nerr = None
    except USBError as ex:
        nerr = ex
    check(nerr is not None and nerr.errno == 16 and gp.dev is None and not dev.claimed and dev.disposed == 1,
          f"NI driver: a busy adapter (claim fails) is released again: {nerr!r}")
    dev = FakeNIDev()
    dev.not_ready = 5
    gp.dev = dev
    try:
        gp._hs_wait_for_ready(tries=2)
        nerr = None
    except nh.GpibError as ex:
        nerr = ex
    check(nerr is not None and "never reported ready" in str(nerr), f"NI driver: no ready reply -> GpibError: {nerr}")
    for sn, bus in (("01XXXXXX", [FakeNIDev()]), (None, [])):
        NI_BUS[:] = bus
        try:
            nh.GpibUsbHs(sn).open()
            nerr = None
        except nh.GpibError as ex:
            nerr = ex
        check(str(nerr) == "no GPIB-USB-HS (3923:709b) found" and (not bus or bus[0].ctrl == []),
              f"NI driver: no adapter (with serial {sn}) -> GpibError, nothing touched: {nerr}")
    # find_adapters: USB descriptors only
    NI_BUS[:] = [FakeNIDev(), FakeNIDev(None)]
    check(nh.find_adapters() == ["01C3FC19", ""] and NI_FIND == {"find_all": True, "idVendor": 0x3923, "idProduct": 0x709B}
          and all(d.out == [] and d.ctrl == [] and not d.claimed for d in NI_BUS),
          f"NI driver find_adapters: serial numbers (3923:709b), an unreadable one as '', no transfer: {NI_FIND}")
    print("   NI GPIB-USB-HS driver (ni_usb_hs.py, fake pyusb answering like probe_log.txt): init writes, IFC, command "
          "chunks, device_write with LF + EOI, errors 5 / 8 / 10, STOP on a USB timeout, serial poll, close")

    # hp8656b's ni_usb backend on the driver above
    nlog = []
    ngen = hp8656b.HP8656B(log=nlog.append)
    dev = FakeNIDev()
    NI_BUS[:] = [dev]
    check(ngen.open("", "ni_usb", 7) == 7 and ngen.connected and ngen.backend == "ni_usb" and ngen.adapter == "NI GPIB-USB-HS 01C3FC19"
          and dev.out == [INIT, IFC, REN_ON] and dev.ren and dev.claimed,
          f"NI: open = claim, init, IFC, REN on; the adapter named by its serial: {ngen.adapter!r}")
    check(any("connected via NI GPIB-USB-HS 01C3FC19 (IFC sent, REN on), GPIB address 7" in s for s in nlog), f"NI: connect logged: {nlog}")
    ngen.set_frequency(141.51803e6)
    ngen.set_level(-20)
    ngen.rf(True)
    ngen.write("AM 30 PC")
    ngen.write("+X")                             # '+' is refused only on a Prologix (whose adapter it would reconfigure)
    check(dev.got == [([7], b"FR 141.51803 MZ\n", True), ([7], b"AP -20 DM\n", True), ([7], b"R3\n", True),
                      ([7], b"AM 30 PC\n", True), ([7], b"+X\n", True)],
          f"NI: every command one data write to GPIB address 7, LF-terminated with EOI (as visa / prologix send it): {dev.got}")
    n = len(dev.out)
    for ni_bad in ("R2\nR3", "AP -20 DM µ"):
        try:
            ngen.write(ni_bad)
            check(False, f"NI: raw command {ni_bad!r} accepted")
        except hp8656b.SigGenError:
            pass
    check(len(dev.out) == n, "NI: a raw command with a newline or non-ASCII is refused before anything is sent")
    # nobody listening (error 8, NO_LISTENER; error 5, NO_BUS): SigGenError, the session kept
    nobody = []
    for ni_cut, ni_name in (("listeners", "NO_LISTENER"), ("powered", "NO_BUS")):
        setattr(dev, ni_cut, set() if ni_cut == "listeners" else False)
        ncaught = None
        try:
            ngen.rf(False)
        except hp8656b.SigGenError as ex:
            ncaught = ex
        check(type(ncaught) is hp8656b.SigGenError and ngen.connected and ngen.rf_on is True and dev.ren and dev.claimed
              and str(ncaught) == f"no instrument answered at GPIB address 7 (R2 not delivered, {ni_name}): is the 8656B on, at "
                                  "that address, and cabled?", f"NI: {ni_name} -> SigGenError, the connection stays open: {ncaught!r}")
        nobody.append(ncaught)
        dev.listeners, dev.powered = {7}, True
    print(f"   NI write error 8 -> {nobody[0].__class__.__name__}: {nobody[0]}")
    ngen.rf(False)
    check(dev.got[-1] == ([7], b"R2\n", True) and ngen.rf_on is False, "NI: the bus works again after nobody answered")
    # GPIB timeout, another GPIB error, an adapter that stops answering, an unplugged one: SigGenLinkError, closed
    for ni_case, ni_text, ni_note in ((("gpib_error", 10), "GPIB error 10 (TIMEOUT)", "REN off: the 8656B is back in LOCAL"),
                                      (("gpib_error", 3), "GPIB error 3 (ADDRESSING)", "REN off: the 8656B is back in LOCAL"),
                                      (("hang", 2), "adapter did not answer (USB timeout)", "REN not cleared"),
                                      (("gone", True), "USBError: [Errno 19] No such device", "REN not cleared")):
        dev = FakeNIDev()
        NI_BUS[:] = [dev]
        ngen.open("", "ni_usb")
        ngen.rf(True)
        setattr(dev, *ni_case)
        nlog.clear()
        ncaught = None
        try:
            ngen.rf(False)
        except (OSError, hp8656b.SigGenError) as ex:      # what SigGenPanel._send catches; OSError = link lost there
            ncaught = ex
        check(isinstance(ncaught, hp8656b.SigGenLinkError) and isinstance(ncaught, OSError) and not ngen.connected
              and ngen.rf_on is None and ni_text in str(ncaught) and not dev.claimed and dev.disposed == 1
              and len(nlog) == 1 and nlog[0].startswith("HP 8656B: NI GPIB-USB-HS 01C3FC19 released, " + ni_note),
              f"NI: {ni_case} -> SigGenLinkError naming it, the adapter released, the log says whether REN went off: "
              f"{ncaught} / {nlog}")
        if ni_case == ("gpib_error", 10):
            check(dev.out[-2:] == [REN_OFF, CHIP_RESET] and not dev.ren, "NI: after a GPIB timeout close still clears REN")
        if ni_case == ("gone", True):
            print(f"   NI adapter unplugged on R2 -> {ncaught.__class__.__name__}: {ncaught}")
    # close: REN off (the 8656B back in LOCAL), chip reset, released; an adapter chosen by serial number
    dev, dev2 = FakeNIDev(), FakeNIDev("01D00002", listeners=(9,))
    NI_BUS[:] = [dev, dev2]
    ngen.open("01D00002", "ni_usb", 9)
    ngen.rf(True)
    check(ngen.adapter == "NI GPIB-USB-HS 01D00002" and ngen.address == 9 and dev.out == [] and dev2.got == [([9], b"R3\n", True)],
          "NI: an adapter chosen by serial number, address 9")
    ngen.close()
    ngen.open("auto", "ni_usb")
    nlog.clear()
    ngen.close()
    check(dev.out[-2:] == [REN_OFF, CHIP_RESET] and not dev.claimed and not ngen.connected
          and nlog == ["HP 8656B: NI GPIB-USB-HS 01C3FC19 released, REN off: the 8656B is back in LOCAL"],
          f"NI: 'auto' = first adapter; close() clears REN, resets the chip, releases the adapter: {nlog}")
    # open failures: each a clear SigGenError, nothing left open
    for ni_case, ni_target, ni_msg in (
            ("none", "", "cannot open the NI GPIB-USB-HS: no GPIB-USB-HS (3923:709b) found"),
            ("none", "01XXXXXX", "cannot open the NI GPIB-USB-HS 01XXXXXX: no GPIB-USB-HS (3923:709b) found"),
            ("busy", "", "cannot open the NI GPIB-USB-HS: USBError: [Errno 16] Resource busy (is another program using it?)"),
            ("libusb", "", "cannot open the NI GPIB-USB-HS: NoBackendError: No backend available: brew install libusb"),
            ("no_cic", "", "NI GPIB-USB-HS 01C3FC19: not controller-in-charge after IFC (status 0x0010): unplug it, plug it "
                           "in again and Connect"),
            ("ren", "", "NI GPIB-USB-HS 01C3FC19: REN on failed: GPIB error 2 (ATN_STATE)")):
        dev = FakeNIDev()
        NI_BUS[:] = [] if ni_case == "none" else [dev]
        dev.busy, dev.no_cic, dev.ren_error, NI_NO_LIBUSB[0] = ni_case == "busy", ni_case == "no_cic", 2 * (ni_case == "ren"), ni_case == "libusb"
        try:
            ngen.open(ni_target, "ni_usb")
            nerr = None
        except hp8656b.SigGenError as ex:
            nerr = ex
        NI_NO_LIBUSB[0] = False
        check(str(nerr) == ni_msg and not isinstance(nerr, hp8656b.SigGenLinkError) and not ngen.connected and not dev.claimed
              and not dev.ren and (ni_case not in ("no_cic", "ren") or dev.out[-1] == CHIP_RESET),
              f"NI open, {ni_case}: {nerr}")
    # without pyusb: a message that names it, and no adapters listed
    sys.modules["usb"] = None
    sys.modules.pop("ni_usb_hs", None)
    try:
        ngen.open("", "ni_usb")
        nerr = None
    except hp8656b.SigGenError as ex:
        nerr = ex
    check(str(nerr) == "pyusb is not installed: pip install pyusb (needs libusb: brew install libusb)" and not ngen.connected
          and hp8656b.ni_adapters() == [], f"NI without pyusb: {nerr}")
    print(f"   NI without pyusb -> {nerr}")
    sys.modules.update({"usb": usb_pkg, "ni_usb_hs": nh})
    # the adapter list (ni_usb_hs.find_adapters); [] without libusb
    NI_BUS[:] = [FakeNIDev(), FakeNIDev(None)]
    check(hp8656b.ni_adapters() == ["01C3FC19", ""] and NI_FIND == {"find_all": True, "idVendor": 0x3923, "idProduct": 0x709B},
          f"NI: adapters listed by serial number (3923:709b), an unreadable one as '': {NI_FIND}")
    NI_NO_LIBUSB[0] = True
    check(hp8656b.ni_adapters() == [], "NI: no libusb -> no adapters listed (no error)")
    NI_NO_LIBUSB[0] = False
    # PPG_NO_VISA=1 (emulators, previews): no USB scan, no adapter opened, even with pyusb there
    os.environ["PPG_NO_VISA"] = "1"
    NI_FIND.clear()
    try:
        ngen.open("", "ni_usb")
        nerr = None
    except hp8656b.SigGenError as ex:
        nerr = ex
    check(hp8656b.ni_adapters() == [] and NI_FIND == {} and nerr is not None and "PPG_NO_VISA" in str(nerr)
          and all(d.ctrl == [] and d.out == [] for d in NI_BUS) and not ngen.connected,
          f"NI with PPG_NO_VISA=1: nothing scanned, open refused before the adapter is touched ({nerr})")
finally:
    os.environ.pop("PPG_NO_VISA", None)
    if ni_env is not None:
        os.environ["PPG_NO_VISA"] = ni_env
    NI_BUS.clear()
    for ni_mod, ni_was in ni_saved.items():     # not 'm': the Manual setup further down
        if ni_was is NI_UNSET:
            sys.modules.pop(ni_mod, None)
        else:
            sys.modules[ni_mod] = ni_was
print("   NI GPIB-USB-HS backend: claim, init, IFC, REN at open; LF + EOI writes to the address; nobody listening keeps "
      "the connection; USB / bus errors close it; REN off at close; pyusb named when missing")


class FakeVisaError(Exception):                 # not an OSError, like pyvisa.errors.VisaIOError
    error_code = -1073807265                    # VI_ERROR_NLISTENERS: the 8656B is switched off


class FakeGpib:
    def __init__(self, res):
        self.res, self.sent, self.dead, self.closed = res, [], False, False

    def write(self, cmd):
        if self.dead:
            raise FakeVisaError("VI_ERROR_NLISTENERS (-1073807265): No listeners condition is detected")
        self.sent.append(cmd)

    def close(self):
        self.closed = True


class FakeRM:
    listing = []

    def open_resource(self, res):
        return FakeGpib(res)

    def list_resources(self):
        return list(self.listing)


saved_pyvisa = sys.modules.get("pyvisa")
sys.modules["pyvisa"] = types.SimpleNamespace(ResourceManager=FakeRM)
try:
    check(gen.open("GPIB0::9::INSTR", "visa") == 9 and gen.address == 9, "VISA: the address comes from the resource string")
    check(gen.open("", "visa", 12) == 12 and gen._inst.res == "GPIB0::12::INSTR", "VISA: resource built from the address")
    try:
        gen.open("GPIB0::7::INSTR", "visa", 9)
        check(False, "VISA resource address 7 opened while address 9 was asked for")
    except hp8656b.SigGenError as ex:
        check(not gen.connected, f"VISA address mismatch refused: {ex}")
        print(f"   VISA GPIB0::7::INSTR with addr 9 -> {ex}")
    gen.open("GPIB0::7::INSTR", "visa", 7)
    ginst = gen._inst
    gen.rf(True)
    ginst.dead = True
    gcaught = None
    try:
        gen.rf(False)
    except (OSError, hp8656b.SigGenError) as ex:       # what SigGenPanel._send catches; OSError = link lost there
        gcaught = ex
    check(isinstance(gcaught, hp8656b.SigGenLinkError) and isinstance(gcaught, OSError) and not gen.connected and ginst.closed
          and ginst.sent == ["R3"], f"a VISA error (not an OSError) becomes SigGenLinkError and closes the driver: {gcaught!r}")
    print(f"   VISA write error on R2 -> {type(gcaught).__name__}: {gcaught}")
    scan_env = os.environ.pop("PPG_NO_VISA", None)       # pyvisa is FakeRM here: scan it even when the caller set PPG_NO_VISA
    FakeRM.listing = ["USB0::0x2A8D::0x1797::MY00000001::INSTR", "ASRL/dev/ttyUSB0::INSTR", "ASRL/dev/cu.usbmodem1101::INSTR",
                      "GPIB0::7::INSTR", "USB0::0x2A8D::0x1797::MY00000001::RAW"]
    check(dsox.list_resources() == ["USB0::0x2A8D::0x1797::MY00000001::INSTR"], f"scope list: USB instruments only {dsox.list_resources()}")
    FakeRM.listing = []
    sres, swhy = dsox.find_resources()
    check(sres == [] and "no USB instrument" in swhy, f"empty scope list explained: {swhy}")
    sys.modules["pyvisa"] = None
    sres, swhy = dsox.find_resources()
    check(sres == [] and "pyvisa is not installed" in swhy, f"missing pyvisa explained: {swhy}")
    if scan_env is not None:
        os.environ["PPG_NO_VISA"] = scan_env
finally:
    if saved_pyvisa is None:
        sys.modules.pop("pyvisa", None)
    else:
        sys.modules["pyvisa"] = saved_pyvisa

print("== 2b3. LTC-20 temperature controller (ltc20.py) on the HP 8656B's GPIB bus; experiment rows with a temperature")
import threading
import ltc20
check(ltc20.parse_reading("  77.123K;") == (77.123, "K") and ltc20.parse_reading("4.2K") == (4.2, "K")
      and ltc20.parse_reading(" 300.000 C;") == (300.0, "C"), "LTC replies: the value and its unit")
for bad, why in ((". . . . .K;", "no reading"), ("------ ;", "no reading"), ("  -1.00K;", "over or under range"),
                 ("ERR;", "cannot read")):
    try:
        ltc20.parse_reading(bad)
        check(False, f"LTC reply {bad!r} accepted")
    except ltc20.LTCError as ex:
        check(why in str(ex), f"LTC reply {bad!r} refused: {ex}")
for bad in ("abc", 0.5, 401, float("nan"), float("inf"), -3):
    try:
        ltc20.check_setpoint(bad)
        check(False, f"set point {bad!r} accepted")
    except ValueError:
        pass
for bad in (16, -1, "x"):
    try:
        ltc20.check_address(bad)
        check(False, f"LTC address {bad!r} accepted")
    except ValueError:
        pass
check(ltc20.check_setpoint("77.5") == 77.5 and ltc20.check_address(" 15 ") == 15, "set point and address in range")
gap0, sgap0, ltc20.GAP_S, ltc20.SET_GAP_S = ltc20.GAP_S, ltc20.SET_GAP_S, 0.0, 0.0
try:
    fake = ltc20.FakeLTC20(address=15, t0=295.0, tau_s=0)
    tc = ltc20.LTC20(fake, 15)
    check(tc.identify().startswith("Conductus LTC-20") and tc.temperature() == 295.0 and tc.state() == 0 and tc.heater() == 0.0,
          "LTC-20: *IDN?, sensor 1, state (MONITOR), heater")
    n = len(fake.got)
    check(tc.set_setpoint(80) == 80.0 and fake.istate == 1
          and fake.got[n:] == ["SETP1,80.000;", "QSETP?1;", "QISTATE?;", "SCONT;", "QISTATE?;"],
          f"set point: SETP, read back, CONTROL switched on when it was in MONITOR: {fake.got[n:]}")
    n = len(fake.got)
    check(tc.set_setpoint(90.25) == 90.25 and fake.got[n:] == ["SETP1,90.250;", "QSETP?1;", "QISTATE?;"],
          f"already in CONTROL: no SCONT: {fake.got[n:]}")
    fake.istate = 2
    try:
        tc.set_setpoint(100)
        check(False, "a set point during autotune was taken as regulating")
    except ltc20.LTCError as ex:
        check("autotune" in str(ex), f"autotune running: refused: {ex}")
    fake.istate = 1
    fake.unit = "C"
    try:
        tc.temperature()
        check(False, "a reading in °C was taken as K")
    except ltc20.LTCError as ex:
        check("display unit to K" in str(ex), f"°C display refused: {ex}")
    fake.unit, fake.sensor_ok = "K", False
    r = tc.read_all()
    check(r["t"] is None and r["sp"] == 100.0 and r["state"] == 1 and "no sensor 1 reading" in r["errors"][0],
          f"read_all: a missing sensor is an error of that reading only: {r}")
    fake.sensor_ok = True
    real_write = fake.bus_write
    fake.bus_write = lambda a, c: fake.got.append(c)          # a controller that ignores SETP
    try:
        tc.set_setpoint(120)
        check(False, "a set point the controller did not take was accepted")
    except ltc20.LTCError as ex:
        check("holds 100.000 K" in str(ex), f"set point read back differs: {ex}")
    fake.bus_write = real_write
    check(tc.release() == "SLLOCK0;" and not fake.locked, "release: SLLOCK0 frees the front panel")
    tc2 = ltc20.LTC20(fake, 15, sensor=2)
    check(tc2.temperature() == 295.0 and fake.got[-1] == "QSAMP?2;", "sensor 2 read with QSAMP?2")
    real_query = fake.bus_query

    def no_heater(a, c, timeout_s=1.0):                        # a controller that does not answer QHEAT?
        if c.startswith("QHEAT"):
            raise hp8656b.SigGenError(f"no reply from GPIB address {a} to {c}")
        return real_query(a, c, timeout_s)
    fake.bus_query = no_heater
    r = tc2.read_all()
    check(r["t"] == 295.0 and r["heater"] is None and r["state"] == 1 and r["errors"] == ["heater: no reply from GPIB "
                                                                                          "address 15 to QHEAT?;"],
          f"no reply to QHEAT?: only the heater reading is missing, the poll goes on: {r}")
    fake.bus_query = lambda a, c, timeout_s=1.0: (_ for _ in ()).throw(hp8656b.SigGenError("no reply"))
    try:
        tc2.read_all()
        check(False, "a poll with no temperature reply counted as a reading")
    except hp8656b.SigGenError:
        pass
    fake.bus_query = real_query
finally:
    ltc20.GAP_S, ltc20.SET_GAP_S = gap0, sgap0

# the bus: Prologix '++addr' for the other instrument, '++eot' set once, '++read eoi', and back to the 8656B's address
gm5, gs5 = os.openpty()
tty.setraw(gs5)
pl_seen, pl_answers, pl_stop = [], {"QSAMP?1;": b"  77.000K;\n"}, threading.Event()


def prologix_with_ltc(m):
    """An adapter with an LTC-20 behind it, until pl_stop is set (it must have ended before the pty is closed: on macOS
    a close() waits for a read() of the same pty)."""
    import select
    answer_ver(m, b"Prologix GPIB-USB Controller version 6.107\r\n")
    buf, asked = b"", None
    while not pl_stop.is_set():
        if not select.select([m], [], [], 0.05)[0]:
            continue
        try:
            c = os.read(m, 1)
        except OSError:
            return
        if not c:
            return
        buf += c
        if buf.endswith(b"\n"):
            line, buf = buf.decode().strip(), b""
            pl_seen.append(line)
            if line in pl_answers:
                asked = line
            elif line == "++read eoi" and asked:      # the instrument talks only when read
                os.write(m, pl_answers[asked])
                asked = None


pl_thread = threading.Thread(target=prologix_with_ltc, args=(gm5,), daemon=True)
pl_thread.start()
pg = hp8656b.HP8656B()
pg.open(os.ttyname(gs5), "prologix", 7)
r1 = pg.bus_query(15, "QSAMP?1;")
pg.rf(False)
pg.bus_write(15, "SLLOCK0;")
check(wait_until(lambda: "SLLOCK0;" in pl_seen, 2) and r1.strip() == "77.000K;"
      and pl_seen[7:] == ["++addr 15", "++eot_char 10", "++eot_enable 1", "QSAMP?1;", "++read eoi", "++addr 7", "R2",
                          "++addr 15", "SLLOCK0;"],
      f"Prologix: the LTC-20 addressed and read up to EOI, the 8656B addressed again before R2: {r1!r} {pl_seen[7:]}")
t0 = time.monotonic()
try:
    pg.bus_query(15, "QHEAT?;", timeout_s=0.3)
    check(False, "no reply taken as a reply")
except hp8656b.SigGenError as ex:
    check(not isinstance(ex, hp8656b.SigGenLinkError) and pg.connected and "no reply from GPIB address 15" in str(ex)
          and time.monotonic() - t0 < 2, f"Prologix: no reply is an instrument error, the link stays: {ex}")
for addr, cmd, why in ((7, "QSAMP?1;", "is the HP 8656B's"), (15, "++clr", "not starting with '+'"), (15, "A;\nB;", "plain ASCII")):
    try:
        pg.bus_query(addr, cmd)
        check(False, f"bus_query({addr}, {cmd!r}) accepted")
    except hp8656b.SigGenError as ex:
        check(why in str(ex), f"bus_query({addr}, {cmd!r}) refused: {ex}")
pg.close()
try:
    pg.bus_query(15, "QSAMP?1;")
    check(False, "a bus query with the adapter closed")
except hp8656b.SigGenError as ex:
    check("HP 8656B panel" in str(ex), f"adapter closed: {ex}")
pl_stop.set()
pl_thread.join(2)
for fd in (gm5, gs5):
    os.close(fd)


class LtcVisa(FakeGpib):                         # a VISA session to the LTC-20: write, then read the reply
    def __init__(self, res):
        super().__init__(res)
        self.timeout, self.reply, self.error = None, None, None

    def write(self, cmd):
        super().write(cmd)
        self.reply = "  77.000K;" if cmd == "QSAMP?1;" else None

    def read(self):
        if self.error is not None:
            raise self.error
        if self.reply is None:
            ex = FakeVisaError("VI_ERROR_TMO (-1073807339): Timeout expired before operation completed")
            ex.error_code = hp8656b.VI_ERROR_TMO
            raise ex
        return self.reply


class LtcRM(FakeRM):
    opened = []

    def open_resource(self, res):
        LtcRM.opened.append(res)
        return LtcVisa(res) if res == "GPIB0::15::INSTR" else FakeGpib(res)


sys.modules["pyvisa"] = types.SimpleNamespace(ResourceManager=LtcRM)
try:
    vg = hp8656b.HP8656B()
    vg.open("GPIB0::7::INSTR", "visa", 7)
    r2, r3 = vg.bus_query(15, "QSAMP?1;"), vg.bus_query(15, "QSAMP?1;", timeout_s=0.5)
    ltc_res = vg._others[15]
    check(r2 == r3 == "  77.000K;" and LtcRM.opened == ["GPIB0::7::INSTR", "GPIB0::15::INSTR"] and ltc_res.timeout == 500,
          f"VISA: a second resource on the same board for the LTC-20, opened once: {LtcRM.opened}")
    try:
        vg.bus_query(15, "QHEAT?;")
        check(False, "VISA timeout taken as a reply")
    except hp8656b.SigGenError as ex:
        check(not isinstance(ex, hp8656b.SigGenLinkError) and vg.connected, f"VISA timeout: an instrument error, link kept: {ex}")
    ltc_res.error = FakeVisaError("VI_ERROR_IO (-1073807298): Could not perform operation because of I/O error")
    ltc_res.error.error_code = -1073807298
    try:
        vg.bus_query(15, "QSAMP?1;")
        check(False, "VISA I/O error taken as a reply")
    except hp8656b.SigGenError as ex:
        check(isinstance(ex, hp8656b.SigGenLinkError) and not vg.connected and ltc_res.closed,
              f"VISA I/O error: the link is lost, both sessions closed: {ex}")
finally:
    if saved_pyvisa is None:
        sys.modules.pop("pyvisa", None)
    else:
        sys.modules["pyvisa"] = saved_pyvisa

# experiment rows: temperature, equilibrate, the tolerance, lists inside lists (one level)
edir = tempfile.mkdtemp(dir=RUN)
ea, eb = os.path.join(edir, "a.json"), os.path.join(edir, "b.json")
for p in (ea, eb):
    with open(p, "w") as f:
        f.write(core.Setup().to_json())
inner = os.path.join(edir, "inner.exp.json")
with open(inner, "w") as f:
    f.write(core.Experiment(items=[core.ExperimentItem("a.json", "1"), core.ExperimentItem(eb, "2"),
                                   core.ExperimentItem("a.json", "1", enabled=False)]).to_json())
check(core.expand_list(inner) == [(ea, "1"), (eb, "2")] and core.is_experiment_list(inner) and not core.is_experiment_list(ea)
      and not core.is_experiment_list(os.path.join(edir, "missing.json")),
      f"a list as a row: its enabled rows, relative paths from its own folder: {core.expand_list(inner)}")
# a list sent with its programs in one folder (PICO Pulse Designer's Collect into folder: bare names), read from another
# working folder: beside the list first, else from the working folder (the bench lists), absolute as it is
sent, cwd_dir, here = tempfile.mkdtemp(dir=RUN), tempfile.mkdtemp(dir=RUN), os.getcwd()
os.makedirs(os.path.join(sent, "more"))
for p in (os.path.join(sent, "echo.json"), os.path.join(sent, "more", "t2.json"), os.path.join(cwd_dir, "echo.json"),
          os.path.join(cwd_dir, "local.json")):
    with open(p, "w") as f:
        f.write(core.Setup().to_json())
rows = ["echo.json", "more/t2.json", "local.json", "missing.json", ea]
sent_list = os.path.join(sent, "sent.exp.json")
with open(sent_list, "w") as f:
    f.write(json.dumps({"items": [{"path": p, "repeat": "1", "enabled": True} for p in rows], "settle": "1 s"}))
try:
    os.chdir(cwd_dir)                                   # holds a decoy echo.json, and local.json that only it has
    got = [it.path for it in core.read_experiment_list(sent_list).items]
    want = [os.path.join(sent, "echo.json"), os.path.join(sent, "more", "t2.json"), "local.json",
            os.path.join(sent, "missing.json"), ea]
    check(got == want and [it.path for it in core.Experiment.from_json(open(sent_list).read()).items] == rows,
          f"list rows: bare names beside the list (not the working folder's decoy), else the working folder's, "
          f"absolute as written; without a folder as written: {got}")
    back = core.Experiment(items=[core.ExperimentItem(p) for p in want]).to_json(sent)
    check([it["path"] for it in json.loads(back)["items"]] == rows,
          f"Save list in that folder writes the same: relative inside it (with /), the others as they were: {back}")
    check(core.relative_row_path(os.path.join(os.path.dirname(sent), "x.json"), sent) == os.path.join(os.path.dirname(sent), "x.json")
          and core.relative_row_path(os.path.join(sent, "..x.json"), sent) == "..x.json",
          "a file above the list's folder stays absolute ('..' never written); a name starting '..' is inside")
    with open(inner, "w") as f:
        f.write(core.Experiment(items=[core.ExperimentItem("a.json", "1"), core.ExperimentItem("local.json", "2")]).to_json())
    check(core.expand_list(inner) == [(ea, "1"), ("local.json", "2")],
          f"a list as a row, from another working folder: the same rule: {core.expand_list(inner)}")
finally:
    os.chdir(here)
with open(inner, "w") as f:
    f.write(core.Experiment(items=[core.ExperimentItem("a.json", "1"), core.ExperimentItem(eb, "2")]).to_json())
for name, items, why in (("outer", [core.ExperimentItem(inner)], "one level of lists only"),
                         ("warm", [core.ExperimentItem(ea, "1", True, "80")], "give the temperature to the outer row"),
                         ("none", [core.ExperimentItem(ea, "1", False)], "no enabled rows")):
    p = os.path.join(edir, name + ".exp.json")
    with open(p, "w") as f:
        f.write(core.Experiment(items=items).to_json())
    try:
        core.expand_list(p)
        check(False, f"list {name} accepted as a row")
    except ValueError as ex:
        check(why in str(ex), f"list {name} as a row refused: {ex}")
hot = core.Experiment(items=[core.ExperimentItem(inner, "1", True, "77.5", "20", "0.2"), core.ExperimentItem(ea)], t_band="0.05")
d_hot = json.loads(hot.to_json())
check(core.Experiment.from_json(hot.to_json()) == hot and d_hot["t_band"] == "0.05" and "temperature" not in d_hot["items"][1]
      and d_hot["items"][0]["tolerance"] == "0.2" and hot.items[0].tolerance_k() == 0.2 and hot.items[1].tolerance_k() is None,
      "an experiment list with temperatures: saved and read back the same; empty fields left out")
plain = json.loads(core.Experiment(items=[core.ExperimentItem(ea)]).to_json())
check("t_band" not in plain and set(plain["items"][0]) == {"path", "repeat", "enabled"},
      "a list without temperatures is written as before them")
it = core.ExperimentItem(ea, "1", True, " 77.5 K ", "20")
check(it.setpoint_k() == 77.5 and it.hold_s() == 1200 and core.ExperimentItem(ea, equilibrate="30 s").hold_s() == 30
      and core.ExperimentItem(ea).setpoint_k() is None and core.ExperimentItem(ea).hold_s() == 0 and hot.band_k() == 0.05,
      "temperature in K, equilibrate (a bare number is minutes), tolerance")
for bad in (core.ExperimentItem(ea, temperature="abc"), core.ExperimentItem(ea, temperature="0"),
            core.ExperimentItem(ea, equilibrate="-1"), core.ExperimentItem(ea, equilibrate="x")):
    try:
        bad.setpoint_k()
        bad.hold_s()
        check(False, f"bad experiment row accepted: {bad}")
    except ValueError:
        pass
for bad in ("0", "x", "-0.1"):
    try:
        core.Experiment(t_band=bad).band_k()
        check(False, f"tolerance {bad!r} accepted")
    except ValueError:
        pass
plain_setup = core.Setup()
check("temp" not in json.loads(plain_setup.to_json()) and plain_setup.temp_target() is None
      and core.Setup.from_json(plain_setup.to_json()).temp == core.default_temp(),
      "a setup without a temperature is written as before (no temp fields)")
warm = core.Setup(temp_manual={"setpoint_k": "80 K", "tolerance_k": "", "hold": "5"})
d_warm, warm2 = json.loads(warm.to_json()), core.Setup.from_json(warm.to_json())
check(d_warm["temp"] == core.default_temp() and d_warm["temp_manual"] == {"setpoint_k": "80 K", "tolerance_k": "", "hold": "5"} and warm2 == warm
      and warm2.temp_target("manual") == (80.0, 300.0, None) and warm2.temp_target("sequence") is None
      and core.Setup(temp={"setpoint_k": "80", "tolerance_k": "0.5 K", "hold": ""}).temp_target("sequence") == (80.0, 0.0, 0.5),
      f"a tab's temperature: saved for that tab only, set point 80 K and hold 5 min read back: {d_warm['temp_manual']}")
for bad in ({"setpoint_k": "x", "hold": ""}, {"setpoint_k": "80", "hold": "-2"}, {"setpoint_k": "0", "hold": ""},
            {"setpoint_k": "80", "tolerance_k": "0"}, {"setpoint_k": "80", "tolerance_k": "y"}):
    try:
        core.Setup(temp=bad).temp_target("sequence")
        check(False, f"tab temperature {bad} accepted")
    except ValueError:
        pass
print("   LTC-20: replies, set point (read back, CONTROL), autotune / °C / no sensor refused; the bus over Prologix "
      "(++addr, ++read eoi) and VISA (second resource); rows with T / Equilibrate, lists inside lists (one level)")

slog = []
sc = dsox.DSOX2002A(log=slog.append)
sf = dsox.FakeScope()
check(sc.open("USB0::FAKE::INSTR", dev=sf).startswith("KEYSIGHT"), "scope: open the fake")
check(sc.apply({"points": 10000, "acq_count": 1e6}) is True, "scope: apply() returns True")
check(":WAVeform:POINts:MODE NORMal" in sf.cmds and ":WAVeform:POINts 1000" in sf.cmds and sf.running and not sc.errors
      and ":ACQuire:COUNt 65536" in sf.cmds and sf.cmds[-1] == ":SYSTem:ERRor?",
      "scope: AVER gets NORMal mode, 1000 points and a count of at most 65536; error queue read")
sf.cmds.clear()
sc.apply({"acq_type": "NORM", "points": 3000})
sc.acquire({"acq_type": "NORM", "points": 3000})
check(":WAVeform:POINts:MODE RAW" in sf.cmds and ":STOP" in sf.cmds and ":WAVeform:POINts 2000" in sf.cmds
      and sf.cmds.index(":STOP") < sf.cmds.index(":WAVeform:POINts 2000")
      and any("3000 points is not possible with NORM: using 2000" in m for m in slog),
      f"scope: NORM uses RAW points, rounded down to an allowed value, set after :STOP: {[c for c in sf.cmds if 'POINts' in c]}")
# TRIG OUT is always on and left alone: the DSOX2002A without a mask / WaveGen licence takes only :CALibrate:OUTPut
# TRIGgers (MASK and WAVEgen give -220), so apply() never sends it, not even for an older config's "trig_out"
sf.cmds.clear()
sc.apply({"trig_out": True})
sc.apply({"trig_out": False})
sc.apply({})
scal = [c for c in sf.cmds if c.upper().startswith((":CAL", "CAL"))]
check("trig_out" not in dsox.DEFAULT_SETTINGS and len(sf.cmds) > 20 and not scal,
      f"scope: apply() sends no :CALibrate:OUTPut (TRIG OUT left alone), an old 'trig_out' key ignored: {scal}")
sf.errors = ['-113,"Undefined header"']
sc.apply({})
check(sc.errors == ['-113,"Undefined header"'] and any("Undefined header" in s for s in slog), "scope: SCPI errors read back and logged")
ncmd = len(sf.cmds)
for bad in ({"timebase": float("inf")}, {"ch1_scale": "x"}, {"trig_source": "LINE"}, {"coupling": "GND"}):
    try:
        sc.apply(bad)
        check(False, f"scope settings {bad} accepted")
    except dsox.ScopeError:
        pass
check(len(sf.cmds) == ncmd, "scope: bad settings are refused before anything is sent")
sf.cmds.clear()
sc.arm(100000)
check(sf.cmds[:3] == [":TER?", ":ACQuire:COUNt 65536", ":RUN"], f"scope: arm clears :TER? first, count clamped: {sf.cmds[:3]}")
check(sc.wait_armed(0.1), "scope: :AER? says armed")
sf.cmds.clear()
strc = sc.acquire({}, require_trigger=True)
check(sorted(strc) == [1, 2] and len(strc[1][1]) == 1000 and sf.cmds.index(":TER?") < sf.cmds.index(":STOP") and not sc.failed,
      "scope: acquire checks :TER? before :STOP, both channels fetched")
try:
    dsox.FakeScope().read_raw()
    check(False, "the fake scope answered read_raw without :WAVeform:DATA?")
except Exception as ex:
    check(getattr(ex, "error_code", None) == dsox.VI_ERROR_TMO, "fake scope: read_raw before :WAVeform:DATA? times out")
check(dsox.parse_block(b"#800000004abcd\n") == b"abcd", "parse_block: complete block")
for bad in (b"#8%08d" % 2000 + bytes(500), b"#0abc", b"#8000", b"abc", b""):
    try:
        dsox.parse_block(bad)
        check(False, f"parse_block accepted {bad[:12]!r}")
    except dsox.ScopeError:
        pass


def fake_scope(fail):
    ds, fs = dsox.DSOX2002A(), dsox.FakeScope(fail=fail)
    ds.open("USB0::FAKE::INSTR", dev=fs)
    return ds, fs


try:
    dsox.DSOX2002A().open("USB0::FAKE::INSTR", dev=dsox.FakeScope(fail="idn"))
    check(False, "a scope that does not answer *IDN? was accepted")
except dsox.ScopeError as ex:
    print(f"   *IDN? timeout -> {ex}")
dsc = dsox.DSOX2002A()
try:
    dsc.open("USB0::FAKE::INSTR", dev=dsox.FakeScope(fail="idn"))
except dsox.ScopeError:
    pass
check(not dsc.connected, "scope: not connected after an *IDN? timeout")
for mode, key in (("empty", "no data"), ("short", "timeout on :WAVeform:DATA?")):
    dsc, sfk = fake_scope(mode)
    try:
        dsc.acquire({})
        check(False, f"scope: {mode} waveform block accepted")
    except dsox.ScopeError as ex:
        check(key in str(ex) and dsc.connected and set(dsc.failed) == {1, 2}, f"scope: {mode} block refused, still connected: {ex}")
        print(f"   {mode} waveform block -> {str(ex)[:110]}")
check(sfk.clears >= 1, "scope: a timeout sends a device clear")
dsc, sfk = fake_scope("notrig")
dsc.arm(None)
try:
    dsc.acquire({}, require_trigger=True)
    check(False, "scope: acquisition without a trigger accepted")
except dsox.ScopeError as ex:
    check("did not trigger" in str(ex) and sfk.cmds[-1] == ":STOP", f"scope: no trigger -> refused, scope stopped: {ex}")
check(sorted(dsc.acquire({})) == [1, 2], "scope: without require_trigger ('Acquire now') the data is fetched")
dsc, sfk = fake_scope("ch2")
strc = dsc.acquire({})
check(sorted(strc) == [1] and set(dsc.failed) == {2} and dsc.connected, f"scope: channel 2 failing keeps channel 1: {dsc.failed}")
strc = dsc.acquire({"ch2": False})
check(sorted(strc) == [1] and not dsc.failed, "scope: a channel that is not enabled is not fetched")
dsc, sfk = fake_scope("hung")
serrs = []
for fn in (lambda: dsc.apply({}), lambda: dsc.arm(4), lambda: dsc.acquire({})):
    try:
        fn()
    except dsox.ScopeError as ex:
        serrs.append(type(ex).__name__)
check(serrs == ["ScopeError", "ScopeError", "ScopeLinkError"] and not dsc.connected, f"scope: {dsox.MAX_TIMEOUTS} timeouts in a row disconnect: {serrs}")
dsc, sfk = fake_scope("lost")
try:
    dsc.arm(4)
    check(False, "scope: a lost connection was not reported")
except dsox.ScopeLinkError as ex:
    check(not dsc.connected, f"scope: lost connection closes the session: {ex}")
dsc, sfk = fake_scope("io_ch2")
strc = dsc.acquire({})
check(sorted(strc) == [1] and set(dsc.failed) == {2} and dsc.connected and sfk.clears == 1,
      f"scope: one VI_ERROR_IO is handled like a timeout (device clear, still connected): {dsc.failed}")
dsc, sfk = fake_scope("lost_ch1")
try:
    dsc.acquire({})
    check(False, "scope: a connection lost on channel 1 was not reported")
except dsox.ScopeLinkError as ex:
    check(not dsc.connected and set(dsc.failed) == {1, 2}, f"scope: link lost on channel 1 -> ScopeLinkError, both listed: {dsc.failed}")
except dsox.ScopeError as ex:
    check(False, f"scope: link lost on channel 1 came back as a plain ScopeError: {ex}")
dsc, sfk = fake_scope("lost_ch2")
strc = dsc.acquire({})
check(sorted(strc) == [1] and set(dsc.failed) == {2} and not dsc.connected,
      f"scope: link lost on channel 2 -> channel 1 returned, connected False: {dsc.failed}")
for mode in ("idn_once", "stale"):
    dsc, sfk = fake_scope(mode)
    check(dsc.connected and sfk.idns == 2 and sfk.clears == 1, f"scope: {mode}: device clear, *IDN? asked again, connected")
dsc, sfk = fake_scope(None)
check(sfk.clears == 0 and sfk.idns == 1, "scope: a normal connect sends no device clear")
import errno

# --- points on a running scope: the DSOX2002A (fw 02.50) takes at most 50 000 :WAVeform:POINts while it runs (more
# gives -222 "Data out of range"; 100 000 once stopped), so apply() sends the points in NORMal mode only (AVER,
# <= 1000) and acquire() sets the RAW points after :STOP
pf = dsox.FakeScope()
pf.write(":WAVeform:POINts 100000")
p_running = list(pf.errors)
pf.errors.clear()
pf.write(":STOP")
pf.write(":WAVeform:POINts 100000")
check(p_running == ['-222,"Data out of range"'] and not pf.errors and pf.points == 100000,
      f"fake scope: -222 for 100 000 points while running, taken once stopped: {p_running}")
plog = []
ps, pf = dsox.DSOX2002A(log=plog.append), dsox.FakeScope()
ps.open("USB0::FAKE::INSTR", dev=pf)
ps.apply({"acq_type": "NORM", "points": 100000})
pts_sent = [c for c in pf.cmds if c.startswith(":WAVeform:POINts ")]
check(pf.running and ":WAVeform:POINts:MODE RAW" in pf.cmds and not pts_sent and ps.errors == [] and not pf.errors,
      f"scope: apply() with NORM 100 000 points on a running scope: RAW mode, no points sent, error queue empty: {pts_sent} {ps.errors}")
ptr = ps.acquire({"acq_type": "NORM", "points": 100000})
check(pf.cmds.index(":STOP") < pf.cmds.index(":WAVeform:POINts 100000") and sorted(ptr) == [1, 2]
      and all(len(ptr[c][1]) == 100000 for c in ptr) and ps.errors == [] and not ps.failed
      and not any("points available" in m for m in plog),
      f"scope: acquire() sets 100 000 points after :STOP and gets them on both channels: "
      f"{ {c: len(ptr[c][1]) for c in ptr} } {ps.errors}")
pf.write(":RUN")
pf.cmds.clear()
ps.apply({"acq_type": "AVER", "points": 1000})
check(":WAVeform:POINts 1000" in pf.cmds and pf.running and ps.errors == [],
      "scope: AVER (NORMal mode) still sends its 1000 points with apply(), on a running scope")

# --- a hung scope under pyvisa-py: a write that times out comes back as ValueError('[Errno 60] Operation timed out')
# with pyusb's USBTimeoutError as its context; pyvisa-py's USB session has no device clear (VI_ERROR_NSUP_OPER), so the
# clear goes out as USBTMC requests on the session's own pyusb handle


class USBTimeoutError(OSError):                 # pyusb's class name (usb.core.USBTimeoutError is an OSError)
    pass


def raised_in(inner, text):
    """ValueError(text) raised while handling inner, as pyvisa-py's USB write does: inner is its __context__."""
    try:
        raise inner
    except Exception:
        try:
            raise ValueError(text)
        except ValueError as v:
            return v


tmo_cause = ValueError("write failed")
tmo_cause.__cause__ = USBTimeoutError(errno.ETIMEDOUT, "Operation timed out")
timeouts = {"context": raised_in(USBTimeoutError(errno.ETIMEDOUT, "Operation timed out"), "write failed"),
            "cause": tmo_cause, "text": ValueError(f"[Errno {errno.ETIMEDOUT}] Operation timed out"),
            "errno": OSError(errno.ETIMEDOUT, "x"), "-errno": OSError(-errno.ETIMEDOUT, "x"),
            "VI_ERROR_TMO": dsox._FakeVisaError(dsox.VI_ERROR_TMO, "VI_ERROR_TMO"), "TimeoutError": TimeoutError()}
check(all(dsox._is_timeout(e) and dsox._is_transient(e) for e in timeouts.values()),
      f"scope: pyvisa-py's timeout forms are timeouts: {[k for k, e in timeouts.items() if not dsox._is_timeout(e)]}")
nodev = raised_in(OSError(errno.ENODEV, "No such device (it may have been disconnected)"), f"[Errno {errno.ENODEV}] No such device")
nodev_late = OSError(errno.ENODEV, "No such device")       # an errno of its own: ENODEV while handling a timeout
nodev_late.__context__ = timeouts["text"]
eio = raised_in(OSError(errno.EIO, "Input/Output Error"), f"[Errno {errno.EIO}] Input/Output Error")
nsup = dsox._FakeVisaError(dsox.VI_ERROR_NSUP_OPER, "VI_ERROR_NSUP_OPER (timed out)")
plain = ValueError("could not convert string to float: '+9.9E+37x'")
check(not dsox._is_timeout(nodev) and not dsox._is_transient(nodev) and dsox._is_link_lost(nodev)
      and not dsox._is_timeout(nodev_late) and dsox._is_link_lost(nodev_late)
      and dsox._is_transient(eio) and not dsox._is_timeout(eio)
      and not any(f(e) for f in (dsox._is_timeout, dsox._is_transient, dsox._is_link_lost) for e in (nsup, plain)),
      "scope: wrapped ENODEV = link lost, wrapped EIO = transient, a VISA status or a plain ValueError is neither")

def scope_call(fn):
    """fn() -> its result, or the ScopeError it raised (a check then fails instead of the suite stopping)."""
    try:
        return fn()
    except dsox.ScopeError as ex:
        return ex


rlog = []
rs, rf = dsox.DSOX2002A(log=rlog.append), dsox.FakeScope(pyvisa_py=True)
rs.open("USB0::FAKE::INSTR", dev=rf)
rf.jam()
rerr = None
try:
    rs.apply({})
except dsox.ScopeError as ex:
    rerr = ex
check(type(rerr) is dsox.ScopeError and "timeout on" in str(rerr) and "(device clear sent)" in str(rerr) and rs.connected
      and not rf.stuck and rf.clears == 1, f"scope (pyvisa-py): a hung parser -> one timeout, device clear, still connected: {rerr}")
check([r[:4] for r in rf.usb.requests] == [(0xA1, 5, 0, 0), (0xA1, 6, 0, 0), (0xA1, 6, 0, 0)] and rf.usb.halts == [0x02, 0x81]
      and any("USBTMC clear" in m for m in rlog),
      f"scope (pyvisa-py): clear() unsupported -> INITIATE_CLEAR, CHECK_CLEAR_STATUS while pending, halts cleared: "
      f"{rf.usb.requests} {rf.usb.halts}")
check(not rf.errors and scope_call(lambda: rs.apply({})) is True and rs.errors == [] and not any("-310" in m for m in rlog)
      and rs.connected,
      f"scope (pyvisa-py): the clear's -310 is read off and not reported; the next apply() works: {rs.errors}")
rf.errors = ['-113,"Undefined header"']
rf.jam()
try:
    rs.arm(4)
except dsox.ScopeError:
    pass
check(rs.errors == ['-113,"Undefined header"'] and any("read after a device clear" in m and "-113" in m for m in rlog)
      and not rf.errors and scope_call(lambda: rs.apply({})) is True,
      f"scope: an error queued before the clear is still logged, only -310 dropped: {rs.errors}")
rf.jam()
rf.clear_fails = True                            # the USBTMC requests time out as well: nothing frees it
rlog.clear()
rkinds = []
for fn in (lambda: rs.arm(4), lambda: rs.apply({}), lambda: rs.acquire({})):
    try:
        fn()
    except dsox.ScopeError as ex:
        rkinds.append(type(ex).__name__)
check(rkinds == ["ScopeError"] * (dsox.MAX_TIMEOUTS - 1) + ["ScopeLinkError"] and not rs.connected
      and any("device clear failed" in m for m in rlog) and any("connection lost" in m for m in rlog),
      f"scope (pyvisa-py): a scope that stays hung is disconnected after {dsox.MAX_TIMEOUTS} timeouts: {rkinds}")
for stuck_open in (dsox.FakeScope(fail="stuck", pyvisa_py=True), dsox.FakeScope(fail="stuck")):
    olog = []
    osc = dsox.DSOX2002A(log=olog.append)
    idn = scope_call(lambda: osc.open("USB0::FAKE::INSTR", dev=stuck_open))
    check(str(idn).startswith("KEYSIGHT") and osc.connected and stuck_open.clears == 1 and stuck_open.idns == 1
          and not stuck_open.errors and osc.errors == [] and (stuck_open.pyvisa_py == any("USBTMC" in m for m in olog)),
          f"scope: open() on a scope left hung ({'pyvisa-py' if stuck_open.pyvisa_py else 'VISA clear'}): "
          f"device clear, -310 read off, *IDN? again, connected")
check(dsox.usbtmc_clear(object()) == (False, "not a pyvisa-py USB session") and dsox.DSOX2002A()._clear() is False,
      "scope: the USBTMC clear refuses a session that is not pyvisa-py's; _clear() without a session does nothing")

# --- PPG_NO_VISA=1: no VISA scan, no real resource opened (emulators, previews, rehearsals); a fake still works
touched = []


class NoTouch:
    def __getattr__(self, name):
        touched.append(name)
        raise AttributeError(name)


nv_env, nv_mod = os.environ.get("PPG_NO_VISA"), sys.modules.get("pyvisa")
try:
    os.environ["PPG_NO_VISA"] = "1"
    sys.modules["pyvisa"] = NoTouch()
    nres = dsox.find_resources()
    nerr = None
    try:
        dsox.DSOX2002A().open("USB0::0x0957::0x179B::MY00000001::INSTR")
    except dsox.ScopeError as ex:
        nerr = ex
    nfake = dsox.DSOX2002A()
    check(nres == ([], "VISA scan off (PPG_NO_VISA)") and dsox.list_resources() == [] and nerr is not None
          and "PPG_NO_VISA" in str(nerr) and not touched and nfake.open("USB0::FAKE::INSTR", dev=dsox.FakeScope()).startswith("KEYSIGHT"),
          f"PPG_NO_VISA=1: find_resources {nres}, open() refused ({nerr}), pyvisa untouched {touched}, a fake device still opens")
    os.environ["PPG_NO_VISA"] = "0"
    check(not dsox.visa_off(), "PPG_NO_VISA=0 leaves VISA on")
finally:
    if nv_env is None:
        os.environ.pop("PPG_NO_VISA", None)
    else:
        os.environ["PPG_NO_VISA"] = nv_env
    if nv_mod is None:
        sys.modules.pop("pyvisa", None)
    else:
        sys.modules["pyvisa"] = nv_mod

csvfn = os.path.join(RUN, "meta.csv")
dsox.save_csv(csvfn, {1: ([0.0, 1e-6], [0.1, 0.2], {})}, {"program": "T1, 90deg", "note": "two\nlines"})
csvrows = open(csvfn).read().splitlines()
check(csvrows[0] == "# program=T1, 90deg, note=two lines" and csvrows[1] == "time_s,ch1_V" and len(csvrows) == 4, f"CSV header stays one line: {csvrows[:2]}")
print("   scope: IDN timeout, empty / short blocks, no trigger, one channel failing, hung and lost links, error queue, points")
print("   scope: VI_ERROR_IO kept like a timeout, link loss per channel, *IDN? retried behind a device clear; echoing adapter")
print("   scope: RAW points set after :STOP (-222 above 50 000 while running), pyvisa-py timeouts and its USBTMC clear, "
      "-310 read off, PPG_NO_VISA")

print("== 2c. transmitter attenuators: 64 combinations, lead time, idle setting, two-word states")
combos = core.atten_combinations()
check(len(combos) == 64 and len({b for b, _ in combos}) == 64, "64 distinct combinations")
totals = sorted({core.atten_db(b) for b, _ in combos})
check(totals == list(range(0, 43)), f"totals cover 0..42 dB: {totals[:5]}..{totals[-3:]}")
dup = [core.atten_db(b) for b, _ in combos]
check(dup == sorted(dup) and combos[0][1] == "0 dB (none)" and combos[-1][1] == "42 dB (1+2+4+5+10+20)", "sorted by dB")
check(core.parse_atten("5 dB (1+4)") == core.parse_atten("1+4") == core.BIT["ATT1"] | core.BIT["ATT4"], "parse display form")
check(core.parse_atten("1, 2 10") == core.parse_atten("1+2+10") and core.atten_label(core.parse_atten("1+2+10")) == "13 dB (1+2+10)", "parse separators")
for bad in ("3", "1+1", "7 dB", "x"):
    try:
        core.parse_atten(bad)
        check(False, f"'{bad}' accepted")
    except ValueError:
        pass
print(f"   {len(combos)} combinations, totals 0..42 dB in 1 dB steps ({sum(1 for d in range(43) if dup.count(d) > 1)} totals reachable two ways)")
at = sequence([("90x", "5us", "0", ["TX"], "", "", {"after": "START", "delay": "50us", "atten": "1+4"}),
               ("180y", "10us", "90", ["TX"], "", "", {"after": "prev", "delay": "95us", "atten": "0"}),
               ("acq", "500us", "-", ["RX"], "", "", {"after": "prev", "delay": "20us"})],
              period="3 s", att_lead="10us", att_idle="1+2+4+5+10+20")
c = full_check(at, "attenuator levels")
check(c.ok and c.scan_pulses[0]["ATT1"] == [(0, us(140)), (us(680), 3 * FS)] and c.scan_pulses[0]["ATT20"] == [(0, us(40)), (us(680), 3 * FS)],
      f"idle 42 dB, 5 dB from 10 us before the 90 pulse, 0 dB from 10 us before the 180, idle after the acquisition: {c.scan_pulses[0]['ATT1'] if c.ok else c.errors}")
check(c.att_changes == [(us(40), core.parse_atten("1+4")), (us(140), 0)], "att_changes list")
check(c.scan_pulses[0]["VAR"] == [(us(50), us(55))] and c.scan_pulses[0]["FIX"] == [(us(150), us(160))],
      f"path gates: VAR with the 5 dB pulse, FIX with the 0 dB pulse: VAR {c.scan_pulses[0]['VAR']} FIX {c.scan_pulses[0]['FIX']}")
pg = sequence([("90x", "5us", "0", ["VAR"], "", "", {"after": "START", "delay": "50us", "atten": "0"}),
               ("acq", "20us", "-", ["RX", "FIX", "TX"], "", "", {"after": "prev", "delay": "10us"})], period="3 s", att_idle="0")
c2 = full_check(pg, "path gates from idle attenuation")
check(c2.ok and c2.scan_pulses[0]["FIX"] == [(us(50), us(55))] and c2.scan_pulses[0]["VAR"] == [] and c2.scan_pulses[0]["TX"] == [(us(50), us(55))],
      "0 dB -> FIX and TX with the phase pulse; ticked TX/VAR/FIX boxes ignored; the RX window gets none")
tr = sequence([("90x", "5us", "0", [], "", "", {"after": "START", "delay": "50us", "atten": "0"}),
               ("180y", "10us", "90", [], "", "", {"after": "prev", "delay": "95us", "atten": "1+4"})], period="3 s", att_idle="0")
for st in tr.steps:
    st.tx_lead, st.tx_lag, st.path_lead, st.path_lag = "1us", "2us", "3us", "4us"
c3 = full_check(tr, "TX / path trims")
check(c3.ok and c3.scan_pulses[0]["TX"] == [(us(49), us(57)), (us(149), us(162))] and c3.scan_pulses[0]["FIX"] == [(us(47), us(59))]
      and c3.scan_pulses[0]["VAR"] == [(us(147), us(164))], f"trims: TX 1/2 us, path 3/4 us around each phase pulse: {c3.scan_pulses[0]['TX']}")
c4 = core.compile_setup(sequence([("90x", "5us", "0", [], "", "", {"after": "START", "delay": "1us"})], trims="2us"))
check(c4.ok and any("open before the scan starts" in w for w in c4.warnings) and c4.scan_pulses[0]["TX"][0][0] == 0, "gate lead clamped at t = 0 with a warning")
print("   TX opens with every phase pulse (tx_lead / tx_lag), FIX at 0 dB or VAR otherwise (path_lead / path_lag)")
check(c.idle == core.parse_atten("1+2+4+5+10+20") and len(c.words) == 18, f"idle pattern {c.idle:04x}, {len(c.words)} words for a 3 s scan")
print(f"   sequence: 42 dB idle -> 5 dB at 40 us -> 0 dB at 140 us -> 42 dB after 680 us; whole 3 s scan = {len(c.words) // 2} states")
c = full_check(sequence([("90x", "5us", "0", ["TX"], "", "", {"after": "START", "delay": "2us", "atten": "10"})], period="3 s", att_lead="10us"), "lead clamped")
check(c.ok and any("before the scan starts" in w for w in c.warnings) and c.scan_pulses[0]["ATT10"][0] == (0, us(5) + us(2)), f"lead time clamped at t = 0 with a warning: {c.warnings}")
print(f"   lead longer than the delay -> warning: {c.warnings[0][:80]}...")
c = full_check(manual({"TX": dict(delay="10us", width="5us")}, period="3 s", trigger="external", att="5+10", att_idle="20"), "manual att, external")
check(c.ok and pairs(c.words)[0] == (core.parse_atten("20"), 0) and c.scan_pulses[0]["ATT5"] == [(0, us(15))] and c.scan_pulses[0]["ATT20"] == [(us(15), 3 * FS)],
      f"manual: 15 dB during the scan, trigger wait at the idle 20 dB: {pairs(c.words)[:3]}")
print("   manual tab: attenuation held for the scan, idle setting during the trigger wait and between scans")
rf = {"VAR": dict(delay="0", width="8us"), "TX": dict(delay="1us", width="6us"), "PH0": dict(delay="2us", width="4us")}
c = core.compile_setup(manual(rf, att="4+5"))
check(c.ok and any("as each scan starts" in w for w in c.warnings), f"manual: RF on VAR 2 us after the attenuators switch -> warning: {c.warnings}")
for tag, s in (("idle = scan attenuation", manual(rf, att="4+5", att_idle="4+5")),
               ("FIX path", manual({**rf, "FIX": rf["VAR"], "VAR": dict(delay="100us", width="1us")}, att="4+5")),
               ("RF after the lead", manual({k: dict(v, delay=f"{20 + i}us") for i, (k, v) in enumerate(rf.items())}, att="4+5"))):
    c = core.compile_setup(s)
    check(c.ok and not any("as each scan starts" in w for w in c.warnings), f"manual: {tag} -> no attenuator warning: {c.warnings}")
print("   manual tab: an RF pulse on VAR closer to the scan start than the attenuator lead is warned")
s = manual(rf, att="4+5"); s.att_lead = "0"
c = core.compile_setup(s)
check(c.ok and any("15 µs max" in w for w in c.warnings), f"manual: a sequence-tab lead of 0 does not silence the warning: {c.warnings}")
check(not core.compile_setup(sequence([("a", "5us", "0", ["TX"], "", "", {"atten": "3"})])).ok, "bad atten rejected")
check(not core.compile_setup(manual({"TX": dict(delay="1us", width="1us")}, att_idle="7")).ok, "bad idle atten rejected")
c = core.compile_setup(manual({"TX": dict(delay="1us", width="1us")}, period="2 min", att_idle="0"))
check(c.ok and len(c.words) == 14, f"2 min period -> {len(c.words) // 2} states (was 4293 words)")
print(f"   2 min period now costs {len(c.words) // 2} states instead of 4293 words")
d = core.Setup(mode="sequence", period="3 s", steps=at.steps, att_lead="7us", att_idle="5", att_manual="1")
check(core.Setup.from_json(d.to_json()) == d, "JSON round trip with atten fields")

print("== 2c2. TX and FIX/VAR gates wrap phase pulses by the trims; default attenuation 0 dB")
tw = sequence([("90x", "5us", "0", [], "", "", {"after": "START", "delay": "50us"}),
               ("180y", "10us", "90", [], "", "", {"after": "prev", "delay": "95us", "atten": "1+4"}),
               ("acq", "500us", "-", ["RX", "TRIG"], "", "", {"after": "prev", "delay": "20us"})],
              period="3 s", trims=("1us", "2us", "3us", "4us"))
c = full_check(tw, "gate trims")
check(c.ok and c.scan_pulses[0]["TX"] == [(us(49), us(57)), (us(149), us(162))], f"TX opens 1 us before and closes 2 us after each phase pulse: {c.scan_pulses[0]['TX']}")
check(c.scan_pulses[0]["FIX"] == [(us(47), us(59))] and c.scan_pulses[0]["VAR"] == [(us(147), us(164))], "FIX around the 0 dB pulse, VAR around the 5 dB pulse, 3 us / 4 us trims")
check(c.scan_pulses[0]["RX"] == [(us(180), us(680))] and c.scan_pulses[0]["TX"][-1][1] < us(180), "no TX for the acquisition window")
print("   TX 1 us early / 2 us late, FIX/VAR 3 us early / 4 us late around every phase pulse; RX window without TX")
c = core.compile_setup(sequence([("a", "5us", "0", [], "", "", {"after": "START", "delay": "1us"})], trims=("2us", "0", "3us", "0")))
check(c.ok and c.scan_pulses[0]["TX"][0] == (0, us(6)) and any("open at t = 0" in w for w in c.warnings), "gates clamped at t = 0 with a warning")
c = core.compile_setup(sequence([("a", "5us", "0", [], "", "", {"after": "START", "delay": "20us"})], trims=("5us", "0", "2us", "0")))
check(any("lead is shorter" in w for w in c.warnings), "warning when the path lead is shorter than the TX lead")
check(core.Step().atten == "0", "a new step defaults to 0 dB")
c = core.compile_setup(sequence([("a", "5us", "0", []), ("b", "5us", "0", [], "", "", {"atten": "1"}), ("c", "5us", "0", [])], att_idle="0", att_lead="0"))
check([b for _, b in c.att_changes] == [1024, 0], f"a pulse repeating the current setting adds no change: {c.att_changes}")
check(core.compile_setup(core.Setup(mode="manual", scans="7", scans_manual="2", att_idle_manual="0",
                                    manual=[core.ManualChannel(enabled=True, delay="1us", width="1us")] + [core.ManualChannel() for _ in range(9)])).passes == 2,
      "Manual tab uses scans_manual")
pp = sequence([("a", "5us", "0", [], "", "", {"after": "START", "delay": "50us"}), ("b", "5us", "0", [], "", "", {"after": "prev", "delay": "50us"})], period="3 s")
pp.steps[0].tx_lead, pp.steps[0].tx_lag = "1us", "1us"
pp.steps[1].tx_lead, pp.steps[1].tx_lag, pp.steps[1].path_lead = "5us", "0", "7us"
c = full_check(pp, "per-pulse trims")
check(c.ok and c.scan_pulses[0]["TX"] == [(us(49), us(56)), (us(100), us(110))] and c.scan_pulses[0]["FIX"] == [(us(50), us(55)), (us(98), us(110))],
      f"each pulse keeps its own trims: {c.scan_pulses[0]['TX']} {c.scan_pulses[0]['FIX']}")
check(core.OUTPUTS[6].key == "FIX" and core.OUTPUTS[7].key == "VAR" and core.OUTPUTS[8].name == "TRIG", "output order FIX, VAR, TRIG, AUX")
print("   clamping and lead-order warnings; new steps default to 0 dB; Manual tab has its own scan count; per-pulse trims")

print("== 2c3. VER 2.0 board: MIX, TX1, TX2, RX1, TRIG, RX2 on GP4..GP9, MIX around RF, no path gates, files moved by job")
# both boards' lanes as the schematic generator draws them (kicad/ppg10_board_sch.py: OUTS, and OUTS[4:10] with --ver2)
_SCH = os.path.join(ROOT, "kicad", "ppg10_board_sch.py")
if os.path.isfile(_SCH):
    tree = ast.parse(open(_SCH, encoding="utf-8").read())
    sch_rev1 = next(ast.literal_eval(n.value) for n in ast.walk(tree) if isinstance(n, ast.Assign)
                    and isinstance(n.targets[0], ast.Name) and n.targets[0].id == "OUTS")
    sch_ver2 = sch_rev1[:4] + next(ast.literal_eval(n.value) for n in ast.walk(tree) if isinstance(n, ast.Assign)
                                   and ast.unparse(n.targets[0]) == "OUTS[4:10]") + sch_rev1[10:]
else:                                       # shared package without kicad/: compare the lanes with themselves
    print("   kicad/ppg10_board_sch.py not present: lane order not compared with the schematic")
    sch_rev1 = [(o.key, o.name) for o in core.BOARDS["rev1"].outputs]
    sch_ver2 = [(o.key, o.name) for o in core.BOARDS["ver2"].outputs]
check([(o.key, o.name) for o in core.BOARDS["rev1"].outputs] == sch_rev1 and [o.gpio for o in core.OUTPUTS] == list(range(16)),
      "rev1 / VER 1.1: GP0..GP15 carry the schematic's lanes, in order")
check(core.BOARD.key == "rev1" and core.Config.DEFAULTS["board"] == "rev1" and core.SEQ_LINE_KEYS == ("RX", "TRIG", "AUX"),
      "rev1 is the board in use until one is picked, and the GUI's default")
core.use_board("ver2")
try:
    check([(o.key, o.name) for o in core.OUTPUTS] == sch_ver2 and [o.gpio for o in core.OUTPUTS] == list(range(16)),
          f"VER 2.0: GP0..GP15 carry the schematic's lanes (--ver2), in order: {[o.name for o in core.OUTPUTS[:10]]}")
    gp = {"PH0": 0, "PH90": 1, "PH180": 2, "PH270": 3, "MIX": 4, "TX1": 5, "TX2": 6, "RX1": 7, "TRIG": 8, "RX2": 9,
          "ATT1": 10, "ATT2": 11, "ATT4": 12, "ATT5": 13, "ATT10": 14, "ATT20": 15}     # the owner's map, 2026-10-16
    check(core.BIT == {k: 1 << g for k, g in gp.items()} and core.SEQ_LINE_KEYS == ("TX1", "TX2", "RX1", "TRIG", "RX2")
          and core.RF_MASK == core.PHASE_MASK | core.BIT["MIX"] | core.BIT["TX1"],
          "VER 2.0: bit n of a pattern drives the lane on GPn; a step turns on TX1, TX2, RX1, TRIG, RX2; the CW-RF guard "
          "counts the phases, MIX and TX1")
    for o in core.PULSE_OUTPUTS:               # each lane alone, through the PIO program and the reference
        c = full_check(manual({o.key: dict(delay="1us", width="2us")}), f"VER 2.0 Manual {o.name}")
        check(c.ok and {p for p, _ in c.states if p} == {1 << o.gpio}, f"VER 2.0 Manual: {o.name} drives GP{o.gpio} alone")
    sq = sequence([("p90", "5us", "0", [], "", "", {"after": "START", "delay": "20us"}),
                   ("acq", "50us", "-", ["TX1", "RX2", "TRIG"], "", "", {"delay": "5us", "atten": ""}),
                   ("p180", "10us", "90", ["TX2"], "", "", {"delay": "10us", "atten": "1+4"})],
                  period="3 s", trims=("1us", "2us", "3us", "4us"))
    c = full_check(sq, "VER 2.0 sequence")
    sp = c.scan_pulses[0]
    check(c.ok and sp["MIX"] == [(us(19), us(27)), (us(89), us(102))] and sp["PH0"] == [(us(20), us(25))]
          and sp["PH90"] == [(us(90), us(100))], f"MIX opens 1 us before and closes 2 us after each phase pulse: {sp['MIX']}")
    check(sp["RX2"] == sp["TRIG"] == [(us(30), us(80))] and sp["TX2"] == [(us(90), us(100))] and sp["RX1"] == []
          and "FIX" not in sp and "VAR" not in sp, "the ticked lines play as ticked; no path gate opens with an RF pulse "
          "(the 3 us / 4 us F/V trims are not used)")
    check(sp["TX1"] == [(us(20), us(25)), (us(30), us(80)), (us(90), us(100))], "TX1 comes on with both RF pulses by itself, "
          f"for their own length, and over the step it is ticked in: {sp['TX1']}")
    # the transmit board's rule (TXEN = MIX on >= 12 us before TXON = TX1, off >= 7 us after it) and its warnings
    gate_warn = lambda c: [x for x in c.warnings if "the transmit board needs MIX on" in x]
    check(len(gate_warn(c)) == 1 and gate_warn(c)[0].startswith("Steps 1, 3: ") and "MIX lead to 12us and MIX lag to 7us" in
          gate_warn(c)[0], f"1 us / 2 us MIX trims are warned once, for the two RF steps only: {gate_warn(c)}")
    dflt = core.Setup(mode="sequence")
    c = full_check(dflt, "VER 2.0: the program a new sequence starts with")
    sp = c.scan_pulses[0]
    check(c.ok and sp["PH0"] == sp["TX1"] == [(us(12), us(22))] and sp["MIX"] == [(0, us(29))] and not c.warnings,
          f"a new VER 2.0 sequence: RF with TX1 from 12 to 22 us inside MIX from 0 to 29 us, no warning: {sp['TX1']} {sp['MIX']} "
          f"{c.warnings}")
    edge = lambda lead, lag: gate_warn(core.compile_setup(sequence([("p", "5us", "0", [], "", "", {"after": "START", "delay": "20us",
                                                                                                "tx_lead": lead, "tx_lag": lag})])))
    check(not edge("12us", "7us") and not edge("20us", "9us") and edge("11.99us", "7us") and edge("12us", "6.99us"),
          "12 us and 7 us or more are not warned, 10 ns less of either is")
    c = full_check(sequence([("p", "5us", "0 -", [], "", "", {"after": "START", "delay": "20us", "tx_lead": "12us", "tx_lag": "7us"})],
                            scans="2"), "VER 2.0: a phase list with an empty scan")
    check(c.scan_pulses[0]["TX1"] == [(us(20), us(25))] and c.scan_pulses[1]["TX1"] == [], "a scan whose phase entry is — has no TX1")
    c = full_check(sequence([("p", "2us", "0", [], "1", "50", {"after": "START", "delay": "20us", "loop_gap": "30us",
                                                              "tx_lead": "12us", "tx_lag": "7us"})]), "VER 2.0: 50 repeats")
    sp = c.scan_pulses[0]
    check(c.ok and len(sp["TX1"]) == 50 and sp["TX1"] == sp["PH0"], "TX1 follows each of 50 repeated pulses")
    man = lambda **ch: [x for x in core.compile_setup(manual({k: dict(delay=d, width=w) for k, (d, w) in ch.items()})).warnings
                        if "no RF leaves the transmit board" in x]
    check(man(PH0=("20us", "5us"))[0].startswith("MIX and TX1 are never on during a phase pulse")
          and man(PH0=("20us", "5us"), MIX=("8us", "24us"))[0].startswith("TX1 is never on")
          and man(PH0=("20us", "5us"), MIX=("8us", "24us"), TX1=("30us", "5us"))
          and not man(PH0=("20us", "5us"), MIX=("8us", "24us"), TX1=("20us", "5us")) and not man(RX1=("1us", "5us")),
          "Manual tab: a phase pulse without MIX or TX1 is warned, one with both (and a program without RF) is not")
    bad = sequence([("p", "5us", "0", [], "", "", {"after": "START", "delay": "20us", "path_lead": "abc"})])
    check(core.compile_setup(bad).ok, "VER 2.0: the F/V trims are not read, so a bad one is no error")
    rx_tx = lambda on, ph="0": core.compile_setup(sequence([("s", "5us", ph, on, "", "", {"after": "START", "delay": "20us"})], trims="1us")).warnings
    check(any(x.startswith("RX1 is on while MIX is on") for x in rx_tx(["RX1"]))
          and any(x.startswith("RX1 is on while TX1 is on") for x in rx_tx(["TX1", "RX1"], "-"))
          and not any(" is on while " in x for x in rx_tx(["RX2", "TX2"]) + rx_tx(["TX2", "RX1"], "-")),
          "receiver open during transmit: RX1 with MIX or TX1 is warned; RX2 and TX2 are general-purpose")
    sw = lambda rx: core.compile_setup(sequence([("rx", "100us", "-", [rx], "", "", {"after": "START"}),
                                                 ("p", "5us", "0", [], "", "", {"after": "1", "edge": "start", "delay": "50us",
                                                                                 "atten": "10"})])).warnings
    check(any(x.startswith("The attenuator lines switch while RX1 is on") for x in sw("RX1"))
          and not any("switch while" in x for x in sw("RX2")), "an attenuator switch while RX1 is open is warned, not RX2")
    # no FIX path past the attenuators: a 0 dB pulse holds the level until its gates close, as an attenuated one does
    zero_then_10 = lambda gap: sequence([("a", "5us", "0", [], "", "", {"after": "START", "delay": "20us", "atten": "0"}),
                                         ("b", "5us", "90", [], "", "", {"delay": gap, "atten": "10"})],
                                        att_lead="15us", trims=("1us", "1us", "0", "0"))
    c = full_check(zero_then_10("0.5us"), "VER 2.0: 0 dB, then 10 dB 0.5 us later")
    check(not c.ok and any("(0 dB (none)) keeps its gates open until t = 26 µs" in e for e in c.errors),
          f"VER 2.0: the switch to 10 dB cannot come while the 0 dB pulse's gates are open: {c.errors}")
    c = full_check(zero_then_10("3us"), "VER 2.0: 0 dB, then 10 dB 3 us later")
    check(c.ok and any("after the gates of step 1's 0 dB pulse close" in x for x in c.warnings),
          f"VER 2.0: 3 us later it waits for those gates, with a late-switch warning: {c.warnings}")
    check(core.step_on_notes([core.Step(on=["MIX", "FIX", "RX1"])]) ==
          ["Step 1: the output MIX is ignored: MIX opens with every phase pulse (each step's MIX lead and lag set its timing)",
           "Step 1: 'FIX' is not an output of the pulse sequence (use TX1, TX2, RX1, TRIG, RX2) and is ignored"],
          "VER 2.0 load notes: MIX ticked in a step, FIX from a rev1 file")
finally:
    core.use_board("rev1")
c = full_check(zero_then_10("0.5us"), "rev1: 0 dB, then 10 dB 0.5 us later")
st = core.Step()
check(st.tx_lead == st.tx_lag == "0us" and core.first_step().delay == "0us" and not core.BOARD.rf_lines
      and not any("transmit board" in x for x in core.compile_setup(core.Setup(mode="sequence")).warnings),
      "rev1 unchanged: a new step has no TX lead or lag, nothing comes on by itself, no transmit-board warning")
check(c.ok and not core.compile_setup(bad).ok, "rev1 unchanged: the 0 dB pulse is on FIX, past the attenuators, so they may "
      "switch during it; a bad F/V trim is an error")
# setup files: a file says which board it was saved for ("board", none = rev1), and is moved onto the board in use by job
old = core.Setup(mode="manual", steps=[core.Step(label="acq", after="START", phase="-", on=["RX", "AUX", "TRIG"])])
for i, dly in ((4, "1us"), (5, "2us"), (6, "3us"), (9, "4us")):          # TX, RX, FIX (no VER 2.0 lane), AUX
    old.manual[i] = core.ManualChannel(enabled=True, delay=dly)
text = old.to_json()
check('"board"' not in text, "a rev1 file has no \"board\": written as before VER 2.0")
core.use_board("ver2")
try:
    notes = []
    s2 = core.Setup.from_json(text, notes)
    check([c.delay if c.enabled else None for c in s2.manual] == [None] * 4 + ["1us", None, None, "2us", None, "4us"]
          and s2.steps[0].on == ["RX1", "RX2", "TRIG"], "a rev1 file on VER 2.0: TX -> MIX, RX -> RX1, AUX -> RX2 (Manual "
          "outputs and step outputs), FIX left off")
    check(notes == ["this file was saved for the rev1 / VER 1.1 board: its outputs are moved to this VER 2.0 board's lanes by "
                    "job (TX → MIX, RX → RX1, AUX → RX2); Manual output FIX has no lane here and is left off"], f"its note: {notes}")
    s2.manual[5] = core.ManualChannel(enabled=True, delay="5us")      # TX1: no rev1 lane
    t2 = s2.to_json()
    check(t2.startswith('{\n  "board": "ver2",') and core.Setup.from_json(t2).to_json() == t2,
          "a VER 2.0 file says so first and loads back unchanged on VER 2.0")
finally:
    core.use_board("rev1")
notes = []
s1 = core.Setup.from_json(t2, notes)
check([c.delay if c.enabled else None for c in s1.manual] == [None] * 4 + ["1us", "2us", None, None, None, "4us"]
      and s1.steps[0].on == ["RX", "AUX", "TRIG"] and notes[0].endswith("(MIX → TX, RX1 → RX, RX2 → AUX); Manual output TX1 "
                                                                       "has no lane here and is left off"),
      f"a VER 2.0 file on rev1: moved back by job, TX1 left off: {notes}")
try:
    core.Setup.from_json('{"board": "ver9"}')
    unknown = False
except ValueError as ex:
    unknown = "ver9" in str(ex)
check(unknown, "a file for a board this version does not know is refused")
print("   lanes match the schematic generator on both boards; each VER 2.0 lane alone through the PIO; MIX around RF, ticked "
      "lines as ticked, no path gates; RX1 / TX1 warnings; 0 dB holds until its gates close; files moved by job both ways")

print("== 2c4. gate-delay compensation (audit R-01): per-lane assert / release table, joint rounding, snapped edges")
CAL = {"on": True, "vsw": -7.5, "vsw_now": -7.5, "date": "2026-10-19",
       "lanes": {"PH0": [112, 75], "PH90": [118, 70], "PH180": [101, 77], "PH270": [145, 109], "MIX": [130, 80],
                 "TX1": [99, 69], "TX2": [126, 88], "RX1": [105, 90], "RX2": [140, 71], "TRIG": [6, 6]}}
core.use_board("ver2")
try:
    check(core.GATE_CAL is None and core.gate_cal_active() is None, "no gate-delay table unless one is set")
    clean = core.use_gate_cal(CAL)
    check(set(clean["lanes"]) == set(core.BOARD.driver) and "TRIG" not in clean["lanes"] and len(core.BOARD.driver) == 9,
          f"the table keeps the 9 driver lanes of VER 2.0, not TRIG (the reference): {sorted(clean['lanes'])}")
    for bad, why in (({"lanes": {"MIX": [130]}}, "two numbers"), ({"lanes": {"MIX": [-5, 70]}}, "outside"),
                     ({"lanes": {"MIX": [5000, 70]}}, "outside"), ({"vsw": "x"}, "number of volts")):
        try:
            core.use_gate_cal(bad)
            msg = "accepted"
        except ValueError as ex:
            msg = str(ex)
        check(why in msg and core.gate_cal_active() is not None, f"a bad table is refused and the one in use kept: {msg}")
    # 1. off, zeros, or no table: the words are exactly those without compensation
    progs = [manual({"TRIG": dict(delay="0", width="1us"), "PH0": dict(delay="2us", width="1us"),
                     "MIX": dict(delay="2us", width="1us"), "RX1": dict(delay="5us", width="20us")}),
             sequence([("p", "2us", "0 90 180 270", ["TRIG"], "", "", {"after": "START", "delay": "3us", "tx_lead": "0.2us"}),
                       ("acq", "50us", "-", ["RX1"], "", "", {"delay": "10us"})])]
    core.use_gate_cal(None)
    plain = [core.compile_setup(p) for p in progs]
    for tbl, tag in ((dict(CAL, on=False), "switched off"), (dict(CAL, lanes={k: [0, 0] for k in CAL["lanes"]}), "all zeros"),
                     ({"on": True, "lanes": {"TRIG": [6, 6]}}, "only TRIG")):
        core.use_gate_cal(tbl)
        check(core.gate_cal_active() is None and all(core.compile_setup(p).words == c.words and core.compile_setup(p).notes
              == c.notes and core.compile_setup(p).warnings == c.warnings for p, c in zip(progs, plain)),
              f"a table {tag}: the same words, warnings and notes as with no table")
    # 2. joint rounding: start tdA early, width + (tdA - tdR) rounded once: at the switch within half a clock
    core.use_gate_cal(CAL)
    rng, worst = random.Random(7), 0.0
    for n in range(300):
        key = rng.choice(core.BOARD.driver)
        a, r = rng.uniform(90, 150), rng.uniform(60, 125)
        core.use_gate_cal({"on": True, "lanes": {key: [a, r]}})
        d, w = rng.randint(200, 3000), rng.randint(20, 2000)          # clocks
        c = core.compile_setup(manual({key: dict(delay=f"{d / 150:.10f}us", width=f"{w / 150:.10f}us")}))
        (s2, e2), = c.scan_pulses[0][key]
        T = 1e9 / c.fsys
        start_err, width_err = s2 * T + a - d * T, (e2 * T + r) - (s2 * T + a) - w * T
        ok = c.ok if (w + (a - r) / T) >= core.CAL_MIN_GATE - 0.5 else not c.ok
        worst = max(worst, abs(width_err))
        if not (abs(start_err) <= T / 2 + 1e-9 and abs(width_err) <= T / 2 + 1e-9 and ok):
            check(False, f"joint rounding {key} tdA {a:.1f} tdR {r:.1f} width {w}: start {start_err:+.2f} ns, width "
                         f"{width_err:+.2f} ns at the switch, ok {c.ok} {c.errors}")
            break
    check(worst <= 1e9 / core.FSYS_DEFAULT / 2, f"300 random gates: width at the switch within half a clock (worst {worst:.2f} ns)")
    # 3. shortest compensated gate: an error, not a warning, below 20 clocks played
    core.use_gate_cal(CAL)
    c80, c100 = (core.compile_setup(manual({"PH0": dict(delay="2us", width=w)})) for w in ("80ns", "100ns"))
    check(not c80.ok and "under the 20 clocks (133.3 ns)" in c80.errors[0] and "at least 100 ns" in c80.errors[0]
          and c100.ok and c100.scan_pulses[0]["PH0"] == [(283, 304)],
          f"0° (112 / 75 ns): 80 ns plays as 18 clocks: refused; 100 ns plays as 21: accepted at 283..304: {c80.errors} "
          f"{c100.scan_pulses[0]['PH0']}")
    core.use_gate_cal(None)
    check(core.compile_setup(manual({"PH0": dict(delay="2us", width="80ns")})).ok, "without a table 80 ns is accepted as before")
    # 4. coincident edges of different lanes land within 5 clocks: snapped onto the earlier one, warned with the loss
    core.use_gate_cal(CAL)
    c = core.compile_setup(progs[0])
    p0 = c.scan_pulses[0]
    check(c.ok and p0["PH0"][0][0] == p0["MIX"][0][0] == 280 and p0["TRIG"] == [(0, 150)]
          and any("moved onto it, losing up to" in w for w in c.warnings)
          and any(n.startswith("Gate delays compensated (0°, MIX, RX1") for n in c.notes),
          f"0° and MIX both at 2 us (283 and 280 once shifted): edges snapped onto 280, warned, noted: {p0['PH0']} {p0['MIX']} {c.warnings}")
    # 5. -VSW now against -VSW measured: warned beyond 0.2 V only
    for now, warn in ((-7.6, False), (-7.75, True), (-7.25, True)):
        core.use_gate_cal(dict(CAL, vsw_now=now))
        got = any(w.startswith("-VSW is set to") for w in core.compile_setup(progs[0]).warnings)
        check(got == warn, f"-VSW now {now} V, table at -7.5 V: warned {got}")
    core.use_gate_cal(CAL)
    # 6. a gate that would have to start before the scan: opens at 0, warned
    c = core.compile_setup(manual({"PH270": dict(delay="50ns", width="1us")}))
    check(c.ok and c.scan_pulses[0]["PH270"][0][0] == 0 and any("before the scan starts" in w for w in c.warnings),
          f"0.05 us start with tdA 145 ns: clamped to 0, warned: {c.warnings}")
    # 7. the calibration helper: TRIG 0-1 us, the lane 2-4 us, MIX (phase lanes) or 0° (MIX) 1-5 us, until Stop
    core.use_gate_cal(dict(CAL, on=False))
    for key, helper in (("PH90", "MIX"), ("MIX", "PH0"), ("RX2", None)):
        cs = core.calibration_setup(core.Setup(), key)
        c = core.compile_setup(cs)
        p = c.scan_pulses[0]
        check(c.ok and c.scans == 0 and p["TRIG"] == [(0, us(1))] and p[key] == [(us(2), us(4))]
              and (p[helper] == [(us(1), us(5))] if helper else sum(map(len, p.values())) == 2 + sum(len(p[k]) for k in core.ATT_KEYS)),
              f"calibration sequence for {key}: TRIG 0-1 us, {key} 2-4 us, {helper or 'no helper'} 1-5 us: {p}")
    try:
        core.calibration_setup(core.Setup(), "TRIG")
        msg = "accepted"
    except ValueError as ex:
        msg = str(ex)
    check("not a driver lane" in msg, f"no calibration sequence for TRIG: {msg}")
    # 8. compensated fuzz: random Manual programs and sequences on VER 2.0 with the table: an accepted one has no state
    # under MIN_STATE, plays through the PIO model as compiled, and every isolated gate is at the switch within half a
    # clock (a snapped one within MIN_STATE - 1 clocks more)
    core.use_gate_cal(CAL)
    rng, acc, snaps, T = random.Random(11), 0, 0, 1e9 / core.FSYS_DEFAULT
    for n in range(150):
        chans = {}
        for key in core.KEYS[:10]:
            if rng.random() < 0.5:
                w = rng.randint(15, 3000) / 150
                chans[key] = dict(delay=f"{rng.randint(0, 3000) / 150:.10f}us", width=f"{w:.10f}us",
                                  count=str(rng.choice([1, 1, 2, 3])), interval=f"{w + rng.randint(10, 600) / 150:.10f}us")
        su = manual(chans, period="2 ms")
        c = core.compile_setup(su)
        core.use_gate_cal(None)
        u = core.compile_setup(su)
        core.use_gate_cal(CAL)
        if not c.ok:
            continue
        acc += 1
        snapped = any("moved onto it" in w for w in c.warnings)
        snaps += snapped
        if any(d < core.MIN_STATE for st in c.scan_states for _, d in st):
            check(False, f"compensated fuzz {n}: a state under MIN_STATE")
            break
        pio_check(c, f"compensated fuzz {n}")
        slack = T / 2 + (core.MIN_STATE - 1) * T * snapped + 1e-9
        for key, (a, r) in core.gate_cal_active()["lanes"].items():
            want, got = core._union(u.scan_pulses[0].get(key, [])), c.scan_pulses[0].get(key, [])
            if len(want) != len(got):
                continue                                     # merged by a snap: covered by the state check above
            for (s, e), (s2, e2) in zip(want, got):
                if s * T < a or abs(s2 * T + a - s * T) > slack or abs((e2 * T + r) - e * T) > slack + T / 2:
                    if s * T >= a:
                        check(False, f"compensated fuzz {n} {key}: {s}..{e} -> {s2}..{e2} off by more than {slack:.1f} ns")
                    break
    check(acc >= 40 and snaps >= 5, f"compensated fuzz: {acc}/150 Manual programs accepted, {snaps} with snapped edges")
    for n in range(100):
        rows = []
        for i in range(rng.randint(1, 6)):
            rows.append([f"s{i}", f"{rng.randint(1, 200) * 0.05:.2f}us", rng.choice(["-", "0", "90 270", "0 90 180 270"]),
                         [k for k in core.LINE_KEYS if rng.random() < 0.3], "", "",
                         {"delay": f"{rng.choice([0, 0.1, 0.2, 1, 3])}us", "tx_lead": f"{rng.choice([0, 0.1, 0.5])}us"}])
        c = core.compile_setup(sequence(rows, period="5 ms", scans="4", att_lead="0"))
        if c.ok:
            if any(d < core.MIN_STATE for st in c.scan_states for _, d in st):
                check(False, f"compensated sequence fuzz {n}: a state under MIN_STATE")
                break
            pio_check(c, f"compensated sequence fuzz {n}")
    print(f"   off / zeros / TRIG only: identical words; 300 random gates within {worst:.2f} ns of their width at the switch; "
          f"80 ns refused, 100 ns accepted; snapped edges warned; -VSW 0.2 V rule; calibration sequences; fuzz {acc} "
          f"accepted ({snaps} snapped) + 100 sequences, no state under 5 clocks, PIO model as compiled")
finally:
    core.use_gate_cal(None)
    core.use_board("rev1")

print("== 2d. separate periods per tab, audio-filter address bytes")
sp = core.Setup(mode="manual", period="3 s", period_manual="5 s", att_idle="0")
sp.manual[4] = core.ManualChannel(enabled=True, delay="1us", width="1us")
check(core.compile_setup(sp).pass_cycles == 5 * FS, "Manual tab uses period_manual")
sp2 = core.Setup(mode="sequence", period="4 s", period_manual="5 s", att_idle="0", steps=[core.Step(duration="5us", on=["TX"], after="START")])
check(core.compile_setup(sp2).pass_cycles == 4 * FS, "Sequence tab uses period")
old = core.Setup.from_json(json.dumps({"mode": "manual", "period": "7 s"}))
check(old.period_manual == "7 s" and old.period == "7 s", "old file: one period applies to both tabs")
check(core.Setup.from_json(sp.to_json()) == sp, "JSON round trip with period_manual and audio")
print("   Manual and Pulse-sequence tabs compile with their own periods; old files apply theirs to both")
check(core.audio_byte("10k", "10k") == 0xAA and core.audio_byte("1k", "100k") == 0xC8 and core.audio_byte("3k", "3k", enable=False) == 0x11,
      f"audio bytes {core.audio_byte('1k', '100k'):02x}")
check(core.audio_decode(0xC8) == ("1k", "100k", True, True) and core.audio_decode(0x0F)[0] is None, "audio decode")
check([p[1] for p in core.AUDIO_POSITIONS] == [0, 1, 2, 3, 4] and core.AUDIO_LABELS["1k"].startswith("39.2 k")
      and core.AUDIO_LABELS["30k"].startswith("1.30 k")
      and core.AUDIO_LABELS["100k"].startswith("499 Ω") and "~75 kHz" in core.AUDIO_LABELS["100k"], "positions S1..S5 = 1..100 kHz (VER 1.0 bank)")
try:
    core.audio_byte("7k", "1k")
    check(False, "bad audio key accepted")
except ValueError:
    pass
print("   audio byte: I=1 kHz, Q=100 kHz, both enabled -> 0xc8;  default 0xaa = 10 kHz on both")
rx_ok = all(core.rx_att_byte(core.rx_att_text(b)) == b and core.rx_att_byte(core.rx_att_label(b)) == b
            and core.atten_db(core.rx_att_bits(b)) == sum(db for i, db in enumerate((1, 2, 4, 5, 10, 20)) if b >> i & 1)
            for b in range(64))
check(rx_ok and len({core.rx_att_text(b) for b in range(64)}) == 64, "rx_att_byte / rx_att_text / rx_att_label round-trip all 64 settings")
check(core.rx_att_byte("0") == 0 and core.rx_att_byte("1") == 0x01 and core.rx_att_byte("20") == 0x20 and core.rx_att_byte("1+4") == 0x05
      and core.rx_att_byte("42 dB (1+2+4+5+10+20)") == 0x3F and core.rx_att_label(0) == "0 dB (none)" and core.rx_att_label(0x18) == "15 dB (5+10)",
      f"RXATT bits: 1 dB = bit 0 .. 20 dB = bit 5 (1+4 -> {core.rx_att_byte('1+4'):02x})")
for bad in (0x40, -1, 0xFF):
    try:
        core.rx_att_bits(bad)
        check(False, f"RXATT byte {bad} accepted")
    except ValueError:
        pass
try:
    core.rx_att_byte("9")
    check(False, "bare total 9 accepted as a receiver setting")
except ValueError:
    pass
rs = core.Setup(mode="sequence", rx_att="10+20", rx_att_manual="1+4")
check(core.Setup.from_json(rs.to_json()) == rs and rs.tab_rx_att() == "10+20" and rs.tab_rx_att("manual") == "1+4",
      "rx_att / rx_att_manual: JSON round trip, each tab its own")
old_rx = core.Setup.from_json(json.dumps({"mode": "sequence", "period": "2 s", "audio": {"i": "1k"}}))
check(old_rx.rx_att == "0" and old_rx.rx_att_manual == "0" and core.rx_att_byte(old_rx.tab_rx_att("manual")) == 0,
      "a setup file from before the receiver attenuators loads them at 0 dB")
check(core.Setup.from_json(json.dumps({"rx_att": "5"})).rx_att_manual == "5", "a file with only rx_att gives both tabs that value")
check("rx_att" not in json.loads(core.Setup().to_json()) and "rx_att_manual" not in json.loads(core.Setup().to_json()),
      "both at 0 dB: no rx_att keys in the file (as before them; bench setups stay byte-identical)")
for a_, m_ in (("10", "0"), ("0", "1+2")):
    one = core.Setup(rx_att=a_, rx_att_manual=m_)
    check(core.Setup.from_json(one.to_json()) == one and {"rx_att", "rx_att_manual"} <= json.loads(one.to_json()).keys(),
          f"rx_att {a_} / rx_att_manual {m_}: both keys written, round trip")
print("   receiver attenuators: 64 settings round-trip, 1+4 -> 05, old setups load 0 dB, per tab")

print("== 2f. SPI: frames, SpiTransport against a byte-level fake slave, firmware/spi_link.py on a bit-level model")
import filecmp, spi_frame, transport
check(filecmp.cmp(os.path.join(ROOT, "spi_frame.py"), os.path.join(ROOT, "firmware", "spi_frame.py"), shallow=False),
      "spi_frame.py and firmware/spi_frame.py are byte-identical")
import ast


def fw_function(name, path):
    """Source text of the top-level function `name` in the file `path`, or None."""
    src = open(path).read()
    return next((ast.get_source_segment(src, n) for n in ast.parse(src).body
                 if isinstance(n, ast.FunctionDef) and n.name == name), None)


ab_main = fw_function("aligned_buffer", os.path.join(ROOT, "firmware", "main.py"))
check(ab_main is not None and ab_main == fw_function("aligned_buffer", os.path.join(ROOT, "firmware", "spi_link.py")),
      "aligned_buffer() is the same, character for character, in firmware/main.py and firmware/spi_link.py")
ab_ok = True
for ab_size, ab_align in ((4, 4), (2, 4096), (4096, 4096), (100, 256), (7, 8)):
    ab_view, ab_addr = fw.aligned_buffer(ab_size, ab_align)  # the emulator places buffers 0x30 past a 16-byte boundary
    ab_raw, ab_off = hw.HW._find(ab_addr)
    ab_view[0], ab_view[-1] = 0x5A, 0xA5
    ab_ok &= (ab_addr % ab_align == 0 and len(ab_view) == ab_size and ab_raw is not None and ab_view.obj is ab_raw
              and ab_off + ab_size <= len(ab_raw) and ab_raw[ab_off] == 0x5A and ab_raw[ab_off + ab_size - 1] == 0xA5)
check(ab_ok and fw.RING_ADDR % fw.RING_BYTES == 0 and len(fw.ring) == fw.RING_BYTES,
      "aligned_buffer(): the address is aligned, the view writes at that address and keeps its buffer alive; "
      "the control ring is 4 kB aligned")
check(spi_frame.command_frame("STATUS?") == b"\xc0\x07\x00\x61STATUS?\x7d", "command frame")
rf = spi_frame.reply_frame("OK 1\n")
check(rf[:4] == b"\xa5\x05\x00\x5f" and rf[4:9] == b"OK 1\n" and rf[9] == spi_frame.csum(b"OK 1\n"), "reply frame")
check(spi_frame.IDLE == b"\xa5\x00\x00\x5a" and spi_frame.reply_frame("x" * 300)[1:3] == bytes((300 & 0x7F, 300 >> 7)),
      "idle frame A5 00 00 5A; length in 7-bit bytes")
cp = spi_frame.CommandParser()
check(cp.feed(b"\x00\x00" + spi_frame.command_frame("PING") + spi_frame.command_frame("OE 1")[:4]) == ["PING"], "parser: junk skipped, partial frame kept")
check(cp.feed(spi_frame.command_frame("OE 1")[4:]) == ["OE 1"], "parser: completed across feeds")
flip = bytearray(spi_frame.command_frame("OE 0"))
flip[5] ^= 0x01                                             # 'OE 0' -> 'OD 0'
check(cp.feed(bytes(flip) + spi_frame.command_frame("STOP")) == [b"OD 0", "STOP"], "parser: a flipped bit fails psum (bytes back), the next frame parses")
check(cp.feed(b"\xc0\xff\xff" + spi_frame.command_frame("OE 0")) == ["OE 0"], "parser: C0 FF FF is no header, the next command is not swallowed")
check(cp.feed(b"\xc0\x00\x10\x6a" + spi_frame.command_frame("PING")) == ["PING"], "parser: a length over MAX_FRAME is no header")
check(cp.feed(spi_frame.frame(spi_frame.CMD, b"\xff\xfe") + spi_frame.command_frame("PING")) == [b"\xff\xfe", "PING"], "parser: non-UTF-8 is reported, no wedge")
try:
    spi_frame.command_frame("W " + "0" * spi_frame.MAX_FRAME)
    check(False, "command over MAX_FRAME framed")
except ValueError:
    pass
alias = 0
for n in list(range(0, 400)) + list(range(400, spi_frame.MAX_FRAME + 1, 7)) + [spi_frame.MAX_FRAME]:
    pay = bytes(0x41 + i % 26 for i in range(n))
    fr = spi_frame.reply_frame(pay)
    for ph in range(4):
        for st in range(10):                               # up to 9 idle bytes left in the TX FIFO + shift register
            frames, rest, need = spi_frame.scan((spi_frame.IDLE * 4)[ph:ph + st] + fr, spi_frame.ACK_MARK)
            alias += bool(rest or need or [p for ok, p in frames if p or not ok] != ([pay] if n else []))
check(alias == 0, f"stale idle bytes never combine with a reply header into a false one ({alias} cases)")
mpy_check = os.path.join(HERE, "mpy_spi_check.py")            # the self-test to run once under MicroPython
mc = subprocess.run([sys.executable, mpy_check], cwd=ROOT, capture_output=True, text=True, timeout=60)
check(mc.returncode == 0 and mc.stdout.rstrip().endswith("checks") and "PASS" in mc.stdout and "FAIL" not in mc.stdout,
      f"tests/mpy_spi_check.py passes under CPython: {mc.stdout.strip().splitlines()[-1:]} {mc.stderr[-300:]}")
mc_dir = tempfile.mkdtemp(dir=RUN)                             # ... and fails on a broken spi_frame
shutil.copy(mpy_check, mc_dir)
with open(os.path.join(ROOT, "firmware", "spi_frame.py")) as f:
    mc_src = f.read()
with open(os.path.join(mc_dir, "spi_frame.py"), "w") as f:
    f.write(mc_src.replace("except ValueError:", "except KeyError:"))
mc_bad = subprocess.run([sys.executable, os.path.join(mc_dir, "mpy_spi_check.py")], cwd=mc_dir, capture_output=True, text=True, timeout=60)
check("except ValueError:" in mc_src and mc_bad.returncode == 1 and "FAIL: CommandParser raised" in mc_bad.stdout,
      f"tests/mpy_spi_check.py catches a spi_frame whose parser misses the UTF-8 error: {mc_bad.stdout.strip().splitlines()[-1:]}")
mc_syntax = []
for mc_path in (mpy_check, os.path.join(ROOT, "firmware", "spi_frame.py")):
    with open(mc_path) as f:
        mc_syntax += [(os.path.basename(mc_path), type(n).__name__, getattr(n, "lineno", 0)) for n in ast.walk(ast.parse(f.read()))
                   if isinstance(n, (ast.JoinedStr, ast.NamedExpr)) or (isinstance(n, ast.Attribute) and n.attr == "hex")]
check(not mc_syntax, f"tests/mpy_spi_check.py and spi_frame.py keep to MicroPython syntax (no f-strings, walrus or .hex()): {mc_syntax}")


class FakeSlave:
    """Byte-level Pico side, independent of spi_link.py.  MISO is one stream: when a frame is armed, `stale` idle
    bytes (starting at idle phase `phase`) are still queued in front of it, as in the TX FIFO and shift register;
    the idle stream restarts after it.  Replies are armed `delay` bytes after their command has been clocked in;
    an empty line gets none, as in the firmware.  Every xfer2, command writes included, uses up len(data) bytes."""
    IDN = "OK PICO-PPG,3.8,ch=16,fsys=150000000,maxwords=32768,chip=RP2350"

    def __init__(self, stale=9, phase=0, delay=0):
        self.parser, self.stale, self.phase, self.delay = spi_frame.CommandParser(), stale, phase, delay
        self.q, self.idle_i, self.pos, self.arm = bytearray(), 0, 0, []
    def event(self, text):
        self.q += (spi_frame.IDLE * 4)[self.phase:self.phase + self.stale] + spi_frame.reply_frame(text + "\n")
        self.idle_i = 0
    def xfer2(self, data):
        out = []
        for b in bytes(data):
            while self.arm and self.arm[0][0] <= self.pos:
                self.event(self.arm.pop(0)[1])
            if self.q:
                out.append(self.q.pop(0))
            else:
                out.append(spi_frame.IDLE[self.idle_i % 4])
                self.idle_i += 1
            self.pos += 1
            for line in self.parser.feed(bytes((b,))):
                if line:
                    r = {"PING": "OK", "*IDN?": self.IDN}.get(line, "ERR unknown")
                    self.arm.append((self.pos + self.delay, r))
        return out
    def close(self):
        pass


def spi_read(tr, want, tries=6):
    got = b""
    for _ in range(tries):
        got += tr.read()
        if len(got) >= len(want):
            break
    return got


lost = 0
for st in range(10):
    for ph in range(4):
        for dl in range(15):
            fs = FakeSlave(stale=st, phase=ph, delay=dl)
            tr = transport.SpiTransport(dev=fs)
            tr.write(b"PING\n")
            lost += spi_read(tr, b"OK\n") != b"OK\n"
            fs.event("DONE 5")                             # an event armed before the next command write
            tr.write(b"*ID")
            tr.write(b"N?\n")
            want = b"DONE 5\n" + FakeSlave.IDN.encode() + b"\n"
            lost += spi_read(tr, want) != want
            lost += tr.bad_frames
check(lost == 0, f"byte-level fake: stale 0..9 x phase 0..3 x reply delay 0..14, event before a command: {lost} lost")
lk_spi = core.PicoLink()
lk_spi.open(transport.SpiTransport(dev=FakeSlave()))
check(lk_spi.info["id"] == core.TIMING_ID and lk_spi.cmd("PING") == "", "PicoLink over the SPI transport")


class DeadSlave:
    def __init__(self, v):
        self.v = v
    def xfer2(self, data):
        return [self.v] * len(data)
    def close(self):
        pass


for v in (0x00, 0xFF):
    tr, t0, err = transport.SpiTransport(dev=DeadSlave(v)), time.monotonic(), None
    while time.monotonic() - t0 < 2 and err is None:
        try:
            tr.read()
            time.sleep(0.01)            # a reader's polling pace: the dead-slave detection is timed
        except OSError as ex:
            err = ex
    dt = time.monotonic() - t0
    check(err is not None and 0.15 < dt < 0.8 and "no SPI slave" in str(err), f"MISO stuck at {v:02x}: OSError after {dt:.2f} s: {err}")
try:
    core.PicoLink().open(transport.SpiTransport(dev=DeadSlave(0)))
    check(False, "PicoLink opened a dead SPI slave")
except (OSError, core.LinkError) as ex:
    check("no SPI slave" in str(ex), f"PicoLink.open on a dead SPI slave: {ex}")
tr, t0 = transport.SpiTransport(dev=FakeSlave()), time.monotonic()
try:
    while time.monotonic() - t0 < 0.35:
        tr.read()
        time.sleep(0.005)               # a reader's polling pace for 0.35 s: a live slave must not be declared dead
except OSError as ex:
    check(False, f"a live idle slave was declared dead: {ex}")
print(f"   frames: 7-bit lengths, keyed checksums, no aliasing with stale idle bytes (all lengths x 40 stale prefixes)")
print(f"   SpiTransport: one MISO stream, 600 stale/phase/delay cases, events before commands; dead slave -> OSError in ~{dt:.2f} s")

import spi_emu                                              # the real firmware/spi_link.py on a model of the RP2350
try:
    @spi_emu.RP2.asm_pio(out_init=spi_emu.RP2.PIO.IN_LOW)
    def _no_set_init():
        set(pindirs, 1)
    check(False, "a PIO program using set() without set_init was accepted")
except AssertionError:
    pass


def spi_link_on_model(fw=os.path.join(ROOT, "firmware")):
    """firmware/spi_link.py (or the copy in fw) on the model; returns MISO's longest drive after CS rose."""
    spl = spi_emu.load_spilink(fw)
    check(spl.spi_tx.opts["set_init"] is not None and len(spl.spi_tx.ins) + len(spl.spi_rx.ins) <= 32,
          "spi_link PIO programs: set_init given, both fit PIO1")

    def emu(bits=True, half=16, lag=None):
        chip = spi_emu.Chip(bits=bits)
        sv = spi_emu.Slave(spl)
        m = spi_emu.Master(chip, half=half, lag=lag, after=sv.service)
        return chip, sv, m, transport.SpiTransport(dev=m)

    def emu_cmd(tr, line, want):
        tr.write(line.encode() + b"\n")
        return spi_read(tr, want, 8)

    miss, drv, aborts = 0, 0, 0
    for half, lag in ((16, 1), (16, 16), (75, 40)):          # 75 clocks per half period = 1 MHz SCK
        chip, sv, m, tr = emu(half=half, lag=lag)
        sv.event("EVT ready")
        miss += spi_read(tr, b"EVT ready\n") != b"EVT ready\n"
        for k in range(0, 14, 1 if half < 50 else 4):         # an event armed before each byte of a probe
            m.hook = (k, lambda k=k: sv.event("DONE %d" % k))
            miss += spi_read(tr, b"DONE %d\n" % k) != b"DONE %d\n" % k
        for k in range(0, 12, 1 if half < 50 else 4):         # ... and inside a command transfer
            m.hook = (k, lambda k=k: sv.event("EV %d" % k))
            miss += emu_cmd(tr, "ECHO x%d" % k, b"EV %d\nOK x%d\n" % (k, k)) != b"EV %d\nOK x%d\n" % (k, k)
        miss += chip.undriven_samples + tr.bad_frames + sv.link.bad
        miss += spi_frame.IDLE * 2 not in bytes(m.xfer2([0] * 12))   # the chain has restarted the idle stream
        drv = max(drv, chip.max_drv_cs_high)
        aborts += sv.link.dma_idle.aborts
    check(miss == 0, f"bit-level: events armed at every byte offset, SCK at 4.7 and 1 MHz, CS lag 1..40 clocks: {miss} lost / undriven")
    check(0 < drv <= 8, f"MISO is released within {drv} clocks of CS going high")
    check(aborts > 0, f"idle DMA stopped {aborts} times, CTRL.EN cleared before every abort (RP2350-E5; the model asserts it)")
    chip, sv, m, tr = emu()
    lk3 = core.PicoLink()
    lk3.open(tr)
    check(lk3.info["id"] == core.TIMING_ID and lk3.cmd("ECHO abc") == "abc", "PicoLink through the real SpiLink")
    ok = True
    for nb in (1, 3, 7, 13):                                # transfers cut mid-byte: both machines realign on CS
        m.xfer2([0xC0, 0xC0], nbits=nb)
        ok &= emu_cmd(tr, "ECHO after %d" % nb, b"OK after %d\n" % nb) == b"OK after %d\n" % nb
    check(ok and sv.link.bad == 0, "a transfer cut mid-byte: RX and TX start the next one on a byte boundary")
    sv.link._stop_idle()                                    # the TX FIFO runs dry
    under = bytes(m.xfer2([0] * 16))
    sv.link._arm_idle(True)
    again = bytes(m.xfer2([0] * 12))
    check(any(under[:9] == (spi_frame.IDLE * 4)[k:k + 9] for k in range(4)) and under[9:] == bytes(7)
          and again.lstrip(b"\x00")[:8] == spi_frame.IDLE * 2,
          f"TX underrun: 00 bytes, and the stream stays byte-aligned ({under.hex()} / {again.hex()})")
    check(emu_cmd(tr, "PING", b"OK\n") == b"OK\n", "link works after the underrun")
    bad = bytearray(spi_frame.command_frame("OE 0"))
    bad[5] ^= 0x01
    m.xfer2(bad)
    r1 = spi_read(tr, b"ERR bad SPI frame\n")
    badw = bytearray(spi_frame.command_frame("W 00000001 00000002"))
    badw[8] ^= 0x04
    m.xfer2(badw)
    m.xfer2(b"\xc0\xff\xff\x00")
    r2 = spi_read(tr, b"x" * 40, 3)
    check(r1 == b"ERR bad SPI frame\n" and r2 == b"" and sv.link.bad == 2 and emu_cmd(tr, "PING", b"OK\n") == b"OK\n",
          f"bad command frames: ERR for OE, none for W (COMMIT reports it), junk ignored, link not wedged: {r1} {r2}")
    chip, sv, m, tr = emu(bits=False)
    sv.event("EVT ready")
    for i in range(300):                                    # no master reading: the backlog stays bounded
        sv.link.write("DONE %05d padding padding padding\n" % i)
    p = sv.link.pending
    check(len(p) <= spl.PENDING_MAX and p.startswith(spl.OVERFLOW) and p.endswith(b"DONE 00299 padding padding padding\n"),
          f"pending capped at {len(p)} bytes, oldest lines dropped behind one '{spl.OVERFLOW.decode().strip()}'")
    sizes = []
    m.after = lambda: (sv.service(), sizes.append(len(sv.link.reply)))
    sv.link.flush()
    got = spi_read(tr, b"x" * 2100, 40).decode().splitlines()
    check(got[:2] == ["EVT ready", "EVT link overflow"] and got[-1] == "DONE 00299 padding padding padding"
          and all(l.startswith("DONE ") for l in got[2:]) and max(sizes) <= spi_frame.MAX_FRAME + 5,
          f"backlog sent as frames of at most {max(sizes)} bytes, {len(got)} lines, nothing torn")
    rnd = random.Random(7)
    chip, sv, m, tr = emu(bits=False)
    m.after = None
    want = got = b""
    for i in range(300):                                    # random soak: commands, events at random offsets
        if rnd.random() < 0.4:
            m.hook = (rnd.randrange(14), lambda i=i: sv.event("EVT %d" % i))
            want += b"EVT %d\n" % i
        if rnd.random() < 0.5:
            s = b"x" * rnd.randrange(1, 300)
            tr.write(b"ECHO %d %s\n" % (i, s))
            sv.service()
            want += b"OK %d %s\n" % (i, s)
        got += tr.read()
        if rnd.random() < 0.3:
            sv.service()
    for _ in range(20):
        sv.service()
        got += tr.read()
    gl, wl = got.decode().splitlines(), want.decode().splitlines()
    check(sorted(gl) == sorted(wl) and [l for l in gl if l[:2] == "OK"] == [l for l in wl if l[:2] == "OK"]
          and [l for l in gl if l[:3] == "EVT"] == [l for l in wl if l[:3] == "EVT"],
          f"byte-level soak: 300 steps of commands and events at random offsets, {len(wl)} lines, none lost, in order")
    return drv


try:
    drv = spi_link_on_model()
except Exception as ex:                                     # the model met something the chip would not do
    drv = None
    check(False, f"firmware/spi_link.py on the RP2350 model: {type(ex).__name__}: {ex}")
print(f"   firmware/spi_link.py on a bit-level PIO / DMA model: nothing lost at any arming offset, MISO released in {drv} clocks,")
print(f"   realigns after cut bytes, 00 on underrun, ERR on bad frames, backlog capped and split into frames")

import serial                                               # USB: transport.SerialTransport opens a port exclusively
bm, bs = os.openpty()
tb, busy = transport.SerialTransport(os.ttyname(bs)), None
try:
    transport.SerialTransport(os.ttyname(bs)).close()
except transport.PortBusyError as ex:
    busy = ex
tb.close()
transport.SerialTransport(os.ttyname(bs)).close()
os.close(bm)
os.close(bs)
check(isinstance(busy, OSError) and "is busy" in str(busy), f"a serial port already open elsewhere: PortBusyError (an OSError): {busy}")


class _Serial32:                                            # pyserial 3.0-3.2: no exclusive= (checked after the baud rate)
    def __init__(self, port, baud, **kw):
        if not isinstance(baud, int):
            raise ValueError("Not a valid baudrate: %r" % (baud,))
        if "exclusive" in kw:
            raise ValueError("unexpected keyword arguments: %r" % ({"exclusive": kw["exclusive"]},))
        self.kw = kw

    def reset_input_buffer(self):
        pass

    def close(self):
        pass


_real_serial = serial.Serial
serial.Serial = _Serial32
t32 = e32 = None
try:
    t32 = transport.SerialTransport("/dev/null")
    transport.SerialTransport("/dev/null", baud="fast")
except ValueError as ex:
    e32 = ex
finally:
    serial.Serial = _real_serial
check(t32 is not None and isinstance(t32.ser, _Serial32) and "exclusive" not in t32.ser.kw and "baudrate" in str(e32),
      f"pyserial without exclusive=: plain open; other ValueErrors still raised ({e32})")
print(f"   SerialTransport: a held port -> PortBusyError; pyserial 3.0-3.2 (no exclusive=) falls back to a plain open")

print("== 2h. core: bad numbers, state budget, attenuator conflicts, merged states, file loading, config, PicoLink")
for bad in ("1e400", "1e999 s", "-1e400 us", "25 h", "2000 min", "90000 s"):
    try:
        core.parse_time(bad)
        check(False, f"parse_time accepted {bad}")
    except ValueError:
        pass
check(core.parse_time("1440 min") == 86400.0, "a whole day is still a time")
for bad in ("2.5", "inf", "-inf", "nan", "3x", "0", ""):
    try:
        core.parse_count(bad, "Repeat")
        check(False, f"parse_count accepted {bad!r}")
    except ValueError as ex:
        check(str(ex).startswith("Repeat must be"), f"parse_count message: {ex}")
check(core.parse_count("3") == 3 and core.parse_count("1e3") == 1000 and core.parse_count("0", minimum=0) == 0, "parse_count accepts whole numbers")
huge = [("manual delay", manual({"TX": dict(delay="1e400 s", width="1us")})), ("manual width", manual({"TX": dict(width="1e999 s")})),
        ("manual interval", manual({"TX": dict(width="1us", count="2", interval="1e400")})),
        ("manual count", manual({"TX": dict(width="1us", count="inf")})), ("manual count nan", manual({"TX": dict(width="1us", count="nan")})),
        ("manual period", manual({"TX": dict(width="1us")}, period="1e400 s")), ("manual scans", manual({"TX": dict(width="1us")}, scans="inf")),
        ("sequence duration", sequence([("a", "1e400 s", "0", [])])), ("sequence delay", sequence([("a", "5us", "0", [], "", "", {"delay": "1e999"})])),
        ("sequence trim", sequence([("a", "5us", "0", [], "", "", {"tx_lead": "1e400 s"})])),
        ("sequence loop count", sequence([("a", "5us", "0", [], "", "inf")])), ("sequence loop start", sequence([("a", "5us", "0", [], "inf", "2")])),
        ("sequence scans", sequence([("a", "5us", "0", [])], scans="1e400")), ("sequence att lead", sequence([("a", "5us", "0", [])], att_lead="1e400 s")),
        ("scans too large", sequence([("a", "5us", "0", [])], scans="1e300"))]
for tag, s in huge:
    try:
        r = core.compile_setup(s)
        check(not r.ok and r.errors and not r.words, f"{tag}: refused without raising: {r.errors}")
    except Exception as ex:
        check(False, f"{tag}: compile_setup raised {type(ex).__name__}: {ex}")
print(f"   'inf', '1e400', 'nan' and longer than a day are refused in every field: {core.compile_setup(huge[5][1]).errors[0]}")
s = manual({"TX": dict(width="1us")})
s.manual = None                                             # a malformed Setup: reported, never raised
r = core.compile_setup(s)
check(not r.ok and "Internal compiler error" in r.errors[0] and r.scan_pulses and r.scan_states, f"compile_setup never raises: {r.errors}")
r = core.compile_setup(core.Setup(mode="Sequence?"))
check(not r.ok and "Unknown mode" in r.errors[0], f"unknown mode refused: {r.errors}")
r = core.compile_setup(manual({"TX": dict(delay="-1us", width="1us")}))
check(r.errors == ["TX delay must not be negative"], f"no doubled prefix: {r.errors}")
ext = manual({"TX": dict(delay="1us", width="1us")}, period="0", trigger="external")
check(core.compile_setup(ext).ok, "external trigger with a hold-off of 0 compiles")
r = core.compile_setup(manual({"TX": dict(delay="1us", width="1us")}, period="-3 s"))
check(r.errors == ["Period must not be negative (it is -3 s)"], f"negative period: {r.errors}")

t0 = time.monotonic()
big = [("loop x20000", sequence([("a", "5us", "0", [], "", "", {"after": "START"}), ("b", "5us", "-", ["RX"], "1", "20000", {"delay": "20us"})], period="3 s"), "expand"),
       ("loop x8000", sequence([("a", "5us", "0", [], "", "", {"after": "START"}), ("b", "5us", "-", ["RX"], "1", "8000", {"delay": "20us"})], period="3 s"), "states"),
       ("Manual count 200000 x10", manual({k: dict(delay=f"{i * 0.02}us", width="1us", count="200000", interval="2us") for i, k in enumerate(core.KEYS[:10])},
                                           period="3 s"), "pulses need"),
       ("Manual count 8193", manual({"TX": dict(delay="0", width="1us", count="8193", interval="2us")}, period="3 s"), "pulses need"),
       ("a day-long state x3000", sequence([("a", "5us", "0", [], "", "", {"after": "START"}), ("b", "1440 min", "-", ["RX"], "1", "3000")], period="3 s"), "")]
for tag, s, key in big:
    t = time.monotonic()
    r = core.compile_setup(s)
    dt = time.monotonic() - t
    check(not r.ok and not r.words and any(key in e for e in r.errors) and dt < 2.0, f"{tag}: refused in {dt:.2f} s: {r.errors[:1]}")
r = core.compile_setup(manual({"TX": dict(delay="0", width="1us", count="8192", interval="2us")}, period="3 s"))
check(r.ok and len(r.words) == 32768, f"8192 pulses from t = 0 fill the Pico exactly: {len(r.words)} words {r.errors[:1]}")
r = core.compile_setup(manual({"TX": dict(delay="10us", width="1us", count="8192", interval="2us")}, period="3 s"))
check(not r.ok and r.errors == ["The sequence needs 16385 states; the Pico holds 16384"] and not r.words and r.scan_states,
      f"one state too many: refused before the words are built, diagram kept: {r.errors}")
print(f"   oversized programs refused before any word is built (all five in {time.monotonic() - t0:.2f} s): {big[2][0]} -> {core.compile_setup(big[2][1]).errors[0]}")

edges = manual({"TX": dict(delay="10us", width="1us", count="20", interval="3us"), "RX": dict(delay="10.01us", width="1us", count="20", interval="3us")})
r = core.compile_setup(edges)
check(len(r.errors) == 6 and r.errors[-1] == "... and 35 more edges too close together", f"every close edge counted: {r.errors[-1:]} ({len(r.errors)})")
r = core.compile_setup(manual({"TX": dict(delay="soon", width="1us"), "RX": dict(delay="10.01us", width="1us"), "AUX": dict(delay="10us", width="1us")}))
check(len(r.errors) == 1 and "not a time" in r.errors[0], f"no edge errors on top of an earlier error: {r.errors}")
rf4 = sequence([(f"p{i}", "5us", "0", [], "", "", {"delay": "20us"}) for i in range(4)] + [("acq", "5us", "-", ["RX"], "", "", {"delay": "20us"})],
               period="3 s", trims=("2us", "1us", "1us", "1us"))
r = core.compile_setup(rf4)
lw = [w for w in r.warnings if "lead is shorter" in w]
check(lw == ["Steps 1, 2, 3, 4: FIX/VAR lead is shorter than TX lead, so TX opens before the path is selected"], f"lead warning once, RF steps only: {lw}")

b = sequence([("A", "5us", "0", [], "", "", {"after": "START", "delay": "20us"}), ("B", "5us", "0", [], "", "", {"delay": "1.99us"})],
             period="3 s", trims=("1us", "1us", "1us", "1us"))
c = full_check(b, "RF pulses 1.99 us apart")
check(c.ok and c.scan_pulses[0]["TX"] == [(us(19), c.placed[1][2] + us(1))],
      f"no false 'edges too close' where B's gates open inside A's: TX stays on across both: {c.scan_pulses[0]['TX'] if c.ok else c.errors}")
train = sequence([("p", "1us", "0", [], "1", "1000", {"after": "START", "delay": "1.5us"})], period="3 s", trims=("1us", "1us", "2us", "2us"))
c = full_check(train, "1000-pulse train")
check(c.ok and len(c.words) // 2 <= 2010, f"a 1000-pulse train with 1.5 us gaps needs about 2000 states, not 5000: {len(c.words) // 2} {c.errors[:1]}")
print(f"   no state boundary where nothing changes: 1000-pulse train -> {len(c.words) // 2 if c.ok else c.errors[0]} states")

att = lambda rows, **kw: sequence(rows, period="3 s", att_lead="10us", trims=("1us", "1us", "2us", "2us"), **kw)
ATT_RE = re.compile(r"The attenuator change for step (\d+).*? the RF pulse of step (\d+)")      # what pico_ppg_software.py matches
# the errors left: an RF pulse needs another level and starts before an earlier RF pulse is safe from the switch (an
# attenuated one's gates still open), or comes so close to an RF pulse on the other path (FIX at 0 dB, VAR otherwise)
# that both path gates would be open while one of them plays
ADVICE = "give both the same attenuation, or set step 2's Atten to keep"
PATHS = "so both paths would be open during an RF pulse: delay step 2 by at least"
conflicts = [   # (tag, setup, the complete error list)
    ("overlapping RF pulses, 20 dB then 0 dB", att([("A", "100us", "0", [], "", "", {"after": "START", "delay": "50us", "atten": "20"}),
                                                   ("B", "5us", "90", [], "", "", {"after": "1", "edge": "start", "delay": "20us", "atten": "0"})]),
     ["The attenuator change for step 2 (to 0 dB (none)) cannot come before its RF pulse starts at t = 70 µs, because the RF pulse "
      f"of step 1 (20 dB (20)) keeps its gates open until t = 152 µs: delay step 2 by at least 82 µs (92 µs gives the attenuators "
      f"their full lead time), {ADVICE}"]),
    ("touching RF pulses, 20 dB then 10 dB", att([("A", "5us", "0", [], "", "", {"after": "START", "delay": "50us", "atten": "20"}),
                                                  ("B", "5us", "90", [], "", "", {"delay": "0", "atten": "10"})]),
     ["The attenuator change for step 2 (to 10 dB (10)) cannot come before its RF pulse starts at t = 55 µs, because the RF pulse "
      f"of step 1 (20 dB (20)) keeps its gates open until t = 57 µs: delay step 2 by at least 2 µs (12 µs gives the attenuators "
      f"their full lead time), {ADVICE}"]),
    ("two leads clamped to t = 0", att([("A", "5us", "0", [], "", "", {"after": "START", "delay": "3us", "atten": "20"}),
                                        ("B", "5us", "90", [], "", "", {"delay": "1us", "atten": "0"})]),
     ["The attenuator change for step 2 (to 0 dB (none)) cannot come before its RF pulse starts at t = 9 µs, because the RF pulse "
      f"of step 1 (20 dB (20)) keeps its gates open until t = 10 µs: delay step 2 by at least 1 µs (11 µs gives the attenuators "
      f"their full lead time), {ADVICE}"]),
    ("a 0 dB and a 6 dB pulse starting together", att([("A", "5us", "0", [], "", "", {"after": "START", "delay": "50us", "atten": "0"}),
                                                       ("B", "5us", "90", [], "", "", {"after": "1", "edge": "start", "atten": "2+4"})]),
     ["The attenuator change for step 2 (to 6 dB (2+4)) puts its RF pulse on the VAR path at t = 50 µs, while the RF pulse of step 1 "
      f"(0 dB (none)) holds the FIX gate open until t = 57 µs, {PATHS} 7 µs, {ADVICE}"]),
    ("a 6 dB pulse right after a 0 dB one", att([("A", "5us", "0", [], "", "", {"after": "START", "delay": "50us", "atten": "0"}),
                                                 ("B", "5us", "90", [], "", "", {"atten": "2+4"})]),
     ["The attenuator change for step 2 (to 6 dB (2+4)) puts its RF pulse on the VAR path at t = 55 µs, while the RF pulse of step 1 "
      f"(0 dB (none)) holds the FIX gate open until t = 57 µs, {PATHS} 2 µs, set step 1's FIX/VAR lag and step 2's FIX/VAR "
      f"lead to 0, {ADVICE}"]),
    ("a 42 dB pulse right after a 0 dB one", att([("A", "5us", "0", [], "", "", {"after": "START", "delay": "50us", "atten": "0"}),
                                                  ("B", "10us", "90", [], "", "", {"atten": "1+2+4+5+10+20"})]),
     ["The attenuator change for step 2 (to 42 dB (1+2+4+5+10+20)) puts its RF pulse on the VAR path at t = 55 µs, while the RF "
      f"pulse of step 1 (0 dB (none)) holds the FIX gate open until t = 57 µs, {PATHS} 2 µs, set step 1's FIX/VAR lag and step "
      f"2's FIX/VAR lead to 0, {ADVICE}"]),
    ("a 0 dB pulse whose FIX lead reaches into a 20 dB one", att([("A", "5us", "0", [], "", "", {"after": "START", "delay": "50us", "atten": "20",
                                                                                                  "tx_lag": "0.5us", "path_lag": "0.5us"}),
                                                                 ("B", "5us", "90", [], "", "", {"delay": "1us", "atten": "0", "path_lead": "3us"})]),
     ["The attenuator change for step 2 (to 0 dB (none)) opens the FIX gate at t = 53 µs, while the RF pulse of step 1 (20 dB (20)) "
      f"plays on VAR until t = 55 µs, {PATHS} 2 µs, shorten step 2's FIX/VAR lead to at most 1 µs, {ADVICE}"]),
]
for tag, s, want in conflicts:
    r = full_check(s, tag)
    check(not r.ok and r.errors == want, f"{tag}: {r.errors} != {want}")
    hit = ATT_RE.match(r.errors[0]) if r.errors else None
    check(hit is not None and hit.groups() == ("2", "1"), f"{tag}: the GUI's outline pattern finds steps 2 and 1 in {r.errors[:1]}")
    print(f"   {tag:42s} -> {r.errors[0][:100] if r.errors else 'NO ERROR'}...")
for delay, warned in (("2us", True), ("12us", False)):             # the advice: at least 2 us, 12 us for the full lead
    fix = copy.deepcopy(conflicts[1][1])
    fix.steps[1].delay = delay
    c = full_check(fix, f"touching pulses, step 2 delayed by {delay}")
    check(c.ok and any("switches its attenuators" in w for w in c.warnings) == warned
          and c.att_changes == [(us(40), core.parse_atten("20")), (us(57), core.parse_atten("10"))],
          f"delayed by the advised amount: {c.errors[:1]} {c.warnings}")
fix = copy.deepcopy(conflicts[0][1])
fix.steps[1].delay = "102us"
c = full_check(fix, "overlap, step 2 delayed by 82 us")
check(c.ok and nz(c.warnings) == [] and c.att_changes == [(us(40), core.parse_atten("20")), (us(152), 0)],
      f"a 0 dB pulse (FIX) right as the 20 dB pulse's gates close: {c.errors[:1]} {c.warnings}")
for atten in ("keep", "20"):                                         # ... or the same level, or keep
    fix = copy.deepcopy(conflicts[0][1])
    fix.steps[1].atten = atten
    c = full_check(fix, f"overlap with Atten {atten}")
    check(c.ok and c.att_changes == [(us(40), core.parse_atten("20"))], f"Atten {atten}: {c.errors[:1]}")
for k, field, value in ((4, "delay", "2us"), (6, "delay", "3us"), (6, "path_lead", "1us"), (4, "atten", "keep"), (6, "atten", "20")):
    fix = copy.deepcopy(conflicts[k][1])
    setattr(fix.steps[1], field, value)
    c = full_check(fix, f"{conflicts[k][0]}, step 2 {field} {value}")
    check(c.ok, f"{conflicts[k][0]}: the advised {field} {value} clears it: {c.errors[:1]}")
spin = copy.deepcopy(conflicts[4][1])                                 # a spin lock: 0 dB 90x, then a 6 dB pulse right after it
spin.steps[0].path_lag = spin.steps[1].path_lead = "0"
spin.steps[1].duration = "200us"
c = full_check(spin, "a spin lock with FIX/VAR lag 0 and lead 0")
check(c.ok and c.scan_pulses[0]["FIX"] == [(us(48), us(55))] and c.scan_pulses[0]["VAR"] == [(us(55), us(257))]
      and c.att_changes == [(us(50) + 5, core.parse_atten("2+4"))],
      f"FIX closes as the 6 dB pulse starts and VAR opens there, the attenuators switch during the 0 dB pulse: {c.errors[:1]} "
      f"{c.scan_pulses[0]['FIX'] if c.ok else ''} {c.scan_pulses[0]['VAR'] if c.ok else ''}")
check(any("after step 1's 0 dB pulse starts" in w for w in c.warnings), f"... with the late-switch warning: {c.warnings}")
two0 = [   # the path check looks at every earlier pulse on the other path, not only the last one
    ("the FIX lag of the first of two 0 dB pulses", att([("A", "5us", "0", [], "", "", {"after": "START", "delay": "50us", "atten": "0", "path_lag": "3us"}),
                                                         ("B", "1us", "0", [], "", "", {"atten": "0", "path_lag": "0"}),
                                                         ("C", "5us", "90", [], "", "", {"delay": "1us", "atten": "2+4", "path_lead": "0"})]),
     "The attenuator change for step 3 (to 6 dB (2+4)) puts its RF pulse on the VAR path at t = 57 µs, while the RF pulse of step 1 (0 dB "
     f"(none)) holds the FIX gate open until t = 58 µs, so both paths would be open during an RF pulse: delay step 3 by at least 1 µs, "
     f"shorten step 1's FIX/VAR lag to at most 2 µs, give both the same attenuation, or set step 3's Atten to keep"),
    ("a VAR lead into the longer of two 0 dB pulses", att([("A", "30us", "0", [], "", "", {"after": "START", "delay": "50us", "atten": "0", "path_lag": "0"}),
                                                           ("B", "5us", "90", [], "", "", {"after": "1", "edge": "start", "delay": "5us", "atten": "0", "path_lag": "0"}),
                                                           ("C", "5us", "180", [], "", "", {"after": "1", "delay": "1us", "atten": "2+4", "path_lead": "2us"})]),
     "The attenuator change for step 3 (to 6 dB (2+4)) opens the VAR gate at t = 79 µs, while the RF pulse of step 1 (0 dB (none)) plays "
     f"on FIX until t = 80 µs, so both paths would be open during an RF pulse: delay step 3 by at least 1 µs, shorten step 3's FIX/VAR lead "
     f"to at most 1 µs, give both the same attenuation, or set step 3's Atten to keep"),
    ("a VAR lead into the second of two 0 dB pulses", att([("A", "5us", "0", [], "", "", {"after": "START", "delay": "50us", "atten": "0", "path_lag": "0"}),
                                                           ("B", "5us", "90", [], "", "", {"delay": "5us", "atten": "0", "path_lag": "0"}),
                                                           ("C", "5us", "180", [], "", "", {"delay": "1us", "atten": "2+4", "path_lead": "2us"})]),
     "The attenuator change for step 3 (to 6 dB (2+4)) opens the VAR gate at t = 64 µs, while the RF pulse of step 2 (0 dB (none)) plays "
     f"on FIX until t = 65 µs, so both paths would be open during an RF pulse: delay step 3 by at least 1 µs, shorten step 3's FIX/VAR lead "
     f"to at most 1 µs, give both the same attenuation, or set step 3's Atten to keep"),
]
two0.append(("a keep pulse whose VAR lead reaches into a 0 dB pulse", att([("A", "10us", "0", [], "", "", {"after": "START", "delay": "50us", "atten": "0", "path_lag": "5us"}),
                                                                             ("B", "1us", "90", [], "", "", {"delay": "5us", "atten": "20"}),
                                                                             ("C", "5us", "180", [], "", "", {"atten": "keep", "path_lead": "7us"})]),
             "The attenuator change for step 3 (to 20 dB (20)) opens the VAR gate at t = 59 µs, while the RF pulse of step 1 (0 dB (none)) plays "
             "on FIX until t = 60 µs, so both paths would be open during an RF pulse: delay step 3 by at least 1 µs, shorten step 3's FIX/VAR lead "
             "to at most 6 µs, or give both the same attenuation"))
for tag, s, want in two0:
    r = full_check(s, tag)
    check(r.errors == [want] and ATT_RE.match(r.errors[0]).groups() == ("3", want.split("RF pulse of step ")[1][0]), f"{tag}: {r.errors} != {[want]}")
# a 0 dB pulse at 0 dB already, but whose own switch back to 0 dB had to wait for an attenuated pulse: the delay advised
# must cover that wait too, or the delayed pulse would start inside the attenuated level
late0 = att([("A", "40us", "0", [], "", "", {"after": "START", "delay": "50us", "atten": "0"}),
             ("B", "5us", "90", [], "", "", {"after": "1", "edge": "start", "atten": "20", "tx_lag": "3us"}),
             ("C", "5us", "180", [], "", "", {"after": "1", "edge": "start", "atten": "0"})])
r = full_check(late0, "a 0 dB pulse whose switch waits for a 20 dB one")
e3 = [e for e in r.errors if ATT_RE.match(e) and ATT_RE.match(e).group(1) == "3"]
check(e3 == ["The attenuator change for step 3 (to 0 dB (none)) cannot come before its RF pulse starts at t = 50 µs, because the RF pulse of "
             "step 2 (20 dB (20)) keeps its gates open until t = 58 µs: delay step 3 by at least 8 µs (18 µs gives the attenuators their full "
             "lead time), give both the same attenuation, or set step 3's Atten to keep"], f"the wait for step 2's gates is in the advice: {r.errors}")
late0.steps[2].delay = "8us"
r = full_check(late0, "... delayed by 8 us")
check(r.errors and not any(ATT_RE.match(e) and ATT_RE.match(e).group(1) == "3" for e in r.errors), f"the advised delay clears step 3: {r.errors}")
lp = att([("A", "5us", "0", [], "", "", {"after": "START", "delay": "50us", "atten": "0"}), ("B", "5us", "90", [], "1", "5", {"atten": "2+4"})])
r = full_check(lp, "a looped path clash")
check(not r.ok and [ATT_RE.match(e).groups() for e in r.errors] == [("2", "1")] and f"{PATHS} 2 µs" in r.errors[0],
      f"a clash in each of 5 loop passes: one error for the step: {r.errors}")
five = att([(k, "5us", "0", [], "", "", {"after": "START" if k == "A" else "prev", "delay": "50us" if k == "A" else "0", "atten": a})
            for k, a in zip("ABCDE", ("20", "10", "20", "10", "20"))])
r = full_check(five, "five touching pulses")
check(not r.ok and len(r.errors) == 4 and [ATT_RE.match(e).group(1) for e in r.errors[:3]] == ["2", "3", "4"]
      and r.errors[-1] == "... and 1 more steps whose RF pulse comes too close to one at another attenuation", f"listed 3 at a time: {r.errors}")
loop = att([("A", "5us", "0", [], "", "", {"after": "START", "delay": "50us", "atten": "20"}),
            ("B", "5us", "90", [], "1", "10", {"delay": "0", "atten": "10"})])
r = full_check(loop, "a looped clash")
check(not r.ok and len(r.errors) == 1 and "step 2 by at least 2 µs" in r.errors[0], f"one error per step, not one per loop pass: {r.errors}")

# pulses without RF never switch the attenuators, whatever their Atten says
cpmg_att = att([("90x", "5us", "0", [], "", "", {"after": "START", "delay": "50us", "atten": "1+4"}), ("tau", "95us", "-", []),
                ("180y", "10us", "90", [], "", "", {"atten": "keep"}), ("acq", "100us", "-", ["RX"], "", "", {"delay": "5us"})])
c = full_check(cpmg_att, "wait and acquisition at the default 0 dB after a 5 dB pulse")
check(c.ok and nz(c.warnings) == [] and c.att_changes == [(us(40), core.parse_atten("1+4"))]
      and c.scan_pulses[0]["ATT1"] == c.scan_pulses[0]["ATT4"] == [(us(40), us(265))] and c.scan_pulses[0]["VAR"] == [(us(48), us(57)), (us(148), us(162))],
      f"the wait and the acquisition keep the 5 dB; the 180 (keep) plays at 5 dB on VAR: {c.errors[:1]} {c.warnings} {c.att_changes}")
un = att([("A", "5us", "0", [], "", "", {"after": "START", "delay": "50us", "atten": "0"}), ("acq", "100us", "-", ["RX"], "", "", {"delay": "5us", "atten": "20"}),
          ("B", "5us", "0", [], "", "", {"delay": "50us", "atten": "keep"}), ("aux", "1us", "-", ["AUX"], "", "", {"delay": "5us", "atten": "keep"})])
c = full_check(un, "a step without RF set to 20 dB")
check(c.ok and nz(c.warnings) == ["Step 2 has no RF pulse, so its attenuator setting is not used: step 3 (keep) plays at 0 dB (none), not 20 dB (20)"]
      and c.att_changes == [] and c.scan_pulses[0]["ATT20"] == [] and c.scan_pulses[0]["VAR"] == [],
      f"warned once, naming the keep pulse that now plays at 0 dB; nothing switched, B on FIX: {c.warnings} {c.att_changes}")
un.steps[3].atten = "1+2"
c = full_check(un, "two steps without RF set")
check(c.ok and nz(c.warnings) == ["Steps 2, 4 have no RF pulse, so their attenuator setting is not used: step 3 (keep) plays at 0 dB (none), "
                              "not 20 dB (20)"], f"one warning for both: {c.warnings}")
un4 = copy.deepcopy(un)
un4.steps[1].atten = "20"
un4.steps[3:] = [copy.deepcopy(un.steps[2]) for _ in range(3)]
c = full_check(un4, "four keep pulses after an unused 20 dB")
check(c.ok and nz(c.warnings) == ["Step 2 has no RF pulse, so its attenuator setting is not used: step 3 (keep) plays at 0 dB (none), not 20 dB (20); "
                              "step 4 (keep) plays at 0 dB (none), not 20 dB (20); step 5 (keep) plays at 0 dB (none), not 20 dB (20); ... and 1 more"],
      f"the keep pulses listed 3 at a time: {c.warnings}")
un.steps[1].atten, un.steps[3].atten = "0", "0 dB (none)"
check(core.compile_setup(un).warnings == [], "0 dB (in any spelling) or keep on a step without RF is the default: no warning")

# a switch that has to wait for the previous attenuated pulse's gates, but still comes before its own pulse
gap = att([("A", "5us", "0", [], "", "", {"after": "START", "delay": "50us", "atten": "20"}), ("B", "5us", "90", [], "", "", {"delay": "3us", "atten": "10"})])
c = full_check(gap, "gap shorter than the attenuator lead")
check(c.ok and c.att_changes == [(us(40), core.parse_atten("20")), (us(57), core.parse_atten("10"))]
      and nz(c.warnings) == ["Step 2 switches its attenuators only 1 µs before its RF pulse, after the gates of step 1's 20 dB pulse close "
                         "(lead time 10 µs): its start may see the attenuators still settling"],
      f"switched at step 1's gate close (57 us), warned: {c.errors[:1]} {c.warnings} {c.att_changes}")
gap.steps[1].atten = "0"
c = full_check(gap, "gap shorter than the lead, 0 dB after")
check(c.ok and nz(c.warnings) == [] and c.att_changes[-1] == (us(57), 0), f"a 0 dB pulse runs on FIX, which bypasses the attenuators: no warning {c.warnings}")
touch0 = sequence([("A", "5us", "0", [], "", "", {"after": "START", "delay": "50us", "atten": "20"}), ("B", "5us", "90", [], "", "", {"atten": "10"})],
                  period="3 s", att_lead="10us", trims="0")
c = full_check(touch0, "touching pulses without gate lag")
check(c.ok and c.att_changes[-1] == (us(55), core.parse_atten("10")) and nz(c.warnings) ==
      ["Step 2 switches its attenuators as its RF pulse starts, after the gates of step 1's 20 dB pulse close (lead time 10 µs): "
       "its start may see the attenuators still settling"], f"no gate lag: the switch comes as step 1 ends: {c.errors[:1]} {c.warnings}")
touch0.att_lead = "0"
c = full_check(touch0, "touching pulses, no lead")
check(c.ok and nz(c.warnings) == [], f"attenuator lead 0: nothing is late {c.warnings}")
# the Attenuator lead itself shorter than the ZFATs' 15 us: warned once, naming the attenuated RF steps (not a 0 dB one,
# which takes the FIX path past the attenuators); 15 us or more, or no attenuation change, gives no such warning
zrows = [("p1", "10us", "0", ["TX"], "", "", {"after": "START", "delay": "40us", "atten": "10"}),
         ("p2", "10us", "90", ["TX"], "", "", {"delay": "60us", "atten": "0"}),
         ("p3", "10us", "180", ["TX"], "", "", {"delay": "60us", "atten": "20"})]
zw = lambda lead, rows=zrows: [w for w in core.compile_setup(sequence(rows, period="3 s", att_lead=lead, trims="0")).warnings
                               if w.startswith("Attenuator lead is ")]
check(zw("0") == ["Attenuator lead is 0 s, shorter than the ZFAT switching time (15 µs max): the RF pulse of steps 1, 3 "
                  "may start while the attenuators still settle. Set Attenuator lead to 15 µs or more"]
      and len(zw("10us")) == 1 and zw("15us") == [] and zw("20us") == []
      and zw("0", [(n, d, ph, on, lf, lt, dict(kw, atten="0")) for n, d, ph, on, lf, lt, kw in zrows]) == [],
      f"Attenuator lead under 15 µs (ZFAT) warned once, naming the attenuated steps only: {zw('0')} {zw('15us')}")
print("   Attenuator lead under the ZFATs' 15 µs: one warning naming the attenuated RF steps; none at 15 µs or with 0 dB only")
fixv = att([("A", "5us", "0", [], "", "", {"after": "START", "delay": "50us", "atten": "0"}), ("B", "5us", "90", [], "", "", {"delay": "2us", "atten": "2+4"})])
c = full_check(fixv, "a 6 dB pulse 2 us after a 0 dB one")
check(c.ok and c.att_changes == [(us(50) + 5, core.parse_atten("2+4"))] and nz(c.warnings) ==
      ["Step 2 switches its attenuators only 6.96667 µs before its RF pulse, after step 1's 0 dB pulse starts (lead time 10 µs): "
       "its start may see the attenuators still settling"], f"switched during the 0 dB pulse (FIX), just after it starts: {c.warnings} {c.att_changes}")

# the old refusals that were not physics: they compile now
fixed = [att([("A", "100us", "0", [], "", "", {"after": "START", "delay": "50us", "atten": "20"}),
              ("B", "5us", "90", [], "", "", {"delay": "12us", "atten": "0"})]),
         att([("A", "100us", "0", [], "", "", {"after": "START", "delay": "50us", "atten": "20"}),
              ("B", "5us", "90", [], "", "", {"delay": "5us", "atten": "0"})]),
         att([("A", "5us", "0", [], "", "", {"after": "START", "delay": "50us", "atten": "20"}), ("acq", "500us", "-", ["RX"], "", "", {"atten": ""})]),
         att([("A", "5us", "0", [], "", "", {"after": "START", "delay": "50us", "atten": "20"}), ("acq", "500us", "-", ["RX"])]),
         att([("A", "5us", "0", [], "", "", {"after": "START", "delay": "50us", "atten": "20"}), ("B", "5us", "90", [], "", "", {"delay": "30us", "atten": ""}),
              ("C", "5us", "0", [], "", "", {"delay": "3us", "atten": "10"})]),
         att([("A", "5us", "0", [], "", "", {"after": "START", "delay": "3us", "atten": "20"}), ("B", "5us", "90", [], "", "", {"delay": "1us", "atten": "20"})])]
for n, s in enumerate(fixed):
    c = full_check(s, f"attenuation fixed {n}")
    check(c.ok, f"compiles: the gap covers the gate lag, the step keeps the level or has no RF, or both match: {c.errors}")
check(any("step 3 switches its attenuators only 1 µs" in w.lower() for w in core.compile_setup(fixed[4]).warnings), "a kept level overtaken: step 3 warned, not refused")
fixp = att([("A", "5us", "0", [], "", "", {"after": "START", "delay": "20us", "atten": "0"}), ("B", "50us", "0", [], "", "", {"delay": "8us", "atten": "20"})])
c = full_check(fixp, "change inside a 0 dB (FIX) pulse")
check(c.ok and c.scan_pulses[0]["FIX"] == [(us(18), us(27))] and c.scan_pulses[0]["VAR"] == [(us(31), us(85))],
      f"an attenuator change inside a 0 dB pulse is allowed: FIX bypasses the attenuators: {c.errors[:1]}")

# phase cycling and a looped CPMG with alternating attenuation
pc = att([("90", "5us", "0 90 180 270", ["TRIG"], "", "", {"after": "START", "delay": "50us", "atten": "2+4"}), ("tau", "50us", "-", []),
          ("180", "10us", "90 180", [], "", "", {"atten": "0"}), ("acq", "200us", "-", ["RX"], "", "", {"delay": "5us"}),
          ("sat", "5us", "0 -", [], "", "", {"delay": "20us", "atten": "10"})], scans="4")
c = full_check(pc, "phase-cycled, 6 dB / 0 dB / 10 dB")
check(c.ok and c.cycle_len == 4 and nz(c.warnings) == [] and [(t, core.atten_db(b)) for t, b in c.att_changes] == [(us(40), 6), (us(95), 0), (us(330), 10)]
      and all(sp["FIX"] == [(us(103), us(117))] and sp["ATT10"] == [(us(330), us(347))] for sp in c.scan_pulses)
      and [sp["VAR"] for sp in c.scan_pulses] == [[(us(48), us(57)), (us(338), us(347))], [(us(48), us(57))]] * 2
      and c.scan_pulses[1]["PH0"] == [] and c.scan_pulses[1]["PH90"] == [(us(50), us(55))],
      f"every scan: 6 dB on VAR for the 90, 0 dB on FIX for the 180; step 5 ('0 -') switches to 10 dB in every scan: {c.errors[:1]} {c.warnings}")
alt = lambda tau, a180a: att([("90", "5us", "0", [], "", "", {"after": "START", "delay": "50us", "atten": "10"}), ("tau", tau, "-", []),
                              ("180a", "10us", "90", [], "", "", {"atten": a180a}), ("t1", tau, "-", ["RX"]),
                              ("180b", "10us", "90", [], "", "", {"atten": "10"}), ("t2", tau, "-", ["RX"], "3", "8")])
c = full_check(alt("20us", "0"), "looped CPMG, 10 dB / 0 dB")
check(c.ok and len(c.att_changes) == 17 and [core.atten_db(b) for _, b in c.att_changes] == [10] + [0, 10] * 8
      and all(s - t == us(10) for (t, _), (_, s, _) in zip(c.att_changes[1:], [p for p in c.placed if p[0] in (2, 4)])),
      f"every 180 switches a full lead before it: {c.errors[:1]} {c.att_changes[:4]}")
c = full_check(alt("5us", "20"), "looped CPMG, 10 dB / 20 dB, 5 us gaps")
check(c.ok and [w for w in nz(c.warnings) if "attenuators" in w] == ["Step 3 switches its attenuators only 3 µs before its RF pulse, after the gates of step 1's 10 dB pulse close; "
                              "step 5 only 3 µs, after the gates of step 3's 20 dB pulse close (lead time 10 µs): their starts may see "
                              "the attenuators still settling"], f"gaps shorter than the lead: one warning for the steps: {c.errors[:1]} {c.warnings}")

# the safety net: a plan with a change inside an attenuated pulse is refused, whatever made it
real_levels = core._att_levels
def bad_levels(*a):
    plan = real_levels(*a)
    ch = [plan.changes[0], (us(52), plan.changes[1][1])]
    return plan._replace(changes=ch, times=[t for t, _ in ch])
core._att_levels = bad_levels
try:
    far = att([("A", "5us", "0", [], "", "", {"after": "START", "delay": "50us", "atten": "20"}), ("B", "5us", "90", [], "", "", {"delay": "50us", "atten": "10"})])
    r = core.compile_setup(far)
finally:
    core._att_levels = real_levels
check(not r.ok and r.errors == ["The RF pulse of step 1 would not play at its attenuation 20 dB (20) (internal attenuator check: please report this program)"],
      f"the final check catches a change inside an attenuated pulse: {r.errors}")
check(core.compile_setup(far).ok, "the same program with the real plan compiles")
print("   attenuators: only RF pulses switch them; a switch waits for an attenuated pulse's gates (warned when late);")
print("   overlapping RF pulses with different levels, or a 0 dB and an attenuated pulse so close that FIX and VAR would both")
print("   be open during one of them, are refused with the delay (or the gate trims) that fixes them")

old = json.loads(core.Setup().to_json())
for mode, want in (("Sequence", "sequence"), (" MANUAL ", "manual")):
    check(core.Setup.from_json(json.dumps(dict(old, mode=mode))).mode == want, f"mode {mode!r} loads as {want}")
for bad in ({"mode": "sequenz"}, {"manual": [{"enabled": "maybe"}]}, {"steps": [{"on": 5}]}, {"steps": [{"delay": None}]}, {"siggen": {"rf_on": "2"}}):
    try:
        core.Setup.from_json(json.dumps(dict(old, **bad)))
        check(False, f"loaded {bad}")
    except ValueError as ex:
        print(f"   refused on load: {json.dumps(bad):38s} -> {ex}")
ld = core.Setup.from_json(json.dumps(dict(old, manual=[{"enabled": "false", "delay": 5}, {"enabled": 1}], steps=[{"on": "RX, AUX", "duration": 7}],
                                         siggen={"rf_on": "true", "level_dbm": -20})))
check(ld.manual[0].enabled is False and ld.manual[0].delay == "5" and ld.manual[1].enabled is True and ld.steps[0].on == ["RX", "AUX"]
      and ld.steps[0].duration == "7" and ld.siggen["rf_on"] is True and ld.siggen["level_dbm"] == "-20", "values coerced to their field types on load")
notes = []
ign = core.Setup.from_json(json.dumps({"mode": "sequence", "att_lead": "0", "steps": [
    {"phase": "0", "delay": "5us", "on": ["TX", "RX"], "after": "START"}, {"on": ["VAR1", "AUX"], "delay": "5us"}, {"on": ["RX"]}, {"on": ["FOO"]}]}), notes)
check(notes == ["Steps 1, 2: the outputs TX, VAR are ignored: TX opens with every phase pulse and FIX / VAR follow the attenuation "
                "(each step's TX and FIX/VAR lead and lag set their timing)",
                "Step 4: 'FOO' is not an output of the pulse sequence (use RX, TRIG, AUX) and is ignored"]
      and ign.steps[0].on == ["TX", "RX"] and ign.steps[1].on == ["VAR", "AUX"], f"load-time notes for step outputs the compiler ignores, values kept: {notes}")
clean = copy.deepcopy(ign)
for st in clean.steps:
    st.on = [k for k in st.on if k in core.SEQ_LINE_KEYS]
check(core.compile_setup(ign).ok and core.compile_setup(ign).scan_states == core.compile_setup(clean).scan_states, "the compiler ignores them: same states as without them")
n2 = []
check(core.Setup.from_json(core.Setup(mode="sequence").to_json(), n2) == core.Setup(mode="sequence") and n2 == [] and core.step_on_notes(clean.steps) == [],
      f"no notes for a setup the GUI saved: {n2}")
print(f"   load-time note: {notes[0][:96]}...")

fw_src = open(os.path.join(ROOT, "firmware", "main.py"), encoding="utf-8").read()
try:                                                    # the pin table in the firmware's header comment, in GPIO order
    head = "GP0..GP15 -> two SN74ACT244 buffers:"
    i0 = fw_src.index(head) + len(head)
    fw_names = [n.strip() for n in fw_src[i0:fw_src.index("(transmitter attenuator", i0)].replace("#", " ").split(",")]
except ValueError:
    fw_names = []
check(fw_names == [o.name.replace(" dB", "") for o in core.OUTPUTS], f"ppg_core.OUTPUTS in the order of firmware/main.py's pin table: {fw_names}")
check([o.gpio for o in core.OUTPUTS] == list(range(fw.OUT_BASE, fw.OUT_BASE + fw.NCH)) and len(core.OUTPUTS) == fw.NCH == len(PROG.opts["out_init"])
      == core.PAT_BITS == fw.PAT_BITS and core.PAT_MASK == fw.PAT_MASK, "OUTPUTS are GP0..GP15, the PIO program's 16 OUT pins, a 16-bit pattern")
check(fw.oe_n.id == fw.OE_N_PIN == 16 and f"OE on GP{fw.OE_N_PIN}" in core.__doc__ and fw.trig.id == fw.TRIG_PIN == 17
      and f"trigger input (GP{fw.TRIG_PIN})" in core.__doc__, "OE on GP16 and the trigger on GP17, as ppg_core's docstring says")
check(not {fw.OE_N_PIN, fw.TRIG_PIN, fw.LED_RUN_PIN, fw.LED_FAULT_PIN, fw.AUD_SER_PIN, fw.AUD_SRCLK_PIN, fw.AUD_RCLK_PIN}
      & {o.gpio for o in core.OUTPUTS}, "no firmware control pin is also a pulse output")
check(core.OVERHEAD == fw.STATE_OVERHEAD and core.MAX_WORDS_DEFAULT == fw.MAX_WORDS and core.MIN_STATE == fw.STATE_OVERHEAD + 1,
      "state overhead (4 clocks) and buffer size (32768 words) agree")
idn = core._parse_idn(fw.handle("*IDN?")[3:])
check(idn["id"] == core.TIMING_ID and idn["ch"] == str(len(core.OUTPUTS)) and int(idn["maxwords"]) == core.MAX_WORDS_DEFAULT
      and int(idn["fsys"]) == core.FSYS_DEFAULT, f"*IDN? matches what PicoLink expects: {idn}")
check(not any(hasattr(core, k) for k in ("OE_GPIO", "TRIG_GPIO", "PICO_PIN")), "the unused 10-output pin constants are gone from ppg_core")
check(not any(hasattr(core, k) for k in ("SensorLink", "SENSOR_NAMES", "MIN_PERIOD_S", "TX_DUTY_WARN", "default_interlock"))
      and not hasattr(core.Config, "compile_limits") and "interlock" not in core.Setup.__dataclass_fields__
      and "duty" not in core.Compiled.__dataclass_fields__ and "log_dir" not in core.Config.DEFAULTS
      and not any(hasattr(fw, k) for k in ("USE_INTERLOCK", "INTLK_PIN", "intlk", "intlk_open", "intlk_state")),
      "the interlock is gone: no sensor link, period minimum, duty limit or interlock setting in ppg_core, no GP20 loop in the firmware")
print(f"   pin table: ppg_core OUTPUTS = GP0..GP15 in firmware/main.py's order, OE GP{fw.OE_N_PIN}, trigger GP{fw.TRIG_PIN}, "
      f"{fw.STATE_OVERHEAD}-clock overhead, {fw.MAX_WORDS} words")
tb = core.Setup(mode="sequence", period="4 s", period_manual="5 s", audio_manual={"i": "1k", "q": "1k", "link": True})
check(tb.tab("period") == "4 s" and tb.tab("period", "manual") == "5 s" and tb.tab_audio("manual")["i"] == "1k" and tb.tab_scans() == tb.scans,
      "Setup.tab() picks each tab's own setting")
check(core.Setup.from_json(json.dumps({"mode": "sequence", "period": "7 s", "siggen": {"level_dbm": "-3"}})).tab("period", "manual") == "7 s"
      and core.Setup.from_json(json.dumps({"siggen": {"level_dbm": "-3"}})).siggen_manual["level_dbm"] == "-3", "old single-tab files give both tabs their values")
check(core.Experiment.from_json(json.dumps({"items": [{"path": "a.json", "repeat": 2, "enabled": "true"}]})).items[0].repeat == "2", "experiment item coerced")
check(core.ExperimentItem("a.json", "3").times() == 3, "ExperimentItem.times")
for rep in ("2.5", "inf", "3x"):
    comp, err = core.check_experiment_item(manual({"TX": dict(width="1us")}, period="3 s"), repeat=rep)
    check(err and "Repeat" in err, f"Repeat {rep} refused: {err}")
comp, err = core.check_experiment_item(manual({"TX": dict(width="1us")}, period="20us"), repeat="2")
check(err is None and comp.ok, f"the Experiment check has no minimum period: a 20 us period is accepted: {err}")

cdir = tempfile.mkdtemp(dir=RUN)
cp = os.path.join(cdir, "sub", "config.json")
cfg = core.Config(cp)
check(cfg.load_status == "missing", "config: first start")
cfg.set_password("engineer", "secret7")
cfg["fullscreen"] = False
cfg.save()
check(os.path.exists(cp + ".bak") and not os.path.exists(cp + ".tmp") and json.load(open(cp + ".bak"))["engineer_pw"] == cfg["engineer_pw"], "config: .bak kept, no .tmp left")
open(cp, "w").write('{"engineer_pw": "tor')                               # a torn write
c2 = core.Config(cp)
check(c2.load_status == "restored" and c2.check_password("engineer", "secret7") and os.path.exists(cp + ".damaged") and c2.load_error,
      f"config: a damaged file is replaced by its backup ({c2.load_status})")
c2.save()
check(core.Config(cp).load_status == "ok" and json.load(open(cp + ".bak"))["engineer_pw"] == c2["engineer_pw"], "config: saving over a damaged file keeps the good backup")
open(cp, "w").write("[1, 2")
open(cp + ".bak", "w").write("")
c3 = core.Config(cp)
check(c3.load_status == "damaged" and c3.check_password("engineer", "admin"), "config: nothing readable -> defaults, reported as damaged")
op = os.path.join(cdir, "old", "config.json")             # saved before 2026-10-01: the interlock's settings, the user password
os.makedirs(os.path.dirname(op))
with open(op, "w") as f:
    json.dump({"salt": c2["salt"], "engineer_pw": c2["engineer_pw"], "user_pw": "0" * 64, "min_period_s": 1e-5, "tx_duty_warn": 0.5,
               "software_sources": {"period": False, "duty": True}, "sensor_link": {"type": "spi", "port": ""}, "log_dir": "/tmp",
               "fullscreen": False, "timing_link": {"type": "usb", "port": "/dev/ppg10-timing"}}, f)
c4 = core.Config(op)
c4.save()
saved = json.load(open(op))
check(c4.load_status == "ok" and c4.check_password("engineer", "secret7") and c4["fullscreen"] is False
      and c4["timing_link"]["port"] == "/dev/ppg10-timing" and not set(core.Config.OBSOLETE) & (set(c4.data) | set(saved))
      and set(core.Config.OBSOLETE) == {"min_period_s", "tx_duty_warn", "sensor_link", "software_sources", "log_dir", "user_pw"}
      and core.DEFAULT_PASSWORDS == {"engineer": "admin"},
      f"an old config with min_period_s, tx_duty_warn, sensor_link, software_sources, log_dir and user_pw still loads, its other "
      f"settings kept; the next save drops those keys: {sorted(saved)}")
print("   config: atomic save with .bak; a torn file is restored from the backup; an old file's interlock settings are dropped")
# the rename to Pico-PPG-Software (2026-10-21): ~/.ppg10/config.json is copied to ~/.pico-ppg-software/ once
lp = os.path.join(cdir, "home", ".ppg10", "config.json")
np_ = os.path.join(cdir, "home", ".pico-ppg-software", "config.json")
check(core.CONFIG_PATH.endswith(os.path.join(".pico-ppg-software", "config.json"))
      and core.LEGACY_CONFIG_PATH.endswith(os.path.join(".ppg10", "config.json")), "rename: the config paths")
check(core.adopt_legacy_config(np_, lp) is None and not os.path.exists(os.path.dirname(np_)),
      "rename: no PPG-10 settings, nothing copied and no folder made")
os.makedirs(os.path.dirname(lp))
shutil.copyfile(op, lp)
shutil.copyfile(op, lp + ".bak")
check(core.adopt_legacy_config(np_, lp) == lp and open(np_).read() == open(lp).read() == open(np_ + ".bak").read()
      and os.path.exists(lp) and os.path.exists(lp + ".bak"),
      "rename: the PPG-10 config.json and its .bak are copied to the new folder, the old ones kept")
cn = core.Config(np_)
check(cn.load_status == "ok" and cn.check_password("engineer", "secret7") and cn.adopted_from is None,
      "rename: the copied settings load, the engineer password with them (a named path never copies anything itself)")
with open(np_, "w") as f:
    json.dump({"fullscreen": True}, f)
check(core.adopt_legacy_config(np_, lp) is None and json.load(open(np_)) == {"fullscreen": True},
      "rename: settings already in the new folder are never overwritten by the PPG-10 ones")
print("   config: the PPG-10 settings are copied to ~/.pico-ppg-software once, never over newer ones")


class FakePico:
    """A transport that answers like the timing firmware (or not at all when silent)."""
    name = "fake"

    def __init__(self, idn="PICO-PPG,3.8,ch=16,fsys=150000000,maxwords=32768,chip=RP2350", silent=False):
        self.idn, self.silent, self.out, self.closed = idn, silent, b"", False

    def write(self, d):
        for line in d.decode().splitlines():
            if self.silent or not line.strip() or line.startswith("W "):
                continue
            c = line.split()[0]
            self.out += ({"*IDN?": "OK " + self.idn, "STATUS?": "OK running=0 oe=0"}.get(c, "OK") + "\n").encode()

    def read(self, n=4096):
        o, self.out = self.out, b""
        return o

    def close(self):
        self.closed = True


for idn, key in (("OTHER-FW,1.0,chip=RP2350", "not the timing Pico"), ("PPG10-PICO,2.0,ch=10,fsys=150000000", "ch=10"),
                 ("PPG10-PICO,3.1,ch=16,fsys=fast", "unreadable")):
    ft_, lk = FakePico(idn), core.PicoLink()
    try:
        lk.open(ft_)
        check(False, f"{idn} accepted")
    except core.LinkError as ex:
        check(key in str(ex) and not lk.connected and ft_.closed, f"wrong firmware refused and closed: {ex}")
for idn in ("PICO-PPG,3.8,ch=16,fsys=150000000,maxwords=32768,chip=RP2350",
            "PPG10-PICO,3.7,ch=16,fsys=150000000,maxwords=32768,chip=RP2350"):
    lk = core.PicoLink()
    lk.open(FakePico(idn))
    check(lk.connected and lk.info["id"] == idn.split(",")[0],
          f"rename: the timing Pico is accepted as {idn.split(',')[0]} (firmware 3.8 on, and 3.7 and older)")
    lk.close()


class Busy(FakePico):
    def write(self, d):
        raise OSError("port busy")


bz, lk = Busy(), core.PicoLink()
try:
    lk.open(bz)
    check(False, "open on a busy port succeeded")
except OSError:
    check(not lk.connected and bz.closed, "an OSError during open leaves the link closed")
logs = []
lk = core.PicoLink(log=logs.append)
lk.events = ["DONE 4"]
lk.open(FakePico("PPG10-PICO,3.2,ch=16,fsys=150000000,maxwords=32768,list=a,b,chip=RP2350"))
check(lk.info["list"] == "a,b" and lk.info["chip"] == "RP2350" and lk.max_words == 32768, f"IDN values with commas: {lk.info}")
check(lk.poll_events() == [] and lk.stale_events == ["DONE 4"] and "DONE 4" in logs[0], "an event from before the reconnect is logged, not delivered")
import logging
lk2, seen = core.PicoLink(), []
hd = logging.Handler()
hd.emit = lambda rec: seen.append(rec.getMessage())
logging.getLogger("ppg_core").addHandler(hd)
lk2.events = ["FAULT underrun after 3 of 10 passes - outputs disabled"]
try:
    lk2.open(Busy())
except OSError:
    pass
lk2.open(FakePico())
logging.getLogger("ppg_core").removeHandler(hd)
check(lk2.stale_events == ["FAULT underrun after 3 of 10 passes - outputs disabled"] and any("FAULT" in m for m in seen) and lk2.poll_events() == [],
      f"without a log callback a stale FAULT still reaches the 'ppg_core' logger and survives a failed open: {lk2.stale_events} {seen}")
try:
    lk.upload(core.compile_setup(manual({"TX": dict(width="1us")}, period="3 s"), fsys=125_000_000))
    check(False, "program for 125 MHz uploaded to a 150 MHz Pico")
except core.LinkError as ex:
    check("125 MHz" in str(ex), f"fsys mismatch refused: {ex}")
lk.ser.out += b"OK stopped after 3\nEVT late\n"                            # a late reply, then an event
check(lk.status()["running"] == "0" and "late reply dropped" in logs[-1] and lk.poll_events() == ["EVT late"], "a late reply is dropped, not taken as the next reply")
lk.ser.silent = True
kinds, t = [], time.monotonic()
for _ in range(3):
    try:
        lk.status(timeout=core.POLL_TIMEOUT)
    except core.LinkError as ex:
        kinds.append(type(ex).__name__)
check(kinds == ["LinkError", "LinkError", "LinkLost"] and issubclass(core.LinkLost, OSError) and time.monotonic() - t < 1.5,
      f"a silent Pico: two timeouts, then LinkLost (an OSError): {kinds}")
lk.ser.silent = False
check(lk.status() and lk.timeouts == 0, "one reply resets the timeout count")
lk.ser.silent = True
for _ in range(2):
    try:
        lk.status(timeout=0.02)
    except core.LinkError:
        pass
n_log = len(logs)
lk.ser.out += b"OK running=1 scans=3 req=0 oe=1\nDONE 4\nERR late\n"       # two late replies around an event
check(lk.timeouts == 2 and lk.poll_events() == ["DONE 4"] and lk.timeouts == 0
      and logs[n_log:] == ["late reply dropped: OK running=1 scans=3 req=0 oe=1", "late reply dropped: ERR late"],
      f"poll_events drops a late reply as a command does: logged, not handed out as an event, timeout count restarted: {logs[n_log:]}")
lk.ser.silent = False


class LatePico(FakePico):
    """Answers every command, but only `late` s after it came."""

    def __init__(self, late):
        super().__init__()
        self.late, self.due = late, []

    def write(self, d):
        o, self.out = self.out, b""
        super().write(d)
        self.due.append((time.monotonic() + self.late, self.out))
        self.out = o

    def read(self, n=4096):
        now, o = time.monotonic(), b""
        while self.due and self.due[0][0] <= now:
            o += self.due.pop(0)[1]
        return o


late_log, late_ev, kinds = [], [], []
lp = core.PicoLink(log=late_log.append)
lp.open(LatePico(0.08))
for _ in range(5):                  # as GuiLink.background_poll does it: events first, then STATUS? with a short timeout
    late_ev += lp.poll_events()
    try:
        lp.status(timeout=0.05)
        kinds.append("ok")
    except core.LinkError as ex:
        kinds.append(type(ex).__name__)
    time.sleep(0.1)                 # the GUI's 100 ms poll tick (the point of the test is the timing)
check(kinds == ["LinkError"] * 5 and late_ev == [] and lp.timeouts == 1
      and sum(m.startswith("late reply dropped: OK running=0") for m in late_log) == 4,
      f"a Pico that answers every poll just too late is not declared lost; its replies are dropped, not events: {kinds} {late_ev} {late_log}")
print("   PicoLink: exact firmware ID, stale events set aside, late replies dropped (also by poll_events), LinkLost after 3 silent commands")

print("== 3. fuzz: 200 random Manual programs, 200 random pulse sequences with loops and phase cycles (rev1, then VER 2.0)")


def fuzz(rng, tag=""):
    """200 random Manual programs and 200 random pulse sequences on the board in use (core.use_board), each through
    full_check.  Returns (Manual programs accepted, sequences accepted, how often each attenuator rule fired: refused,
    late switch, unused Atten, RF levels checked, refused for the path gates alone)."""
    okm = oks = 0
    for n in range(200):
        g = 0.01 if n % 2 else 0.1
        chans = {}
        for key in core.KEYS[:10]:
            if rng.random() < 0.6:
                w = rng.randint(4, 300) * g
                chans[key] = dict(delay=f"{rng.randint(0, 2000) * g:.2f}us", width=f"{w:.2f}us",
                                  count=str(rng.choice([1, 1, 2, 5])), interval=f"{w + rng.randint(1, 300) * g:.2f}us")
        combo = lambda: core.atten_combo(rng.randrange(64) << 10)
        c = full_check(manual(chans, period="2 ms", trigger=rng.choice(["internal", "external"]), att=combo(),
                              att_idle=combo()), f"{tag}manual fuzz {n}")
        okm += c.ok
    att0 = (ATT_CONFLICTS[0], ATT_LATE[0], ATT_UNUSED[0], RF_LEVELS[0], ATT_PATH[0])
    for n in range(200):
        rows, nsteps = [], rng.randint(1, 9)
        for i in range(nsteps):
            ph = rng.choice(["-", "-", "0", "90", "180", "270", "0 180", "0 90 180 270", "90 -"])
            on = [k for k in core.LINE_KEYS if rng.random() < 0.3]
            extra = {"atten": core.atten_combo(rng.randrange(64) << 10)} if rng.random() < 0.4 else {}
            if rng.random() < 0.5:
                extra.update({k: f"{rng.choice([0, 0.5, 1, 3])}us" for k in ("tx_lead", "tx_lag", "path_lead", "path_lag")})
            if n % 4:           # 3 programs in 4: gaps from none to more than the longest lead (10 us) + gate lag (3 us),
                extra["delay"] = f"{rng.choice([0, 2, 5, 8, 13.5, 13.5])}us"         # half the steps without a setting keep
                if "atten" not in extra and rng.random() < 0.5:                   # the level, and some start inside the
                    extra["atten"] = ""                                           # step before; the rest play back to back
                if i and rng.random() < 0.1:
                    extra.update(after=str(i), edge="start")
            rows.append([f"s{i}", f"{rng.randint(1, 400) * 0.05:.2f}us", ph, on, "", "", extra])
        for _ in range(rng.randint(0, 3)):
            e = rng.randrange(nsteps)
            rows[e][4], rows[e][5] = str(rng.randint(1, e + 1)), str(rng.randint(1, 4))
        c = full_check(sequence(rows, period="5 ms", scans="4", trigger=rng.choice(["internal", "external"]),
                                att_lead=f"{rng.choice([0, 0.5, 2, 10])}us", att_idle=core.atten_combo(rng.randrange(64) << 10)),
                       f"{tag}seq fuzz {n}")
        oks += c.ok
    return okm, oks, [a - b for a, b in zip((ATT_CONFLICTS[0], ATT_LATE[0], ATT_UNUSED[0], RF_LEVELS[0], ATT_PATH[0]), att0)]


rng = random.Random(10)
okm, oks, d = fuzz(rng)
print(f"   Manual: {okm} matched cycle-for-cycle, {200 - okm} rejected;  "
      f"sequences: {oks} matched, {200 - oks} rejected (overlapping loops etc.)")
check((okm, oks) == (151, 129), f"fuzz acceptance (seed 10): {okm}/200 Manual programs and {oks}/200 sequences accepted, expected "
      f"151 and 129; a compiler change that accepts or refuses other programs must update these numbers on purpose")
check(all(d), f"the fuzz exercised every attenuator rule (refused, late switch, unused Atten, level checks, path gates): {d}")
print(f"   attenuators: {d[0]} programs refused (an RF pulse starts before the switch it needs may happen, or both path gates "
      f"would be open during one: {d[4]} for that alone), {d[1]} warned for a late switch, {d[2]} for an unused Atten, the "
      f"reference agreeing on each; {d[3]} RF pulses played at their programmed level on the right path, the other one closed")
core.use_board("ver2")          # the same programs on VER 2.0: MIX wraps each RF pulse, no path gates, nothing bypasses
try:                            # the attenuators (the reference model follows core.BOARD)
    okm2, oks2, d2 = fuzz(random.Random(10), "VER 2.0 ")
finally:
    core.use_board("rev1")
print(f"   VER 2.0, the same seed: Manual {okm2} matched, sequences {oks2} matched; attenuators: {d2[0]} refused, {d2[1]} "
      f"warned for a late switch, {d2[2]} for an unused Atten, {d2[3]} RF pulses held their level until their gates closed")
check((okm2, oks2) == (151, 145), f"VER 2.0 fuzz acceptance (seed 10): {okm2}/200 Manual programs and {oks2}/200 sequences "
      f"accepted, expected 151 and 145 (more sequences than rev1's 129: no path conflicts, though 0 dB pulses no longer "
      f"bypass the attenuators); a compiler change that accepts or refuses other programs must update these on purpose")
check(all(d2[:4]) and d2[4] == 0, f"the VER 2.0 fuzz exercised every attenuator rule but the path gates, which it has not: {d2}")

print("== 4. firmware end-to-end over a pseudo-terminal (PicoLink <-> firmware/main.py)")
dump = os.path.join(RUN, "pico_ppg_dump.json")
proc = support.FirmwareProcess(support.TIMING_FW, RUN, name="timing", dump=dump)
link = core.PicoLink()


def wait_done(timeout=30):
    return wait_event(link, "DONE", timeout)


def load():
    with open(dump) as f:
        return json.load(f)


def check_run(d, comp, tag):
    st = pairs(comp.words)
    for j, rec in enumerate(d["passes"]):
        if not check([p for _, p in rec] == [p & M for p, _ in st], f"{tag}: pass {j + 1} patterns"):
            return
        nxt = d["passes"][j + 1][0][0] if j + 1 < len(d["passes"]) else d.get("run_end", d["cycle"])   # DONE then puts idle
        for i, (_, x) in enumerate(st):
            t_next = rec[i + 1][0] if i + 1 < len(rec) else nxt
            if x and t_next - rec[i][0] != x + 4:
                return check(False, f"{tag}: pass {j + 1} state {i} duration")


try:
    proc.start()                                            # returns at 'EVT ready', not after a fixed sleep
    print("   *IDN? ->", link.open(proc.port))
    check(link.info.get("ch") == "16" and link.fsys == FS, "IDN: 16 channels, 150 MHz")
    for tag, setup in (("Manual, 3 scans", m), ("CPMG sequence, 4 scans = 2 phase cycles", cpmg)):
        comp = core.compile_setup(setup, link.fsys, link.max_words)
        link.upload(comp)
        link.run(comp.passes)
        ev = wait_done()
        d = load()
        check(ev == f"DONE {comp.passes}" and d["pass_count"] == comp.passes, f"{tag}: {ev}")
        check_run(d, comp, tag)
        check(d["pins"] == 0, f"{tag}: outputs low at the end")
        print(f"   {tag:40s} -> {ev} ({comp.passes * comp.cycle_len} scans), every edge exact, gapless")
    s = copy.deepcopy(cpmg)
    s.trigger = "external"
    comp = core.compile_setup(s)
    link.upload(comp)
    link.run(comp.passes)
    ev = wait_done()
    d = load()
    check(ev == "DONE 2" and len(d["trig_rises"]) == 4, f"external: {ev}, {len(d['trig_rises'])} trigger edges used")
    check_run(d, comp, "external CPMG")
    print(f"   CPMG, external trigger, 4 scans        -> {ev}; waited for {len(d['trig_rises'])} trigger edges, one per scan")
    comp = core.compile_setup(manual({"TRIG": dict(delay="0", width="1us")}, period="100us", scans="1500"))
    link.upload(comp)
    link.run(comp.passes)
    ev = wait_done(60)
    check(ev == "DONE 1500" and load()["pass_count"] == 1500, f"1500 scans: {ev}")
    print(f"   1500 scans (control list refilled)     -> {ev}")
    comp = core.compile_setup(manual({"TX": dict(delay="10us", width="5us"), "AUX": dict(delay="30us", width="1us")},
                                     period="1 ms", scans="0"))
    link.upload(comp)
    link.run(0)
    sts = []                                                # the STATUS? replies read while waiting: the last one is checked
    wait_until(lambda: sts.append(link.status()) or int(sts[-1].get("scans", 0)) > 10, 5)
    st = sts[-1]
    r = link.stop()
    check(st["running"] == "1" and int(st["scans"]) > 10 and load()["pins"] == 0, f"continuous {st}")
    print(f"   continuous run -> STATUS scans={st['scans']} while running; STOP -> '{r}', outputs low")
    for pat in (0xFFFF, 0x0010, 0x8201):
        link.set_static(pat)
        check(load()["pins"] == pat, f"SET {pat:03x}")
    check(link.output_enable(True) == "oe=1" and link.status()["oe"] == "1" and link.output_enable(False) == "oe=0", "OE")
    print("   SET ffff / 0010 / 8201 -> exactly those outputs high;  OE 1 / OE 0 -> ok")
    check(load()["audio"] == 0xAA and link.status()["audio"] == "aa", f"audio default after boot: {load()['audio']}")
    r = link.set_audio(core.audio_byte("1k", "100k"))
    wait_until(lambda: load()["audio"] == 0xC8, 2)          # the emulator's dump (written at the RCLK edge, before the reply)
    check(r == "audio=c8" and load()["audio"] == 0xC8 and link.status()["audio"] == "c8", f"AUDIO c8 -> shift register {load()['audio']}")
    link.set_audio(0x33)
    check(wait_until(lambda: load()["audio"] == 0x33, 2), "AUDIO 33 latched")
    print("   AUDIO c8 -> 74HC595 outputs c8 (I 1 kHz, Q 100 kHz), STATUS? reports it;  boot default aa")
    check(load()["rxatt"] == 0 and link.status()["rxatt"] == "00", f"receiver attenuators 0 dB after boot: {load()['rxatt']}")
    r = link.set_rx_att(core.rx_att_byte("1+10"))
    wait_until(lambda: load()["rxatt"] == 0x11, 2)
    d = load()
    check(r == "rxatt=11" and d["rxatt"] == 0x11 and d["audio"] == 0x33 and d["sr16"] == 0x1133 and link.status()["rxatt"] == "11",
          f"RXATT 11 after AUDIO 33: 16-bit register {d['sr16']:#06x}")
    link.set_audio(0xAA)
    wait_until(lambda: load()["audio"] == 0xAA, 2)
    d = load()
    check(d["sr16"] == 0x11AA and link.status()["audio"] == "aa" and link.status()["rxatt"] == "11", f"AUDIO aa after RXATT 11: {d['sr16']:#06x}")
    try:
        link.cmd("RXATT 40")
        check(False, "RXATT 40 accepted")
    except core.LinkError as ex:
        check("00..3f" in str(ex) and load()["sr16"] == 0x11AA, f"RXATT 40 refused, register kept: {ex}")
    link.set_rx_att(0)
    print("   RXATT 11 (11 dB) -> second 74HC595, AUDIO kept in U3 both ways; RXATT 40 refused;  boot default 00")
    comp = core.compile_setup(manual({"TX": dict(delay="1us", width="1us")}, period="20us", scans="5000"))
    link.upload(comp)
    try:
        link.run(comp.passes)
        check(False, "5000 short scans accepted")
    except core.LinkError as ex:
        print(f"   5000 scans of 20 us -> refused: {ex}")
    link.cmd("CLEAR")
    link.ser.write(b"W 00000401 00000802\n")
    try:
        link.cmd("COMMIT 2 deadbeef 000")
        check(False, "bad checksum accepted")
    except core.LinkError as ex:
        print(f"   corrupted upload -> refused: {ex}")
    link.cmd("CLEAR")
    link.ser.write(b"W 00000401 1ffffffff zz\n")
    try:
        link.cmd("COMMIT 3 00000000 000")
        check(False, "overlong word accepted")
    except core.LinkError as ex:
        check("bad word" in str(ex), f"overlong word: {ex}")
        print(f"   word wider than 32 bits -> refused: {ex}")
    st = link.status()
    check(st["words"] == "0", "a failed upload leaves no sequence loaded")
    try:
        link.run(1)
        check(False, "RUN with nothing loaded accepted")
    except core.LinkError as ex:
        print(f"   RUN with nothing loaded -> refused: {ex}")
    link.close()
    proc.close_pty()                                        # nobody holds the port now: the emulator must go by itself
    try:
        rc = proc.wait(5)
    except subprocess.TimeoutExpired:
        rc = None
    check(rc == 0, f"the emulator exits by itself (status 0) once its pty is closed, so none is left spinning: {rc}")
    print(f"   pty closed -> the emulator exits by itself (status {rc})")
finally:
    link.close()
    proc.stop()

print("== 4b. timing firmware guards, error paths and safety reactions (in-process, then over a pty)")
import machine, micropython, threading
H = hw.HW


class FwLink:
    """Stands in for UsbLink in main(): hands out `lines` (a callable is run instead), then raises Ctrl-C."""
    def __init__(self, lines=()):
        self.lines, self.sent = list(lines), []
    def poll(self, ms):
        return True
    def readline(self):
        if not self.lines:
            raise KeyboardInterrupt
        item = self.lines.pop(0)
        if callable(item):
            item()
            return ""
        return item
    def write(self, s):
        self.sent.append(s.strip())
    def flush(self):
        pass


def fcmd(line):
    return fw.handle(line)


def fw_load(states, idle=0):
    words = [w for st in states for w in st]
    fcmd("CLEAR")
    fcmd("W " + " ".join("%08x" % w for w in words))
    return fcmd("COMMIT %d %08x %04x" % (len(words), sum(words) & 0xFFFFFFFF, idle))


def fw_status():
    return dict(kv.split("=", 1) for kv in fcmd("STATUS?").split() if "=" in kv)


def settle(timeout=10):
    """Until the emulated DMA chain has ended (or timeout seconds)."""
    wait_until(lambda: not H.busy(), timeout, step=0.005)


def fw_main(link):
    """Run main() on a FwLink until it raises Ctrl-C; True if the KeyboardInterrupt came back out."""
    fw.make_link = lambda: link
    try:
        fw.main()
    except KeyboardInterrupt:
        return True
    finally:
        fw.make_link = make_link0
    return False


make_link0, fwl = fw.make_link, FwLink()
fw.link = fwl
fw.halt(0)
inits0 = H.sm_inits
prog = [(0x0010, 996), (0x0020, 7496)]              # 1000 + 7500 clocks, ends on a pattern that is not the idle one
st = fw_status()
check(list(st) == ["running", "scans", "req", "oe", "trig", "words", "cycles", "audio", "rxatt"] and st["scans"] == "0",
      f"STATUS? fields (no intlk=, rxatt= last); scans=0 at boot: {st}")
check(st["rxatt"] == "00" and fw.RXATT_DEFAULT == 0 and fw.rxatt == 0, f"receiver attenuators at 0 dB at boot: {st}")
fw.write_sr(fw.RXATT_DEFAULT, fw.AUDIO_DEFAULT)               # what main() does at boot
check(H.sr_out == 0x00AA and fcmd("STATUS?").endswith("audio=aa rxatt=00"), f"boot: 16-bit register {H.sr_out:#06x} = rxatt 00, audio aa")
check(fcmd("AUDIO c8") == "OK audio=c8" and fcmd("RXATT 15") == "OK rxatt=15" and H.sr_out == 0x15C8,
      f"AUDIO then RXATT: rxatt in the second chip, audio in U3 ({H.sr_out:#06x})")
check(fcmd("RXATT 3f") == "OK rxatt=3f" and fcmd("AUDIO 33") == "OK audio=33" and H.sr_out == 0x3F33
      and fw_status()["rxatt"] == "3f" and fw_status()["audio"] == "33", f"RXATT then AUDIO: both kept ({H.sr_out:#06x})")
for bad in ("40", "ff", "-1"):
    check(fcmd("RXATT " + bad).startswith("ERR rxatt must be 00..3f") and H.sr_out == 0x3F33 and fw.rxatt == 0x3F,
          f"RXATT {bad} refused, nothing shifted: {fcmd('RXATT ' + bad)}")
fw.write_sr(fw.RXATT_DEFAULT, fw.AUDIO_DEFAULT)
check(fcmd("*IDN?") == "OK PICO-PPG,%s,ch=16,fsys=%d,maxwords=%d,chip=%s,grid=%d,ref=xtal,board=rev1" % (
      fw.VERSION, fw.FSYS, fw.MAX_WORDS, fw.CHIP, fw.GRID_CLOCKS),
      f"*IDN? ends with grid=, ref=xtal (stock MicroPython: own crystal, not the 10 MHz reference), board=rev1 (GP20 "
      f"open, its pull-up reads high), no intlk=: {fcmd('*IDN?')}")
H.pins[20] = 0                                  # the VER 2.0 board-ID strap: 1 kOhm from GP20 to GND
idn_v2 = fcmd("*IDN?")
H.pins[20] = 1
check(idn_v2.endswith(",board=ver2") and fcmd("*IDN?").endswith(",board=rev1") and fw.board_id.id == 20,
      f"*IDN? reads the GP20 strap each time: low = board=ver2, high = board=rev1: {idn_v2}")
# --- firmware 3.7: OE 1 checks +5V on J4 first (audit R-06): all lanes LOW, GP16 released to an input with its
# pull-down for SUPPLY_WAIT_MS, OE_N read (high only with +5V on R30 / R31), GP16 an output HIGH again, the held pattern back
check(fw.SUPPLY_WAIT_MS == 1000 and fcmd("SET 0021") == "OK" and H.out == 0x0021, "supply check: a SET pattern held first")
n_chk, t0 = len(H.oe_checks), time.monotonic()
r = fcmd("OE 1")
dt = time.monotonic() - t0
check(r == "OK oe=1" and fw.oe_on and H.pins[16] == 0 and H.modes[16] == "out" and len(H.oe_checks) == n_chk + 1
      and H.oe_checks[-1] == 0 and H.out == 0x0021 and fw.held == 0x0021 and 1.0 <= dt < 2.0,
      f"OE 1 with +5V: GP16 released once with every lane LOW, then OE_N low, GP16 an output, the SET pattern back, "
      f"1-2 s (the GUI waits 2 s): {r} {H.oe_checks[n_chk:]} {H.out:#06x} {dt:.2f} s")
t0 = time.monotonic()
check(fcmd("OE 1") == "OK oe=1" and len(H.oe_checks) == n_chk + 1 and time.monotonic() - t0 < 0.5,
      "OE 1 while already on: no second check, no wait")
fcmd("OE 0")
H.supply5v = False                              # USB on, J4 unplugged
r = fcmd("OE 1")
check(r == "ERR no +5V on J4 - outputs stay off" and not fw.oe_on and H.pins[16] == 1 and H.modes[16] == "out"
      and len(H.oe_checks) == n_chk + 2 and H.out == 0x0021 and fcmd("STATUS?").split()[4] == "oe=0",
      f"OE 1 without +5V: refused, OE_N stays high (GP16 an output again), outputs off, the pattern back: {r}")
check(fcmd("OE 0") == "OK oe=0" and H.pins[16] == 1 and len(H.oe_checks) == n_chk + 2, "OE 0 needs no check, also without +5V")
H.supply5v = True
fcmd("SET 0000")
print("   OE 1: +5V check (lanes LOW, GP16 released 1 s, OE_N read): on with +5V, ERR no +5V on J4 without, the held pattern back")
check(fcmd("RUN -1") == "ERR pass count must be >= 0 (0 = until STOP)", "RUN -1 refused")
check(fcmd("FOO 1") == "ERR unknown command FOO", "unknown command")
check(fw_load(prog) == "OK words=4 cycles=8500", "COMMIT counts STATE_OVERHEAD clocks per state")
fcmd("CLEAR")
fcmd("W 00000010 000003e4 00000020 00001d48")
check(fcmd("COMMIT 6 00002144 0000") == "ERR expected 6 words, received 4", "COMMIT count mismatch")
fcmd("CLEAR")
fcmd("W 00000010 000003e4 00000020")
check(fcmd("COMMIT 3 00000414 0000").startswith("ERR odd word count"), "odd word count")
fcmd("CLEAR")
for i in range(0, fw.MAX_WORDS + 1, 1024):
    fcmd("W " + " ".join(["00000000"] * min(1024, fw.MAX_WORDS + 1 - i)))
check(fcmd("COMMIT %d 00000000 0000" % (fw.MAX_WORDS + 1)) == "ERR sequence longer than %d words" % fw.MAX_WORDS,
      f"{fw.MAX_WORDS + 1} words refused")
check(fcmd(fw.TOO_LONG + "STATUS? xxxx") == "ERR line longer than %d characters" % fw.LINE_MAX, "over-long line refused")
fcmd("CLEAR")
check(fcmd(fw.TOO_LONG + "W 00000001 00000002") is None and fcmd("COMMIT 2 00000003 0000") == "ERR line longer than %d characters" % fw.LINE_MAX,
      "over-long W line: no reply, refused at COMMIT")
print("   RUN -1, unknown command, COMMIT count mismatch, odd count, 32769 words, over-long lines -> refused")

fw_load(prog)
check(fcmd("RUN 100000") == "OK running scans=100000", "RUN 100000")
buf0 = bytes(fw.buf[:16])
check(fcmd("W 0000ffff 00000005") is None and fcmd("COMMIT 2 00010004 0000") == "ERR busy - STOP first" and bytes(fw.buf[:16]) == buf0,
      "W and COMMIT while running: refused, buffer unchanged")
check(fcmd("CLEAR") == "ERR busy - STOP first" and fcmd("SET ffff") == "ERR busy - STOP first" and fcmd("RUN 5") == "ERR already running",
      "CLEAR, SET, RUN while running refused")
wait_until(lambda: H.pass_count >= 3, 2)             # a few passes played (trigger() zeroes the count at RUN)
r = fcmd("STOP")
n = int(r.split()[-1])
st = fw_status()
check(r.startswith("OK stopped after") and 1 < n < 1000 and st["scans"] == str(n) and st["req"] == "100000" and not H.busy(),
      f"STOP -> STATUS? scans = passes played ({r}, {st['scans']}), not the request")
print(f"   W / COMMIT / CLEAR / SET / RUN while running -> refused; STOP -> '{r}', STATUS? scans={st['scans']} req={st['req']}")
fw_load(prog)
fcmd("RUN 100000")
wait_until(lambda: H.pass_count >= 30, 5, step=0.002)
fw.service()                                        # the loop has counted and re-armed part of the run
p_rearm = H.pass_count
wait_until(lambda: H.pass_count >= p_rearm + 5, 2, step=0.002)     # and the run plays on
ring_calls, service_ring0 = [], fw.service_ring
fw.service_ring = lambda: ring_calls.append(1) or service_ring0()
try:
    r = fcmd("STOP")
finally:
    fw.service_ring = service_ring0
n = int(r.split()[-1])
check(not ring_calls and n - H.pass_count in (0, 1) and fw_status()["scans"] == str(n) and not H.busy(),
      f"STOP halts at once, without re-arming the control list first ({len(ring_calls)} service_ring calls), and the "
      f"count is still exact: {r}, the emulator played {H.pass_count} (+1 when the last re-arm had started one more)")
print(f"   STOP on a run longer than the control list -> halted before any re-arm, '{r}' ({H.pass_count} played)")

fw_load(prog, idle=0x0400)
fwl.sent.clear()
fcmd("RUN 3")
settle()
fw.service()
check(fwl.sent == ["DONE 3"] and H.pass_count == 3 and H.out == 0x0400 and fw_status()["scans"] == "3",
      f"DONE puts the idle pattern on the pins: {fwl.sent} pins {H.out:04x}")
fw_load(prog, idle=0x0400)
fwl.sent.clear()
fcmd("RUN 300")
wait_until(lambda: H.pass_count >= 5, 2, step=0.002)               # the run is playing
stalled0, active0 = fw.sm_stalled, type(fw.dma_data).active
def busy_race(self, v=None):                        # both BUSY flags read low, each between two chain turns
    return False if v is None else active0(self, v)
early = []
fw.sm_stalled = lambda: True                        # very short passes starve SM0 for a moment at every chain turn
try:
    fw.service()
    type(fw.dma_data).active = busy_race
    fw.service()
    early += fwl.sent
except AssertionError as ex:                        # the old service(): idle words put between the DMA's words
    early.append(str(ex))
finally:
    fw.sm_stalled, type(fw.dma_data).active = stalled0, active0
mid = fw.running and H.busy()
settle()
fw.service()
check(early == [] and mid and fwl.sent == ["DONE 300"] and H.pass_count == 300 and H.out == 0x0400,
      f"a stall while the chain still runs is not the end, even when both BUSY flags read low between chain turns "
      f"(the control list is not at its null entry yet): {early} {mid}, then {fwl.sent} after {H.pass_count} passes")
fw_load(prog)
fwl.sent.clear()
fcmd("OE 1")
fcmd("RUN 3000")
wait_until(lambda: H.pass_count >= 5, 2, step=0.002)               # the run is playing
def slow_stall():                                   # the chain moves on during the TXSTALL window
    n0 = H.pass_count
    wait_until(lambda: H.pass_count >= n0 + 2, 5, step=0.001)
    return True
fw.sm_stalled, type(fw.dma_data).active = slow_stall, busy_race
try:
    fw.service()
finally:
    fw.sm_stalled, type(fw.dma_data).active = stalled0, active0
st = fw_status()
check(fwl.sent == [] and st["running"] == "1" and st["oe"] == "1" and H.pins[16] == 0 and H.busy(),
      f"a run longer than the control list: a stall and idle BUSY flags while the count still moves are not taken "
      f"for an under-run: {fwl.sent} {st}")
fcmd("STOP")
fcmd("OE 0")
fw_load([(0x0010, 1), (0x0000, 1)])                 # 10-clock passes: no refill, the whole list in one loop turn
fwl.sent.clear()
for n in (fw.RING_LEN, fw.RING_LEN - 1):
    fcmd("RUN %d" % n)
    settle()
    fw.service()
check(fwl.sent == ["DONE %d" % fw.RING_LEN, "DONE %d" % (fw.RING_LEN - 1)] and H.pass_count == fw.RING_LEN - 1,
      f"runs that use the whole control list end in DONE, also when its position has wrapped back to 0: {fwl.sent}")
print("   DONE only once the DMA chain has ended (BUSY low, control list at its null entry, count still): a stall "
      "mid-chain is neither DONE nor an under-run")
fw_load(prog)
fcmd("RUN 0")
check(bool(machine.mem32[fw.PIO0_FDEBUG] & fw.TXSTALL_SM0), "emulated TXSTALL is sticky: still set from the last stall")
check(not fw.sm_stalled(), "sm_stalled() clears it first, so a running chain is not taken for the end")
fcmd("STOP")
check(H.sm_inits == inits0, f"halt() restarts SM0 instead of re-running out_init ({H.sm_inits - inits0} extra inits)")
print("   DONE -> idle pattern on the pins; sticky TXSTALL; STOP / SET / COMMIT / RUN never re-run out_init")
d_ch, c_ch = fw.dma_data.channel, fw.dma_ctrl.channel
HALT_SEQ = [("en", d_ch, False), ("en", c_ch, False), ("abort", c_ch), ("abort", d_ch)]
fw_load(prog)
H.dma_log.clear()
fcmd("RUN 0")
wait_until(lambda: H.pass_count >= 1, 2)
fcmd("STOP")
log = list(H.dma_log)
check(log == HALT_SEQ + [("en", c_ch, True), ("en", d_ch, True), ("trigger", d_ch)] + HALT_SEQ,
      f"RP2350-E5: halt() clears EN on the data, then the control channel (non-triggering ctrl writes) before either "
      f"abort; start() enables both again before the trigger: {log}")
fcmd("RUN 0")
wait_until(lambda: H.pass_count >= 1, 2)
e5 = []
for step in (lambda: fw.dma_ctrl.active(0),                         # the old halt(): abort with EN still set
             lambda: setattr(fw.dma_data, "ctrl", fw.DATA_OFF),     # data paused, the control channel still enabled
             lambda: fw.dma_data.active(0)):
    try:
        step()
    except AssertionError as ex:
        e5.append(str(ex)[:10])
time.sleep(0.005)                                   # a pass under way when EN went off ends first ...
n0 = H.pass_count
time.sleep(0.03)                                    # ... then no pass may follow (a check that nothing happens: fixed waits)
paused = H.pass_count == n0 and H.busy()
r = fcmd("STOP")
check(e5 == ["RP2350-E5:"] * 2 and paused and r.startswith("OK stopped after") and not H.busy(),
      f"the DMA model refuses an abort while EN is set on the channel or its partner ({len(e5)} of 2 refused), "
      f"a data channel with EN = 0 pauses ({paused}), and halt() then stops it: {r}")
fw_load(prog)
fcmd("RUN 0")
wait_until(lambda: H.pass_count >= 1, 2)
fw.dma_ctrl.ctrl = fw.CTRL_OFF                      # the chain trigger into a disabled control channel is ignored
settle()
ended = not H.busy()
r = fcmd("STOP")
check(ended and r.startswith("OK stopped after") and fcmd("SET 0400") == "OK" and H.out == 0x0400,
      f"control channel EN = 0: the chain ends after the pass; halt() still flushes the FIFO and holds the pattern ({r})")
fcmd("SET 0000")
reads, writes, read32_0, write32_0 = [], [], H.read32, H.write32
H.read32 = lambda a: reads.append(a) or read32_0(a)
H.write32 = lambda a, v: writes.append((a, v)) or write32_0(a, v)
try:
    fw.halt()
finally:
    del H.read32, H.write32
xor = [w for w in writes if w[0] == fw.PIO0_SM0_SHIFTCTRL_XOR]
check(fw.PIO0_SM0_SHIFTCTRL not in reads and fw.PIO0_SM0_SHIFTCTRL_XOR == 0x502010D0 and xor == [(0x502010D0, 1 << 31)] * 2
      and H.shiftctrl == hw.SHIFTCTRL_INIT,
      f"halt() flushes the FIFOs by flipping FJOIN_RX twice through SHIFTCTRL's atomic XOR alias (pio_sm_clear_fifos): "
      f"no read-modify-write, so no big ints on the Pico: reads {reads} writes {xor}")
print(f"   RP2350-E5: halt() = EN off (data, control), then abort (control, data); the model refuses an abort with EN set;"
      f" FIFO flush = 2 writes to the SHIFTCTRL XOR alias")

fw_load(prog)
fwl.sent.clear()
fcmd("OE 1")
fcmd("RUN 3000")
settle()                                            # no service(): the control list is not re-armed
fw.service()
st = fw_status()
k = fw.RING_LEN - 1
check(H.pass_count == k and fwl.sent == ["FAULT underrun after %d of 3000 passes - outputs disabled" % k]
      and st["running"] == "0" and st["scans"] == str(k) and st["oe"] == "0" and H.pins[16] == 1,
      f"refill loop stalled -> the chain stops after {H.pass_count} passes and reports it: {fwl.sent} {st}")
fw_load(prog)
fwl.sent.clear()
fcmd("RUN 3000")
wait_until(lambda: H.pass_count >= 20, 5, step=0.002)
fw.service()                                        # one refill, then the loop stalls again
settle()
fw.service()
check(fwl.sent == ["FAULT underrun after %d of 3000 passes - outputs disabled" % H.pass_count] and k < H.pass_count < 3000,
      f"after a refill the reported count is still exact: {fwl.sent} (emulator played {H.pass_count})")
print(f"   3000 passes with the refill loop stalled -> {fwl.sent[0] if fwl.sent else '-'} (no replayed passes)")

fw_load(prog)
L = FwLink(["OE 1", "RUN 0", lambda: wait_until(lambda: H.pass_count >= 2, 2)])     # a turn with the run playing
ok = fw_main(L)
check(ok and "OK oe=1" in L.sent and "OK running scans=0" in L.sent and H.pins[16] == 1 and not fw.oe_on and not fw.running
      and not H.busy() and micropython._intr_char == 3, f"Ctrl-C in main(): OE off, run halted, then the REPL: {L.sent}")
calls = []
service0 = fw.service
def failing_service():
    calls.append(1)
    if len(calls) == 2:                             # the turn that started the run
        raise RuntimeError("test fault")
    service0()
fw.service = failing_service
snap = []                                           # taken on the next loop turn, before the final Ctrl-C forces OE off
fw_load(prog)
L = FwLink(["OE 1", "RUN 0", lambda: snap.append((fw.oe_on, H.pins[16], fw.running, H.busy())), "PING"])
fw_main(L)
check(snap == [(False, 1, False, False)] and "FAULT firmware error RuntimeError: test fault" in L.sent and "OK pong" in L.sent,
      f"an error in the main loop: outputs off and the run halted (oe_on, GP16, running, DMA = {snap}), FAULT, the loop carries on: {L.sent}")
oe_off0, calls[:] = fw.oe_off, [1]
def failing_oe_off():                               # a second error inside the fallback (a MemoryError, say)
    fw.oe_off = oe_off0
    raise MemoryError
fw.oe_off = failing_oe_off
snap = []
fw_load(prog)
L = FwLink(["RUN 0", lambda: snap.append((fw.running, H.busy())), "PING"])
try:
    ok = fw_main(L)
except BaseException as ex:
    ok = ex
fw.service, fw.oe_off = service0, oe_off0
check(ok is True and snap == [(False, False)] and "FAULT firmware error RuntimeError: test fault" in L.sent and "OK pong" in L.sent,
      f"an error inside the fallback: the run is still halted, FAULT sent, no REPL: {ok!r} {snap} {L.sent}")
def failing_abort(v=None):                          # a DMA abort that fails on the silicon
    raise RuntimeError("DMA abort failed")
snap = []
fw_load(prog)
L = FwLink(["OE 1", "RUN 0", lambda: setattr(fw.dma_ctrl, "active", failing_abort), "STOP",
            lambda: snap.append((fw.oe_on, H.pins[16], fw.running)), "SET 0000", lambda: delattr(fw.dma_ctrl, "active"),
            "STOP", lambda: snap.append((fw.oe_on, H.pins[16], fw.running, H.busy())),
            "OE 1", "RUN x", "SET zz", lambda: snap.append((fw.oe_on, H.pins[16]))])
fw_main(L)
check(L.sent[3:6] == ["FAULT firmware error RuntimeError: DMA abort failed", "ERR DMA abort failed", "ERR busy - STOP first"]
      and L.sent[6].startswith("OK stopped after") and L.sent[8].startswith("ERR invalid") and L.sent[9].startswith("ERR invalid")
      and snap == [(False, 1, True), (False, 1, False, False), (True, 0)],
      f"a halt() that fails in STOP: outputs off (oe_on, GP16, running = {snap[:1]}), FAULT firmware error before the ERR "
      f"reply, a later STOP halts; a mistyped RUN / SET is only an ERR, the outputs stay on {snap[2:]}: {L.sent}")
restart0, snap = fw.sm.restart, []
def failing_restart():                              # fails once: halt() stops half-way with SM0 disabled
    fw.sm.restart = restart0
    raise MemoryError("restart")
fw_load(prog, idle=0x0400)
L = FwLink(["OE 1", lambda: setattr(fw.sm, "restart", failing_restart), "SET 0020",
            lambda: snap.append((fw.oe_on, H.pins[16], fw.running, H.out, H.sm_on, fw.halt_failed))])
fw_main(L)
check(L.sent[2:4] == ["FAULT firmware error MemoryError: restart", "ERR restart"] and snap == [(False, 1, False, 0x0400, True, False)],
      f"a halt() that fails in SET: outputs off, FAULT, ERR; the fallback's second halt() holds the idle pattern "
      f"(oe_on, GP16, running, pins, SM0 on, halt_failed = {snap}): {L.sent}")
fw_load(prog)
fcmd("OE 1")
fcmd("RUN 0")
halt0, hits = fw.halt, []
def interrupted_halt(pattern=None):                 # a second Ctrl-C was already pending when safe_stop() began
    if not hits:
        hits.append(1)
        raise KeyboardInterrupt
    halt0(pattern)
fw.halt = interrupted_halt
try:
    fw.safe_stop()
    ok = True
except BaseException as ex:
    ok = ex
fw.halt = halt0
check(ok is True and hits and not fw.running and not H.busy() and H.pins[16] == 1 and not fw.oe_on and micropython._intr_char == 3,
      f"a pending second Ctrl-C does not cut safe_stop() short: OE off, halted, Ctrl-C re-enabled ({ok!r})")
micropython.kbd_intr(3)
H.dump_path, dump_err, stop_t = os.path.join(RUN, "race_dump.json"), [], threading.Event()
def toggle16():                                     # main-thread dumps (GP16) while runs end (DMA-thread dumps)
    v = 0
    while not stop_t.is_set():
        try:
            H.pin_write(16, v)
        except Exception as ex:
            dump_err.append(repr(ex))
        v ^= 1
tt = threading.Thread(target=toggle16, daemon=True)
tt.start()
fw.link = fwl
fw_load(prog)
fwl.sent.clear()
try:
    for _ in range(20):
        fcmd("RUN 3")
        settle()
        fw.service()
except Exception as ex:
    dump_err.append(repr(ex))
stop_t.set()
tt.join()
H.pin_write(16, 1)
H.dump_path = None
check(not dump_err and fwl.sent == ["DONE 3"] * 20, f"emulator dumps from two threads do not collide: {dump_err[:2]} {fwl.sent[-2:]}")
if fw.running:
    fcmd("STOP")
rfd, wfd = os.pipe()
class PipeIn:                                       # UsbLink on a pipe: what one readline() call takes
    def fileno(self):
        return rfd
    class buffer:
        @staticmethod
        def readinto(b):
            b[0:1] = os.read(rfd, 1)
            return 1
stdin0, sys.stdin = sys.stdin, PipeIn()
try:
    ul = fw.UsbLink()
finally:
    sys.stdin = stdin0
os.write(wfd, b"X" * 200)
got = []
for _ in range(3):
    got.append((ul.readline(), ul.n))
os.write(wfd, b"\nPING\xff\rSTATUS?\n")
got += [ul.readline(), ul.readline(), ul.readline(), ul.readline()]
os.close(wfd)
os.close(rfd)
check(got == [("", 64), ("", 128), ("", 192), "X" * 200, "PING?", "STATUS?", ""],
      f"UsbLink.readline() takes at most READ_CHUNK = 64 bytes per call, reads bytes (0xff -> '?'), CR or LF ends a line: {got[:3]} {got[3:4] == ['X' * 200]} {got[4:]}")
import select, types
class IPoll:                                        # MicroPython's select.poll(): ipoll() reuses one result tuple
    def __init__(self):
        self.p, self.calls = select.poll(), 0
    def register(self, *a):
        self.p.register(*a)
    def ipoll(self, ms=-1, flags=0):
        self.calls += 1
        return iter(self.p.poll(ms))
    def poll(self, ms=-1):
        raise AssertionError("poll() builds a list and a tuple on every call: the reader must use ipoll()")
rfd, wfd = os.pipe()
select0, fw.select = fw.select, types.SimpleNamespace(poll=IPoll, POLLIN=select.POLLIN)
stdin0, sys.stdin = sys.stdin, PipeIn()
try:
    ul = fw.UsbLink()
    os.write(wfd, b"PING\n" + b"W " + b"0" * 2000 + b"\n")
    got = [ul.poll(0), ul.readline()] + [ul.readline() for _ in range(40)]
    got = got[:2] + [g for g in got[2:] if g]
    got += [ul.poll(0), ul.readline(), len(ul.chars) == fw.LINE_MAX]
except AssertionError as ex:
    got = [str(ex)]
finally:
    fw.select, sys.stdin = select0, stdin0
    os.close(wfd)
    os.close(rfd)
check(got == [True, "PING", fw.TOO_LONG + "W " + "0" * (fw.LINE_MAX - 2), False, "", True] and ul.ip.__self__.calls > 30,
      f"UsbLink uses MicroPython's allocation-free ipoll() when there is one, and fills a fixed LINE_MAX buffer: {str(got)[:120]}")
# no watchdog (removed in firmware 3.4, owner 2026-10-08): nothing in the firmware starts or touches one
fw_src = open(support.TIMING_FW, encoding="utf-8").read()
check(not hasattr(fw, "drv_stat") and "Pin(20" not in fw_src and "drv=" not in fw_src,
      "firmware 3.4: GP20 (the rev3 driver-supply status) is read by nothing; STATUS? has no drv= (owner, 2026-10-08)")
check(not hasattr(fw, "USE_WDT") and not hasattr(fw, "wdt") and "WDT" not in fw_src and "WATCHDOG" not in fw_src.upper().replace("NO WATCHDOG", ""),
      "firmware 3.4: no watchdog (no USE_WDT, machine.WDT or WATCHDOG register write)")
fw.link = fwl
r = subprocess.run([sys.executable, "-c", "import sys, importlib.util; sys.path[:0] = sys.argv[1:3]; import support; "
                    "support.install_micropython_time(machine=sys.argv[3]); s = importlib.util.spec_from_file_location("
                    "'m', sys.argv[4]); m = importlib.util.module_from_spec(s); s.loader.exec_module(m); "
                    "print(m.REF, hasattr(m, 'USE_WDT'), hasattr(m, 'USE_INTERLOCK'))", os.path.join(HERE, "mocks"), HERE,
                    "PICO NMR Pico2 10MHz ref with RP2350", support.TIMING_FW], capture_output=True, text=True, timeout=60)
check(r.stdout.split() == ["ext10MHz", "False", "False"] and fw.REF == "xtal",
      f"the 10 MHz build: ref=ext10MHz (stock MicroPython: xtal), no watchdog, no interlock: {r.stdout.split()} {r.stderr[-200:]}")
print("   Ctrl-C -> OE off + halt before the REPL, also with a second Ctrl-C pending; loop error -> OE off + halt + FAULT,"
      " loop continues, also when the fallback fails; no watchdog")

dump4 = os.path.join(RUN, "timing_guards_dump.json")


def load4():
    with open(dump4) as f:
        return json.load(f)


p4 = support.FirmwareProcess(support.TIMING_FW, RUN, name="timing_guards", dump=dump4)
L4_log = []
L4 = core.PicoLink(log=L4_log.append)


def l4_lines():
    """(events, replies) read on L4 by poll_events(): a reply to a line written straight to the port is a late
    reply to poll_events, so it is dropped and logged; the replies come back from L4's log, in order."""
    n = len(L4_log)
    ev = L4.poll_events()
    return ev, [m[len("late reply dropped: "):] for m in L4_log[n:] if m.startswith("late reply dropped: ")]


def l4_wait(last, timeout):
    """l4_lines() read again and again until a reply starting with last has come, or timeout seconds have passed:
    (events, replies) of all those reads, so nothing read on the way is lost."""
    evs, lates = [], []

    def got():
        e, late = l4_lines()
        evs.extend(e)
        lates.extend(late)
        return any(x.startswith(last) for x in lates)
    wait_until(got, timeout)
    return evs, lates


try:
    p4.start()
    L4.open(p4.port)
    d = load4()
    check("intlk" not in L4.info and d["oe_n"] == 1 and d["sm_inits"] == 1, f"boot: OE_N (GP16) high, out_init once: {d['oe_n']} {L4.info}")
    comp = core.compile_setup(manual({"TX": dict(delay="10us", width="5us")}, period="1 ms", scans="0"))
    L4.upload(comp)
    check(L4.output_enable(True) == "oe=1" and load4()["oe_n"] == 0, "OE 1 -> OE_N (GP16) low")
    check(L4.output_enable(False) == "oe=0" and load4()["oe_n"] == 1, "OE 0 -> OE_N high")
    # service() must keep running while a command line is still coming in: a run started just before ends with its
    # DONE although the line is not complete (a reader that waited for the line end would hold the DONE back)
    comp_n = core.compile_setup(manual({"TX": dict(delay="10us", width="5us")}, period="1 ms", scans="100"))
    L4.upload(comp_n)
    L4.poll_events()
    L4.run(comp_n.passes)
    L4.ser.write(b"STAT")                              # a half-typed command must not stop service()
    ev = wait_event(L4, "DONE", 10)
    r = L4.cmd("US?")
    check(ev == f"DONE {comp_n.passes}" and r.startswith("running=0") and f" scans={comp_n.passes} " in f" {r} ",
          f"half-typed line pending: the run still ends with DONE ({ev}); the line completes later: STAT + US? = STATUS? ({r})")
    L4.poll_events()
    L4.ser.write(b"PING\r")
    ev, late = l4_wait("OK pong", 2)
    check(ev == [] and late == ["OK pong"] and L4.timeouts == 0,
          f"CR alone ends a line; its reply, read by poll_events, is dropped as a late one, not an event: {ev} {late}")
    try:
        L4.cmd("X" * 1100)
        check(False, "1100-character line accepted")
    except core.LinkError as ex:
        check("line longer than 1024" in str(ex), f"over-long line: {ex}")
    L4.cmd("CLEAR")
    L4.ser.write(b"W " + b"00000000 " * 200 + b"\n")
    try:
        L4.cmd("COMMIT 200 00000000 0000")
        check(False, "over-long W line accepted")
    except core.LinkError as ex:
        check("line longer than 1024" in str(ex), f"over-long W line refused at COMMIT: {ex}")
    check(L4.cmd("PING") == "pong", "link still in step after the refusals")
    L4.poll_events()
    L4.ser.write(b"PING\xff\nPING\n")                   # MicroPython's text read(1) would wait for 4 more bytes after 0xff
    ev, late = l4_wait("OK pong", 2)
    check(ev == [] and late == ["ERR unknown command PING?", "OK pong"],
          f"a byte >= 0x80 is read as one byte ('?'): the next line is not swallowed: {ev} {late}")
    L4.upload(comp_n)
    L4.poll_events()
    L4.run(comp_n.passes)
    t0 = time.time()
    wt = threading.Thread(target=L4.ser.write, args=(b"X" * 400000,), daemon=True)
    wt.start()                                          # a stream with no line end must not stop service() either
    ev = wait_event(L4, "DONE", 10)
    dt, mid = time.time() - t0, wt.is_alive()
    wt.join(20)
    L4.ser.write(b"\n")
    tail_ev, tail = l4_wait("ERR line longer", 3)
    check(ev == f"DONE {comp_n.passes}" and mid and tail_ev == [] and tail == ["ERR line longer than 1024 characters"]
          and L4.cmd("PING") == "pong",
          f"a run ends during a 400 kB line with no end: {ev} after {dt * 1000:.0f} ms (stream still going: {mid}); {tail_ev} {tail}")
    print(f"   half-typed line: the run still ends with DONE; CR ends a line; lines over 1024 characters refused;"
          f" a non-ASCII byte is one byte; DONE {dt * 1000:.0f} ms into a 400 kB line with no end")
    L4.upload(comp)
    L4.output_enable(True)
    L4.run(0)
    wait_until(lambda: int(L4.status().get("scans", 0)) >= 2, 2)     # passes are playing
    check(load4()["oe_n"] == 0 and L4.status()["running"] == "1", "running with OE on before Ctrl-C")
    L4.ser.write(b"\x03")
    try:
        rc = p4.wait(5)
    except subprocess.TimeoutExpired:
        rc = None
    d = load4()
    check(rc == 130 and d["oe_n"] == 1 and d["pins"] == comp.idle, f"Ctrl-C: OE_N high and the sequence halted before the REPL (exit {rc}, oe_n {d['oe_n']})")
    print(f"   Ctrl-C during a run with OE on -> OE_N high, halted, REPL (emulator exit {rc})")
finally:
    L4.close()
    p4.stop()

# --- firmware 3.7 on a VER 2.0 board (GP20 strapped low) with USB only (J4 off): GP18 / GP19 (J7 MOSI / SCK) stay
# inputs, never driven; OE 1 is refused within the GUI's 2 s and RUN with the outputs off still works; OE 1 during a run
# is refused (the check needs the lanes idle)
dump5 = os.path.join(RUN, "timing_ver2_no5v_dump.json")
p5 = support.FirmwareProcess(support.TIMING_FW, RUN, name="timing_ver2_no5v", dump=dump5,
                             env={"PPG_FW_GP20": "0", "PPG_FW_NO5V": "1"})
L5 = core.PicoLink()
try:
    p5.start()
    L5.open(p5.port)
    d5 = json.load(open(dump5)) if os.path.exists(dump5) else {}
    L5.set_static(0x0010)
    d5 = json.load(open(dump5))
    check(L5.info.get("board") == "ver2" and L5.info.get("version") == fw.VERSION and d5["modes"].get("18") == "in"
          and d5["modes"].get("19") == "in", f"VER 2.0: GP18 / GP19 set up as inputs at boot, never outputs: {d5['modes']}")
    t0 = time.monotonic()
    try:
        L5.output_enable(True)
        r5 = "accepted"
    except core.LinkError as ex:
        r5 = str(ex)
    dt5 = time.monotonic() - t0
    d5 = json.load(open(dump5))
    check("no +5V on J4 - outputs stay off" in r5 and d5["oe_n"] == 1 and L5.status()["oe"] == "0" and dt5 < 2.0
          and d5["pins"] == 0x0010, f"J4 off: OE 1 refused in {dt5:.2f} s (PicoLink waits 2 s), OE_N high: {r5}")
    L5.upload(core.compile_setup(manual({"TX": dict(delay="10us", width="5us")}, period="1 ms", scans="0")))
    L5.run(0)
    try:
        L5.output_enable(True)
        r5 = "accepted"
    except core.LinkError as ex:
        r5 = str(ex)
    check("busy - STOP first" in r5 and L5.status()["running"] == "1" and json.load(open(dump5))["oe_n"] == 1,
          f"OE 1 during a run (outputs off): refused, the run goes on: {r5}")
    L5.stop()
    print(f"   VER 2.0, J4 off: GP18 / GP19 inputs; OE 1 -> ERR no +5V on J4 in {dt5:.2f} s; OE 1 during a run -> busy")
finally:
    L5.close()
    p5.stop()

mw, sw = os.openpty()
tty.setraw(sw)
idn_reply = [b""]


def idn_stub():
    buf = b""
    while True:
        try:
            b = os.read(mw, 256)
        except OSError:
            return
        if not b:
            return
        buf += b
        while b"\n" in buf:
            line, buf = buf.split(b"\n", 1)
            if line.strip() == b"*IDN?":
                os.write(mw, idn_reply[0])


threading.Thread(target=idn_stub, daemon=True).start()
for reply in (b"OK OTHER-FW,1.0,chip=RP2350\n", b"OK PPG10-PICO,2.0,ch=10,fsys=150000000\n"):
    idn_reply[0] = reply
    lw = core.PicoLink()
    try:
        lw.open(os.ttyname(sw))
        check(False, f"PicoLink accepted {reply!r}")
    except core.LinkError as ex:
        check(not lw.connected, f"PicoLink.open refuses {reply.decode().strip()!r} and closes the port: {ex}")
print("   PicoLink.open refuses another firmware and the old 10-channel firmware")

print("== 5. KiCad generators: stored outputs up to date, rev1 fixes, the rev3 board (10 MHz ref, driver), check_netlist")
KI = os.path.join(ROOT, "kicad")
if not os.path.isfile(os.path.join(KI, "ppg10_board_sch.py")):
    print("   kicad/ generators not present: skipped")
else:
    import glob, re
    kd = os.path.join(RUN, "kicad")
    os.makedirs(kd)
    for f in os.listdir(KI):
        if f.endswith(".py"):
            shutil.copy(os.path.join(KI, f), kd)
    nets = {}
    for args, base in ((["ppg10_board_sch.py"], "ppg10_board"), (["ppg10_board_sch.py", "--rev3"], "ppg10_board_rev3"),
                       (["ppg10_board_sch.py", "--ver2"], "ppg10_board_v2")):      # VER 2.0 since 493d4b2 (audit A1-03)
        r = subprocess.run([sys.executable] + args, cwd=kd, capture_output=True, text=True)
        check(r.returncode == 0, f"kicad/{' '.join(args)} runs: {r.stderr.strip()[-300:]}")
        nets[base] = json.load(open(os.path.join(kd, base + "_nets_expected.json"))) if r.returncode == 0 else {}
        stored = os.path.join(KI, base + "_nets_expected.json")
        check(os.path.isfile(stored) and json.load(open(stored)) == nets[base], f"kicad/{base}_nets_expected.json matches its generator")
    # rev2 (a draft, never built) was dropped on 2026-10-08: no generator option, no stored net list
    r = subprocess.run([sys.executable, "ppg10_board_sch.py", "--rev2"], cwd=kd, capture_output=True, text=True)
    check(r.returncode != 0 and "rev2 was dropped" in r.stderr and not glob.glob(os.path.join(kd, "*rev2*"))
          and not glob.glob(os.path.join(KI, "*rev2*_nets_expected.json")),
          f"ppg10_board_sch.py --rev2 is refused (rev2 dropped) and no rev2 net list is stored: {r.stderr.strip()[-200:]}")
    r1, r3 = nets["ppg10_board"], nets["ppg10_board_rev3"]
    b1 = open(os.path.join(kd, "ppg10_board.kicad_sch"), "rb").read().decode("utf-8")
    b3 = open(os.path.join(kd, "ppg10_board_rev3.kicad_sch"), "rb").read().decode("utf-8")
    P = lambda *pins: sorted([list(p) for p in pins])
    def prop3(ref, name):
        m = re.search(r'\(property "Reference" "%s".*?\(property "%s" "([^"]*)"' % (re.escape(ref), name), b3, re.S)
        return m.group(1) if m else None
    # rev1 = the built board: J15 (a spare header, unused) straight to GP20, GP16 drives OE_N
    check(r1.get("GP20_SPARE") == P(("A1", "26"), ("J15", "1")) and "INTLK" not in r1,
          f"rev1 J15.1 = GP20, the spare header: {r1.get('GP20_SPARE')}")
    check(r1.get("OE_N") == P(("A1", "21"), ("R33", "2"), ("U1", "1"), ("U1", "19"), ("U2", "1"), ("U2", "19")), "rev1 OE_N unchanged")
    check("LED_GP18_A" in r1 and "LED_GP19_A" in r1 and not any(n.endswith("_K") for n in r1), "rev1 LED nets named after the anode")
    check("RaspberryPi_Pico_SMD_TH" not in b1 and "031-5329" not in b1 and "Module:RaspberryPi_Pico_Common_Unspecified" in b1
          and "Connector_Coaxial:BNC_Amphenol_031-5539_Vertical" in b1, "rev1 Pico and BNC footprints are standard-library names")
    check(b1.count('(lib_id "PPG10:PWR_FLAG")') == 2, "rev1 has PWR_FLAGs on +5V and GND")
    txt1 = re.findall(r'\((?:text|comment \d+) "([^"]*)"', b1)
    check(not any(re.search(r"\bJ[34]\b", t) for t in txt1) and any("J13" in t for t in txt1) and any("J14" in t for t in txt1),
          "rev1 sheet texts name the audio header J13 and the trigger BNC J14")
    rev = lambda t: re.search(r'\(rev "([^"]*)"\)', t).group(1)
    check(rev(b1) != rev(b3) and '(company "' in b1 and "°" in b1, "title block rev/company passed in by the generator, file is UTF-8")
    check("J15: spare header on GP20, unused" in " ".join(txt1) and not any("sensor" in t.lower() or "USE_INTERLOCK" in t for t in txt1),
          "rev1 sheet: J15 labelled as the spare header on GP20, nothing about the sensor Pico or USE_INTERLOCK")
    check(len(re.findall(r'\(property "Value" "33R" [^\n]*\(justify left\) hide\)\)', b1)) == 16, "R1..R16 values hidden")
    no_intlk = lambda t: not (re.search(r"interlock(?! removed)|INTLK|OE_REQ|shorting", t, re.I) or re.search(r"\bOR[- ]gate|\bJ15\b|1G32", t))
    # rev3 draft: the built rev1 timing board plus the circuits of the rev2 draft (the 10 MHz reference input, the
    # reference watch, the OE_N fail-safe divider, R11-R16 220R, RN2 4 x 1k) and the TC4428A switch driver.  Lanes 0..7
    # go to U8/U9 (74LS07) instead of J1..J8; each channel: 680R to +10V_G, J175, 1k to -VSW, TC4428A between GND and
    # -VSW, 47R to OUT (J1..J8) and /OUT (J19..)
    GATES = ("PH0", "PH90", "PH180", "PH270", "TX", "RX", "FIX", "VAR")
    lanes = [g + "_OUT" for g in GATES]
    used3 = {ref for pins in r3.values() for ref, _ in pins}
    # the rev2 draft's audit parts carry other references on rev3 (the driver uses R43, R53, R54, U10, U11, C14..C17):
    # the map must be the same in the sheet and the PCB generator, onto references rev3 uses
    maps = [ast.literal_eval(re.search(r"REV2_TO_REV3 = (\{.*?\})", open(os.path.join(kd, f), encoding="utf-8").read(), re.S).group(1))
            for f in ("ppg10_board_sch.py", "ppg10_board_pcb.py")]
    R23 = maps[0]
    check(maps[0] == maps[1] and len(set(R23.values())) == len(R23) and set(R23.values()) <= used3
          and not set(R23.values()) & set(R23),
          "rev2-draft -> rev3 reference map: the same in the sheet and PCB generators, onto references rev3 uses")
    # rev3 keeps rev1's timing nets: everything but OE_N (R83 added), GP20 (J15 gone; DRV_STAT), the eight gate lanes
    # (RN4 before U1, the 74LS07 inputs instead of J1..J8 after it), the supplies (sheet 5.8: VBUS gone, below) and
    # AUD_SRCLK / AUD_RCLK, which also reach U22 (the receiver attenuators' 74HCT595, chained behind U3)
    skip = ("OE_N", "GP20_SPARE", "+3V3", "+5V", "GND", "VBUS", "AUD_SRCLK", "AUD_RCLK") + tuple(lanes) + GATES
    check(all(r3.get(n) == v for n, v in r1.items() if n not in skip)
          and all(r3.get(g_) == sorted(r1[g_] + [["RN4", str(k + 2)]]) for k, g_ in enumerate(GATES))
          and r3.get("AUD_SRCLK") == sorted(r1["AUD_SRCLK"] + [["U22", "11"]])
          and r3.get("AUD_RCLK") == sorted(r1["AUD_RCLK"] + [["U22", "12"]])
          and r3.get("SPI_CS") == r1["SPI_CS"],
          "rev3 keeps every rev1 net apart from OE_N, GP20, the supplies and the eight gate lanes; RN4 joins GP0..GP7; "
          "AUD_SRCLK / AUD_RCLK also reach U22; SPI_CS as on rev1")
    ls07_in = [("U8", "1"), ("U8", "3"), ("U8", "5"), ("U8", "9"), ("U9", "1"), ("U9", "3"), ("U9", "5"), ("U9", "9")]
    ls07_out = [("U8", "2"), ("U8", "4"), ("U8", "6"), ("U8", "8"), ("U9", "2"), ("U9", "4"), ("U9", "6"), ("U9", "8")]
    check(all(sorted(map(list, (set(map(tuple, r1[lane])) - {(f"J{k + 1}", "1")}) | {ls07_in[k]})) == r3.get(lane)
              for k, lane in enumerate(lanes)),
          "rev3 lanes: R1..R8 and RN1 as on rev1, the SMA J1..J8 replaced by a 74LS07 input")
    # supplies: +5V = rev1's + R33 (the OE_N divider now runs from +5V) + D7's anode (sheet 5.8: VSYS from +5V) + U22 and
    # its C31 (receiver attenuators); +3V3 =
    # rev1's less R33, plus the 10 MHz chain (U6, U7, C9, C10, C29), the reference watch (U20, U21, R87, C27) and R81
    # (DRV_STAT pull-up); GND keeps rev1's but J15
    check(r3.get("+5V") == sorted(r1["+5V"] + [["R33", "1"], ["D7", "2"], ["U22", "10"], ["U22", "16"], ["C31", "1"]])
          and set(map(tuple, r3.get("+3V3", []))) == (set(map(tuple, r1["+3V3"])) - {("R33", "1")})
          | {("U6", "5"), ("U7", "5"), ("C9", "1"), ("C10", "1"), ("C29", "1"), ("U20", "3"), ("U20", "8"), ("U21", "5"),
             ("R87", "1"), ("C27", "1"), ("R81", "1")}
          and set(map(tuple, r1["GND"])) - {("J15", "2")} <= set(map(tuple, r3.get("GND", []))),
          "rev3 supplies: +5V = rev1's + R33 + D7 + U22, C31; +3V3 = rev1's - R33 + U6, U7, C9, C10, C29, U20, U21, R87, C27, R81; GND keeps "
          "rev1's (bar J15)")
    gnd3 = set(map(tuple, r3.get("GND", [])))
    # the OE_N fail-safe (rev2 draft audit R-01): GP16 drives OE_N straight; R33 to +5V and R83 to GND hold it at
    # 0.6 x +5V whenever GP16 is not driven (no +3V3 needed)
    check(r3.get("OE_N") == sorted(r1["OE_N"] + [["R83", "2"]]) and ["R33", "1"] in r3.get("+5V", []) and ("R83", "1") in gnd3
          and prop3("R33", "Value") == "10k" and prop3("R83", "Value") == "15k",
          f"rev3 OE_N = rev1's (GP16, R33, the four '244 OE pins) + R83 15k to GND, R33 10k to +5V: {r3.get('OE_N')}")
    # 10 MHz reference input (rev2 draft, 2026-09-28): J16 -> R40 49R9 to GND -> C8 -> U6 (R41 feedback) -> U7 -> R42 -> J17
    check(r3.get("REF_IN") == P(("C8", "1"), ("J16", "1"), ("R40", "1")) and r3.get("CLK_BIAS") == P(("C8", "2"), ("R41", "1"), ("U6", "2"))
          and r3.get("CLK_AMP") == P(("R41", "2"), ("U6", "4"), ("U7", "2")) and r3.get("CLK_SQ") == P(("R42", "1"), ("U20", "2"), ("U7", "4"))
          and r3.get("CLK_XIN") == P(("J17", "1"), ("R42", "2"))
          and all((u, "3") in gnd3 for u in ("U6", "U7")) and ("R40", "2") in gnd3 and ("J17", "2") in gnd3
          and [prop3(r, "Value") for r in ("R40", "C8", "R41", "R42")] == ["49R9", "10nF", "220k", "68R"],
          "rev3 10 MHz ref: J16 -> R40 49R9 to GND -> C8 10n -> U6 (R41 220k feedback) -> U7 -> R42 68R -> J17 (XIN), "
          "U6/U7 on +3V3")
    # reference watch (audit 2026-09-30, G5): U20 '1G123 on CLK_SQ -> REF_OK -> U21 '1G07 -> R88 -> RUN (A1 pin 30, C28)
    check(r3.get("REF_OK") == P(("U20", "5"), ("U21", "2")) and r3.get("REF_CX") == P(("C26", "2"), ("U20", "6"))
          and r3.get("REF_RC") == P(("C26", "1"), ("R87", "2"), ("U20", "7")) and r3.get("RUN_OD") == P(("R88", "1"), ("U21", "4"))
          and r3.get("RUN") == P(("A1", "30"), ("C28", "1"), ("R88", "2"))
          and all(p in gnd3 for p in (("U20", "1"), ("U20", "4"), ("U21", "3"), ("C27", "2"), ("C28", "2"), ("C29", "2")))
          and [prop3(r, "Value") for r in ("R87", "C26", "R88", "C28", "C27", "C29")] == ["2k", "100pF", "68R", "10nF", "100nF", "10uF"],
          "rev3 reference watch: CLK_SQ -> U20 (R87 2k, C26 100p to +3V3) -> U21 open drain -> R88 68R -> RUN with C28 10n; "
          "C27 100n, C29 10u on +3V3")
    # rev2 draft audit G4: R11-R16 (the J12 attenuator lines) are 220R, R1-R10 33R; RN2 (TRIG, AUX pull-downs) 4 x 1k SIP5
    check(all(prop3(f"R{k}", "Value") == "33R" for k in range(1, 11)) and all(prop3(f"R{k}", "Value") == "220R" for k in range(11, 17)),
          f"rev3 R1-R10 33R, R11-R16 220R: {[(k, prop3(f'R{k}', 'Value')) for k in range(1, 17)]}")
    check(prop3("RN2", "Value") == "4 x 1k (SIP5)" and prop3("RN2", "Footprint") == "Resistor_THT:R_Array_SIP5"
          and ["RN2", "2"] in r3.get("TRIG_OUT", []) and ["RN2", "3"] in r3.get("AUX_OUT", []) and ("RN2", "1") in gnd3
          and not any(p[0] == "RN2" and p[1] in ("4", "5") for v in r3.values() for p in v),
          "rev3 RN2: 4 x 1k SIP5 pull-downs on TRIG and AUX (pins 4, 5 unused), common pin to GND")
    chan_ok = []
    for c, g_ in enumerate(GATES):
        rg, rl, ra, rb = (f"R{43 + 4 * c + i}" for i in range(4))
        q_, u_, cd = f"Q{c + 1}", f"U{10 + c}", f"C{11 + c}"
        chan_ok.append(r3.get(f"GATE_{g_}") == P(ls07_out[c], (rg, "2"), (q_, "3"))
                       and r3.get(f"LEVEL_{g_}") == P((q_, "1"), (rl, "1"), (u_, "2"), (u_, "4"))
                       and r3.get(f"DRVA_{g_}") == P((u_, "7"), (ra, "1")) and r3.get(f"DRVB_{g_}") == P((u_, "5"), (rb, "1"))
                       and r3.get(f"{g_}_DRV_N") == P((ra, "2"), (f"J{19 + c}", "1"))
                       and r3.get(f"{g_}_DRV") == P((rb, "2"), (f"J{c + 1}", "1"))
                       and [rg, "1"] in r3.get("+10V_G", []) and [rl, "2"] in r3.get("-VSW", [])
                       and [u_, "3"] in r3.get("-VSW", []) and [u_, "6"] in r3.get("GND", []) and [q_, "2"] in r3.get("GND", [])
                       and [cd, "1"] in r3.get("GND", []) and [cd, "2"] in r3.get("-VSW", []))
    check(all(chan_ok), f"rev3 driver channels: 74LS07 -> 680R (to +10V_G)/J175 -> 1k/TC4428A (VDD on GND, VSS on -VSW) -> 47R -> "
                        f"OUT J1..J8 (OUT B) and /OUT J19..J26 (OUT A): {chan_ok}")
    check(r3.get("+5V_DRV") == P(("J18", "2"), ("U8", "14"), ("U9", "14"), ("C19", "1"), ("C20", "1"), ("C23", "1"),
                                 ("U8", "11"), ("U8", "13"), ("U9", "11"), ("U9", "13"), ("U18", "3"), ("D5", "1"), ("FB1", "2"))
          and ["J18", "3"] in r3.get("+10V", []) and ["J18", "4"] in r3.get("-VSW", [])
          and ["J18", "1"] in r3.get("GND", []) and ["J18", "5"] in r3.get("GND", [])
          and not any(ref in ("U8", "U9") for ref, _ in r3.get("+5V", [])),
          "rev3 J18 = the driver board's J25 (GND +5V_DRV +10V -VSW GND); U8/U9 on +5V_DRV, not on the board's +5V "
          "behind FB1; spare 74LS07 inputs on +5V_DRV (A-09)")
    # sheet 5.8 (owner, 2026-10-13): J18 powers the whole board.  +5V_DRV -> FB1 -> +5V, +5V -> D7 (B5819W) -> VSYS;
    # VBUS (A1 pin 40) is in no net, so USB powers the Pico alone and never the board
    check(r3.get("VSYS") == P(("A1", "39"), ("D7", "1")) and ["FB1", "1"] in r3.get("+5V", [])
          and "VBUS" not in r3 and ["A1", "40"] not in [p for v in r3.values() for p in v]
          and prop3("D7", "Value") == "B5819W" and prop3("FB1", "Value") == "600R"
          and "Current limit 400 mA" in b3 and "USB powers only the Pico" in b3 and "GP20 reads HIGH" in b3,
          f"rev3 sheet 5.8: J18 +5V_DRV -> FB1 -> +5V -> D7 -> VSYS, VBUS open (USB powers the Pico only), 400 mA limit: "
          f"VSYS {r3.get('VSYS')}")
    # post-audit (sheets 5.1, 5.2): power sequencing, J18 clamps, GP0..GP7 pull-downs, DRV_OK on GP28, 47R in 2010
    check(r3.get("+10V") == P(("J18", "3"), ("C21", "1"), ("Q9", "2"), ("R79", "1"), ("C30", "1"))
          and r3.get("+10V_G") == P(*[(f"R{43 + 4 * c}", "1") for c in range(8)], ("Q9", "3"), ("R80", "1"), ("C24", "1"))
          and r3.get("SEQ_G") == P(("Q9", "1"), ("R79", "2"), ("R78", "1"), ("C30", "2")) and r3.get("SEQ_PD") == P(("R78", "2"), ("Q10", "3"))
          and r3.get("DRV_OK") == P(("U18", "2"), ("Q10", "1"), ("R77", "1"), ("Q11", "1"))
          and {("Q10", "2"), ("R77", "2"), ("R80", "2"), ("C24", "2"), ("U18", "1")} <= gnd3,
          "rev3 sequencing (B-03): 680R pull-ups on +10V_G = Q9 (S +10V) switched by Q10 from U18's DRV_OK; R77/R80 to GND; "
          "sheet 5.4: C30 gate-source (+10V to SEQ_G)")
    check(("D3", "1") in gnd3 and ["D3", "2"] in r3.get("-VSW", []) and ("D5", "2") in gnd3
          and not any(ref == "D4" for pins in r3.values() for ref, _ in pins),
          "rev3 J18 clamps (A-03): D3 -VSW -> GND, D5 GND -> +5V_DRV; no +10V clamp (fix round 1: with the plug shifted "
          "toward pin 1 it put about 9 V on +5V_DRV)")
    check(("RN4", "1") in gnd3 and r3.get("DRV_SENSE") == P(("R82", "2"), ("Q11", "3")) and ("Q11", "2") in gnd3
          and r3.get("DRV_STAT") == P(("A1", "26"), ("R81", "2"), ("R82", "1"))
          and r3.get("SPI_CS") == P(("A1", "34"), ("J11", "4")),
          "rev3 RN4 10k to GND on GP0..GP7 (A-06); GP20 (pin 26, DRV_STAT) pulled to +3V3 by R81, to GND by Q11 when "
          "DRV_OK (A-02); since sheet 5.6 the SPI CS (GP28) carries nothing else (R-03)")
    check('"R_2010_5025Metric' in b3 or "Resistor_SMD:R_2010_5025Metric" in b3, "rev3 47R output resistors are 2010 (A-05)")
    # owner, 2026-10-15: the board is the "Pico-PPG Timing Board", VER 1.1; the rev field carries the sheet number too
    check('(rev "VER 1.1 (sheet 5.9)")' in b3 and '(title "Pico-PPG Timing Board VER 1.1' in b3 and "rev3" not in
          " ".join(re.findall(r'\((?:title|company|comment \d+) "([^"]*)"', b3)) and all(f'"{v}"' in b3 for v in ("MAX809M", "AO3401A", "2N7002", "B5819W", "8 x 10k (SIP9)")),
          "rev3 sheet 5.9 carries the post-audit parts; its title block says Pico-PPG Timing Board, VER 1.1, not rev3")
    # sheet 5.5 (2026-10-01): the interlock is gone (rev3 references of the rev2 draft's interlock parts); GP16 drives
    # OE_N straight (checked above, with R33 / R83); GP20 was in no net on sheet 5.5 and is only on DRV_STAT since sheet 5.6
    INTLK3 = ("J15", "R38", "R39", "C6", "D6", "R86", "U19", "C25", "R84", "R85", "U5", "C7")
    check(not used3 & set(INTLK3) and ["A1", "26"] not in [p for n, v in r3.items() if n != "DRV_STAT" for p in v]
          and not any(n.startswith("INTLK") or n == "OE_REQ_N" for n in r3),
          "rev3 sheet 5.5: no J15, R38, R39, C6, D6, R86, U19, C25, R84, R85, U5 or C7; no INTLK* or OE_REQ_N net; GP20 only "
          "on DRV_STAT (sheet 5.6)")
    txt3 = re.findall(r'\((?:text|comment \d+|title) "([^"]*)"', b3)
    check("RN1 1k: a Hi-Z '244 (OE_N high: power-up, reset, Pico unpowered) reads LOW = RF OFF" in txt3
          and all(no_intlk(t) for t in txt3),
          "rev3 sheet 5.5: RN1's title-block note (a Hi-Z '244 reads LOW = RF OFF), no text about an interlock, J15 loop or OR gate")
    # sheet 5.4 (owner decisions 2026-09-30): faster Q9 stage, keyed J18, D4 stays out
    check(prop3("R79", "Value") == "4k7" and prop3("R78", "Value") == "2k2" and prop3("R80", "Value") == "2k2"
          and prop3("C30", "Value") == "4.7nF" and prop3("C30", "Footprint") == "Capacitor_SMD:C_0805_2012Metric"
          and all(prop3(r, "Footprint") == "Resistor_SMD:R_0805_2012Metric" for r in ("R78", "R79", "R80")),
          f"rev3 sheet 5.4 Q9 stage: R79 4k7, R78 2k2, R80 2k2, C30 4.7nF 0805: "
          f"{[(r, prop3(r, 'Value')) for r in ('R78', 'R79', 'R80', 'C30')]}")
    check(prop3("J18", "Footprint") == "Connector_JST:JST_XH_B5B-XH-A_1x05_P2.50mm_Vertical"
          and r3.get("+5V_DRV") and ["J18", "2"] in r3["+5V_DRV"] and ["J18", "4"] in r3.get("-VSW", []),
          f"rev3 sheet 5.4: J18 is a keyed JST XH B5B-XH-A, same pinout: {prop3('J18', 'Footprint')}")
    check("does NOT detect a missing -VSW or +10V" in b3 and "Never short OUT or /OUT for long" in b3
          and "the SPI link no longer depends on the power order" in b3 and "power the SPI master before J18" not in b3,
          "rev3 sheet notes: GP20 = +5V_DRV only, 47R short limit, the SPI CS freed in sheet 5.6")
    check("Power-up in any order, ramps of 0.1 ms or slower" in b3 and "Power-down in any order and at any speed" in b3
          and "Keep RF off while plugging J18" in b3 and "J18 is keyed (JST XH)" in b3
          and "check a new cable with a meter" in b3 and "the old J25 cable does not fit" in b3
          and not any(s in b3 for s in ("0.6 ms", "0.35 ms", "+5V_DRV off last", "Mark both cable ends", "not keyed", "9.4 V")),
          "rev3 sheet notes (sheet 5.4): power order from the round-3 grid (any order, RF off while plugging J18); J18 "
          "keyed, cable check; the 0.6 ms, '+5V_DRV off last', 9.4 V and 'not keyed' notes are gone")
    check('"8 x 1k (SIP9)"' in b3 and all(f'"{v}"' in b3 for v in ("SN74LS07DR", "TC4428AEOA713", "MMBFJ175LT1G")),
          "rev3 RN1 is 1k (a released lane reads LOW at the 74LS07) and the driver parts carry their order codes")
    cli = subprocess.run([sys.executable, "-c", "import check_netlist as c, sys; print(c.find_kicad_cli(sys.argv) or '')"],
                         cwd=kd, capture_output=True, text=True).stdout.strip()
    cn = lambda *a: subprocess.run([sys.executable, "check_netlist.py"] + list(a), cwd=kd, capture_output=True, text=True)
    r = cn("--stored")
    check(r.returncode == 2 and "missing" in r.stdout, "check_netlist --stored without a stored netlist cannot check (exit 2)")
    r = cn("--rev2")
    check(r.returncode == 2 and "rev2 was dropped" in r.stdout, f"check_netlist --rev2 is refused (rev2 dropped, exit 2): {r.stdout.strip()[-200:]}")
    if not cli:
        print("   kicad-cli not found: fresh netlist checks skipped")
    else:
        r = cn("--strict", "ppg10_board")
        check(r.returncode == 0 and "ERC: 0 errors" in r.stdout and "matches the intention" in r.stdout, f"rev1 netlist, ERC and footprints: {r.stdout[-400:]}")
        r = cn("--strict", "--save", "ppg10_board_rev3")
        check(r.returncode == 0 and "ERC: 0 errors" in r.stdout and "matches the intention" in r.stdout, f"rev3 netlist, ERC and footprints: {r.stdout[-400:]}")
        r = cn("--strict", "ppg10_board_v2")
        check(r.returncode == 0 and "ERC: 0 errors" in r.stdout and "matches the intention" in r.stdout, f"VER 2.0 netlist, ERC and footprints: {r.stdout[-400:]}")
        r = cn("--all", "--no-erc")
        check(r.returncode == 0 and r.stdout.count("matches the intention") == 3 and "== ppg10_board_rev3" in r.stdout
              and "== ppg10_board_v2" in r.stdout and "rev2" not in r.stdout,
              f"check_netlist --all checks rev1, rev3 and VER 2.0: {r.stdout[-300:]}")
        # rev3 (sheet 5.6): GP20 reads the +5V_DRV status with R81 and R82 (the rev2 draft left it unconnected)
        import xml.etree.ElementTree as ET
        base = "ppg10_board_rev3"
        xp = os.path.join(kd, base + "_netlist.xml")
        gp20 = [[(nd.get("ref"), nd.get("pin"), nd.get("pintype")) for nd in n.findall("node")]
                for n in (ET.parse(xp).getroot().iter("net") if os.path.isfile(xp) else [])
                if any(nd.get("ref") == "A1" and nd.get("pin") == "26" for nd in n.findall("node"))]
        check(len(gp20) == 1 and sorted((r, p) for r, p, _ in gp20[0]) == [("A1", "26"), ("R81", "2"), ("R82", "1")],
              f"{base}: GP20 (A1 pin 26) on DRV_STAT with R81 and R82: {gp20}")
        sch3 = os.path.join(kd, "ppg10_board_rev3.kicad_sch")
        os.utime(sch3, (time.time() + 5, time.time() + 5))
        r = cn("--stored", "--rev3")
        check(r.returncode == 1 and "older than" in r.stdout, "a stored netlist older than its schematic fails")
        sch1 = os.path.join(kd, "ppg10_board.kicad_sch")          # the reviewers' test: J15's wire stops short of GP20
        s = open(sch1, encoding="utf-8").read()
        m = re.search(r"\(wire \(pts \(xy [\d.]+ 116\.84\) \(xy 124\.46 116\.84\)\)", s)
        check(m is not None, "found the J15 -> GP20 wire in the rev1 sheet")
        if m:
            open(sch1, "w", encoding="utf-8").write(s.replace(m.group(0), m.group(0).replace("(xy 124.46 116.84)", "(xy 121.92 116.84)")))
            r = cn("--no-erc", "ppg10_board")
            check(r.returncode == 1 and "MISMATCH GP20_SPARE" in r.stdout, "check_netlist catches a J15 wire that misses GP20")
        print("   kicad-cli export: rev1, rev3 and VER 2.0 match; DRV_STAT on GP20 on rev3; a broken J15 wire is caught")

print("== 6. the test scripts: every fixed wait says why")
# A wait for something that happens ends as soon as it has (support.wait_until / wait_event / read_until, test_qt's
# wait_for / settle); a fixed wait is left only where the time is the point, and its line says so.
def fixed_waits(path, call):
    with open(path, encoding="utf-8") as f:
        return [i for i, line in enumerate(f, 1) if re.match(call, line) and "#" not in line]
probe = os.path.join(RUN, "waits_probe.py")                    # the check itself: a bare wait is found, a said one is not
with open(probe, "w", encoding="utf-8") as f:
    f.write('print("== 3. x")\ntime.sleep(0.1)  # why\n    time.sleep(0.2)\n')
check(fixed_waits(probe, r"\s*time\.sleep\(") == [3], "the fixed-wait check finds a bare time.sleep and passes a said one")
bare_all = fixed_waits(os.path.join(HERE, "test_all.py"), r"\s*time\.sleep\(")
bare_qt = fixed_waits(os.path.join(HERE, "test_qt.py"), r"\s*pump\(")
check(not bare_all, f"test_all.py: every time.sleep says why on its line (else wait_until / wait_event): lines {bare_all}")
check(not bare_qt, f"test_qt.py: every fixed pump() says why on its line (else wait_for / settle): lines {bare_qt}")
print("   fixed waits: each one is a check that something does NOT happen, a simulated device's delay, or a pace the test "
      "times, and says so")

print("== 7. rev3 clock: the MicroPython board for the 10 MHz reference on XIN")
# The pico-sdk has PLL settings only for a 12 MHz crystal, so firmware/micropython_board/PICO_NMR_EXT10MHZ gives its own:
# both VCOs inside 750-1600 MHz, 150 MHz and 48 MHz out, and the board name main.py looks for.
BOARD = os.path.join(ROOT, "firmware", "micropython_board", "PICO_NMR_EXT10MHZ")
hdr = open(os.path.join(BOARD, "pico2_ext10mhz.h"), encoding="utf-8").read()
cdef = {k: eval(v.replace("/*", "#")) for k, v in re.findall(r"#define\s+(\w+)\s+(.+)", hdr) if not k.startswith("_")}
for pll, out_hz in (("SYS", 150_000_000), ("USB", 48_000_000)):
    vco, ref = cdef[f"PLL_{pll}_VCO_FREQ_HZ"], cdef["XOSC_HZ"] // cdef[f"PLL_{pll}_REFDIV"]
    got = vco // (cdef[f"PLL_{pll}_POSTDIV1"] * cdef[f"PLL_{pll}_POSTDIV2"])
    check(cdef["XOSC_HZ"] == 10_000_000 and vco % ref == 0 and 16 <= vco // ref <= 320 and 750e6 <= vco <= 1600e6
          and 1 <= cdef[f"PLL_{pll}_POSTDIV2"] <= cdef[f"PLL_{pll}_POSTDIV1"] <= 7 and got == out_hz,
          f"PLL_{pll}: 10 MHz x {vco // ref} = {vco / 1e6:g} MHz / {cdef[f'PLL_{pll}_POSTDIV1']} / {cdef[f'PLL_{pll}_POSTDIV2']} = {got / 1e6:g} MHz")
fw = open(os.path.join(ROOT, "firmware", "main.py"), encoding="utf-8").read()
tag = re.search(r'REF_TAG = "([^"]+)"', fw).group(1)
name = re.search(r'MICROPY_HW_BOARD_NAME\s+"([^"]+)"', open(os.path.join(BOARD, "mpconfigboard.h"), encoding="utf-8").read()).group(1)
check(tag in name and tag not in "Raspberry Pi Pico2 with RP2350", f"the board name '{name}' carries main.py's REF_TAG '{tag}'; stock MicroPython's does not")
target = int(re.search(r"FSYS_TARGET = ([0-9_]+)", fw).group(1).replace("_", ""))
check(target % 10_000_000 == 0 and target <= 200_000_000, f"FSYS_TARGET {target / 1e6:g} MHz is a whole multiple of 10 MHz, at most 200 MHz")
check("LED,GPIO25" in open(os.path.join(BOARD, "pins.csv")).read(), "pins.csv is the Pico 2's (LED on GPIO25)")

print("== 8. rev3 PCB: router tests, then the board rebuilt from its schematic, routed, and checked by KiCad's DRC")
KPY = "/Applications/KiCad/KiCad.app/Contents/Frameworks/Python.framework/Versions/3.9/bin/python3"
if not os.path.isfile(os.path.join(ROOT, "kicad", "ppg10_board_pcb.py")) or not os.path.isfile(KPY):
    print("   KiCad's Python or the PCB generator not present: skipped")
else:
    r = subprocess.run([sys.executable, os.path.join(ROOT, "kicad", "test_pcb_router.py")], capture_output=True, text=True)
    check(r.returncode == 0, f"kicad/test_pcb_router.py passes: {r.stdout.strip()[-300:]} {r.stderr.strip()[-300:]}")
    flag, base, name = ["--rev3"], "ppg10_board_rev3", "rev3"
    # rev3 is the only board the generator builds (no flag builds it too); the rev2 draft was dropped on 2026-10-08
    r = subprocess.run([KPY, os.path.join(ROOT, "kicad", "ppg10_board_pcb.py"), "--rev2", "--out", os.path.join(RUN, "pcb_dropped"),
                        "--no-route", "--no-export"], capture_output=True, text=True)
    check(r.returncode == 2 and "rev2 was dropped" in r.stderr and not os.path.exists(os.path.join(RUN, "pcb_dropped")),
          f"ppg10_board_pcb.py --rev2 is refused (rev2 dropped): {r.stderr.strip()[-200:]}")
    pout = os.path.join(RUN, "pcb_" + name)
    # the generator reads <base>.kicad_sch next to itself: section 5 wrote fresh sheets into its run folder (the
    # generated sheets are not in the repository), so the board is built there
    src = kd if "kd" in globals() and os.path.isfile(os.path.join(kd, base + ".kicad_sch")) else os.path.join(ROOT, "kicad")
    r = subprocess.run([KPY, os.path.join(src, "ppg10_board_pcb.py"), "--out", pout, "--no-export"] + flag,
                       capture_output=True, text=True)
    check(r.returncode == 0, f"ppg10_board_pcb.py {' '.join(flag)} runs: {r.stderr.strip()[-400:]}")
    if r.returncode == 0:
        rep = json.load(open(os.path.join(pout, base + "_drc.json")))
        errors = [v for v in rep["violations"] if v["severity"] == "error"]
        warns = sorted({v["type"] for v in rep["violations"] if v["severity"] == "warning"})
        check(not errors, f"{name} DRC: no errors ({[v['description'] for v in errors][:5]})")
        check(not rep["unconnected_items"], f"{name} DRC: every net connected ({len(rep['unconnected_items'])} unconnected)")
        check(not rep["schematic_parity"], f"{name} DRC: the board matches the schematic ({[v['description'] for v in rep['schematic_parity']][:5]})")
        check(warns in ([], ["lib_footprint_mismatch"]), f"{name} DRC warnings only lib_footprint_mismatch (A1: antenna keep-out narrowed): {warns}")
        res = json.load(open(os.path.join(pout, "router_result.json")))
        check(not res["unrouted"], f"{name} router: every net routed ({res['unrouted']})")
        # owner, 2026-10-15: the silkscreen title block names the board "Pico-PPG Timing Board", VER 1.1 (no "rev3")
        silk = re.findall(r'\(gr_text "([^"]*)"', open(os.path.join(pout, base + ".kicad_pcb"), encoding="utf-8").read())
        check("Pico-PPG Timing Board" in silk and "VER 1.1" in silk and not any("rev3" in t or "VER 1.0" in t for t in silk),
              f"{name} silkscreen title block: Pico-PPG Timing Board, VER 1.1: {[t for t in silk if 'PPG' in t or 'VER' in t]}")
        # the 50-ohm driver outputs stay on F.Cu, and no OUT line passes within 1 mm of another socket's centre pin
        prob = json.load(open(os.path.join(pout, "router_problem.json")))
        pins = {(p["ref"], p["pad"]): (p["center"], n["name"]) for n in prob["nets"] for p in n["pins"]}
        outs = {f"/{g}{s}" for g in ("PH0", "PH90", "PH180", "PH270", "TX", "RX", "FIX", "VAR") for s in ("_DRV", "_DRV_N")}
        drv = [t for t in res["tracks"] if t["net"] in outs]          # not +5V_DRV, the U8/U9 supply
        check(drv and all(t["layer"] == "F.Cu" for t in drv), "rev3 driver outputs routed on F.Cu only (over the GND plane)")
        def dist(p, a, b):
            (px, py), (ax, ay), (bx, by) = p, a, b
            dx, dy = bx - ax, by - ay
            L = dx * dx + dy * dy
            u = 0.0 if L == 0 else max(0.0, min(1.0, ((px - ax) * dx + (py - ay) * dy) / L))
            return ((px - ax - u * dx) ** 2 + (py - ay - u * dy) ** 2) ** 0.5
        near = [(t["net"], ref) for (ref, pad), (ctr, net) in pins.items() if pad == "1" and ref.startswith("J")
                for t in drv if t["net"] != net and dist(ctr, t["start"], t["end"]) < 1.0 + 1.025 + t["width"] / 2]
        check(not near, f"rev3 no driver output passes within 1 mm of another SMA's centre pin: {near[:4]}")
        # BOM and CPL tables (audit C2-11): the LCSC number of each part as the generator's tables give it, and the
        # JLCPCB rotation every CPL line gets, from the netlist of this build (no export needed)
        probe = ("import sys, json; sys.argv = ['x', '--rev3']\n"
                 "import ppg10_board_pcb as p\n"
                 "comps, _ = p.read_netlist(sys.stdin.readline().strip())\n"
                 "out = {}\n"
                 "for ref, c in comps.items():\n"
                 "    code = p.lcsc_for(ref, c['value'], c['footprint'])\n"
                 "    if code is None: continue\n"
                 "    off = p.JLC_ROT_LCSC.get(code, p.jlc_rotation(c['footprint'].split(':')[1]))\n"
                 "    out[ref] = [code, (p.PLACE[ref][2] + off) % 360]\n"
                 "print(json.dumps({'parts': out, 'verified': sorted(p.JLC_ROT_VERIFIED)}))\n")
        r = subprocess.run([KPY, "-c", probe], cwd=src, input=os.path.join(pout, base + ".net") + "\n",
                           capture_output=True, text=True)
        check(r.returncode == 0, f"rev3 BOM/CPL probe runs: {r.stderr.strip()[-300:]}")
        if r.returncode == 0:
            bc = json.loads(r.stdout.strip().splitlines()[-1])
            parts, verified = bc["parts"], set(bc["verified"])
            code = lambda ref: parts.get(ref, [None])[0]
            rot = lambda ref: parts.get(ref, [None, None])[1]
            check(code("RN1") == "C9111" and all(code(f"U{u}") == "C55181" for u in range(10, 18))
                  and all(code(f"Q{q}") == "C133304" for q in range(1, 9)),
                  "rev3 BOM: RN1 C9111 (8 x 1k), U10-U17 C55181 (TC4428AEOA713), Q1-Q8 C133304 (J175)")
            # sheet 5.5: no interlock part left in the BOM or CPL, and none of its LCSC codes
            gone = {"J15", "R38", "R39", "C6", "D6", "R86", "U19", "C25", "R84", "R85", "U5", "C7"}
            check(not set(parts) & gone and not {c for c, _ in parts.values()} & {"C2861488", "C2500", "C158012", "C17936"},
                  f"rev3 BOM/CPL sheet 5.5: no interlock part (J15, U5, U19, D6, R38, R39, R84-R86, C6, C7, C25) and no "
                  f"interlock-only LCSC code: {sorted(set(parts) & gone)}")
            check(code("U18") == "C19631721" and code("Q9") == "C15127" and code("Q10") == code("Q11") == "C8545"
                  and all(code(f"D{i}") == "C8598" for i in (3, 5)) and "D4" not in parts and code("RN4") == "C8692"
                  and all(code(f"R{45 + 4 * c + i}") == "C174983" for c in range(8) for i in (0, 1))
                  and code("R77") == "C149504" and code("R81") == "C17560" and code("R79") == "C17673"
                  and code("R78") == code("R80") == "C17520" and code("C30") == "C1744" and code("J18") == "C157991",
                  "rev3 BOM: the post-audit parts (U18 MAX809M, Q9 AO3401A, Q10/Q11 2N7002, D3/D5 B5819W, no D4, RN4 10k, 47R 2010; "
                  "sheet 5.4: R79 4k7 C17673, R78/R80 2k2 C17520, C30 4.7nF C1744, J18 JST XH C157991)")
            # the rev2 draft's audit fixes on rev3 (merge of rev2-10mhz-ref, 2026-09-30), under rev3's references
            r2p = {"RN2": ("C11389", 90), "U20": ("C123302", 180), "U21": ("C7829", 180), "R83": ("C17475", 90),
                   "R87": ("C17604", 0), "R88": ("C17802", 0), "C26": ("C1790", 0), "C27": ("C49678", 0),
                   "C28": ("C1710", 90), "C29": ("C13585", 90), "R41": ("C17556", 90)}
            bad = {k: (parts.get(k), v) for k, v in r2p.items() if tuple(parts.get(k, ())) != v}
            check(not bad and all(code(f"R{k}") == "C17557" for k in range(11, 17)),
                  f"rev3 BOM/CPL: the rev2 draft's audit parts (R83 15k, U20 '1G123, U21 '1G07, RN2 4 x 1k, R11-R16 220R) with their "
                  f"LCSC numbers and checked rotations: {bad}")
            missing = sorted(ref for ref, (c, _) in parts.items() if not c)
            check(not missing, f"rev3 BOM: every JLCPCB-assembled part has an LCSC number: {missing}")
            unchecked = sorted({c for c, _ in parts.values() if c} - verified)
            check(not unchecked, f"rev3 CPL: every LCSC part's rotation was checked against its EasyEDA footprint "
                                 f"(JLC_ROT_VERIFIED): {unchecked}")
            # the folder README says "All 48 lines of the sheet 5.5 JLCPCB BOM": one line per LCSC number (sheet 5.4:
            # 52, less J15 C158012, U5 C2861488, D6 C2500 and R39's 4k7 1206 C17936)
            check(len({c for c, _ in parts.values() if c}) == 48,
                  f"rev3 BOM has 48 LCSC lines, as the folder README says: {len({c for c, _ in parts.values() if c})}")
            # sheet 5.9 (owner, 2026-10-14: "edge mount"): every SMA is the edge-mount jack C496550 at a board edge,
            # pointing out; its EasyEDA footprint points +x at 0 deg like the board's, so the CPL rotation is the
            # board's: 90 on the top edge (J14, J16, J10, J9, J19, J1, J20, J2), 0 on the right edge (J21, J3 .. J24,
            # J6), 270 on the bottom edge (J25, J7, J26, J8)
            edge = {**{j: 90 for j in ("J14", "J16", "J10", "J9", "J19", "J1", "J20", "J2")},
                    **{j: 0 for j in ("J21", "J3", "J22", "J4", "J23", "J5", "J24", "J6")},
                    **{j: 270 for j in ("J25", "J7", "J26", "J8")}}
            check(all(code(j) == "C496550" and rot(j) == r for j, r in edge.items()),
                  f"rev3 sheet 5.9: every SMA (J1-J10, J14, J16, J19-J26) is the edge-mount jack C496550 (BWSMA-KE-P001), "
                  f"assembled by JLCPCB, CPL rotation 90 / 0 / 270 on the top / right / bottom edge: "
                  f"{[(j, parts.get(j), r) for j, r in edge.items() if parts.get(j) != ['C496550', r]]}")
            want = {"J11": 0, "J12": 270, "J13": 270, "J17": 0, "J18": 180, "C30": 0, "RN3": 180, "RN1": 90, "RN4": 90,
                    "U18": 270, "Q9": 180, "U10": 270, "D3": 0}
            check(all(rot(k) == v for k, v in want.items()),
                  f"rev3 CPL rotations of the THT and post-audit parts: {[(k, rot(k), v) for k, v in want.items() if rot(k) != v]}")
        # full and SMT-only order files written from this build (assembly_files, no full export), and
        # each footprint read here on its own: through-hole = the footprint's through-hole attribute or a plated hole
        import csv
        afab = os.path.join(pout, "fab")
        probe = ("import sys, os, json; sys.argv = ['x', '--rev3']\n"
                 "import pcbnew, ppg10_board_pcb as p\n"
                 "net, pcb, fab = [sys.stdin.readline().strip() for _ in range(3)]\n"
                 "comps, _ = p.read_netlist(net)\n"
                 "os.makedirs(fab, exist_ok=True)\n"
                 "smt, solder = p.assembly_files(fab, pcb, comps)\n"
                 "fps = {f.GetReference(): f for f in pcbnew.LoadBoard(pcb).GetFootprints()}\n"
                 "attr = [r for r, f in fps.items() if f.GetAttributes() & pcbnew.FP_THROUGH_HOLE]\n"
                 "pth = [r for r, f in fps.items() if any(q.GetAttribute() == pcbnew.PAD_ATTRIB_PTH for q in f.Pads())]\n"
                 "straddle = [r for r, f in fps.items() if f.GetLayer() == pcbnew.F_Cu and any(q.GetAttribute() == pcbnew.PAD_ATTRIB_SMD and q.IsOnLayer(pcbnew.B_Cu) for q in f.Pads())]\n"
                 "smd = [r for r, f in fps.items() if f.Pads() and all(q.GetAttribute() == pcbnew.PAD_ATTRIB_SMD for q in f.Pads())]\n"
                 "print(json.dumps({'comps': sorted(comps), 'hand': sorted(p.HAND), 'attr': attr, 'pth': pth, 'smd': smd, 'straddle': straddle,\n"
                 "                  'smt': sorted(smt), 'solder': sorted(solder), 'notes': sorted(p.HAND_SOLDER_NOTES)}))\n")
        r = subprocess.run([KPY, "-c", probe], cwd=src, input="\n".join([os.path.join(pout, base + ".net"),
                           os.path.join(pout, base + ".kicad_pcb"), afab]) + "\n", capture_output=True, text=True)
        check(r.returncode == 0, f"rev3 order-file probe (assembly_files) runs: {r.stderr.strip()[-300:]}")
        if r.returncode == 0:
            fpk = json.loads(r.stdout.strip().splitlines()[-1])
            comps, hand = set(fpk["comps"]), set(fpk["hand"])
            tht = comps & (set(fpk["attr"]) | set(fpk["pth"]) | set(fpk["straddle"]))    # hand-soldered at JLCPCB
            def table(tail, col):
                with open(os.path.join(afab, base + tail), newline="") as f:
                    rows = list(csv.DictReader(f))
                refs = [d for row in rows for d in row[col].replace(" ", ",").split(",") if d]
                return rows, refs
            bom_f, bom_f_refs = table("_bom_jlcpcb.csv", "Designator")
            cpl_f, cpl_f_refs = table("_cpl_jlcpcb.csv", "Designator")
            bom_s, bom_s_refs = table("_bom_jlcpcb_smt_only.csv", "Designator")
            cpl_s, cpl_s_refs = table("_cpl_jlcpcb_smt_only.csv", "Designator")
            sol, sol_refs = table("_hand_solder.csv", "Designators")
            check(tht and comps & set(fpk["attr"]) == comps & set(fpk["pth"]),
                  f"rev3 footprints: the through-hole attribute and the plated holes name the same {len(tht)} parts: "
                  f"{sorted(comps & (set(fpk['attr']) ^ set(fpk['pth'])))}")
            check(not (set(bom_s_refs) | set(cpl_s_refs)) & tht,
                  f"rev3 SMT-only order: no through-hole part in the SMT-only BOM or CPL: {sorted((set(bom_s_refs) | set(cpl_s_refs)) & tht)}")
            check(set(bom_s_refs) == set(cpl_s_refs) == set(fpk["smt"]) == (comps - tht - hand)
                  and set(bom_s_refs) <= set(fpk["smd"]),
                  f"rev3 SMT-only order: the SMT-only BOM and CPL list every SMD part (all pads SMD) but the hand-fitted ones: "
                  f"{sorted(set(bom_s_refs) ^ (comps - tht - hand))} {sorted(set(cpl_s_refs) ^ (comps - tht - hand))}")
            check(set(sol_refs) == set(fpk["solder"]) == tht | hand,
                  f"rev3 hand-solder list = the through-hole footprints + HAND (A1): {sorted(set(sol_refs) ^ (tht | hand))}")
            every = bom_s_refs + sol_refs
            check(len(every) == len(set(every)) and set(every) == comps
                  and sorted(bom_f_refs) == sorted(set(bom_s_refs) | (set(sol_refs) - hand)) == sorted(cpl_f_refs),
                  f"rev3 SMT-only + hand-solder cover every part once, and the full JLCPCB BOM/CPL are the SMT-only ones plus "
                  f"the through-hole parts: twice {sorted({d for d in every if every.count(d) > 1})}, missing {sorted(comps - set(every))}")
            fkey = lambda rows: [tuple(row.values()) for row in rows]
            check(set(fkey(bom_s)) <= set(fkey(bom_f)) and set(fkey(cpl_s)) <= set(fkey(cpl_f)),
                  "rev3 SMT-only BOM and CPL lines are the full JLCPCB lines unchanged (same LCSC numbers, positions, rotations)")
            check(all(int(row["Qty"]) == len(row["Designators"].split(",")) for row in sol)
                  and all(row["LCSC Part #"] for row in sol if not set(row["Designators"].split(",")) <= hand)
                  and set(fpk["notes"]) <= set(sol_refs),
                  "rev3 hand-solder list: Qty = designators on each line, an LCSC number on every line but the hand-fitted A1, "
                  "the orientation notes only on parts in the list")
            # each part on the hand-solder list is the part bought in the full order: (LCSC number, comment, footprint)
            # as on its _bom_jlcpcb.csv line (A1 and other HAND parts: as on _bom_full.csv), and as on _bom_full.csv
            full, _ = table("_bom_full.csv", "Designators")
            jlc_line = {d: (row["LCSC Part #"], row["Comment"], row["Footprint"])
                        for row in bom_f for d in row["Designator"].split(",") if d}
            full_line = {d: (row["LCSC"], row["Comment"], row["Footprint"].split(":")[-1])
                         for row in full for d in row["Designators"].split() if d}
            sol_key = lambda row: (row["LCSC Part #"], row["Comment"], row["Footprint"])
            sol_bad = [(d, sol_key(row), jlc_line.get(d), full_line.get(d))
                       for row in sol for d in row["Designators"].split(",") if d
                       if sol_key(row) != full_line.get(d) or (d not in hand and sol_key(row) != jlc_line.get(d))]
            check(sol_refs and not sol_bad,
                  f"rev3 hand-solder list: LCSC number, comment and footprint of each of its {len(sol_refs)} parts as on the "
                  f"JLCPCB BOM (HAND parts: the full BOM) and the full BOM: {sol_bad}")
            print(f"   {name} SMT-only order: {len(bom_s)} SMT-only BOM lines ({len(bom_s_refs)} parts), hand-solder "
                  f"{len(sol)} lines ({len(sol_refs)} parts: {len(tht)} through-hole footprints, of them hand-fitted anyway "
                  f"{sorted(hand & tht)}; other hand-fitted parts {sorted(hand - tht)})")
        print(f"   {name} board routed: {len(res['tracks'])} segments, {len(res['vias'])} vias, {res['stats'].get('time_total')} s; "
              f"DRC {len(errors)} errors, warnings {warns}")

    # VER 2.0 (audit 2026-10-17 A1-03, C3-04, K03): the board the next order is made from gets the same build, DRC, BOM/CPL
    # rotation and order-file checks as rev3 (the rev3-only value checks above are not repeated)
    flag, base, name = ["--ver2"], "ppg10_board_v2", "VER 2.0"
    pout = os.path.join(RUN, "pcb_ver2")
    # style D board folder (2026-10-20): the KiCad project in pout/project/, files named after the stem
    pproj, stem = os.path.join(pout, "project"), "timing-board-ver2.0"
    src = kd if "kd" in globals() and os.path.isfile(os.path.join(kd, base + ".kicad_sch")) else os.path.join(ROOT, "kicad")
    r = subprocess.run([KPY, os.path.join(src, "ppg10_board_pcb.py"), "--out", pout, "--no-export"] + flag,
                       capture_output=True, text=True)
    check(r.returncode == 0, f"ppg10_board_pcb.py {' '.join(flag)} runs: {r.stderr.strip()[-400:]}")
    if r.returncode == 0:
        rep = json.load(open(os.path.join(pproj, stem + "_drc.json")))
        errors = [v for v in rep["violations"] if v["severity"] == "error"]
        warns = sorted({v["type"] for v in rep["violations"] if v["severity"] == "warning"})
        check(not errors, f"{name} DRC: no errors ({[v['description'] for v in errors][:5]})")
        check(not rep["unconnected_items"], f"{name} DRC: every net connected ({len(rep['unconnected_items'])} unconnected)")
        check(not rep["schematic_parity"], f"{name} DRC: the board matches the schematic ({[v['description'] for v in rep['schematic_parity']][:5]})")
        check(warns in ([], ["lib_footprint_mismatch"]), f"{name} DRC warnings only lib_footprint_mismatch (A1: antenna keep-out narrowed): {warns}")
        res = json.load(open(os.path.join(pproj, "router_result.json")))
        check(not res["unrouted"], f"{name} router: every net routed ({res['unrouted']})")
        silk = re.findall(r'\(gr_text "([^"]*)"', open(os.path.join(pproj, stem + ".kicad_pcb"), encoding="utf-8").read())
        check("Pico-PPG Timing Board" in silk and any("VER 2.0" in t for t in silk) and not any("VER 1.1" in t or "rev3" in t for t in silk),
              f"{name} silkscreen title block: Pico-PPG Timing Board, VER 2.0: {[t for t in silk if 'PPG' in t or 'VER' in t]}")
        probe = ("import sys, json; sys.argv = ['x', '--ver2']\n"
                 "import ppg10_board_pcb as p\n"
                 "comps, _ = p.read_netlist(sys.stdin.readline().strip())\n"
                 "out = {}\n"
                 "for ref, c in comps.items():\n"
                 "    if ref.startswith('TP'): continue\n"
                 "    code = p.lcsc_for(ref, c['value'], c['footprint'])\n"
                 "    if code is None: continue\n"
                 "    off = p.JLC_ROT_LCSC.get(code, p.jlc_rotation(c['footprint'].split(':')[1]))\n"
                 "    out[ref] = [code, (p.PLACE[p.v2_refs.V2_FROM_NEW.get(ref, ref)][2] + off) % 360]\n"
                 "print(json.dumps({'parts': out, 'verified': sorted(p.JLC_ROT_VERIFIED)}))\n")
        r = subprocess.run([KPY, "-c", probe], cwd=src, input=os.path.join(pproj, stem + ".net") + "\n",
                           capture_output=True, text=True)
        check(r.returncode == 0, f"{name} BOM/CPL probe runs: {r.stderr.strip()[-300:]}")
        if r.returncode == 0:
            bc = json.loads(r.stdout.strip().splitlines()[-1])
            parts, verified = bc["parts"], set(bc["verified"])
            code = lambda ref: parts.get(ref, [None])[0]
            missing = sorted(ref for ref, (c, _) in parts.items() if not c)
            check(not missing, f"{name} BOM: every JLCPCB-assembled part has an LCSC number: {missing}")
            unchecked = sorted({c for c, _ in parts.values() if c} - verified)
            check(not unchecked, f"{name} CPL: every LCSC part's rotation was checked against its EasyEDA footprint "
                                 f"(JLC_ROT_VERIFIED): {unchecked}")
            check(code("J6") == "C492443" and code("J5") == "C492441" and code("J4") == "C158012" and code("R32") == "C17513"
                  and all(code(f"R{i}") == "C17634" for i in range(1, 11))
                  and not {c for c, _ in parts.values()} & {"C55181", "C371970", "C133304", "C19631721", "C17975", "C174983"},
                  f"{name} BOM: J6 C492443, J5 C492441, J4 C158012, R32 1k, R1-R10 33R; no switch-driver part (TC4428A, LS07, J175, MAX809M, 680R, 47R): "
                  f"{[(r, code(r)) for r in ('J6', 'J5', 'J4', 'R32', 'R1', 'R10')]}")
        import csv
        afab = os.path.join(pout, "fab")
        probe = ("import sys, os, json; sys.argv = ['x', '--ver2']\n"
                 "import pcbnew, ppg10_board_pcb as p\n"
                 "net, pcb, fab = [sys.stdin.readline().strip() for _ in range(3)]\n"
                 "comps, _ = p.read_netlist(net)\n"
                 "os.makedirs(fab, exist_ok=True)\n"
                 "smt, solder = p.assembly_files(fab, pcb, comps)\n"
                 "fps = {f.GetReference(): f for f in pcbnew.LoadBoard(pcb).GetFootprints()}\n"
                 "attr = [r for r, f in fps.items() if f.GetAttributes() & pcbnew.FP_THROUGH_HOLE]\n"
                 "pth = [r for r, f in fps.items() if any(q.GetAttribute() == pcbnew.PAD_ATTRIB_PTH for q in f.Pads())]\n"
                 "straddle = [r for r, f in fps.items() if f.GetLayer() == pcbnew.F_Cu and any(q.GetAttribute() == pcbnew.PAD_ATTRIB_SMD and q.IsOnLayer(pcbnew.B_Cu) for q in f.Pads())]\n"
                 "smd = [r for r, f in fps.items() if f.Pads() and all(q.GetAttribute() == pcbnew.PAD_ATTRIB_SMD for q in f.Pads())]\n"
                 "print(json.dumps({'comps': sorted(r for r in comps if not r.startswith('TP')), 'hand': sorted(p.HAND), 'attr': attr, 'pth': pth, 'smd': smd, 'straddle': straddle,\n"
                 "                  'smt': sorted(smt), 'solder': sorted(solder), 'notes': sorted(p.HAND_SOLDER_NOTES)}))\n")
        r = subprocess.run([KPY, "-c", probe], cwd=src, input="\n".join([os.path.join(pproj, stem + ".net"),
                           os.path.join(pproj, stem + ".kicad_pcb"), afab]) + "\n", capture_output=True, text=True)
        check(r.returncode == 0, f"{name} order-file probe (assembly_files) runs: {r.stderr.strip()[-300:]}")
        if r.returncode == 0:
            fpk = json.loads(r.stdout.strip().splitlines()[-1])
            comps, hand = set(fpk["comps"]), set(fpk["hand"])
            tht = comps & (set(fpk["attr"]) | set(fpk["pth"]) | set(fpk["straddle"]))    # hand-soldered at JLCPCB
            def table(tail, col):
                with open(os.path.join(afab, stem + tail), newline="") as f:
                    rows = list(csv.DictReader(f))
                refs = [d for row in rows for d in row[col].replace(" ", ",").split(",") if d]
                return rows, refs
            bom_f, bom_f_refs = table("_bom-pcba.csv", "Designator")
            cpl_f, cpl_f_refs = table("_cpl-pcba.csv", "Designator")
            bom_s, bom_s_refs = table("_bom-smt.csv", "Designator")
            cpl_s, cpl_s_refs = table("_cpl-smt.csv", "Designator")
            sol, sol_refs = table("_hand-solder.csv", "Designators")
            check(set(fpk["straddle"]) == {"J1", "J2", "J3"} and set(fpk["straddle"]) <= tht,
                  f"{name} the three edge SMAs (J1, J2, J3, C496550) are straddle parts and go to the hand-solder list: {sorted(fpk['straddle'])}")
            check(not (set(bom_s_refs) | set(cpl_s_refs)) & tht,
                  f"{name} SMT-only order: no through-hole or straddle part in the SMT-only BOM or CPL: {sorted((set(bom_s_refs) | set(cpl_s_refs)) & tht)}")
            check(set(bom_s_refs) == set(cpl_s_refs) == set(fpk["smt"]) == (comps - tht - hand)
                  and set(bom_s_refs) <= set(fpk["smd"]),
                  f"{name} SMT-only order: the SMT-only BOM and CPL list every SMD part (all pads SMD) but the hand-fitted ones: "
                  f"{sorted(set(bom_s_refs) ^ (comps - tht - hand))} {sorted(set(cpl_s_refs) ^ (comps - tht - hand))}")
            check(set(sol_refs) == set(fpk["solder"]) == tht | hand,
                  f"{name} hand-solder list = the through-hole and straddle footprints + HAND (A1): {sorted(set(sol_refs) ^ (tht | hand))}")
            every = bom_s_refs + sol_refs
            check(len(every) == len(set(every)) and set(every) == comps
                  and sorted(bom_f_refs) == sorted(set(bom_s_refs) | (set(sol_refs) - hand)) == sorted(cpl_f_refs),
                  f"{name} SMT-only + hand-solder cover every part once, and the full JLCPCB BOM/CPL are the SMT-only ones plus "
                  f"the hand-fitted parts: twice {sorted({d for d in every if every.count(d) > 1})}, missing {sorted(comps - set(every))}")
            check(all(int(row["Qty"]) == len(row["Designators"].split(",")) for row in sol)
                  and all(row["LCSC Part #"] for row in sol if not set(row["Designators"].split(",")) <= hand)
                  and set(fpk["notes"]) <= set(sol_refs),
                  f"{name} hand-solder list: Qty = designators on each line, an LCSC number on every line but the hand-fitted A1, "
                  "the orientation notes only on parts in the list")
            print(f"   {name} SMT-only order: {len(bom_s)} SMT-only BOM lines ({len(bom_s_refs)} parts), hand-solder "
                  f"{len(sol)} lines ({len(sol_refs)} parts: {len(tht)} hand-soldered footprints, of them straddle {sorted(fpk['straddle'])})")
        print(f"   {name} board routed: {len(res['tracks'])} segments, {len(res['vias'])} vias, {res['stats'].get('time_total')} s; "
              f"DRC {len(errors)} errors, warnings {warns}")

# the Driver Board VER 1.0 (this branch; audit 2026-10-17 C3-04, K03): built from its sheet, routed, KiCad DRC with schematic
# parity, every JLCPCB part with an LCSC number and a checked rotation, the 18 straddle SMAs on the hand-solder list
print("== 9. Driver Board VER 1.0: the board rebuilt from its schematic, routed, DRC, order files")
if not os.path.isfile(os.path.join(ROOT, "kicad", "drv_board_pcb.py")) or not os.path.isfile(KPY):
    print("   KiCad's Python or drv_board_pcb.py not present: skipped")
else:
    base, name = "ppg_driver_v1", "driver"
    pout = os.path.join(RUN, "pcb_driver")
    pproj, stem = os.path.join(pout, "project"), "driver-board-ver1.0"   # style D board folder (2026-10-20)
    src = os.path.join(ROOT, "kicad")
    r = subprocess.run([KPY, os.path.join(src, "drv_board_pcb.py"), "--out", pout, "--no-export"], capture_output=True, text=True)
    check(r.returncode == 0, f"drv_board_pcb.py runs: {r.stderr.strip()[-400:]}")
    if r.returncode == 0:
        rep = json.load(open(os.path.join(pproj, stem + "_drc.json")))
        errors = [v for v in rep["violations"] if v["severity"] == "error"]
        warns = sorted({v["type"] for v in rep["violations"] if v["severity"] == "warning"})
        check(not errors, f"{name} DRC: no errors ({[v['description'] for v in errors][:5]})")
        check(not rep["unconnected_items"], f"{name} DRC: every net connected ({len(rep['unconnected_items'])} unconnected)")
        check(not rep["schematic_parity"], f"{name} DRC: the board matches the schematic ({[v['description'] for v in rep['schematic_parity']][:5]})")
        check(not warns, f"{name} DRC: no warnings: {warns}")
        res = json.load(open(os.path.join(pproj, "router_result.json")))
        check(not res["unrouted"], f"{name} router: every net routed ({res['unrouted']})")
        probe = ("import sys, json\n"
                 "import drv_board_pcb as D, ppg10_board_pcb as p\n"
                 "D.setup_module()\n"
                 "comps, _ = p.read_netlist(sys.stdin.readline().strip())\n"
                 "out = {}\n"
                 "for ref, c in comps.items():\n"
                 "    if ref.startswith('TP'): continue\n"
                 "    code = p.lcsc_for(ref, c['value'], c['footprint'])\n"
                 "    if code is None: continue\n"
                 "    off = p.JLC_ROT_LCSC.get(code, p.jlc_rotation(c['footprint'].split(':')[1]))\n"
                 "    out[ref] = [code, (D.PLACE[ref][2] + off) % 360]\n"
                 "print(json.dumps({'parts': out, 'verified': sorted(p.JLC_ROT_VERIFIED)}))\n")
        r = subprocess.run([KPY, "-c", probe], cwd=src, input=os.path.join(pproj, stem + ".net") + "\n", capture_output=True, text=True)
        check(r.returncode == 0, f"{name} BOM/CPL probe runs: {r.stderr.strip()[-300:]}")
        if r.returncode == 0:
            bc = json.loads(r.stdout.strip().splitlines()[-1])
            parts, verified = bc["parts"], set(bc["verified"])
            code = lambda ref: parts.get(ref, [None])[0]
            missing = sorted(ref for ref, (c, _) in parts.items() if not c)
            check(not missing, f"{name} BOM: every JLCPCB-assembled part has an LCSC number: {missing}")
            unchecked = sorted({c for c, _ in parts.values() if c} - verified)
            check(not unchecked, f"{name} CPL: every LCSC part's rotation was checked against its EasyEDA footprint (JLC_ROT_VERIFIED): {unchecked}")
            check(code("J1") == "C492443" and code("J2") == "C492441" and code("J3") == "C157991" and code("U12") == "C19631721"
                  and all(code(f"R{i}") == "C17513" for i in range(1, 10)) and all(code(f"U{u}") == "C55181" for u in range(3, 12))
                  and all(code(f"J{j}") == "C496550" for j in range(4, 22)) and code("U1") == code("U2") == "C371970",
                  f"{name} BOM: J1 C492443, J2 C492441, J3 C157991, R1-R9 1k C17513, U1/U2 C371970, U3-U11 C55181, U12 C19631721, "
                  f"J4-J21 C496550: {[(r, code(r)) for r in ('J1', 'J2', 'J3', 'R1', 'U1', 'U3', 'U12', 'J4')]}")
        import csv
        afab = os.path.join(pout, "fab")
        probe = ("import sys, os, json\n"
                 "import pcbnew, drv_board_pcb as D, ppg10_board_pcb as p\n"
                 "D.setup_module()\n"
                 "net, pcb, fab = [sys.stdin.readline().strip() for _ in range(3)]\n"
                 "comps, _ = p.read_netlist(net)\n"
                 "os.makedirs(fab, exist_ok=True)\n"
                 "smt, solder = p.assembly_files(fab, pcb, comps)\n"
                 "fps = {f.GetReference(): f for f in pcbnew.LoadBoard(pcb).GetFootprints()}\n"
                 "attr = [r for r, f in fps.items() if f.GetAttributes() & pcbnew.FP_THROUGH_HOLE]\n"
                 "pth = [r for r, f in fps.items() if any(q.GetAttribute() == pcbnew.PAD_ATTRIB_PTH for q in f.Pads())]\n"
                 "straddle = [r for r, f in fps.items() if f.GetLayer() == pcbnew.F_Cu and any(q.GetAttribute() == pcbnew.PAD_ATTRIB_SMD and q.IsOnLayer(pcbnew.B_Cu) for q in f.Pads())]\n"
                 "smd = [r for r, f in fps.items() if f.Pads() and all(q.GetAttribute() == pcbnew.PAD_ATTRIB_SMD for q in f.Pads())]\n"
                 "print(json.dumps({'comps': sorted(r for r in comps if not r.startswith('TP')), 'hand': sorted(p.HAND), 'attr': attr, 'pth': pth, 'smd': smd, 'straddle': straddle,\n"
                 "                  'smt': sorted(smt), 'solder': sorted(solder), 'notes': sorted(p.HAND_SOLDER_NOTES)}))\n")
        r = subprocess.run([KPY, "-c", probe], cwd=src, input="\n".join([os.path.join(pproj, stem + ".net"),
                           os.path.join(pproj, stem + ".kicad_pcb"), afab]) + "\n", capture_output=True, text=True)
        check(r.returncode == 0, f"{name} order-file probe (assembly_files) runs: {r.stderr.strip()[-300:]}")
        if r.returncode == 0:
            fpk = json.loads(r.stdout.strip().splitlines()[-1])
            comps, hand = set(fpk["comps"]), set(fpk["hand"])
            tht = comps & (set(fpk["attr"]) | set(fpk["pth"]) | set(fpk["straddle"]))    # hand-soldered at JLCPCB
            def table(tail, col):
                with open(os.path.join(afab, stem + tail), newline="") as f:
                    rows = list(csv.DictReader(f))
                refs = [d for row in rows for d in row[col].replace(" ", ",").split(",") if d]
                return rows, refs
            bom_f, bom_f_refs = table("_bom-pcba.csv", "Designator")
            cpl_f, cpl_f_refs = table("_cpl-pcba.csv", "Designator")
            bom_s, bom_s_refs = table("_bom-smt.csv", "Designator")
            cpl_s, cpl_s_refs = table("_cpl-smt.csv", "Designator")
            sol, sol_refs = table("_hand-solder.csv", "Designators")
            check(set(fpk["straddle"]) == {f"J{j}" for j in range(4, 22)} and set(fpk["straddle"]) <= tht and {"J1", "J2", "J3"} <= tht,
                  f"{name} the 18 edge SMAs (J4-J21, C496550) are straddle parts and go to the hand-solder list with J1-J3: {sorted(tht)}")
            check(not (set(bom_s_refs) | set(cpl_s_refs)) & tht,
                  f"{name} SMT-only order: no through-hole or straddle part in the SMT-only BOM or CPL: {sorted((set(bom_s_refs) | set(cpl_s_refs)) & tht)}")
            check(set(bom_s_refs) == set(cpl_s_refs) == set(fpk["smt"]) == (comps - tht - hand) and set(bom_s_refs) <= set(fpk["smd"]),
                  f"{name} SMT-only order: the SMT-only BOM and CPL list every SMD part but the hand-fitted ones: "
                  f"{sorted(set(bom_s_refs) ^ (comps - tht - hand))} {sorted(set(cpl_s_refs) ^ (comps - tht - hand))}")
            check(set(sol_refs) == set(fpk["solder"]) == tht | hand,
                  f"{name} hand-solder list = the through-hole and straddle footprints: {sorted(set(sol_refs) ^ (tht | hand))}")
            every = bom_s_refs + sol_refs
            check(len(every) == len(set(every)) and set(every) == comps
                  and sorted(bom_f_refs) == sorted(set(bom_s_refs) | (set(sol_refs) - hand)) == sorted(cpl_f_refs),
                  f"{name} SMT-only + hand-solder cover every part once, and the full JLCPCB BOM/CPL are the SMT-only ones plus the "
                  f"hand-fitted parts: twice {sorted({d for d in every if every.count(d) > 1})}, missing {sorted(comps - set(every))}")
            check(all(int(row["Qty"]) == len(row["Designators"].split(",")) for row in sol) and all(row["LCSC Part #"] for row in sol)
                  and set(fpk["notes"]) <= set(sol_refs),
                  f"{name} hand-solder list: Qty = designators on each line, an LCSC number on every line, the orientation notes only on parts in the list")
            print(f"   {name} SMT-only order: {len(bom_s)} SMT-only BOM lines ({len(bom_s_refs)} parts), hand-solder {len(sol)} lines "
                  f"({len(sol_refs)} parts: {len(tht)} hand-soldered footprints, of them straddle {len(fpk['straddle'])})")
        print(f"   {name} board routed: {len(res['tracks'])} segments, {len(res['vias'])} vias, {res['stats'].get('time_total')} s; "
              f"DRC {len(errors)} errors, warnings {warns}")

print(f"\n{check.summary()}")
sys.exit(1 if check.failed else 0)
