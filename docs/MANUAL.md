# Pico-PPG-Software (formerly PPG-10) Manual — how the code of the PICO NMR Pulse Programmer works and what it can do

This manual explains the programs that make up the PICO NMR Pulse Programmer, how a program you type in the GUI
turns into TTL edges on the SN74ACT244 outputs (on the timing board VER 1.1 J1–J8 are switch-driver outputs at 0 V / −VSW,
not TTL), and every command the timing Pico understands. `README.md` covers
wiring, installation and the bench checks; `GETTING_STARTED.md` is the step-by-step path; this document covers the
software, and it is the one home of the reference tables (file list, protocols, limits, tests).
`docs/CODE_MANUAL.pdf` lists every module, class and function of the PC-side code.

Contents

1. [The system in one picture](#1-the-system-in-one-picture)
2. [From a table in the GUI to an edge on a pin](#2-from-a-table-in-the-gui-to-an-edge-on-a-pin)
3. [`ppg_core.py` — outputs, model, compiler, link, config](#3-ppg_corepy--outputs-model-compiler-link-config)
4. [`firmware/main.py` — the Pico side](#4-firmwaremainpy--the-pico-side)
5. [`pico_ppg_software.py` — the window](#5-pico_ppg_softwarepy--the-window)
6. [Command reference](#6-command-reference)
7. [The setup file (JSON)](#7-the-setup-file-json)
8. [Limits and timing numbers](#8-limits-and-timing-numbers)
9. [Troubleshooting](#9-troubleshooting)
10. [The test suite](#10-the-test-suite)
11. [Changing things](#11-changing-things)

---

## 1. The system in one picture

```
 Raspberry Pi 3B (or a Mac / PC)        timing Pico 2 (RP2350)                           spectrometer
 ┌───────────────────────┐ USB serial ┌──────────────────────────────────────┐ GP0..15 ┌──────────────┐
 │ pico_ppg_software.py (Qt GUI)  │ ─────────► │ firmware/main.py (MicroPython)       │ ──────► │ 2 x 74ACT244 │──► 0°, 90°, 180°, 270°, TX, RX,
 │   ppg_core.py         │  commands  │   command handler ─► RAM buffer      │         │ (5 V TTL)    │    FIX, VAR, TRIG, AUX (SMA J1..J10;
 │                       │            │                                      │         │              │    VER 1.1: J1..J8 via the -VSW driver)
 │   hp8656b.py ─► GPIB  │ ◄───────── │   DMA ─► PIO state machine ─► pins   │ GP16 ─► │ OE (all 4)   │──► Att 1, 2, 4, 5, 10, 20 dB (J12)
 │   dsox.py ─► USB scope│ OK / ERR / │   DONE, FAULT, LEDs                  │ GP17 ◄──┼──────────────┼─── trigger in (J14)
 └───────────────────────┘ DONE/FAULT └──────────────────────────────────────┘
```

| File | Runs on | Job |
|---|---|---|
| `pico_ppg_software.py` | PC | (`ppg10_qt.py` until 2026-10-21) The window (Qt): the Pico 2 and HP 8656B panels at the top with the Status panel beside them, the Pulse sequence, Experiment, Scope / Data and Manual tabs, the timing diagram, the log. |
| `ppg_core.py` | PC | Everything that is not a widget: the outputs, the data model, the compiler, `PicoLink` (the timing Pico's link) and `Config` (`~/.pico-ppg-software/config.json`). Scripts can import it without Qt. |
| `transport.py` | PC | `SerialTransport` (pyserial, opened for exclusive use) and `SpiTransport` (spidev): the byte stream `PicoLink` reads and writes. `open_transport(spec)` builds one from a config entry. |
| `spi_frame.py`, `firmware/spi_frame.py` | PC + Pico | Framing of the SPI link (section 6.5). The two copies must stay byte-identical; `tests/test_all.py` checks that they are. |
| `hp8656b.py` | PC | HP 8656B signal generator (frequency, level, RF on/off) through a Prologix-type serial or a VISA USB-GPIB adapter, or an NI GPIB-USB-HS straight over USB (through `ni_usb_hs.py`). |
| `ni_usb_hs.py` | PC | Userspace driver for the NI GPIB-USB-HS on pyusb + libusb, with no NI software: a port of the Linux kernel's `ni_usb_gpib` driver (linux-gpib). **GPL-2.0-only** (SPDX header), the only file here under that licence. `hp8656b.py` uses it for the `ni_usb` adapter type. |
| `dsox.py` | PC | Keysight DSOX2002A over USB-TMC (pyvisa): settings, arming, waveform fetch, CSV; `FakeScope` answers the same SCPI for the tests. |
| `ltc20.py` | PC | Conductus LTC-20 cryogenic temperature controller (same commands as its successor, the Neocera LTC-21) on the HP 8656B's GPIB bus, through that driver's adapter (`HP8656B.bus_query` / `bus_write`): reading, set point (read back, CONTROL mode), heater, state, front panel released at Disconnect. `FakeLTC20` stands in for it in the tests. Manual: `PICO_PPG/software/instruments-2026-10-01/manuals/Neocera_LTC-21_Users_Manual_3000-140.pdf`, Appendix A. |
| `firmware/main.py` | timing Pico 2 | Receives state words, stores them in RAM and plays them with the RP2350's PIO and DMA, so timing never depends on Python. |
| `firmware/spi_link.py` | timing Pico 2 | SPI slave (PIO + DMA) with the same `poll / readline / write / flush` interface as the USB link. Not yet run on silicon. |
| `pi/` | Raspberry Pi | `setup.sh`, `find_picos.py` (the udev rule that names the timing Pico `/dev/pico-ppg-timing`), the desktop launcher `pico-ppg-software.desktop`, and the MicroPython UF2 for the Pico 2. |
| `kicad/` | — | The timing board's schematic generator (`ppg10_board_sch.py`: rev1 as built and the VER 1.1 draft, with the shared `schlib.py` and `kicadgen.py`), the VER 1.1 PCB generator `ppg10_board_pcb.py` with its router `pcb_router.py` and the router's tests `test_pcb_router.py`, the VER 1.1 drag-and-drop layout editor `board_edit.py` (with `board_geom.py`, which dumps a generated board for it; its saved moves go to `kicad/rev3_layout_edits.json`, which `ppg10_board_pcb.py` applies on top of its own placement, or to the file that `$PPG_LAYOUT_EDITS` names), `check_netlist.py`, the intended-net lists (`*_nets_expected.json`), and the generated sheets, renders and netlists (section 11). |
| `tests/` | PC | `test_all.py` (firmware emulator, compiler, drivers, links), `test_qt.py` (the GUI, headless, both Qt bindings), `support.py` (their shared plumbing), `fw_host.py` (runs a firmware file on emulated hardware), `spi_emu.py` (PIO / DMA model for the SPI slave), `mpy_spi_check.py` (the SPI framing's self-test under MicroPython, section 10), `test_bench.py` (the bench kit, section 10), `mocks/` (MicroPython modules). |
| `bench/` | PC | The bench pulse-verification kit, procedure in `bench/BENCH_TEST.md`: ten test programs (`setups/`, one file per capture), one Experiment list per probe position (`experiments/`), `cases.py` (the programs, positions and scope settings; writes both folders), `bench_gui.py` (the GUI for one bench session, on a copy of its configuration with the Scope tab set up), `pulse_check.py` (analyses the scope CSVs and concludes PASS / FAIL / INCOMPLETE; `--levels` is the quick level check), `simulate_capture.py` (scope-like captures from the emulated firmware, with fault injection), `gui_rehearsal.py` (the whole procedure in the real GUI, offscreen, with an emulated Pico and a simulated scope), `benchlib.py` (shared code), `criteria.json` (the limits) and `example_report/` (the report of a simulated session in which every pulse is good). |
| `docs/` | — | `CODE_MANUAL.pdf` (every PC-side function), `chip_selection.pdf` (the logic parts), and `src/` with their LaTeX sources and `doc_tables.py`, which keeps the tables of this manual in step with the code. |
| `legacy/` | — | Earlier versions, kept for reference: `ppg10_gui_tk.py` (the old tkinter GUI), dated backups, and `pre_review_2026-09-27/` (every file as it was before the 2026-09-27 review). |

**What goes in git.** The repository is for the code: the Python files, `firmware/`, `pi/setup.sh`,
`pi/find_picos.py`, `pi/pico-ppg-software.desktop`, `tests/`, the Markdown docs and the screenshots. In `kicad/`, `.gitignore`
lets in only the generator scripts and the intended-net lists (`kicad/*.py`, `kicad/*_nets_expected.json`). The
generated schematics, their PDF/SVG/PNG renders and exported netlists, `docs/` (with `docs/src`: the LaTeX sources,
`gen_api.py`, `doc_tables.py`, `build.py`), `legacy/`, PDFs and the UF2 are left out on purpose and ship in the
package zip; rebuild the KiCad files with the generators (section 11).

The division of labour is the important design decision. **The PC does all the thinking; the Pico does none.**
The GUI compiles a program into a flat list of "hold this pattern for this many clocks" words. The Pico's only jobs
are to store the list, stream it through hardware and count passes. That is why every edge lands on a 6.667 ns
grid regardless of what Python is doing at the time.

---

## 2. From a table in the GUI to an edge on a pin

1. **You edit a field.** Every entry and checkbox of the program tabs is bound to `MainWindow.on_edit`. It waits
   250 ms after the last keystroke, then calls `MainWindow.recompile`.
2. **The GUI builds a `Setup`.** `MainWindow.get_setup()` reads every widget into a `core.Setup` object: which program
   tab is active (`mode`), each tab's period, scans, trigger and settings, the ten Manual rows and the sequence steps.
3. **The compiler runs.** `core.compile_setup(setup, fsys, max_words)` produces a `Compiled` object: either a list
   of errors, or a list of 32-bit **state words** plus everything the diagram needs. The GUI compiles with the
   connected Pico's clock and memory.
4. **The diagram redraws** from `Compiled.scan_pulses`, and the line above it shows the first error or warning.
5. **You press Run (F5).** If the words differ from what was last sent, the GUI uploads them with
   `PicoLink.upload()`: `CLEAR`, then `W` lines carrying 32 hex words each, then `COMMIT n checksum idle`. The Pico
   checks the count and the checksum and replies `OK words=… cycles=…`. The GUI then applies the tab's audio-filter
   and HP 8656B settings, and with the scope on auto-acquire sets it up and arms it. Then `RUN n` goes out, where n
   is the number of passes.
6. **The Pico starts the hardware.** `start()` fills a control list, enables two DMA channels and triggers the first.
   From here on, no Python code touches the timing.
7. **The PIO state machine plays the states.** Each state is two words: it puts the 16-bit pattern on GP0–GP15 and
   counts down the 32-bit hold. When the DMA has delivered the last word of a pass, it chains to the second DMA
   channel, which re-arms it from the control list, so the next pass starts on the very next clock.
8. **When the last pass ends** the DMA chain stops and the state machine runs out of words and stalls. The
   firmware's main loop sees both (section 4.5), puts the idle pattern back on the pins with `halt()` and prints
   `DONE n`. The GUI's poll thread reads the line
   (the GUI asks it every 100 ms), the window shows "finished", and the scope's data is fetched and saved.

The 74ACT244s copy GP0–GP15 to 5 V TTL (VER 1.1 board: GP0–GP7 then go through the on-board switch driver to OUT/
/OUT at 0 V / −VSW). GP16 drives all four output-enable pins directly (VER 1.1: R33 to +5 V with R83 to GND holds them high
whenever GP16 is not driven); the outputs float (Hi-Z, pulse outputs pulled low by RN1/RN2, 10 kΩ on rev1 and 1 kΩ
on VER 1.1, attenuator lines pulled up to +5 V by RN3) until you press the TTL button (`○ TTL OFF` →
`● TTL ON`), which sends `OE 1`. Firmware 3.7 first checks that the board's +5V (J4) is up, which takes about 1 s
(section 4.7); while a run plays TTL ON is greyed out (TTL OFF always works).

---

## 3. `ppg_core.py` — outputs, model, compiler, link, config

### 3.1 The outputs

Everything about an output lives in one place, the `OUTPUTS` tuple of `Output` records:

<!-- generated: outputs (python3 docs/src/doc_tables.py --write) -->
| key | name | GPIO | bit value | buffer pin (input → output) |
|---|---|---|---|---|
| `PH0` | 0° | GP0 | 0x0001 | U1 1A1 (2) → 1Y1 (18) |
| `PH90` | 90° | GP1 | 0x0002 | U1 1A2 (4) → 1Y2 (16) |
| `PH180` | 180° | GP2 | 0x0004 | U1 1A3 (6) → 1Y3 (14) |
| `PH270` | 270° | GP3 | 0x0008 | U1 1A4 (8) → 1Y4 (12) |
| `TX` | TX | GP4 | 0x0010 | U1 2A1 (11) → 2Y1 (9) |
| `RX` | RX | GP5 | 0x0020 | U1 2A2 (13) → 2Y2 (7) |
| `FIX` | FIX | GP6 | 0x0040 | U1 2A3 (15) → 2Y3 (5) |
| `VAR` | VAR | GP7 | 0x0080 | U1 2A4 (17) → 2Y4 (3) |
| `TRIG` | TRIG | GP8 | 0x0100 | U2 1A1 (2) → 1Y1 (18) |
| `AUX` | AUX | GP9 | 0x0200 | U2 1A2 (4) → 1Y2 (16) |
| `ATT1` | Att 1 dB | GP10 | 0x0400 | U2 1A3 (6) → 1Y3 (14) |
| `ATT2` | Att 2 dB | GP11 | 0x0800 | U2 1A4 (8) → 1Y4 (12) |
| `ATT4` | Att 4 dB | GP12 | 0x1000 | U2 2A1 (11) → 2Y1 (9) |
| `ATT5` | Att 5 dB | GP13 | 0x2000 | U2 2A2 (13) → 2Y2 (7) |
| `ATT10` | Att 10 dB | GP14 | 0x4000 | U2 2A3 (15) → 2Y3 (5) |
| `ATT20` | Att 20 dB | GP15 | 0x8000 | U2 2A4 (17) → 2Y4 (3) |
<!-- end generated: outputs -->

FIX and VAR are the transmitter path gates: FIX the fixed path (0 dB, it bypasses the attenuators), VAR the variable
path through them. TRIG is the trigger for the scope or digitiser; AUX is a general-purpose pulse. The six `ATT`
lines drive the TTL control inputs of the transmitter attenuators, a Mini-Circuits ZFAT-124 (1, 2, 4 dB) and
ZFAT-51020 (5, 10, 20 dB): a high line inserts that step, so the total is the sum of the high steps, 0–42 dB in 1 dB
steps (64 combinations, 21 totals reachable two ways, e.g. 5 dB = "5" or "1+4"; the attenuators' insertion loss
comes on top).

Derived from the tuple: `KEYS` (all sixteen keys in GPIO order), `NAME`, `BIT` (key → bit value), `PULSE_OUTPUTS`
(the first ten), `PHASE_KEYS`, `LINE_KEYS` (TX, RX, FIX, VAR, TRIG, AUX), `SEQ_LINE_KEYS` (RX, TRIG, AUX: the
sequence tab's Outputs menu), `ATT_KEYS`, `ATT_DB`, `PHASE_MASK`, `RF_MASK` (phases + TX, used to ask before holding
RF on continuously) and `ATT_MASK`. `ATT_ALL` is the 42 dB combination `"1+2+4+5+10+20"`; it is not a default. Setup
files from before v2.2 used `VAR1`, `VAR2`, `ADC` and `SCOPE`; `LEGACY_KEYS` maps them to VAR, FIX, AUX and TRIG. A
**pattern** is always a 16-bit integer with bit n = GPn: 0x0011 is "0° and TX on", 0xFC00 all six attenuator steps.
The control pins (OE on GP16, trigger on GP17) are the firmware's business (section 4.1).

Attenuator helpers: `parse_atten("1+4")` → bits (also `"0"`, `"none"` and the display form `"5 dB (1+4)"`; a bare
total such as `"9"` is refused, list the steps: `"4+5"`), `atten_db(bits)`, `atten_combo(bits)` → `"1+4"`,
`atten_label(bits)` → `"5 dB (1+4)"`, `atten_combinations()` → all 64 as `(bits, label)` sorted by dB.

**The timing board VER 2.0** (draft, not built; lanes renamed and reordered by the owner on 2026-10-16) has no
on-board switch driver: its gate lanes leave as 0/5 V TTL on two box headers for a separate driver board, J6 TX GATES
2x08 (0°, 90°, 180°, 270°, MIX, TX1, TX2) and J5 RX GATES 2x03 (RX1, RX2). GP0–GP3, GP8 and GP10–GP15 are as above;
GP4–GP9 carry other lanes (same buffer pins per GP):

| key | GPIO | bit value | job | rev1 / VER 1.1 lane on that pin |
|---|---|---|---|---|
| `MIX` | GP4 | 0x0010 | opens `tx_lead` before every RF pulse and closes `tx_lag` after it, as TX does | TX |
| `TX1` | GP5 | 0x0020 | comes on with every RF pulse of the Pulse-sequence tab by itself, for the pulse's own length (since 2026-12-22: it is the transmit board's TXON, and without it no RF leaves that board); can also be turned on per step; counts as transmit in the checks (RX1 open while it is on is warned; a static TX1 asks the CW-RF question) | RX |
| `TX2` | GP6 | 0x0040 | turned on per step; general-purpose, no checks | FIX |
| `RX1` | GP7 | 0x0080 | the receiver gate, as RX: turned on per step, with the receiver warnings | VAR |
| `TRIG` | GP8 | 0x0100 | as before | TRIG |
| `RX2` | GP9 | 0x0200 | general-purpose, as AUX | AUX |

The firmware plays bit n on GPn whatever the board, so only the GUI and the compiler need to know which board it is.
`BOARDS` holds one `Board` per lane map: `"rev1"` (the rev1 and VER 1.1 boards, `OUTPUTS_REV1`, the default) and
`"ver2"` (`OUTPUTS_VER2`), each naming its tx gate (TX / MIX), its path gates (FIX, VAR / none), its step lines, its
receiver and transmit lines for the warnings, and `aliases` (names from the other board or earlier versions → the
lane with that job: RX ↔ RX1, AUX ↔ RX2, TX ↔ MIX). `use_board(key)` makes one the board in use: `OUTPUTS`,
`PULSE_OUTPUTS`, `KEYS`, `NAME`, `BIT`, `LINE_KEYS`, `SEQ_LINE_KEYS` (VER 2.0: TX1, TX2, RX1, TRIG, RX2),
`LEGACY_KEYS` and `RF_MASK` (VER 2.0: the phases, MIX and TX1) follow it, and so does every compile. One board per
process: the GUI picks it at start (section 5.2c1). VER 2.0 has no FIX / VAR path gates, so every RF pulse, 0 dB
too, passes the attenuators (section 3.4a).

### 3.2 Times and counts

`parse_time(text)` accepts a number with an optional unit: `5` (µs is the default), `2.5us`, `120 ns`, `3 ms`,
`1 s`, `2 min`, `1e-3 s`, and both µ and μ for micro. A bare `m` is refused because it could mean ms or min. A value
longer than 24 h (`MAX_TIME_S`, either sign) or too large to be finite (`1e400`) is refused with `'…' is too long
(at most 24 h)`, and `inf` or `nan` are not times at all; that holds for every time field, including the Experiment
pause. `parse_count(text, what, minimum=1, maximum=None)` accepts whole numbers only (`3`, `3.0`, `1e3`; not `2.5`,
`inf`, `3x`). `fmt_time(seconds)` prints a time with the most sensible unit.

Every time is converted to whole system clocks with `round(t · fsys)`. When the rounding changes the value by more
than one part in a million, the compiler records a **note** such as `VAR delay: 1.23 µs -> 184 clocks =
1.2266667 µs`, which the GUI prints when it uploads. At 150 MHz, multiples of 20 ns are exact.

### 3.3 The data model

Three small dataclasses hold a program exactly as you typed it, as strings, so that `10us` stays `10us` when saved.
Their defaults:

<!-- generated: model (python3 docs/src/doc_tables.py --write) -->
```python
ManualChannel(enabled=False, delay="0", width="1us", count="1", interval="10us")
Step(label="", after="prev", edge="end", delay="0us", duration="10us", phase="0", atten="0", tx_lead="0us",
     tx_lag="0us", path_lead="0us", path_lag="0us", on=[], loop_from="", loop_times="", loop_gap="")
Setup(mode="manual", period="3 s", period_manual="3 s", scans="4096", scans_manual="1", trigger="internal",
      trigger_manual="internal", manual=[ManualChannel() x 10], att_manual="0", att_lead="0", att_idle="0",
      att_idle_manual="0", steps=[Step(label="step 1", after="START")],
      siggen={"frequency_mhz": "17.5", "level_dbm": "0", "rf_on": False},
      siggen_manual={"frequency_mhz": "17.5", "level_dbm": "0", "rf_on": False},
      audio={"i": "10k", "q": "10k", "link": True}, audio_manual={"i": "10k", "q": "10k", "link": True},
      scope={})
```
<!-- end generated: model -->

**Settings that belong to a tab.** Period, scans, trigger, idle attenuation, HP 8656B frequency / level (`siggen`)
and audio-filter corners (`audio`) exist once per program tab: the plain name belongs to the Pulse sequence tab and
`<name>_manual` to the Manual tab (`_TAB_FIELDS` lists them; also `rx_att`, and `temp`, the tab's LTC-20 set point and
tolerance and hold as `{"setpoint_k": "77.5", "tolerance_k": "0.1", "hold": "10"}`, empty by default).
`Setup.tab(name, mode=None)` returns the active (or
named) tab's value; `tab_period()`, `tab_scans()`, `tab_trigger()`, `tab_att_idle()`, `tab_siggen()` and
`tab_audio()` are shorthands. A file without the `_manual` variants gives the shared value to both tabs. `att_lead`
is the Pulse sequence tab's only; `att_manual` is the Manual tab's scan-wide attenuation. `audio` holds the
demodulator filter corners of channels I and Q as `1k`, `3k`, `10k`, `30k`, `100k` (`AUDIO_POSITIONS` maps them to
mux addresses 0–4 and resistors; `audio_byte(i, q)` builds the shift-register byte, `audio_decode(byte)` reads one
back). `siggen` holds the tab's HP 8656B frequency and level, which opening a file restores. `temp_target(mode)` is
the tab's temperature as `(K, hold s, tolerance K or None)` or None (`parse_temperature`, `parse_tolerance`,
`parse_hold`: a bare hold is minutes); `ExperimentItem` has `tolerance` too (`tolerance_k()`); a setup
with no temperature in either tab is written without the `temp` keys, as before them. Files saved before
2026-10-01 also hold an `interlock` object (the reset mode of the interlock, since removed); `from_json` ignores it like
any unknown key, and the next save leaves it out.

**A `Step` is one pulse.** `after` names the pulse it is timed from (`START` = the beginning of the scan, `prev` =
the pulse played before it, or a step number), `edge` says whether the delay counts from that pulse's `end` or
`start`, and `delay` is the time from that edge to the start of this pulse. `phase` makes it an RF pulse.
**The default phase is `"0"`** (since 2026-10-07, like a new row in the GUI): a script or hand-written step without
`phase` is a 0° RF pulse, with TX and a path gate around it. Write `phase="-"` (`"phase": "-"` in a file) on every
step that is not RF: an acquisition window, an RX, TRIG or AUX pulse, a wait. `atten` is
the attenuator setting of an RF pulse: `"1+4"`, `"0"` for no step (the FIX path), or `""` = keep the level of the RF
pulse before it. **The default is `"0"`, not keep**: a script or hand-written step without `atten` asks for 0 dB,
so write `"atten": ""` on every RF pulse that should keep the previous level. A step without a phase never switches
the attenuators, whatever its `atten` says (section 3.4a). `tx_lead`/`tx_lag` and `path_lead`/`path_lag` are the
pulse's own TX and FIX/VAR gate trims; all four default to 0. `on` lists the step's RX / TRIG / AUX outputs
(`SEQ_LINE_KEYS`, the GUI's Outputs menu); TX, FIX and VAR in it are ignored. `loop_from` / `loop_times` make a
loop (section 3.4, step 3), and `loop_gap` (*Gap* in the GUI) is the delay the loop's first step uses in repeats
2..N instead of its own Delay (`""` = Delay; used only when `loop_times` is more than 1).

**Idle attenuation.** `att_idle` (and `att_idle_manual`) is the setting between scans, during a trigger wait and
when stopped. The default is **0 dB** (the owner's choice), not 42 dB; the RN3 pull-ups give 42 dB only while the
board is powered and its outputs are disabled; with the board unpowered the attenuators are not held (README, Outputs
and wiring). `att_manual` and `att_lead` default to 0 (0 dB, and no lead: set the lead to at least the ZFATs' 15 µs
switching time; the compiler warns while it is shorter and a program changes the attenuation).

**Saving and opening.** `Setup.to_json()` and `Setup.from_json(text, notes=None)` are the Save / Open behind the
GUI (section 7). `from_json` ignores unknown keys, fills missing ones with defaults and converts each value to its
field's type; a file it cannot understand raises `ValueError` naming the field (an unknown `mode`, `null` or a list
in a text field, `"enabled": "maybe"`). `notes`, when given, receives load-time notes: `step_on_notes(steps)` names
steps whose `on` list holds TX / FIX / VAR (set by earlier versions) or names that are no sequence outputs; those
entries are ignored and dropped at the next save.

**Scope settings.** `scope` holds the Scope / Data tab's acquisition settings saved with the program: the keys of
`dsox.DEFAULT_SETTINGS` (`ch1`, `ch2`, `chN_scale`, `chN_offset`, `coupling`, `timebase`, `delay`, `trig_source`,
`trig_slope`, `trig_level`, `acq_type`, `acq_count`, `points`). There is one for both program tabs, not a
`scope_manual` twin, since the window has one Scope tab and a Run of either tab arms it the same way. `{}` (the
default) means none: `to_json` leaves the key out, so such a setup is written exactly as before, and the GUI leaves its
Scope tab alone. `from_json` keeps plain values (text, numbers, true / false) as they are and never fails on them: a
`scope` that is not an object, or a list, object or null value in it, is left out with a note. The GUI checks each
value as the tab checks a typed one (section 5.2e).

**Experiments.** `Experiment(items, settle="1 s", t_band="0.1")` and `ExperimentItem(path, repeat="1", enabled=True,
temperature="", equilibrate="")` describe the Experiment tab's list (`.exp.json`, same `to_json` / `from_json` pair).
`settle` is the pause after a program has finished; a bare number there is seconds. `ExperimentItem.times()` is
`repeat` as a whole number ≥ 1, `setpoint_k()` the temperature in K (None when empty), `hold_s()` the equilibrate time
in seconds (a bare number is minutes, empty is 0), `Experiment.band_k()` the tolerance in K.
`Experiment.from_json(text, folder)` finds a relative row path beside the list in `folder` first, else relative to the
working folder (`resolve_row_path`); `to_json(folder)` writes a file in that folder or below it relative to it, with `/`
(`relative_row_path`); without `folder` both keep the paths as written. A row's `path` may name
another experiment list: `is_experiment_list(path)` tells (a JSON object with `"items"`), `expand_list(path)` gives its
enabled rows as `[(setup path, repeat)]`, relative paths found from the list's own folder by the same rule; one level
only, and its rows may not set a temperature (that belongs to the outer row).
`check_experiment_item(setup, fsys, max_words, repeat=None)` compiles a setup as the Experiment tab will run it and
returns `(Compiled, error or None)`; it refuses Scans = 0, and with `repeat` it checks the Repeat text too.

### 3.4 The compiler

`compile_setup(setup, fsys=150_000_000, max_words=32768)` dispatches on `setup.mode`. It **never raises**: an unknown
mode gives `Unknown mode …`, and an unexpected exception inside comes back as `Internal compiler error (…): please
report this program`. All checks are collected rather than raised: the result carries `errors` (the program cannot
run), `warnings` (it can, but look at this) and `notes` (rounding). There is no minimum period and no TX duty check:
both went with the interlock on 2026-10-01, so the sample's and the amplifier's limits are the operator's to keep.

**`compile_manual`** — the Manual tab.

1. For each enabled output: delay, width, count, interval in clocks. Refused: a width below 5 clocks, an interval
   not longer than the width, a field that is not a time, and more pulses than the buffer can hold (n pulses need
   2n − 1 states; checked before any pulse list is built).
2. Pulses of that output are `[(d + k·iv, d + k·iv + w) for k in range(n)]`. The scan attenuation `att_manual` is
   held from t = 0 to the end of the last pulse. When it differs from `att_idle_manual`, a phase pulse overlapping VAR
   that starts before the larger of `att_lead` and 15 µs (the ZFAT maximum switching time) is warned: the attenuators are still settling.
3. `_sweep` puts all rising and falling edges in one list, sorts them and emits a **state** `(pattern, duration)`
   each time the pattern changes. Edges at the same instant switch in the same clock, and an edge inside an output
   that stays on (overlapping pulses of one output are reference-counted) makes no state.

**`compile_steps`** — the Pulse sequence tab, as a chain of helpers; one that meets an error that makes the rest
pointless raises `_Abort`, and the errors come back with an empty scan.

1. `_parse_steps`: each row in clocks (`_ParsedStep`: duration, delay, phase list, reference, edge, RX/TRIG/AUX bits,
   attenuator bits or None for keep, the four trims, the Gap in clocks or None). A bad row adds an error naming the
   field and step, so one typo
   does not hide the rest. `"0 180"` gives a two-entry phase list, which makes the cycle.
2. `_tx_settings`: the attenuator lead and the idle attenuation.
3. `_play_order`: `_loops` reads `loop_from` / `loop_times` into blocks (nested or separate, never overlapping,
   never pointing forwards; an empty `loop_from` is the step itself, which is all the GUI's *× times* column sets);
   `_expand` unrolls them, outermost first, up to `max_words` steps, and records for each pulse played whether it
   uses its loop's Gap: the block's first step in repeats 2..N, when the last step of the block has `loop_gap` set.
4. `_place`: every pulse instance in play order: start = (end or start of its reference) + delay (the Gap instead,
   where step 3 says so). `prev` is the
   instance played just before; a step number is that step's most recent play; `START` is the scan start, or, when a
   loop repeats the step, the end of the previous pulse, so a looped block chains. A pulse that would start before
   the one played before it is an error.
5. `_att_levels`, `_att_conflicts`, `_att_pulses`: the attenuator plan and the path check (section 3.4a).
6. `_phase_cycle`: K is the least common multiple of the phase-list lengths, at most 64.
7. `_phase_scans`: for each of the K scans, every pulse contributes its RX/TRIG/AUX bits; an RF pulse adds its phase
   gate for that scan, TX from `tx_lead` before to `tx_lag` after it, and its path gate, FIX when the level in effect
   at its start is 0 dB and VAR otherwise, from `path_lead` before to `path_lag` after it. Gates that would open before
   t = 0 open at 0 (one warning). Once the states built pass the budget, the remaining scans are skipped.
8. `_finish`, then `_att_tail` (below).

**`_finish`** — common to both.

1. The period (the active tab's) is converted to clocks. A negative one is refused; nothing else sets a lower limit
   (section 8). Scans must be a whole number from 0 (until Stop) to 2³¹ − 1. For an internal start the scan length
   is the period, and a program longer than the period minus 5 clocks is an error. For an external trigger the scan
   length is the larger of the period and the program, and the period acts as a hold-off: a trigger is taken only once
   it has ended, so one that comes exactly one hold-off after the last is missed (a note says so); keep the hold-off
   at least 1 µs shorter than the trigger period.
2. An **idle tail** with the idle attenuator pattern (every other output low) fills each scan up to its length.
3. A state shorter than 5 clocks (33.3 ns) is an error, reported with its time: edges on different outputs must
   coincide exactly or be at least 33.3 ns apart. The first five are listed, then `... and N more edges too close
   together`.
4. The state budget (`max_words / 2`) is checked **before** any word is built, and no words are built once there is
   an error, so an oversized program is refused quickly. Otherwise states become word pairs (pattern, hold − 4); a
   state longer than 2³² − 1 + 4 clocks (28.6 s) is split into equal chunks, and with an external trigger a pair
   `idle pattern, 0` goes in front of each scan: "idle attenuation on the pins, wait for a rising edge on GP17".
5. Warnings: RX on while TX is on; two phase gates on at once; a scan count that is not a whole number of phase
   cycles (rounded up). How long TX is on is not checked.
6. `passes = ceil(scans / K)`: one pass through the buffer is K scans.

`_att_tail` then warns when a repeated scan ends at another level than idle and an RF pulse of the next scan plays at
the idle level before anything switches, with less than the lead time for the attenuators to return (section 3.4a).

### 3.4a Attenuators and transmitter paths

The attenuators sit in the transmit path, so **only RF pulses switch them**:

- **A step without a phase** (a wait, an RX window, TRIG or AUX) keeps whatever is set. A non-zero `atten` on it is
  ignored with the warning `Step N has no RF pulse, so its attenuator setting is not used`, which also names each
  keep step that now plays at another level than the ignored setting would have given (files written before this
  rule relied on it). A `"0"` there, the default, is not warned about.
- **An RF pulse plays at its programmed level**: its own setting; with keep (`""`), the level of the last RF pulse
  before it in play order; before any, the idle setting. So a CPMG train needs the setting on its first RF pulse
  only, with the refocusing pulses on keep.
- **When the level changes**, the six lines switch `att_lead` (default 0: set it to the ZFATs' switching time, 10 µs
  typ., 15 µs max.; the compiler warns while it is shorter) before the pulse starts. A switch that
  would fall before t = 0 happens at 0: `N attenuator setting(s) would switch before the scan starts … the first
  pulse may see the attenuators still settling` (only for a setting that actually changes the level).
- **A switch never touches an earlier RF pulse.** After an attenuated pulse (VAR path) it waits until that pulse's
  gates have closed (its end + the larger of its TX lag and FIX/VAR lag). After a 0 dB pulse (FIX path, which
  bypasses the attenuators) it may come 5 clocks after that pulse has started, since the level at its start decides
  its path. A switch that had to wait but still comes no later than its pulse's start is a warning: `Step N switches
  its attenuators only T before its RF pulse, after the gates of step M's X dB pulse close (lead time L): its start may
  see the attenuators still settling`.
- **A switch that would come after its pulse has started is an error**: an RF pulse at another level starts before
  an earlier attenuated (VAR) pulse's gates have closed, that is less than the larger of that pulse's TX lag and
  FIX/VAR lag after its end, or it overlaps that pulse. The two pulses need not overlap or touch: with trims of 1 µs
  (TX) and 2 µs (FIX/VAR), 1 µs between them is refused and 2 µs compiles (with the late-switch warning above; the
  default trims are 0): `The attenuator change for step N (to X) cannot come before its RF pulse starts at t = …,
  because the RF pulse of step M (Y) keeps its gates open until t = …: delay step N by at least D (D + lead gives
  the attenuators their full lead time), give both the same attenuation, or set step N's Atten to keep`.
- **Only one path may be open while an RF pulse plays.** A 0 dB (FIX) pulse and an attenuated (VAR) pulse need a gap
  of at least the earlier pulse's FIX/VAR lag and at least the later pulse's FIX/VAR lead; otherwise part of one pulse
  would pass through both paths, one at the wrong attenuation. The error names the gap and the trims that would fix
  it: `The attenuator change for step N (to X) puts its RF pulse on the VAR path at t = …, while the RF pulse of step M
  (0 dB (none)) holds the FIX gate open until t = …, so both paths would be open during an RF pulse: delay step N by at
  least D, [shorten step M's FIX/VAR lag …,] give both the same attenuation, or set step N's Atten to keep` (or
  `… opens the FIX gate at t = …, while the RF pulse of step M plays on VAR until …`).
- Up to three such errors are listed, one per step, then `... and K more steps whose RF pulse comes too close to one
  at another attenuation`. The GUI outlines the Atten boxes of the steps named.
- **Between scans** the level returns to idle for the idle tail. When a repeated scan ends at another level and an RF
  pulse of the next scan plays at the idle level before anything switches, and the tail plus that pulse's start is
  shorter than the lead: `The attenuators return to idle (…) only T before the next scan starts, less than the lead
  time L: the RF pulse of step N may see them still settling (lengthen the period or delay that pulse)` (with an
  external trigger: `… only T plus the trigger wait …` and `lengthen the hold-off`). A single scan gets no warning.

In practice: set the attenuation on the first RF pulse of a block and leave the others on keep; leave at least the
lead time plus the gate lag between two RF pulses at different levels; and between a 0 dB and an attenuated pulse
leave at least the FIX/VAR lag of the first and the FIX/VAR lead of the second. `Compiled.att_changes` lists the
switches as `[(time, bits)]`; `_AttPlan.level_at(t)` gives the level in effect at any time.

**On the VER 2.0 board** (section 3.1) there are no path gates and nothing bypasses the attenuators: a 0 dB pulse
plays through them at 0 dB. So a switch waits for every earlier RF pulse's gates to close, 0 dB ones too (its end +
its MIX lag), a 0 dB pulse gets the late-switch and short-lead warnings as an attenuated one does, and the
"only one path" error cannot happen. The step's FIX/VAR lead and lag are not read (a bad value there is no error,
and a file's value is kept for the rev1 board). The rule in short: between two RF pulses at different levels, leave
the lead time plus the first pulse's MIX lag, whatever its level. Example: a 0 dB pulse ending at 25 µs with a 1 µs
MIX lag, then a 10 dB pulse 0.5 µs later, is refused on VER 2.0 (`… the RF pulse of step 1 (0 dB (none)) keeps its
gates open until t = 26 µs …`) and compiles on rev1, where the 0 dB pulse is on FIX.

### 3.4b Errors and warnings at a glance

| message (abridged) | kind | what to do |
|---|---|---|
| `<field>: '…' is not a time …` / `unknown unit …` / `write ms for milliseconds or min for minutes` | error | type a number with ns, us, ms, s or min |
| `'…' is too long (at most 24 h)` | error | any time field: longer than a day, or `1e400` |
| `… must not be negative` · `Period must not be negative (it is …)` | error | |
| `The sequence lasts X but the period is only Y` | error | lengthen the period |
| `Scans must be a whole number >= 0 (0 = run until Stop)` · `Scans must be at most 2147483647 …` | error | |
| `TX: width … is below the minimum 33.33 ns` · `interval (…) must be longer than the width (…)` | error | Manual tab |
| `0°: N pulses need at least M states; the Pico holds 16384 (at most 8192 pulses per output)` | error | Manual tab |
| `Step N: unknown phase '45' …` · `'After' must be START, prev or a step number …` · `edge must be 'end' or 'start' …` | error | |
| `Step N would start … before the pulse played before it …` · `… is timed from step M, which has not played yet …` | error | change After, edge or delay |
| `Loops a-b and c-d overlap …` · `a loop must go back to an earlier step …` · `The loops expand to more than 32768 steps …` | error | |
| `The phase lists make a cycle of K scans (maximum 64)` | error | |
| `The attenuator change for step N … cannot come before its RF pulse starts …` · `… so both paths would be open during an RF pulse …` | error | section 3.4a |
| `Idle attenuation: '9' is not an attenuator combination …` · `Attenuator lead time: …` | error | list the steps, `4+5` |
| `Edges only 6.667 ns apart at t = …` (up to 5, then `... and N more`) | error | make them coincide or 33.3 ns apart |
| `0°: the gate at t = … (…) plays as N clocks once its delays are compensated, under the 20 clocks (133.3 ns) …` | error | gate-delay table in use (section 5.2c1): make the gate at least as long as it says |
| `Gate-delay compensation: N edge(s) came closer than 33.33 ns to another edge and were moved onto it, losing up to X ns …` | warning | the compensation pulled edges of different outputs within 33 ns: they play together; move them 33 ns or more apart for the full correction |
| `-VSW is set to … V but the gate-delay table was measured at … V …` | warning | measure the table again, or set −VSW back (Engineer > System) |
| `0°: the gate at t = … would have to start … before the scan starts …` | warning | it opens at 0, late by that much: start it later |
| `The sequence needs [at least] N states; the Pico holds M` | error | fewer loops, fewer phase-cycle scans, or longer states |
| `Unknown mode …` · `Internal compiler error (…): please report this program` | error | |
| `RX is on while TX is on …` · `Two phase gates are on at the same time …` | warning | |
| `RX1 goes low only 153.3 ns before MIX opens …` · `RX1 goes low just as MIX opens …` · `RX2 is still on when MIX opens …` (rev1: `RX` and `TX`) | warning (GUI) | Combined Rx board (OD-32): its receive gate closes 130–160 ns after the TTL edge, so take RX1 / RX2 low at least 200 ns before the first transmit line or phase gate opens |
| `TRIG goes high together with RX1 …` · `TRIG goes high only 40 ns after RX1 …` | warning (GUI) | the Rx gate opens 30–40 ns after RX1 / RX2 go high: start TRIG at least 50 ns later (a TRIG step timed from the RX step's start, delay 50 ns) |
| `F = 80.02 MHz is within ±50 kHz of 80 MHz: the Rx converter (LO = 160 - F) folds a mirror of the line into the ±100 kHz baseband …` | warning (GUI) | inner mirror zone (OD-11: ±50 / ±33 / ±25 kHz around 80 / 106.667 / 120 MHz; the tab's HP 8656B box turns amber): move F, or use 4-step (0/90/180/270, CYCLOPS) phase cycling with the receiver following it |
| `F = 80.1 MHz is within ±225 kHz of 80 MHz: a mirror of the line reaches the Rx board's J13/J14 outside the ±100 kHz baseband …` | note (GUI) | outer zone (±225 / ±150 / ±113 kHz): information only, the D4 filter removes it |
| `The phase cycle has 4 scans, so 8 scans will run (whole cycles only)` | warning | |
| `Step N: 'Loop to #' is set but '× times' is empty …` (a file or script's `loop_from`) · `Step N: 'Gap' is set but '× times' is empty, so it is not used` · `No step switches any output on` · `No outputs are switched on in the Manual tab` | warning | |
| `Steps …: FIX/VAR lead is shorter than TX lead, so TX opens before the path is selected` | warning | once, for RF steps only |
| `N TX / path gate(s) would open before the scan starts …` | warning | increase the first delay |
| attenuator clamp, late switch, unused setting, idle tail | warning | section 3.4a |
| `The attenuators switch from … to … as each scan starts, but an RF pulse on the VAR path starts … after that …` | warning | Manual tab: delay the RF pulse by the attenuator lead, or set Transmitter Idle to the scan attenuation |
| `VAR delay: 1.23 µs -> 184 clocks = …` · `External trigger: the hold-off is shorter than the sequence …` | note | |

The rows marked *(GUI)* come from the GUI (`rx_board_checks` in `pico_ppg_software.py`, run on every compile of the
two program tabs, from the edges as they leave the pins), not from `ppg_core`: a script that calls `compile_setup` does
not get them. They only warn; Upload and Run go ahead. The limits are `RX_GATE_LEAD`, `RX_GATE_OPEN` and
`MIRROR_ZONES` at the top of that file.

### 3.5 The `Compiled` result

| field | meaning |
|---|---|
| `ok`, `errors`, `warnings`, `notes` | as above; `words` is empty whenever `ok` is False |
| `fsys`, `mode` | the clock compiled for, `"manual"` or `"sequence"` |
| `words` | the list of 32-bit state words, exactly what is uploaded |
| `scan_cycles` | clocks per scan (period, or the hold-off / program length for external trigger) |
| `cycle_len` | K, scans per pass (1 without phase cycling) |
| `scan_states[k]` | scan k as `[(pattern, clocks), …]`, idle tail included |
| `scan_pulses[k]` | scan k as `{key: [(start, end), …]}`, what the diagram draws |
| `active_cycles` | length of the programmed part of the longest scan, before the idle tail |
| `scans`, `passes`, `external` | scans requested (0 = until Stop), passes to send in `RUN`, trigger source |
| `placed` | sequence mode: `[(step index, start, end), …]` in play order, in clocks |
| `att_changes` | sequence mode: `[(time, bits), …]`, when the attenuator level changes within a scan |
| `idle` | the pattern held between scans and when stopped: the idle attenuator bits |
| `pass_cycles`, `states` (properties) | `scan_cycles × cycle_len`; all scans' states in one list |
| `summary()` | the one-line description shown above the diagram |

### 3.6 The state words

```
 word A (pattern):  bits 15..0 = output pattern, bit n = GPn; bits 31..16 unused (0)
 word B (hold):     x = hold − 4 clocks, 32 bits (up to 28.6 s per state)
 the pattern stays on the pins for x + 4 clocks       x = 0 means: pattern on, then wait for the trigger
```

Every state is two FIFO words, always sent as a pair; `COMMIT` refuses an odd word count. Worked example: 0° and TX
on together for 5 µs. Pattern = 0x0001 | 0x0010 = 0x0011; 5 µs = 750 clocks, so x = 746 and the words are
`00000011 000002ea`. A 3 s idle tail is 450 000 000 clocks, which fits one hold word: `00000000 1ad2747c` with the
default 0 dB idle (`0000fc00 1ad2747c` with all six attenuator steps in). Holds above 2³² − 1 + 4 clocks are split
into equal chunks, invisibly.

The +4 is the number of PIO instructions executed per state besides the countdown loop (section 4.2). It lives in
three places that must agree: `OVERHEAD` in `ppg_core.py`, `STATE_OVERHEAD` in `firmware/main.py` (used for the
`cycles=` count), and the literal reference values in `tests/test_all.py`, which keep the check independent. The
test suite fails if the first two disagree with the PIO program.

### 3.7 `PicoLink` — the timing Pico on the PC

`PicoLink(log=None)` speaks the line protocol of section 6.1 over a transport (`transport.py`). Its messages (stale
events, late replies) go to `log`, or by default to the Python logger `ppg_core` at WARNING level (stderr unless
logging is configured).

| call | does |
|---|---|
| `PicoLink.ports()` | `[(device, description, is_pico), …]`, Picos first (USB vendor id 0x2E8A) |
| `open(port)` | port: a serial port name, a transport spec dict or an open transport. Sends `*IDN?`, requires the id `PICO-PPG` (or `PPG10-PICO`, firmware 3.7 and older: `TIMING_IDS`) and `ch=16`, records `fsys` and `max_words` and the parsed reply in `info` (values may contain commas; unknown fields are kept, such as the `intlk=` of firmware 3.1 and 3.2, section 4.7). Events still queued from an earlier connection are not delivered: they are logged and kept in `stale_events` (the last 100). Any failure closes the link again. |
| `close()` | closes the transport; `connected` says whether one is open |
| `cmd(line, timeout=2.0)` | reads what has arrived first (`_drain`: a late `OK`/`ERR` from a command that timed out is dropped and logged and restarts the timeout count, since the Pico is alive; events are kept), sends one line, waits for `OK …` (returns the rest) or `ERR …` (raises `LinkError`); other lines are kept as events. No reply raises `LinkError`; the third command in a row without one (`LOST_AFTER`) raises `LinkLost`, which is also an `OSError`. |
| `poll_events()` | the event lines (`DONE`, `FAULT`, `EVT`) received since the last call, each handed out once; `[]` with no link. It reads what has arrived as `cmd()` does: a late `OK`/`ERR` is logged (`late reply dropped: …`), resets the timeout count and is never handed out, so events are all it returns. A script that writes raw lines to the port (`ser.write`) reads their replies from the log callback |
| `upload(comp, progress=None)` | refuses a program with errors, one compiled for another clock (`compiled for 125 MHz but the Pico runs at 150 MHz`) or one too large; then `CLEAR`, `W` lines of 32 words (`progress(fraction)` is called after each; an exception it raises ends the upload before `COMMIT`, which is how the GUI ends an upload when a `FAULT` comes during it, section 5.8), `COMMIT` (20 s timeout) |
| `run(passes)`, `stop(timeout=2.0)` | `RUN n`, `STOP` |
| `output_enable(on, timeout=2.0)` | `OE 1` / `OE 0` (`OE 1` takes about 1 s from firmware 3.7: the +5V check, section 4.7) |
| `set_static(pattern)`, `set_audio(byte)` | `SET hhhh`, `AUDIO hh` |
| `status(timeout=2.0)` | `STATUS?` parsed into a dict of strings; background polls pass `POLL_TIMEOUT` (0.3 s) |

`cmd()` is synchronous: one command, one reply, in order. The firmware guarantees exactly one reply line per
command (none for `W`), which is what makes this simple scheme safe. The transport: `SerialTransport` opens the port
for exclusive use (`PortBusyError`, an `OSError`, when another program holds it; pyserial 3.0–3.2 has no exclusive
option and opens it plainly); `SpiTransport` is section 6.5.

### 3.8 `Config`

`Config(path=None)` keeps `~/.pico-ppg-software/config.json` (with no path it first copies the PPG-10 `~/.ppg10/config.json` and its `.bak` over, once, when the new file does not exist yet: `adopt_legacy_config`, reported in `adopted_from` / `adopt_error`): the salted SHA-256 hash of the engineer password (default admin),
`fullscreen`, `spi_speed`, `timing_link` (`{"type": "usb", "port": …}` or `{"type": "spi", "bus": …, "device": …}`),
`board` (the timing board's lane map, `"rev1"` or `"ver2"`, default `"rev1"`; section 3.1) and the scope tab's settings. `save()` is atomic: it writes `config.json.tmp`, flushes it to disk and renames it over
the old file, keeping the previous readable file as `config.json.bak`. `load()` reads the file, or its `.bak` when the
file cannot be read; `load_status` is `ok`, `missing`, `restored` or `damaged` (neither readable: defaults in use,
including the default password), with the reason in `load_error`, and an unreadable file is kept as
`config.json.damaged`. A file written before 2026-10-01 loads as it is, less the keys of the removed interlock
(`Config.OBSOLETE`: `min_period_s`, `tx_duty_warn`, `software_sources`, `sensor_link`, `log_dir` and the `user_pw`
hash), which `load()` drops so the next `save()` does not write them back.

---

## 4. `firmware/main.py` — the Pico side

### 4.1 Pins

| GPIO | direction | use |
|---|---|---|
| GP0–GP15 | out | the sixteen outputs, driven by the PIO |
| GP16 | out | `OE_N`: 0 = buffers enabled. Set high before it becomes an output, with an external 10 kΩ pull-up (R33), so the buffers are off from power-up until `OE 1`. GP16 drives the four OE pins directly. VER 1.1: R33 10 kΩ to +5 V with R83 15 kΩ to GND (VER 2.0: R30 / R31), which holds OE_N high also while +3V3 is absent or the Pico is held in reset. Firmware 3.7: at `OE 1` it is released for 1 s to an input with its pull-down, every lane low, and read: high only with +5V up (section 4.7). |
| GP17 | in, pull-down | external trigger; the PIO waits on it |
| GP18, GP19 | out | RUN and FAULT LEDs on rev1 and VER 1.1 (VER 2.0 has none since 2026-10-17: GP18/GP19 reach only J7), USB mode only: RUN is lit while a run plays; FAULT is set up dark and nothing lights it since firmware 3.3 (3.4 likewise). In SPI mode they are MOSI and SCK and are never driven as outputs; on a board that reads VER 2.0 at boot (GP20 low) firmware 3.7 sets them up as inputs and never drives them (J7 may carry an SPI master) |
| GP20 | in | the board-ID strap (firmware 3.6): an input with its pull-up on, read at each `*IDN?`. LOW = the VER 2.0 board (R32, 1 kΩ to GND), reported as `board=ver2`; HIGH = rev1 / VER 1.1 (left open; rev1 brings it out on J15, a spare header), `board=rev1`. Drafts of VER 1.1 sheets 5.6–5.8 had the +5V_DRV status (DRV_STAT, LOW = present) there; sheet 5.9 leaves it open. Up to 3.2 it could read the interlock loop (section 4.7) |
| GP21, GP22, GP26 | out | SER, SRCLK, RCLK of the 74HCT595 that holds the audio-filter mux addresses (`write_audio`: eight bits MSB first, then one latch pulse so all lines change together; `0xAA` = 10 kHz on both channels at boot) |
| GP27, GP28 | — | MISO and CS of the SPI link (J11), SPI mode only |
| on-board LED | out | heartbeat: proves the main loop is alive |

### 4.2 The PIO program

```
      out  pins, 32        ; 1 cycle: word A, its low 16 bits become GP0..GP15 (the OUT pin count)
      out  x, 32           ; 1 cycle: word B, x = hold - 4
      jmp  !x, trig        ; 1 cycle: x == 0 -> trigger wait
loop: jmp  x--, loop       ; x + 1 cycles
      (wrap to top)
trig: wait 0 pin 0         ; wait for GP17 low ...
      wait 1 pin 0         ; ... then high: a rising edge
      jmp  top
```

Seven instructions. The state machine runs at the full system clock (150 MHz). Autopull is on with a 32-bit
threshold, so each `out` consumes one word from the TX FIFO; the DMA keeps the eight-deep joined FIFO full, so the
refill costs no cycle. Counting the cycles gives `out + out + jmp + (x+1)` = **x + 4 clocks per state**
(`STATE_OVERHEAD`). Because all sixteen pins are written by one `out pins` instruction, they switch in the same clock;
there is no channel-to-channel skew inside the Pico. Bench check for the first run on silicon: if every state came
out one clock long, autopull would be costing a cycle, and all three places of section 3.6 would have to become 5.

A state with x = 0 takes the `trig` path: its pattern (the idle attenuator setting, from the compiler) is on the
pins, the machine waits for GP17 low and then high, and jumps back to `top` to play the next state. That state's
pattern appears about four clocks after the edge (two for the input synchroniser, one for the jump, one for the
`out`), with ±1 clock jitter because the trigger is asynchronous.

### 4.3 Memory

`buf` is a 128 kB `bytearray` holding up to 32 768 words = 16 384 states (`MAX_WORDS`; the firmware halves it if the
allocation fails and reports the real size in `*IDN?`). `ring` is the 4 kB **control list**: 1024 entries, each
either the address of `buf` or 0. It must be 4 kB aligned because the DMA wraps its address within a 4 kB window:
`aligned_buffer(size, align)` allocates 8 kB and returns a view of the aligned half with its address.
`firmware/spi_link.py` carries an identical copy of that helper (the tests compare the two), so each file still
deploys on its own. Both buffers are allocated once at start-up and never freed.

### 4.4 The two DMA channels

```
 dma_data:  read buf[0..nwords)  --DREQ paced by PIO TX FIFO-->  PIO0 TXF0      count = nwords
            on completion: chain to dma_ctrl
 dma_ctrl:  read ring[i]  -->  dma_data.AL3_READ_ADDR_TRIG           count = 1, read address wraps in 4 kB
            the value written is either buf's address (re-arm: next pass starts at once) or 0 (a null trigger: stop)
```

`dma_data` copies words into the PIO's transmit FIFO as fast as the FIFO accepts them. When it has copied `nwords`
words it chains to `dma_ctrl`, which copies one entry of the control list into `dma_data`'s
read-address-and-trigger register. If the entry is the buffer address, `dma_data` restarts from word 0 at once — the
FIFO still holds several words, so the state machine never runs dry and the passes are gapless. If the entry is 0
the write is a null trigger and nothing more happens.

`start(scans)` fills the control list before triggering: for `RUN 0`, all 1024 entries with the buffer address; for
a run of up to 1024 passes, `scans − 1` entries and zeros, so the whole run is armed at `RUN` and its count is exact
whatever Python does; for a longer run, 1022 entries, refilled as they are used.

**Counting passes.** `service_ring()` reads how far the control channel's read pointer has moved (`dma_ctrl.read`),
adds the difference to `consumed`, and for a long run re-arms the entries just used while fewer than `scans − 1`
re-arms have been issued. The two entries just behind the DMA are kept at 0, so if the main loop falls more than
1022 passes behind, the chain meets a guard entry and ends early instead of replaying old entries; the firmware then
switches the outputs off and reports `FAULT underrun after N of M passes - outputs disabled`. That only works if
Python visits often enough, which is why `RUN` refuses more than 1024 passes when a pass is shorter than 50 µs
(`MIN_SHORT_PASS_US`): 1024 × 50 µs = 51 ms of slack against a main loop that turns every few ms. `RUN 0` has no such
limit.

`STOP` goes through `stop_run()`: it reads the control channel's position and calls
`halt()` at once, with no re-arm first (re-arming would keep the sequence playing, OE on, for entries that `halt()`
zeroes straight away), then counts `1 + consumed +` the entries read since the last visit, capped at the passes
requested: the same count `service_ring()` would have given. The `halt()` sits in a `finally`, so the sequence
stops even if the position read fails.

### 4.5 Stopping, starting, finishing

`halt(pattern)` is the one way to stop, used by `STOP`, `SET`, `COMMIT`, `start()`, `DONE`, the under-run reaction,
the firmware-error path, Ctrl-C and at boot:

1. zero the control list, so a re-arm already in flight becomes a null trigger;
2. clear CTRL.EN with non-triggering control writes, `dma_data` first (`DATA_OFF`), then `dma_ctrl` (`CTRL_OFF`).
   This is the RP2350-E5 workaround: a channel aborted with EN set can be triggered again, and here the two channels
   trigger each other (`dma_data`'s chain starts `dma_ctrl`; `dma_ctrl`'s write to `AL3_READ_ADDR_TRIG` starts
   `dma_data`). A paused data channel cannot finish a pass, so it cannot chain any more;
3. abort `dma_ctrl`, then `dma_data`, with `DMA.active(0)` (the SDK's `dma_channel_abort()`);
4. `sm.active(0)` (the pins keep their pattern), flush the FIFOs with two writes of `FJOIN_RX` to the atomic XOR
   alias of SM0's SHIFTCTRL (`PIO0_SM0_SHIFTCTRL_XOR`, 0x502010D0): the bit flips and flips back, which empties the
   FIFOs, as the SDK's `pio_sm_clear_fifos()` does. There is no read-modify-write (the register's value is past
   MicroPython's small-int range, so reading and masking it would build big ints on every halt), and every constant
   is module-level. Then `sm.restart()` (not `sm.init()`, which would pull all sixteen outputs low for tens of
   microseconds), put the pattern (the idle pattern unless `SET` asked for another) and a hold word of 1,
   `sm.active(1)`.

**`halt()` is fail-safe.** Its steps run inside `try`: if any of them raises, it sets OE_N high (`oe_off()`) and
the `halt_failed` flag before the error goes on, because a halt cut short can leave a paused DMA channel or any
pattern on the pins, TX mid-pulse included. The main loop then reacts as to any firmware error (section 4.6).

So `STOP`, `SET`, `COMMIT` and `RUN` never pulse the outputs low: no attenuator blip to 0 dB, no spurious low on a
static RX or AUX. `start()` writes `CTRL_ON` to `dma_ctrl` without a trigger, then `DATA_ON` to `dma_data` with the
trigger, so both channels are enabled again before a run.

**DONE detection.** A finite run has ended when the DMA chain has stopped for good and the state machine has played
the last word. `chain_ended()` checks the first: neither DMA channel is busy (`DMA.active()`, the CTRL.BUSY bit) and,
for a run of up to 1024 passes, the control channel stands at its closing null entry (position `scans & 1023`; it
cannot get there before the run ends, which also covers the 1024-pass run whose position wraps to 0). A longer run
ends at its last entry, or at a guard entry if the refill fell behind. `sm_stalled()` checks the second: the PIO sets
a `TXSTALL` flag whenever the state machine tries to fetch from an empty FIFO; it clears the flag, waits 5 µs and
reads it again. `TXSTALL` alone is not enough: passes of a few short states can starve the state machine for a moment
at every chain turn while the chain still runs. The main loop ends the run only when both are true and the pass
count did not move across the 5 µs window. It clears `running` first (so a `halt()` that fails sends one `FAULT`, not
one on every loop turn), then `halt()` puts the idle pattern (the `COMMIT` idle word) on the pins, glitch-free as
`SET` does, with the DMA stopped and the FIFO flushed first, so no idle word can land between the words of a chain
still running; then `DONE n` goes out. If a long run's chain ended at a guard entry (fewer passes than requested),
it is the under-run of section 4.4 instead: OE off, `halt()`, `FAULT underrun …`. In external-trigger mode, waiting
for a trigger is not a FIFO stall, so `DONE` is not reported early.

### 4.6 The main loop and the command handler

```python
while True:
    if link.poll(2):                 # something arrived on USB within 2 ms?
        line = link.readline()       # at most 64 bytes per call: "" until a whole line is in
        if line: r = handle(line)    # -> "OK ...", "ERR ..." or None (for W)
    service()                        # ring refill, DONE, heartbeat
```

`UsbLink.readline()` reads the port as bytes and never blocks: it takes at most 64 bytes per call (`READ_CHUNK`), so
`DONE` and the refill of long runs are serviced even while a very long line or a stream without line ends arrives. It
is the upload's hot loop (a full upload is about 300 kB), so nothing is allocated per byte: it uses MicroPython's
`ipoll()`, which reuses one result tuple where `poll()` builds a list and a tuple on every call, and fills a fixed
1024-byte line buffer in place (`LINE_MAX` and `READ_CHUNK` are `const()`); only a finished line becomes a string. CR
or LF ends a line (an empty line is ignored). A line longer than 1024 characters (`LINE_MAX`) is refused with
`ERR line longer than 1024 characters`; an over-long `W` line gets no reply and makes the next `COMMIT` fail. A byte ≥
0x80 is taken as `?`, so such a command is refused and never merges with the next line.

`handle()` is a plain if-chain over the first word of the line (case-insensitive). Three rules keep the protocol
simple:

- every command gets **exactly one** reply line, `OK …` or `ERR …`;
- `W` gets **no** reply, so a 32 000-word upload does not need 1000 round trips; any problem with a `W` line is
  latched and reported by `COMMIT`;
- anything else the Pico says is an **unsolicited line** (`EVT`, `DONE`, `FAULT`) that the PC can tell apart
  because it does not start with `OK`/`ERR`.

An exception inside a command becomes an `ERR` reply; for bad input (`RUN x`, `SET zz`) that is all, and OE stays
as it was. An exception anywhere else in the loop goes to `fail_safe()`: it switches the outputs off (OE_N high),
halts the sequence, prints `FAULT firmware error <type>: <text>` and carries on (it still answers commands), each
step guarded, so the reaction goes through even if part of it fails. A command whose `halt()` failed (`STOP`, `SET`,
`COMMIT` or `RUN`) gets the same reaction before its reply: the outputs are already off, `fail_safe()` tries the halt
once more and sends the `FAULT` line, then the `ERR` reply follows. `PicoLink` keeps the `FAULT` as an event, and the
GUI logs it and switches the HP 8656B's RF off (section 5.2c). After a failed `STOP` the firmware still reports
`running=1`, so a later `STOP` tries the halt again. **Ctrl-C** (Thonny's Stop, `mpremote`, a stray 0x03) switches
the outputs off first, then halts the sequence, and only then drops to the REPL; a second Ctrl-C arriving at once does
not cut that short. That is still how you update the firmware.

There is no watchdog (firmware 3.3 had one, `USE_WDT`; 3.4 removed it on 2026-10-08, the owner's decision).

**Uploads.** `add_words()` parses each hex token, range-checks it, stores it, and accumulates the 32-bit sum and the
clock count as it goes. `COMMIT n sum idle` compares n and the sum with what arrived; if they match, the sequence
becomes current and `halt()` puts the idle pattern on the outputs. A failed `COMMIT` leaves the Pico with **no**
sequence loaded (`words=0` in `STATUS?`), never with a half-loaded one.

### 4.7 Output enable, and firmware 3.1 and 3.2

`OE 1` drives GP16 low, enabling both '244s; `OE 0` disables them (Hi-Z). GP16 is the only output enable and drives
the four OE pins directly on every board: R33 holds it high from power-up until the firmware drives it (rev1: R33 to
3V3; VER 1.1: R33 to +5 V with R83 to GND, which also holds it while +3V3 is absent or the Pico is held in
reset). Up to 3.6 `OE 1` was always accepted.

**The +5V check (firmware 3.7, audit 2026-10-17 R-06).** With the USB cable in and J4 off, only the Pico runs (D2
blocks USB from +5V), and every HIGH pin back-feeds the dead +5V rail through the '244 input clamps: the gates reach
only about 1.5–2.1 V at the driver, so the switches are undefined. So `OE 1` (when the outputs are off) first holds
every lane low (`halt(0)`), releases GP16 to an input with its pull-down, waits 1 s for the rail to drain through
R30 + R31, and reads OE_N: high (2.4–3.2 V on the divider) only with +5V up. GP16 is then an output again, high, the
pattern held before goes back on the pins, and only then are the outputs enabled. Without +5V the reply is
`ERR no +5V on J4 - outputs stay off` and the outputs stay off; the GUI keeps TTL OFF and says so in the log. The
buffers stay off throughout the check. While a run plays the lanes keep feeding the rail, so `OE 1` with the outputs off
is refused then (`ERR busy - STOP first (OE 1 checks +5V on J4 with the outputs idle)`; the GUI greys TTL ON out
during a run). `OE 0`, and `OE 1` while the outputs are already on, need no check.

The firmware switches the outputs off by itself (OE_N high) on an
under-run (section 4.4), a firmware error or a `halt()` that failed (section 4.6), each reported with a `FAULT` line,
and on Ctrl-C before the REPL. It does not switch the HP 8656B's RF off; the GUI does that when it reads the `FAULT`
(section 5.2c).

There is no interlock. Up to version 3.2 the firmware could watch an interlock loop on GP20 (J15, from the sensor
Pico) when `USE_INTERLOCK` was on (3.2 shipped `None`, which turned it on in the PICO_NMR_EXT10MHZ build; 3.1 shipped
`False`): an open loop switched the outputs off and stopped the run (`FAULT interlock open …`), and `OE 1` and `RUN`
were refused with `ERR interlock open`. The rev2 draft and the sheets up to 4.3 / 5.4 also had an OR gate (U5)
that held OE_N high while the loop was open. Version 3.3 (2026-10-01) removed the interlock together with the sensor
Pico, and sheets 4.4 / 5.5 removed its hardware: the firmware does not use GP20 for it (sheet 5.6 carries the
+5V_DRV status on it), and neither `*IDN?` nor `STATUS?` has an `intlk=` field. **A Pico still running 3.1 or 3.2 talks to the GUI as before:** its `*IDN?` carries
`intlk=off` or `intlk=on` (firmware from before 2026-09-27 also says 3.1 but has no such field) and its `STATUS?`
carries `intlk=`, and the GUI reads neither. Should one have the check switched on and the loop open, its `ERR
interlock open` and `FAULT interlock open …` are logged like any other `ERR` and `FAULT`. On a VER 1.1 board
that is the case for a 3.2 in the 10 MHz build: from sheet 5.6 on GP20 reads high, and the Pico refuses `OE 1` and
`RUN`, whenever +5V_DRV is off. Copy `firmware/main.py` to the Pico to get 3.4 (section 9).

---

## 5. `pico_ppg_software.py` — the window

### 5.1 Layout

The Pulse sequence tab, as in `pico_ppg_software_sequence.png`:

```
                                       PICO NMR Pulse Programmer
┌ Pico-2 Microcontroller ─────────────────────────────────┐  Control        ┌ Status ──────────┐
│ Port [/dev/pico-ppg-timing ▼] [↻] [Connect]  Connected  │  [▶ Run (F5) ]  │    [ TTL ON  ]   │
│ Query PICO [          ] [Send]   [● TTL ON]             │  [■ Stop (Esc)] │    [ RF  –   ]   │
└─────────────────────────────────────────────────────────┘                 │  [ IDLE       ]  │
┌ HP 8656B Signal Generator ──────────────────────────────┐                 │                  │
│ Adapter [NI GPIB-USB-HS ▼] [first adapter ▼] [↻] [7 ▼]  │                 │                  │
│         [Connect]  not connected                        │                 │                  │
│ Query HP-IB [          ] [Send]   [○ RF off]            │                 │                  │
└─────────────────────────────────────────────────────────┘                 └──────────────────┘
                    Pulse sequence │ Experiment │ Scope / Data │ Manual
┌ Run settings of this tab ──┐ ┌ Pulses ───────────────────────────────────────────────────────────────────┐
│ Period [3 s] Scans [4096]  │ │ [+ Add step] [Insert above] [Duplicate] [Delete] [▲ Up] [▼ Down]           │
│ Start (•) internal ( ) ext │ │                                            [Upload] [Save…] [Open…]        │
│ HP 8656B [17.5] MHz [0] dBm│ │ # Label After edge Delay Duration Phase Atten TX lead TX lag F/V lead      │
│ [Apply to HP 8656B]        │ │   F/V Lag Outputs × times Gap                                              │
│ Audio filter ☑ I and Q link│ │ 1 step 1 START end 0us 10us 0 [0 dB (none)] 0us 0us 0us 0us [—] [ ] [=Delay]│
│ I [3.92 kΩ -> 10 kHz]      │ │                                                                            │
│ Q [3.92 kΩ -> 10 kHz]      │ │                                                                            │
│ [Apply filter]  I 10 kHz…  │ │                                                                            │
│ Transmitter Idle [0 dB]    │ │                                                                            │
│ Attenuator lead [0]        │ │                                                                            │
└────────────────────────────┘ └────────────────────────────────────────────────────────────────────────────┘
═══════════════════════════════════════════════ grip ═══════════════════════════════════════════════════════
┌ Pulse graph ─────────────────────────────────────────────────────────────────────────────────────────────┐
│ [Fit view] [⧉ Graph window] ✔ / ⚠ / ✖ first error or warning   show scan [1]  38 states, …  ☐ Show Attenuators│
│ timing diagram: ten lanes and the Atten lane over a time axis                                             │
└───────────────────────────────────────────────────────────────────────────────────────────────────────────┘
```

The tabs are in the order Pulse sequence, Experiment, Scope / Data, Manual; the window opens on Manual. The code
finds a tab by name (`MainWindow.tab()`, `show_tab()`), never by its place. **Run** and **Stop** sit in the *Control*
column between the two panels and the Status panel. The **timing diagram** sits below a grip under the run settings
and the Pulses table on the Pulse sequence tab, beside the run settings and the pulse table on the Manual tab
(static levels below), and below the tabs on Experiment and Scope / Data. The **log** is below the tabs on the Manual
tab only. Dragging a grip makes the split your own (`set_view` still sets the Controls / Balanced / Graph splits, but
the View dropdown is not shown). **⧉ Graph window**, in the diagram's header (and under the Manual run settings),
moves the diagram into its own half-screen window with all sixteen lines; closing it puts the diagram back.

**Light and dark.** The window follows the system's appearance (the Mac's Light or Dark mode, a dark desktop theme)
through the platform palette, and switches when it does (Qt 6.5 and later). The colours the GUI sets itself (status
text, the Live values, step numbers, the log, the timing diagram and the scope plot) have a twin for the dark look
in `DARK_INK` (text and lines) and `DARK_PAPER` (backgrounds): `set_css()` stands in for `setStyleSheet()` and keeps
the sheet as written, `restyle()` redoes them all after a switch, and the painters ask `ink()` / `paper()` as they
draw. In the light look nothing is swapped. The status badges (TTL, RF, IDLE) and the orange or yellow buttons keep
their colours in both looks, with black text on orange and yellow.

### 5.2 Top panels and the Control column

| control | what it does |
|---|---|
| Port, ↻ | lists serial ports, `/dev/pico-ppg-timing` and Picos first (or the SPI link set in Engineer > Link); ↻ rescans after plugging in |
| Connect / Disconnect | opens the port, sends `*IDN?`, shows *Connected* (firmware version, chip and clock in its tooltip), then reads `STATUS?` so a program left running from an earlier session shows as running. A port held by another program gives a *Port busy* box naming what to close. **Disconnect leaves a running program running** (the owner's choice): the Status panel then shows `RUN ?` / `TTL ?` until the next connect, and an experiment is stopped. A `FAULT` still queued when you press Disconnect is logged and switches the HP 8656B's RF off all the same (section 5.8). |
| ○ TTL OFF / ● TTL ON | the outputs button: sends `OE 1` or `OE 0`. Orange `● TTL ON` = the '244s drive the connectors; `○ TTL OFF` = Hi-Z, lines pulled low (attenuator lines high); yellow `? outputs unknown` = the link went while they were on. TTL ON takes about 1 s (firmware 3.7 checks +5V on J4 first), is greyed out while a run plays, and without +5V stays off with `TTL stays OFF: the timing board has no +5 V on J4 …` in the log. A `FAULT` shows them off (the firmware has switched them off); after a switch-off whose `OE 0` did not get through it stays ON, so you can send `OE 0` again. |
| Query PICO | one raw protocol line (section 6.1); the reply shows in the log on the Manual tab; ↑ / ↓ recall earlier lines. A line holding a line break or another control character is never sent (the Pico would take what follows a CR or LF as a second command, unseen): it is logged with escapes (`\n`, `\r`, `\x03`) and `not sent: one command per line`, and kept out of the history. It waits while a Run or Upload is under way. |
| Status | three chips in one column, readable across the room, in a panel as tall as the two panels together: **TTL** (`TTL ON` green, `TTL –`, or `TTL ?`), **RF** (`RF –` not connected, `RF` state unknown, `RF OFF`, `RF ON` green, or `RF ?` after a failed RF off), and **RUN** (`IDLE`, `RUNNING  scan n / N`, or `RUN ?`) |
| ▶ Run (F5) | uploads if the program changed, applies the active tab's audio filter and HP 8656B frequency / level, arms the scope (auto-acquire), then `RUN`; refuses a program with errors and a Run during an experiment. The button is greyed on the Experiment and Scope / Data tabs; F5 on the Experiment tab starts the experiment. |
| ■ Stop (Esc) | `STOP` (an experiment stops too). After a lost link it first connects again to the same port, since the Pico may still be running, and switches everything off there (RF off, `STOP`, `OE 0`). |
| run state | not shown as a label any more: the RUN chip reads it (`RUNNING  scan 12 / 16`, from `STATUS?`); the hidden label (`lbl_state`) still holds idle, `offline - preview only` or `offline - Pico state unknown` |
| Save… | on the Pulse sequence tab (Pulses toolbar) and the Experiment tab: the whole window (both program tabs, their run settings, the Scope tab's acquisition settings) as one JSON file; on the Experiment tab it keeps the last program tab's mode |

The Manual tab has **Upload** and **Open…** in its run settings; the Pulse sequence tab has **Upload**, **Save…** and
**Open…** at the right of its Pulses toolbar. Open… loads a setup file into both tabs and shows
its tab; it logs a note for step outputs the program ignores (the `interlock` object of a file saved before 2026-10-01
is dropped without one). A failed Save… or Save list… shows a message; files are written through a temporary file and
renamed, so a failed save leaves the old file intact.

### 5.2a Run settings of a tab, and the demodulator audio filter

The Manual and Pulse sequence tabs each start with a *Run settings of this tab* box: the tab's **period** (no minimum:
it only has to hold the program, section 3.4), **scans** (0 = ∞), **start** (internal, or ext. trig GP17), **Upload**,
**Open…**, its **HP 8656B frequency and level** (*Apply*, on while the generator is connected, with or without a
Pico, sends them now; Run sends them too; the frequency box turns amber, with the reason in its tooltip, while F lies
in an inner mirror zone of the Combined Rx board's converter, section 3.4b), its audio-filter corners
(one dropdown per channel, I and Q, listing the RF resistor and the corner it gives, an **I and Q linked** box, and
**Apply filter**), its **Temperature** (LTC-20 set point in K, ± tolerance in K (empty: the panel's *default ±*) and
hold time; one 19 px row so the Pulse sequence page
still fits, with the reading at its end: green within the tolerance of the tab's set point, orange outside, grey with
none, details in the tooltip; **Apply temp.** beside the HP 8656B's Apply sends it now), **Transmitter Idle** (the idle
attenuation) and, on the sequence tab, the **Attenuator lead**. **Run with a temperature** (`_run_temp_first`): unless
the LTC-20 already holds that set point with the reading in the band for the hold time (`TempPanel.settled(k, hold,
band)`, which looks back through the recent polls, `TempPanel.hist`, up to 4 h), the set point goes out and the Run waits
(`_twait`; `_temp_wait_check` from the tick) for a reading taken after it within ± the tab's tolerance, held for the
hold time (a reading
outside starts the hold again); then it runs, from its own timer, if the same tab is still in front. Meanwhile the
RUN chip shows *WAIT … K*, Run / F5 and Run experiment are refused, and Stop cancels the wait (`_temp_wait_cancel`;
the set point stays). No LTC-20 with a set point: Run is refused. An experiment's programs never wait here (the
experiment sets the temperature). The
filter setting becomes one byte for the 74HCT595 on GP21/22/26 (section 4.1): bits 0–2 are channel I's mux address,
bit 3 its enable, bits 4–6 and 7 the same for channel Q. The label shows what the Pico's register holds (from `audio=`
in `STATUS?`) and turns amber when it differs; **Run** applies the tab's setting first if they differ. Enables are
always sent high: a low EN opens every mux channel and the filter loses its RF path. On the D4 filter board
VER 1.0 the enable bits have no effect at all (R46 / R50 are not fitted, so EN is held high on that board): a byte
with an enable bit clear still leaves that channel on.

### 5.2b HP 8656B panel

The 8656B has no USB, so a USB-to-GPIB adapter is needed: a **Prologix GPIB-USB** controller or clone (AR488 and
others), which shows up as a serial port, or an NI/Keysight USB-GPIB box through **VISA** (`pip install pyvisa`
plus the vendor driver). Choose the adapter type, the port (GPIB adapters are listed first, Picos last) and the
generator's GPIB address (0–30, factory default 7), and press **Connect**. With VISA the resource field follows the
address box (a resource typed by hand is kept). A Prologix-type adapter is asked for `++ver` first; its reply must
name GPIB, Prologix or AR488 (an echo of the command is skipped), otherwise Connect fails with `no GPIB adapter
answered` or `not a GPIB adapter`. A Pico's port is refused. The label shows the address actually used and the
`++ver` reply as its tooltip.

The type **NI GPIB-USB-HS** drives that adapter straight over USB, without NI or VISA software. Use it where NI has no
GPIB driver, such as an Apple Silicon Mac, where the VISA type cannot reach it. The driver is built in:
`ni_usb_hs.py`, a port of the Linux kernel's `ni_usb_gpib` driver from linux-gpib (GPL-2.0-only). It needs only
pyusb and libusb (`pip install pyusb`; on a Mac also `brew install libusb`). The
port box lists the adapters on USB by serial number (↻ looks again; the first one found is selected) or *first
adapter*. Connect claims the adapter, sets up its GPIB chip as system controller, pulses IFC (the adapter becomes
controller-in-charge) and switches REN on; the label names the
address and the adapter (`connected, addr 7 via NI GPIB-USB-HS 01C3FC19 (RF state unknown)`; on a narrow window
the end is cut off with `…`, the whole text is its tooltip). Each command goes out with LF and EOI on the LF, as
through the Prologix and VISA types. Without pyusb
Connect says `pyusb is not installed: pip install pyusb (needs libusb: brew install libusb)`.
Disconnect (after `R2`) switches REN off, which puts the 8656B back in LOCAL, and releases the adapter; when the
adapter could not take that (unplugged, say) the log says `REN not cleared …`: set the 8656B to LOCAL on its front
panel. Not yet tried on Linux (the Pi): there the user also needs access to the USB device (a udev rule for
3923:709b), and a kernel with its own GPIB driver (`ni_usb_gpib`) must not have claimed the adapter.

**Frequency** (MHz) and **level** (dBm) are in each tab's run settings. **RF** toggles the output (orange = on); a
`FAULT` from the timing Pico or a lost link switches it off (section 5.2c), and it can be switched on again at once.
**Query HP-IB** sends one raw HP-IB program code from the 8656B manual, printable ASCII only, one command per line,
never starting with `+`; after an `R2` / `R3` the RF button follows it (an `R3` the GUI cannot place shows `RF ?`).
The generator cannot report back, so the panel shows what was sent, not what the instrument did: check its display the
first time; after Connect the RF state is unknown (`RF ?`) until RF on or off is pressed.

Any adapter or bus error (a serial error, or any pyvisa error such as `VI_ERROR_NLISTENERS` when the 8656B is off)
closes the link and shows *connection lost*. With the NI GPIB-USB-HS type, a command nobody takes (GPIB error 8,
NO_LISTENER, or 5, NO_BUS: the 8656B off, at another address, or not cabled) is logged as `no instrument answered at
GPIB address 7 (… not delivered, NO_LISTENER): is the 8656B on, at that address, and cabled?` and the connection
stays open; after a failed RF off the RF button then shows `? RF unknown` while connected too, and pressing it sends RF
off again (never RF on). A USB error (adapter unplugged) or another GPIB error closes the connection. A failed RF off is logged as `HP 8656B RF OFF FAILED`, and the button
shows `? RF unknown`. **Disconnect** and **Quit** send `R2` first unless RF is known to be off.

### 5.2c What a FAULT or a lost link does

There is no interlock panel: the interlock, with its sensor Pico, alarms, latch, Test alarm and the software period and
duty limits, was removed on 2026-10-01. Two events still switch the transmitter off, and neither latches:

- **A `FAULT` from the timing Pico**: an under-run, a firmware error, or a halt that failed inside a command (section
  6.1). The firmware has switched its outputs off already (OE_N high), so the GUI sends it nothing: it logs the line
  white on red (`FAULT from the timing Pico: …`), shows the TTL button off (`○ TTL OFF`), switches the HP 8656B's RF off
  (`HP 8656B RF off (timing Pico FAULT)`), keeps a Run being prepared from sending `RUN`, and stops an experiment
  (`_rf_off_after`). An under-run and a firmware error also end the run in the window (the under-run logs `the timing
  Pico ended the run after N scan(s) of M (it fell behind: under-run)`); the next `STATUS?` shows what the Pico does.
- **A lost link to the timing Pico** (USB unplugged, a Pico that stopped answering): the same RF off and experiment
  stop (`HP 8656B RF off (timing Pico link lost)`), what the Pico was doing shown as unknown (`RUN ?`, `TTL ?`), and
  Stop left enabled to connect again (section 5.8).

Run, the TTL button, static levels, RF on and Query PICO work again at once: what the cause needs is the
operator's call. A failed RF off is logged white on red as `HP 8656B RF OFF FAILED: …` and the RF button shows
`? RF unknown`. Quit and a Stop after a lost link go further (`_make_safe`: RF off, then `STOP` and `OE 0`, each on its
own, section 5.8). Nothing in the GUI or the firmware limits the repetition period or the TX duty cycle any more
(section 8).

### 5.2c1 Password and Engineer window

One password, the engineer's (`core.Config`, section 3.8), protects the Engineer window; the log nags while the
default (admin) is set, and a damaged `config.json` gives a message at start (backup restored, or defaults in use).
`ask_password(parent, cfg, role, what)` is the gate (three tries). The *user* password of earlier versions guarded only
the interlock settings and went with them; an older config file still loads (its interlock keys are dropped).

**Ctrl+Shift+E** opens the **Engineer** window, with three tabs: *Password* (change it; a change that cannot be saved
is refused and the old password stays in force), *Link* (USB or SPI for the timing Pico, SPI bus / chip-select, SPI
clock, and over SPI the number of reply frames dropped for a bad checksum; the settings apply for this session even
when the file cannot be written), and *System* (full screen at start, the timing board, the gate-delay table,
versions; the tab scrolls on a small screen). F11 switches
between full screen and a maximised window.

**Timing board** (System tab) says which lane each GP pin drives: *rev1 / VER 1.1* (TX, RX, FIX, VAR, TRIG, AUX on
GP4–GP9, the default) or *VER 2.0* (MIX, TX1, TX2, RX1, TRIG, RX2; section 3.1). The firmware is the same on every
board, so pick the board you have here; firmware 3.6 also reports the board it sits on, and the GUI checks the two (below). **Save system settings**
writes it to `config.json`; it takes effect at the next start of the GUI (the tabs are built from the board's lanes),
and the log says so until then. `--board ver2` (section 5.7) picks it for one run. The board in use is in the Status
panel's title (`Status · VER 2.0`), its lanes in the log at start (VER 2.0) and in the Status panel's tooltip. An
unknown board in `config.json` falls back to rev1 with a warning in the log.

**The Pico checks it.** Firmware 3.6 reads the board-ID strap on GP20 (a 1 kΩ resistor to GND on VER 2.0 only) and
reports `board=` in `*IDN?` (section 6.1). At every connect the GUI compares it with the lanes it was started with.
When they differ, the Status title turns red (`Status · board ≠ Pico`), the log says why, and Run, Upload, TTL ON and
static levels are refused (TTL OFF and All low still go out), so a program for one board's lanes never drives the
other's pins. A question offers to save the Pico's board and restart the GUI on its lanes; Yes does that (a
`--board` on the command line is dropped for the restart), No leaves everything refused until you restart. Older
firmware reports no board: the setting stands, with a warning in the log; copy the current `firmware/main.py` (3.6 or later) to the Pico.

**Gate delays** (System tab; audit 2026-10-17 R-01, `core.use_gate_cal`). Each driver channel (74LS07 → J175 →
TC4428A, on the Driver Board VER 1.0 or on board on VER 1.1) reaches its RF switch tdA after the gate rises (assert,
about 100–145 ns) and tdR after it falls (release, about 70–110 ns), different for every channel, so uncompensated
gates come out 37–53 ns short and the same edge 6–39 ns apart between channels. The table has one row per driver lane
of the board in use (VER 2.0: 0°, 90°, 180°, 270°, MIX, TX1, TX2, RX1, RX2; rev1 / VER 1.1: GP0–GP7), the −VSW it was
measured at, the date (*Today* fills it in), the −VSW set now, and *compensate*. **Save system settings** checks it,
saves it in `config.json` (`gate_cal`) and compiles the program on show again with it; the log names the lanes it
compensates, at start too.

With *compensate* ticked and a non-zero row, every compile (Manual and Pulse sequence, `compile_setup`) plays each
gate of that lane early: start = programmed start − round(tdA), end = start + round(width + tdA − tdR), the two edges
rounded together, so the gate reaches the switch at the programmed time and width within half a clock (3.3 ns), not
the up to 6.6 ns two separately rounded edges would give. The delays are measured from the TRIG OUT edge, so the
gates line up with the scope's trigger (TRIG itself has about 6 ns and is the reference, not in the table). Then:
- edges that land within 33.3 ns (MIN_STATE) of each other after the shift, edges of different outputs or one lane's
  end and next start, are snapped onto the earliest of them: the Pico cannot hold a shorter state, so up to 26.7 ns of
  correction is lost there (warning, with the most lost). Edges the shift did not move are judged as before;
- a compensated gate that plays under 20 clocks (133 ns) is an error: a shorter pin pulse may not swing the J175's
  drain and comes out as a runt or not at all. With typical delays the shortest gate is then about 90–100 ns at the
  switch;
- a gate that would have to start before the scan opens at t = 0, late by the difference (warning);
- −VSW set now more than 0.2 V from the −VSW of the measurement is warned (the delays move 4.5–4.8 ns per volt);
- the diagram shows the pin edges, each gate early by its delay; a note under the compile result says so.

A table switched off, all zeros, or with no row for this board compiles exactly as without one (the same words).

**Measuring** (calibration helper, `core.calibration_setup`): **Test sequence** next to a lane asks first, then loads
into the Manual tab: TRIG 0–1 µs, the lane 2–4 µs, and around a phase lane MIX (rev1: TX) open 1–5 µs, around MIX the
0° gate, so the lane under test sets both RF edges; period 20 µs, until Stop. It replaces the Manual tab's outputs and
switches *compensate* off at once (ticked again by hand after the measurement). Trigger the scope on TRIG OUT (J9),
watch the RF at the switch output with the cable and switch in use, and take the 50 % points: tdA = rise − 2 µs,
tdR = fall − 4 µs. Measure again when −VSW, a cable or a switch changes, or after a large change of room temperature
(about 1 ns per 10 °C per edge).

### 5.2d Experiment tab

A table of saved setup files (# , File, Mode, Period, Scans, Repeat, T (K), ± (K), Equilibrate, Status), a pause between
programs, **Run experiment** / **Stop experiment**, the **Temperature: Conductus LTC-20** panel (`TempPanel`) and a
**Live** box (file, pass, scan, temperature, elapsed, remaining, finish time) with a progress bar. Each file is compiled once, as Run will compile it, and its check kept until the file or the Pico
changes. ▲ / ▼ move a row with its status; Save… re-checks only the row of the file it wrote. Repeat must be a whole
number ≥ 1 (empty means 1; a bad entry is refused and the old value comes back). Items with `"enabled": false` in a
list file show *skipped (disabled)*. The pause reads a bare number as seconds and refuses a negative one.
Open list… finds a relative row path beside the list file first and else relative to the working folder (the bench
lists' `bench/setups/…`), so a folder holding a list and its programs (PICO Pulse Designer's *Collect into folder*: bare
file names) opens wherever the GUI was started; such a row then shows its full path. Save list… writes a file in the
list's folder or below it relative to it, with `/`, and the others as they are (absolute, or relative to the working
folder): the folder stays movable and its lists read the same in PICO Pulse Designer.

The runner (`exp_start`, `exp_launch`, `exp_done`, `exp_stop` in `MainWindow`) works from a snapshot taken at *Run
experiment*: every file must be ready (a finite scan count, no compile error) before anything starts, and while it
runs Add / Remove / Up / Down / Clear / Open list, the pause and the Repeat column are locked. It loads each file into
the window exactly as Open… would, so the file's own tab, period, RF and filter settings apply, then runs it; a
`DONE` moves to the next repeat or file. The pause starts once the run's scope data is saved, and the next program
is started from its own timer, so the polls (`DONE`, `FAULT`, a lost link) keep going while the scope arms. F5 is
refused while an experiment is active. Stop, a timing-Pico `FAULT`, a lost link or Pico Disconnect end the
experiment; the Status column and the log show where it got to. Elapsed and Remaining go past 24 h, and *Finish at*
shows the day when it is not today.

**Lists as rows.** A row may name a whole experiment list (`.exp.json`): Mode shows *List*, Scans the number of its
files (the tooltip lists them), and at *Run experiment* its enabled files go into the snapshot in its place, each with
its own Repeat; the row's Repeat runs the whole list again. One level only (`ppg_core.expand_list`); the outer pause
applies between all programs. The snapshot entries are `(table row, path, repeat, temperature step, note)`.

**Temperature rows.** **T (K)** is the LTC-20 heater set point the row needs (empty: the temperature as it is),
**± (K)** the row's tolerance (empty: the panel's *default ±*, saved with the list as `t_band`) and **Equilibrate** how
long the reading must then stay within ± that tolerance before the row's programs start; a bare number is minutes. All
three are checked as typed (the set point within 1–400 K, `ltc20.check_setpoint`; the tolerance above 0 K). At *Run
experiment* a list with temperature rows needs the LTC-20 connected, and an Equilibrate or ± without a T is refused.
Each snapshot temperature step carries its own tolerance: `(K, equilibrate s, "row" | "file", tolerance K)`. Before such a row's first file the runner goes to phase *temp*
(`_exp_temp_begin`): the set point goes out on the LTC-20's thread (read back, CONTROL on), then `_exp_temp_check`
(from the 100 ms tick) waits for a reading taken after that, within the band; from then the reading must stay in the
band for the Equilibrate time, and one outside it starts that time again (logged). The time to get there is not
limited: Stop ends the wait. While programs run, a reading outside the band of the last set point is logged once per
file (nothing stops). The LTC-20 lost during the wait stops the experiment. A row with no T takes each file's own
tab temperature (`exp_inspect` reads it, `"temp"`) as its temperature step, the file's hold as Equilibrate (step
source `"file"`; skipped when it is already the set point the experiment asked for last); a row's T wins over all of its
files'. Rows or files with a temperature need the LTC-20 connected at *Run experiment*. Remaining counts the Equilibrate times
still to come but not the time to reach each temperature. Every run's data header (CSV `#` line) gets
`temperature_K` and `setpoint_K` at the start and `temperature_end_K` at the end while the LTC-20 is connected.

**LTC-20 panel.** It shares the HP 8656B's GPIB adapter (connect that panel first): GPIB address (0–15, factory 15),
the *default ±* tolerance (for rows and tabs that leave their own empty),
the sensor whose reading counts (1 or 2), Connect (`*IDN?`), the reading (big), set point, heater % and mode, and a
**Set point** box with **Set** for a set point by hand (refused while an experiment runs). The reading is polled every
2 s on the `temp` device thread (`QSAMP?`, `QSETP?1`, `QHEAT?`, `QISTATE?`, a 0.1 s gap between commands); the 8656B's
own commands go out between those exchanges (the driver's lock). Three polls in a row with no reply count as a lost
LTC-20; an adapter failure during its exchange closes the 8656B's link too (*connection lost*, RF unknown).
Disconnect, and the 8656B's Disconnect, send `SLLOCK0` first so the LTC-20's front panel works again.

### 5.2e Scope / Data tab

`ScopeTab` drives a Keysight DSOX2002A through `dsox.py` (install and wiring: README). The **VISA resource** list
shows the USB instruments; when it is empty the status says why (pyvisa or pyusb missing, no libusb backend, no
scope switched on). The tab sets both channels (on/off, V/div, offset, coupling), the timebase and delay, the
trigger (EXT by default, slope, level; the scope's TRIG OUT is always on and the GUI leaves it alone), and the
acquisition: NORM, AVER or HRES and the points, offered as the scope can deliver them (100/250/500/1000 in AVER;
up to 100 000 in NORM and HRES). **Apply to scope** sends them; Connect applies them too. The NORM and HRES points go
out only when the data is fetched, after `:STOP`: a running DSOX2002A refuses more than 50 000 (`-222 Data out of
range`). The last traces are drawn beside these settings (*Last acquisition*, the file's name under them), as tall as
the settings and data panels, so they stay readable at 1400 × 860 whatever the split below the tabs.

**Averages.** The row shows, in bold, what the next Run does with the scope, worked out from the program it starts
(`run_averages`): `Run: 4096 scans → 4096 averages` in AVER (the run's scan count; above 65 536 it says `(the scope's
most)`), `Run: 1 scan → single shot`, `Run: until Stop → single shot (the first scan)`, `Run: single shot, the first
scan (NORM does not average)` in NORM or HRES, and `Run: does not arm the scope …` while auto-acquire is off. The box
beside it, *Apply to scope / Acquire now*, is the count **Apply to scope** (and Connect) sends and so the one **Acquire
now** fetches the average of: 2–65536 (1 or 0 becomes 2, empty becomes 16). A Run that averages sets its own count; the
box is greyed unless the type is AVER.

**Settings saved with each program.** These acquisition settings (not the folder, prefix, auto-acquire or VISA
resource, which stay in the configuration) are part of the setup file: **Save…** writes them as `scope` (section 7),
and **Open…** or an Experiment program puts them on the tab, and so in the configuration, before its Run applies and
arms, so each program of an experiment records with its own timebase, range and averaging. The log says
`scope settings from <file>: timebase 0.001, ch1_scale 0.2` (what changed) or `… as on the Scope / Data tab already`.
A file without `scope` (saved before 2026-10-07; the bench setups) leaves the tab as it is. Each value is checked as a
typed one is: one the tab cannot take (not a finite number, V/div or timebase not above 0, a choice its box does not
offer, not true / false for a channel) leaves that box as it is and the log names it (`<file>: scope setting timebase
'fast' ignored …`); the average count is fitted to 2–65536 and the points to what the type delivers; keys the tab does
not have are skipped. Nothing marks a setup as changed since its last Save…, for these settings as for the rest: a
scope setting changed after Save… goes into the file at the next Save….

With *acquire and save after every run* ticked, Run sets up and arms the scope **before** `RUN` (`:SINGle`, or `:RUN`
averaging the run's scans) and polls `:AER?` for up to 1 s; after the run the enabled channels are fetched only if
the scope triggered (`scope did not trigger …` otherwise) and written as `<prefix>_<program>_<date>_<time>.csv`.
They are fetched with the settings the run armed with, even if the tab has changed since. The first line is a
plain-text header `# key=value, …`: program, scope IDN, acq_type from the preamble, timebase_s_div, scans, mode and
period_s of the program that ran (the bench tools read these by place), `failed=chN` when a channel did not arrive,
then the settings used: `chN_v_div` and `chN_offset_v` of each saved channel, `coupling`, `delay_s`, `trig_source`,
`trig_slope`, `trig_level_v`, `points` (as asked, fitted to the type), `averages` (the run's count, 1 for a single
shot) and `arm` (`run` or `single`). Time and volts columns follow. **Acquire now** does it by hand with the tab's
settings; its `averages` is the count last sent (AVER only) and it has no `arm`. All scope I/O runs on the scope's own thread, so the window stays usable
while the scope is slow; Connect, Apply and Acquire now are greyed while a scope job runs. A timeout (pyvisa-py's
`[Errno 60] Operation timed out` too) or a transient VISA I/O error sends a device clear and keeps the connection.
pyvisa-py has no VISA device clear on USB, so there the clear goes out as a USBTMC clear on the open USB session,
which frees a scope whose parser hangs on a waveform query. The `-310 System error` a clear leaves in the scope's
error queue is dropped; anything else there is logged (section 9). Three timeouts or I/O errors in a row, or a lost
USB link, disconnect the scope, and the tab shows *connection lost*; each auto-save run then logs that its data is
not saved. With `PPG_NO_VISA=1` in the environment (emulator and preview windows, `bench/gui_rehearsal.py`) the list
scans nothing, the status says *not connected (VISA scan off (PPG_NO_VISA))* and Connect refuses. If a dialog was
open while the scope armed and held `RUN` back more than 1 s, the Run is cancelled (`Run cancelled before RUN: held
up N s …: press Run again`).

### 5.3 Manual tab

Three boxes side by side: the run settings, **Pulses: all ten outputs**, and the pulse graph. One row per output:
**On**, the Pico pin and buffer pin for reference, **Delay** from the start of the scan, **Width**, number of
**Pulses** and the **Interval** between pulse starts. Outputs are independent, like a ten-channel delay generator.
Below the rows, **Transmitter attenuation during the scan** (default 0 dB) is held from the start of the scan to the
end of the last pulse; the idle setting applies outside that. An RF pulse on VAR closer to the scan start than the
ZFATs' 15 µs switching time (or the attenuator lead, if longer) is warned. **Static levels** are sixteen toggle buttons, one per
line including the six attenuator steps: tick some and press **Apply** to hold them while nothing is running
(`SET`); **All low** clears them. Applying TX or a phase asks for confirmation, because a phase gate held open with
TX on is CW RF. Static levels are refused while no Pico is connected, a program runs or a Run is being prepared;
those checks are made again after Yes (`_static_refused`), since a lost link or a Run can come while the question is
open.

### 5.4 Pulse sequence tab

The run settings sit on the left and the **Pulses** table beside them; the pulse graph is below a grip, across the
full width. The table has one row per pulse: **#**, **Label**, **After** (which pulse it is timed from), **edge**,
**Delay**, **Duration**, **Phase** (a dropdown you can also type into), **Atten**, the four gate trims **TX lead**,
**TX lag**, **F/V lead**, **F/V Lag** (FIX/VAR lead and lag), **Outputs**, **× times** and **Gap**. **Outputs** is a
dropdown of the lines this pulse switches on besides the RF gates: —, RX, TRIG, AUX, or a combination
(`RX + TRIG`, …, `RX + TRIG + AUX`); they are high for the pulse's duration. **TX, FIX and VAR are not in it**: a
pulse with a phase is an RF pulse; TX opens *TX lead* before it and closes *TX lag* after it, and the path gate
follows the attenuation in effect at its start, FIX at 0 dB and VAR otherwise, opening *F/V lead* before and closing
*F/V Lag* after it. Pulses whose Phase is **—** open neither.

**A new row is an RF pulse**: + Add step and Insert above make a 10 µs pulse at phase 0, 0 dB (FIX), with all four
trims 0 and no Outputs (the `Step` defaults, section 3.3). For an acquisition window or an RX, TRIG or AUX pulse,
set its Phase to **—**, or it opens TX. The trims start at 0: set them to what the TX gate and the path switches
need.

**On the VER 2.0 board** the trim columns are **MIX lead** and **MIX lag** (MIX opens around every RF pulse as TX
does) and there are no F/V columns (no path gates; a file's F/V values are kept, unshown). A new row starts with MIX
lead **12us** and MIX lag **7us**, what the combined TX board needs (TXEN on at least 12 µs before TXON, off at least
7 µs after it), and the first row with a 12us Delay so that the lead fits; an RF row with less is warned, not changed.
**TX1 comes on with every RF pulse by itself**, ticked or not, for the pulse's own length (`Board.rf_lines`). The Manual
tab adds nothing by itself: a phase pulse there without MIX and TX1 is warned. **Outputs** is a tick
list instead of a list of combinations, since five lines make 32: click it, tick any of **TX1**, **TX2**, **RX1**,
**TRIG**, **RX2** (the list stays open while you tick; click outside it to close), and the box shows the ticked
lines, e.g. `RX1 + TRIG + RX2`. TX1 counts as transmit (`RX1 is on while TX1 is on` is warned), TX2 and RX2 are
general-purpose.

**Atten** is a dropdown of all 64 combinations, sorted by total and showing the steps (`5 dB (1+4)`, `5 dB (5)`, …,
`42 dB (1+2+4+5+10+20)`), plus **keep**. A new step starts at 0 dB; choose keep on RF pulses that should stay at the
level set before them. The rules are in section 3.4a; the steps of an attenuator error are outlined in red, and the
line above the diagram says which steps clash. Its hint "a step without RF should have Atten = keep" is older than
these rules (a step without RF no longer switches the attenuators): follow the fix the error text names instead —
delay the later step, give both pulses the same attenuation, or set the later RF step to keep (section 3.4b).

**Timing.** A pulse starts *Delay* after the chosen edge of its *After* pulse. `prev` (the default) is the pulse in
the row above, so a table with all delays at 0 plays the steps back to back; a delay of 95 µs on a `prev`/`end` row
is the gap after the previous pulse. `START` is t = 0 of the scan. A step number times the pulse from an earlier
pulse, for example an AUX pulse 10 µs after the *start* of the acquisition window. Pulses may overlap: two pulses on
the same output are ORed. The one rule is that pulses start in row order. An After that is not an earlier step
(also odd characters in a hand-edited file) stays in the box in red and the compiler reports it.

Click a step number (or into any box of a row) to select it, then use **+ Add step**, **Insert above**,
**Duplicate**, **Delete**, **▲ Up**, **▼ Down**; **Upload**, **Save…** and **Open…** are at the right of the same
toolbar. The step buttons keep numbered *After* references (and a file's loop references) pointing at the same
steps. Delete re-points an After that named the deleted step to `prev` and logs it; Up / Down logs a warning when a
step ends up timed from a later one.

*Repeats.* **× times** on a row plays that pulse that many times in a row (empty or 1 = once); `prev` chains each
repeat to the one before. **Gap** (greyed until × times is more than 1) is the delay of repeats 2..N, measured from
the same edge, in place of Delay; empty (`= Delay`) uses Delay. A Gap with no × times is warned about and not used.
There is no *Loop to #* column any more: a loop over a block of several steps (`loop_from` in a setup file or a
script, section 3.3) still loads, plays, is kept by Save… and is renumbered by the step buttons, but it can only be
set in the file or the script. Inside a repeated block `prev` keeps chaining across passes, and a `START` reference
in a repeated pass means "right after the previous pulse". Loops nest but may not overlap.

*Phase cycling.* Enter several phases separated by spaces, e.g. `0 180` or `0 90 180 270`. Scan 1 uses the first,
scan 2 the second, and so on, wrapping round. The cycle length is their least common multiple; **show scan** picks
which scan of the cycle the diagram shows, and the scan count is rounded up to whole cycles. Your acquisition
software still has to apply the matching receiver sign or phase.

### 5.5 Timing diagram

Ten pulse lanes in GPIO order plus an **Atten** lane: a filled bar wherever an output is high, a thin baseline where
it is low, unused outputs grey. The Atten lane draws the level as bars labelled with the total in dB, the darker the
more attenuation; **Show Attenuators** replaces it with the six raw lines GP10–GP15 (the Graph window opens
with all sixteen). The header shows the first error (✖), warning (⚠) or ✔, the summary, **show scan** (sequence only) and
**Fit view**. The time axis has labelled major ticks and minor ticks, and faint grid lines run up through the lanes.
The dashed line is the end of the scan; with an external trigger a ⚡ marks the trigger wait at t = 0. The mouse wheel
zooms around the pointer, dragging pans, double-click or **Fit view** shows the whole scan (or the programmed part if
the period is much longer). Pulses closer together than a pixel are merged visually, so a 1000-pulse comb still
draws as a solid block. A failed compile with more states than the Pico holds is not drawn.

### 5.6 Log and Query PICO

The log (below the tabs on the Manual tab) shows connection events, uploads (with rounding notes and warnings), runs,
`DONE`, scope data files and anything the Pico says on its own. It keeps the newest 5000 lines; the same line repeated
straight after itself is shown once as `text (×N since hh:mm:ss)`. Lines left from before a reconnect show as
`pico: stale event … (not acted on)`, in red if they hold `FAULT` (a `FAULT` read just as the link closed, or still
queued at Disconnect or Quit, is logged white on red and switches RF off all the same). A `FAULT` and a failed RF off
are the lines shown white on red. A reply that came after its command had timed out shows as
`pico: late reply dropped: OK …` (warning colour; section 5.8). `EVT link overflow` (SPI) shows as a warning.
Unexpected program errors are logged as `internal error … - please report it`, with the traceback in `errors.log` next
to the config file (`~/.pico-ppg-software/errors.log`, rotated at 1 MB). **Query PICO** (section 5.2) is meant for the bench
checks in the README (`*IDN?`, `OE 1`, `SET ffff`, `STATUS?`) and for looking inside when something is odd; after a
command the GUI re-reads `STATUS?`, so the run state and the TTL button stay truthful.

### 5.7 Keyboard shortcuts and command line

F5 = Run, Esc = Stop (also in the Graph window), F11 = full screen, Ctrl+Shift+E = Engineer window, Enter in Query
PICO = Send, ↑ / ↓ there = history. `python3 pico_ppg_software.py --port COM5` connects at start; `--run` also presses Run
once connected; `--board ver2` (or `rev1`) uses that timing board's lanes for this run, whatever Engineer > System
says (section 5.2c1). `PPG_QT=pyqt6` forces PyQt6.

### 5.8 How the GUI keeps itself consistent

- Edits are debounced by 250 ms; Run and Upload flush a pending edit first, so what runs is always what you see. The
  GUI remembers the words it last uploaded (`MainWindow.uploaded`); Run re-uploads only when they changed.
- **Device I/O off the GUI thread.** A 100 ms timer (`_tick`) does no I/O of its own: it asks the poll thread
  (`IOWorker` *poll*) for the timing Pico's events and, when due, `STATUS?` (every 0.5 s while running, 1.5 s idle,
  0.1 s after one went unanswered), with the 0.3 s `POLL_TIMEOUT`. The results are shown on the GUI thread. A
  `STATUS?` read before a command the GUI sent since is not shown. All of the scope's I/O runs on the *scope* thread.
  `GuiLink` puts every exchange with the timing Pico under one lock, so the poll thread and the GUI thread never
  interleave on the port.
- **The commands that switch things stay on the GUI thread**, in order: Run, Stop, OE, uploads, Query PICO, the RF
  off after a `FAULT` or a lost link (`_rf_off_after`), and the switch-off at Quit and at a Stop after a lost link
  (`_make_safe`: RF off, STOP, OE 0), whose STOP and OE 0 wait at most the 0.3 s `POLL_TIMEOUT` each. Stop / Esc, the
  TTL button, the STOP before an upload and Query PICO use the 2 s command timeout, so a silent Pico can hold
  the window that long (plus up to 0.3 s while a background poll lets go of the port; a command gives up after
  `GuiLink.LOCK_WAIT`, 5 s). The `STATUS?` read after a command uses the 0.3 s timeout.
- **A late reply** (one that arrives after its command timed out, for example a `STATUS?` answered just after
  0.3 s) is dropped wherever it is read: before the next command, by the background poll (`PicoLink.poll_events`)
  and, when it arrives as the answer to `STATUS?`, by `GuiLink.status`, which asks once more (a second stray reply
  counts as no reply). It is logged as `pico: late reply dropped: OK …` (warning colour) and never shown as the
  Pico's state or handed out as an event. It also proves the Pico is alive, so a Pico that answers every poll late
  gives a *no reply* message on each poll, not a lost link; one that says nothing at all is still lost after three
  commands.
- **A lost link** (USB unplugged, `LinkLost` after three unanswered commands, a firmware stuck in the REPL) goes
  through `_lost()`: the link is closed, the label shows `connection lost` or `timing Pico not answering (REPL?)`, the
  log names what the Pico was left doing, an experiment stops and the HP 8656B's RF goes off at once, because a USB
  reset does not stop the PIO and the run may go on. Nothing is latched. The Status panel shows `RUN ?` / `TTL ?`.
  Recovery: press **Stop**: it connects to the same port again and switches everything off there (`_make_safe`: RF
  off, STOP, OE 0), then sends its own `STOP`.
- A Run is live while the scope arms: a Stop, a `FAULT`, a lost link or the experiment's end in that time cancels
  `RUN` (`Run cancelled before RUN: …`). While a Run or Upload is being prepared, Run, Upload, Query PICO, static
  levels and Run experiment wait, and Open…, Save…, the Engineer window and the scope's Browse… are refused
  (`wait: a Run is being prepared`). An upload blocks the window behind a wait cursor, so no edit, second Run or
  console `CLEAR` can slip in between its lines. **A `FAULT` is still read during it** (`_upload_watch`, the upload's
  progress callback): at the first `W` line and then every 0.1 s it takes any `FAULT` the timing Pico has sent
  (`GuiLink.take_faults`; other events stay queued for the poll, in order). A `FAULT` switches the HP 8656B's RF off
  at once (its `R2` goes out between two `W` lines), and the upload ends before `COMMIT` (`upload stopped before
  COMMIT: the timing Pico reported a FAULT during it`, or `… the link to the timing Pico was lost`). Before each
  upload the GUI forgets what it last uploaded (`CLEAR` empties the Pico), so after a failed or stopped upload the
  next Run uploads again.
- **Quit** asks while anything could still drive the transmitter (a run, the outputs on, a static TX or phase level,
  RF on, or a link lost while running); Yes switches everything off (connecting again first after a lost link). The
  HP 8656B gets `R2` on the way out unless its RF is known to be off; the device threads end before the window goes.
  At Quit and at Disconnect alike, the events still queued (read by the window's own commands, or just arrived, and
  not yet handed out by a poll) are taken before the link closes (`_take_events`, `_set_aside_all`): they are logged
  as stale, and the first `FAULT` among them is logged white on red (`FAULT from the timing Pico (read as its link
  closed): …`) and switches RF off, as a `FAULT` read by a poll at that moment does.
- **Only what got through is shown as off.** After a switch-off (`_make_safe`) whose `STOP` or `OE 0` did not get
  through, the window keeps showing the run or `● TTL ON`, so the TTL button can send `OE 0` again; the log lists
  what failed (`quit: …; FAILED: …` with a message box, or `Stop after the lost link: nothing got through; FAILED:
  …`). What the Pico was left doing before a connection (`pico_left`) counts as live until a `STATUS?` reply or a
  switch-off that got through says otherwise, so a lost link, Disconnect or Quit after such a failure still treats the
  Pico as possibly live.
- An exception that escapes a Qt slot is logged (`install_excepthook`) instead of letting PyQt6 abort the program
  while the Pico may be pulsing.
- Without pyserial installed, or with no Pico, everything except the hardware buttons works: you can write, preview
  and save programs.

---

## 6. Command reference

### 6.1 Serial protocol (timing Pico)

Plain text over USB CDC (any baud rate; 115200 is used), one command per line ended by LF or CR. Commands are
case-insensitive. Every command is answered by exactly one line starting with `OK` or `ERR`, except `W`, which is not
answered. Numbers in replies are decimal unless stated. A malformed argument gives `ERR` with the parser's message,
and a line over 1024 characters gives `ERR line longer than 1024 characters`.

| command | reply | errors |
|---|---|---|
| `*IDN?` | `OK PICO-PPG,3.8,ch=16,fsys=150000000,maxwords=32768,chip=RP2350,grid=0,ref=ext10MHz,board=ver2` (firmware 3.7 and older: `PPG10-PICO`) — firmware version, channel count, system clock in Hz, buffer size in words, chip, the start grid in clocks (`GRID_CLOCKS`: 0 while `IF_HZ` is 0, section 8) the clock source (`ext10MHz` with the PICO_NMR_EXT10MHZ build, `xtal` on the crystal or with stock MicroPython) and, from 3.6, the timing board (`board=ver2` when the GP20 strap is low, else `board=rev1`; section 4.1). Firmware 3.1 and 3.2 also carry `intlk=on` or `intlk=off` (section 4.7) | — |
| `PING` | `OK pong` | — |
| `CLEAR` | `OK`. Starts a new upload: the receive counter, checksum and the current sequence are reset. | `ERR busy - STOP first` |
| `W h1 h2 … h32` | none. Appends up to 32 words, each as 8 hex digits (fewer digits accepted, more than 32 bits refused). Send as many lines as needed. | latched and reported by `COMMIT` |
| `COMMIT n sum idle` | `OK words=n cycles=c` — n words (an even number: pattern, hold, pattern, hold, …) are now the current sequence, c = clocks per pass. `sum` = 32-bit sum of all words, 8 hex digits; `idle` = the pattern held when stopped, 4 hex digits (`0000` with the default 0 dB idle, `fc00` for 42 dB). | `ERR expected n words, received m` · `ERR odd word count: every state is a pattern word and a hold word` · `ERR checksum mismatch - resend` · `ERR bad word 'x'` · `ERR sequence longer than 32768 words` · `ERR busy` (a `W` arrived while running) · `ERR line longer than 1024 characters` (an over-long `W` line) · `ERR busy - STOP first` |
| `RUN n` | `OK running scans=n`. Plays the sequence n times; `RUN 0` plays until `STOP`. `RUN` alone = `RUN 1`. | `ERR pass count must be >= 0 (0 = until STOP)` · `ERR no sequence loaded` · `ERR already running` · `ERR more than 1024 passes need passes >= 50 us; use RUN 0 or a longer period` |
| `STOP` | `OK stopped after k` — k passes had started (0 when nothing ran). The outputs go to the idle pattern at once. | — |
| `OE 1` / `OE 0` | `OK oe=1` / `OK oe=0`. Enables / disables (Hi-Z) both 74ACT244s. From 3.7 `OE 1` (outputs off) first checks +5V on J4, about 1 s (section 4.7). | `ERR no +5V on J4 - outputs stay off`; `ERR busy - STOP first (OE 1 checks +5V on J4 with the outputs idle)` (3.7) |
| `AUDIO hh` | `OK audio=hh`. Shifts one byte into the 74HCT595 for the audio-filter muxes and latches it (bits 0–2 I address, 3 I enable, 4–6 Q address, 7 Q enable; the D4 filter board VER 1.0 ignores both enables, its EN is always on). Allowed while running. | — |
| `SET hhhh` | `OK`. Holds a static pattern: 4 hex digits, bit n = GPn (`SET ffff` = all high, `SET 0011` = 0° and TX, `SET fc00` = all six attenuator steps in). Stays until the next `SET`, `STOP`, `RUN` or `COMMIT`. Needs `OE 1` to reach the connectors. | `ERR busy - STOP first` |
| `STATUS?` | `OK running=0 scans=0 req=0 oe=0 trig=0 words=0 cycles=0 audio=aa` — running flag; passes (while running: started so far; once ended: played, which after `STOP` or a `FAULT` is the number actually played; 0 at boot); passes requested; output enable; level of GP17; words in the current sequence; clocks per pass; audio-filter byte (firmware 3.1 and 3.2 also report `intlk=` after `oe=`, section 4.7) | — |
| anything else | | `ERR unknown command XYZ` |

A note on the word *scans*: the firmware counts **passes through the buffer** and calls them scans in `RUN`,
`STATUS?`, `STOP` and `DONE`. Without phase cycling one pass is one scan. With a K-scan phase cycle one pass is K
scans; the GUI multiplies by K when it displays counts.

**Unsolicited lines** (never a reply to anything):

| line | when |
|---|---|
| `EVT ready` | once, when the firmware starts |
| `DONE n` | the n-th and last pass has finished; the outputs hold the idle pattern |
| `FAULT underrun after N of M passes - outputs disabled` | a run over 1024 passes whose refill fell more than 1022 passes behind; OE off, halted |
| `FAULT firmware error <type>: <text>` | an unexpected exception in the main loop, or a `halt()` that failed inside `STOP`, `SET`, `COMMIT` or `RUN` (then sent just before that command's `ERR` reply); OE off, halted (tried once more), the firmware carries on |
| `EVT link overflow` | SPI only: reply lines were dropped while no master read them (section 6.5) |

Over SPI a damaged command frame is answered `ERR bad SPI frame` (a damaged `W` line gets no reply). The GUI logs
every `FAULT` white on red and switches the HP 8656B's RF off (section 5.2c).

**A complete session by hand**, as you would type it in Thonny's shell, `mpremote`, or Query PICO. It loads a
two-state sequence — TX and 0° on for 5 µs, then everything low for 95 µs — and runs it 10 times:

```
*IDN?
OK PICO-PPG,3.8,ch=16,fsys=150000000,maxwords=32768,chip=RP2350,grid=0,ref=ext10MHz,board=ver2
OE 1
OK oe=1
CLEAR
OK
W 00000011 000002ea 00000000 000037a6
COMMIT 4 00003aa1 0000
OK words=4 cycles=15000
RUN 10
OK running scans=10
DONE 10
STATUS?
OK running=0 scans=10 req=10 oe=1 trig=0 words=4 cycles=15000 audio=aa
OE 0
OK oe=0
```

The first state is pattern 0x0011 (0° + TX) held for 750 clocks, so x = 746: words `00000011 000002ea`. The second is
pattern 0 held for the remaining 14 250 clocks of the 100 µs period, x = 14 246: words `00000000 000037a6`. The
checksum `00003aa1` is the 32-bit sum of all four words, and the last `COMMIT` argument is the idle pattern.
`core.compile_setup(setup)` produces exactly these words for a Manual program with 0° and TX on, delay 0, width 5 µs,
a 100 µs period, and the scan attenuation (`att_manual`) at its default 0; with `att_manual="4+5"` (9 dB) it gives
`00003011 000002ea 00000000 000037a6`, sum `00006aa1`.

### 6.2 Python API (`ppg_core.py`, `hp8656b.py`, `dsox.py`)

```python
import ppg_core as core

# --- build a program ---------------------------------------------------------------
s = core.Setup(mode="sequence", period="3 s", scans="8", trigger="internal", att_lead="10us", att_idle="0")
trims = dict(tx_lead="1us", tx_lag="1us", path_lead="2us", path_lag="2us")   # the defaults are 0
s.steps = [                                  # phase="-" on every step that is not RF: the default "0" is a 0° pulse
    core.Step(label="90x",  after="START", delay="50us", duration="5us",  phase="0 180", on=["TRIG"], atten="1+4", **trims),
    core.Step(label="180y", after="prev",  delay="95us", duration="10us", phase="90",    atten="0", **trims),
    core.Step(label="acq",  after="prev",  delay="20us", duration="500us", phase="-",    on=["RX"]),
    core.Step(label="aux",  after="3", edge="start", delay="10us", duration="1us", phase="-", on=["AUX"]),
]

# --- compile -----------------------------------------------------------------------
comp = core.compile_setup(s)                 # fsys and max_words default to 150 MHz and 32768; never raises;
if not comp.ok:                              # no minimum period and no TX duty check (section 3.4)
    raise SystemExit("\n".join(comp.errors))
print(comp.summary())                        # 38 states, scan 3 s, 2-scan phase cycle, resolution 6.667 ns
print(comp.scan_pulses[0]["TX"])             # [(7350, 8400), (22350, 24150)]: TX wraps each phase pulse by its 1 us trims
print(comp.scan_pulses[0]["VAR"], comp.scan_pulses[0]["FIX"])   # [(7200, 8550)] [(22200, 24300)]: 5 dB on VAR, 0 dB on FIX
print(comp.scan_pulses[0]["AUX"])            # [(28500, 28650)]  clocks: 10 us after the RX window starts
print(comp.placed)                           # [(0, 7500, 8250), (1, 22500, 24000), (2, 27000, 102000), (3, 28500, 28650)]
print(comp.att_changes)                      # [(4500, 5120), (19500, 0)]: 5 dB (1+4) from 30 us, 0 dB from 130 us
print(core.atten_label(comp.idle))           # 0 dB (none)
print(comp.warnings)                         # []

# --- talk to the Pico --------------------------------------------------------------
link = core.PicoLink()
print(core.PicoLink.ports())                 # [('COM5', 'COM5  [Pico] USB Serial Device', True)]
link.open("COM5")                            # LinkError if no PICO-PPG (or PPG10-PICO) firmware answers; PortBusyError if held
comp = core.compile_setup(s, link.fsys, link.max_words)   # the Pico's real clock and buffer size
link.output_enable(True)
link.upload(comp)                            # CLEAR + W... + COMMIT
link.run(comp.passes)                        # RUN 4  (8 scans / 2-scan cycle)
import time
while not any(e.startswith("DONE") for e in link.poll_events()):
    time.sleep(0.05)
print(link.status())                         # {'running': '0', 'scans': '4', 'req': '4', 'oe': '1', 'trig': '0', ...}
link.output_enable(False)
link.close()
```

`LinkError` is raised for an `ERR` reply or a timeout; `LinkLost` (a `LinkError` and an `OSError`) after three
unanswered commands in a row; `OSError` when the port goes away. Other entry points:
`core.parse_time("3 ms")` → `0.003` (seconds); `core.fmt_time(3.3e-8)` → `'33 ns'`; `core.pattern_names(0x011)` →
`'0° + TX'`; `core.Setup.from_json(open("x.json").read(), notes)`; `link.cmd("SET ffff")` for any raw command;
`core.atten_combinations()`, `core.parse_atten("1+4")`, `core.atten_label(bits)`; `core.check_experiment_item(...)`.

The signal generator from a script:

```python
import hp8656b
gen = hp8656b.HP8656B()
gen.open("COM7", "prologix")                 # returns the GPIB address used: 7 (the default) for Prologix
# gen.open("GPIB0::9::INSTR", "visa")        # VISA: the resource's own address (9); an address that contradicts it is refused
# gen.open("", "ni_usb", 7)                  # NI GPIB-USB-HS over USB: "" or "auto" = first adapter, or its serial number
gen.set_frequency(141.51803e6)               # sends "FR 141.51803 MZ"
gen.set_level(-20)                           # sends "AP -20 DM"
gen.rf(True)                                 # "R3"; gen.rf(False) sends "R2"
gen.write("AM 30 PC")                        # any raw program code: one command, printable ASCII, not starting with '+'

import ltc20                                 # the Conductus LTC-20 on the same bus, through gen's adapter
tc = ltc20.LTC20(gen, address=15)            # factory address 15 (0-15); sensor=2 reads input 2
tc.identify()                                # "*IDN?;"
tc.temperature()                             # 77.123 (K): "QSAMP?1;" -> "  77.123K;"; LTCError for no sensor, -1.00, not K
tc.set_setpoint(80)                          # "SETP1,80.000;", read back with QSETP?1, SCONT when not in CONTROL
tc.read_all()                                # {'t', 'sp', 'heater', 'state', 'errors'}: one poll
tc.release()                                 # "SLLOCK0;": its front panel works again; tc sends nothing more
gen.bus_query(15, "QHEAT?;")                 # any instrument on the bus: write, then read up to EOI (1 s)
gen.close()                                  # also forgets frequency_hz, level_dbm and rf_on
```

`bus_query(address, cmd, timeout_s=1.0)` / `bus_write(address, cmd)` talk to another address on the 8656B's adapter
(Prologix: `++addr`, `++eot_char 10` / `++eot_enable 1` once, `++read eoi`, and `++addr` back before the next 8656B
command; VISA: a second resource on the same board; NI: `device_write` / `device_read`). One exchange at a time (a
lock), so a device thread may call them. No reply or nobody listening: `SigGenError`, the link stays; an adapter or
bus failure: `SigGenLinkError`, the driver closes (the 8656B goes with it). Nothing is logged by them.

`open(target, backend="prologix", address=None)` checks the address (0–30, `ValueError` otherwise) and, for Prologix,
asks `++ver` (the reply is kept in `gen.adapter`). `ValueError` means a value out of range (nothing sent);
`SigGenError` a refused command or a failed open; `SigGenLinkError` (a `SigGenError` and an `OSError`) an adapter or
bus failure during a write, after which the driver has closed itself. Writes time out after 1 s.
With `ni_usb` (built in: `ni_usb_hs.py`, needs pyusb + libusb), `open` pulses IFC and switches REN on, `gen.adapter`
names the adapter (`NI GPIB-USB-HS 01C3FC19`), each command goes out as `device_write(address, cmd + "\n", eoi=True)`,
a write nobody takes (GPIB error 8 NO_LISTENER or 5 NO_BUS) raises a plain `SigGenError` and keeps the connection,
a GPIB timeout, any other GPIB error or a USB error raises `SigGenLinkError` and closes it, and `close()` switches REN
off (the 8656B back in LOCAL). `hp8656b.ni_adapters()` lists the adapters' serial numbers (`[]` without pyusb or
libusb). The driver on its own:

```python
from ni_usb_hs import GpibUsbHs, GpibError, find_adapters
find_adapters()                              # ['01C3FC19']: serial numbers, USB descriptors only
gp = GpibUsbHs(serial=None, pad=0)           # None: the first adapter; the adapter is GPIB address 0
gp.open()                                    # claim, ready-wait, 26 chip init writes, IFC -> controller-in-charge
gp.find_listener(7)                          # (True, 0x20): command bytes only, then NDAC / NRFD read back
gp.remote_enable(True)                       # REN on (gp.ren_state follows it)
gp.device_write(7, b"FR 10 MZ\n")            # UNL UNT LAD7 MTA0, ATN off, the bytes with EOI, UNL UNT
gp.close()                                   # REN off, chip reset, USB released; never raises
```

`GpibError` is an `OSError` with `.code` in linux-gpib's numbering (5 NO_BUS, 8 NO_LISTENER, 10 TIMEOUT, which raises
the subclass `GpibTimeout`), so catch it before `OSError`. A USB read that times out sends the adapter's STOP request
and reads its aborted reply (error 1). `command()` refuses SDC, GET, TCT, LLO and DCL unless `allow_dangerous=True`.
With `PPG_NO_VISA=1` in the environment (the switch `dsox.py` uses for emulators and previews) `hp8656b.ni_adapters()`
scans nothing and `gen.open(..., "ni_usb")` refuses (`ni_usb_hs.py` itself does not look at it), so a preview never
touches a real adapter.
`freq_command(hz)` keeps its zeros below 1 kHz (`FR 100 HZ`); levels that round to zero are sent as `AP 0 DM`.

The scope from a script:

```python
import dsox
res, why = dsox.find_resources()             # USB instruments, and why the list is empty ('' otherwise)
scope = dsox.DSOX2002A(log=print)
scope.open(res[0])                           # *IDN? (asked again behind a device clear if the first try fails)
scope.apply({"acq_type": "AVER", "acq_count": 16, "trig_source": "EXT"})   # checks every value first; returns True
scope.arm(16)                                # :TER? read first, then :RUN averaging 16 (clamped to 2..65536)
scope.wait_armed(1.0)                        # polls :AER?
# ... run the Pico ...
traces = scope.acquire(require_trigger=True) # {ch: (t, v, info)}; channel by channel, scope.failed lists failures
dsox.save_csv("fid.csv", traces, {"program": "cpmg"})
scope.close()
```

`apply` fits the points to what the acquisition type delivers (`points_setting`) and the count to 2–65536
(`clamp_count`), and reads the error queue afterwards (`scope.errors`, `check_errors()`). It sends `:WAVeform:POINts`
only in NORMal mode (AVER); the RAW points (NORM, HRES) go out in `acquire`, after `:STOP`, because a running scope
takes at most `POINTS_WHILE_RUNNING` (50 000). I/O times out after 3 s for commands, longer for waveform blocks in
proportion to their size; a timeout (also pyvisa-py's `ValueError('[Errno 60] Operation timed out')`) or a
`VI_ERROR_IO` sends a device clear and raises `ScopeError` (its text says `device clear sent` or `failed`), and three
in a row or a lost link close the session and raise `ScopeLinkError` (if the link goes after channel 1 has arrived,
`acquire` returns it and `connected` is False). The clear (`_clear`) is VISA's `clear()`, or where that fails
(pyvisa-py: `VI_ERROR_NSUP_OPER`) `usbtmc_clear(inst)`: INITIATE_CLEAR and CHECK_CLEAR_STATUS through the session's
own pyusb handle, then the halt cleared on both bulk endpoints. `_drain_after_clear` then reads `:SYSTem:ERRor?`,
drops the `-310` and logs the rest. With `PPG_NO_VISA=1` set (`dsox.visa_off()`), `find_resources()` returns
`([], "VISA scan off (PPG_NO_VISA)")` and `open()` refuses a resource; `open(…, dev=…)` still works.
`FakeScope(fail=…)` stands in for the instrument in the tests (`'idn'`, `'idn_once'`, `'stale'`, `'empty'`,
`'short'`, `'notrig'`, `'ch2'`, `'io_ch2'`, `'lost_ch1'`, `'lost_ch2'`, `'hung'`, `'lost'`, and `'stuck'`: the
parser hangs from the start, raising what pyvisa-py raises, until a device clear; `jam()` makes it hang later). Like
the real scope it refuses more than 50 000 points (`-222`) while it runs, and every clear queues `-310`.
`FakeScope(pyvisa_py=True)` looks like a pyvisa-py USB session: `clear()` raises `VI_ERROR_NSUP_OPER` and a fake
pyusb device takes the USBTMC clear; `clear_fails = True` makes that clear time out too.

### 6.3 GUI controls at a glance

| do this | to |
|---|---|
| ↻, choose the port, **Connect** | talk to the timing Pico |
| **○ TTL OFF** → **● TTL ON** button | enable the '244s (nothing reaches the connectors until you do) |
| Manual tab, tick **On**, fill Delay/Width/Pulses/Interval | independent pulses per output |
| Manual tab, Static levels → **Apply** | hold outputs high by hand |
| Pulse sequence tab, **+ Add step**, fill the row | write a sequence step by step |
| **Atten** on the first RF pulse, **keep** on the others | set the transmitter attenuation |
| **× times** (and **Gap**) on a step | repeat that pulse (a block of steps: `loop_from` in the file, section 3.3) |
| Phase **—** on a step | make it a plain RX / TRIG / AUX pulse, not RF (a new step is a 0° RF pulse) |
| several phases in one **Phase** field | phase-cycle over scans |
| **show scan** | look at each scan of the phase cycle |
| **F5** / **Esc** | run / stop |
| wheel, drag, double-click on the diagram | zoom, pan, fit |
| the grips, **⧉ Graph window** | share the space between controls and diagram |
| **Query PICO** | send any raw command from section 6.1 |
| **Save…** / **Open…** | keep a program |
| **Ctrl+Shift+E** | the Engineer window: password, link (USB or SPI), system settings |

### 6.4 Sensor Pico protocol (removed)

The sensor Pico, its firmware `firmware/sensor.py`, its protocol and `SensorLink` were removed on 2026-10-01 together
with the interlock; the git history keeps the last version (an earlier one is in
`legacy/pre_review_2026-09-27/firmware/`). A board still running it answers `*IDN?` with `OK PPG10-SENSOR,…`, so
Connect refuses it: *… is not the timing Pico (it says: …)*.

### 6.5 SPI link

`PicoLink.open` accepts a port name, a transport spec dict, or an open transport; the link only calls `write(bytes)`
and `read()` on it. SPI is optional (`TRANSPORT = "spi"` at the top of `main.py`, with `spi_link.py` and
`spi_frame.py` copied next to it; the PC must run the matching `transport.py` and `spi_frame.py`) and **has not been
run on silicon**: the framing, `SpiTransport` and `spi_link.py`'s Python, DMA and PIO logic are tested on the PC
against a model, but the pin timing is not.

**Frames**, both directions: `mark n_lo n_hi hsum payload psum`. `mark` is `C0` (master to slave, one command line,
no newline) or `A5` (slave to master, reply and event lines). The length is `n = n_lo | n_hi << 7`, both bytes below
0x80, n ≤ 1024 (`MAX_FRAME`). `hsum = csum(n_lo, n_hi)` and `psum = csum(payload)`, with `csum = (sum + 0x5A) & 0xFF`;
there is no psum when n = 0. While the slave has nothing to say it streams the idle frame `A5 00 00 5A`.

**Master** (`transport.SpiTransport`, on the Pi's SPI0: CE0 = the timing Pico): every complete line
becomes one command frame. MISO is one continuous stream: every byte clocked is kept, including those clocked during
command writes. Each `read()` clocks a 12-byte probe, then only the bytes a partial frame still lacks; on a bad
header or psum it drops the leading `A5` and scans on (`bad_frames` counts the frames dropped for a bad psum). The slave never resends, so a frame
that fails its checksum is lost and the command it answered times out. MISO reading all 0x00 or all 0xFF for 0.2 s
raises `OSError: no SPI slave answering on spiB.D`, which the GUI treats as a lost link; a Pico whose Python has
stopped but whose PIO and DMA still run keeps streaming idle frames and shows up only as reply timeouts.

**Slave** (`spi_link.SpiLink`, two state machines on PIO1): RX samples MOSI on SCK rising edges into a 4 kB DMA
ring; TX drives MISO only while CS is low and releases it within a few PIO clocks when CS goes high. Both start every
transaction on a byte boundary; a byte cut short by CS is dropped, and an empty TX FIFO sends 00. A reply is a DMA
transfer chained to the idle channel, so the idle stream restarts in hardware. `CommandParser` turns frames into
lines; a damaged command frame is answered `ERR bad SPI frame` (a damaged `W` line gets no reply; `COMMIT` then
refuses the upload). While no master reads, the Pico keeps at most 2 kB of reply text: the oldest lines are dropped
behind one `EVT link overflow` line, and a backlog goes out in frames of at most 1024 bytes. The limit is about
1 MHz SCK; start at 500 kHz. Bench-check the pins with a logic analyser (MISO released at CS high, byte alignment,
margins at 500 kHz and 1 MHz) before trusting it. Before that, `tests/mpy_spi_check.py` runs `spi_frame.py` and the
builtins `spi_link.py` relies on under MicroPython itself, with no SPI wiring: `micropython tests/mpy_spi_check.py`,
or `mpremote mount firmware run tests/mpy_spi_check.py` on a spare Pico (section 10).

---

## 7. The setup file (JSON)

`Save…` writes the whole window as one JSON file; `Open…` restores it. Times are stored as you typed them. This is a
complete file, as `Setup.to_json()` writes it (a phase-cycled echo train: steps 2–3 looped 16 times, the 180° pulse
and the acquisition on keep, the acquisition window marked `"phase": "-"`, and one Manual output; its trims are the
defaults, 0):

<!-- generated: setup (python3 docs/src/doc_tables.py --write) -->
```json
{
  "mode": "sequence",
  "period": "3 s",
  "period_manual": "3 s",
  "scans": "8",
  "scans_manual": "1",
  "trigger": "internal",
  "trigger_manual": "internal",
  "manual": [
    {"enabled": false, "delay": "0", "width": "1us", "count": "1", "interval": "10us"},
    {"enabled": false, "delay": "0", "width": "1us", "count": "1", "interval": "10us"},
    {"enabled": false, "delay": "0", "width": "1us", "count": "1", "interval": "10us"},
    {"enabled": false, "delay": "0", "width": "1us", "count": "1", "interval": "10us"},
    {"enabled": true, "delay": "10us", "width": "5us", "count": "1", "interval": "10us"},
    {"enabled": false, "delay": "0", "width": "1us", "count": "1", "interval": "10us"},
    {"enabled": false, "delay": "0", "width": "1us", "count": "1", "interval": "10us"},
    {"enabled": false, "delay": "0", "width": "1us", "count": "1", "interval": "10us"},
    {"enabled": false, "delay": "0", "width": "1us", "count": "1", "interval": "10us"},
    {"enabled": false, "delay": "0", "width": "1us", "count": "1", "interval": "10us"}
  ],
  "att_manual": "0",
  "att_lead": "10us",
  "att_idle": "0",
  "att_idle_manual": "0",
  "steps": [
    {"label": "90x", "after": "START", "edge": "end", "delay": "50us", "duration": "5us", "phase": "0 180", "atten": "1+4", "tx_lead": "0us", "tx_lag": "0us", "path_lead": "0us", "path_lag": "0us", "on": ["TRIG"], "loop_from": "", "loop_times": "", "loop_gap": ""},
    {"label": "180y", "after": "prev", "edge": "end", "delay": "95us", "duration": "10us", "phase": "90", "atten": "", "tx_lead": "0us", "tx_lag": "0us", "path_lead": "0us", "path_lag": "0us", "on": [], "loop_from": "", "loop_times": "", "loop_gap": ""},
    {"label": "acq", "after": "prev", "edge": "end", "delay": "20us", "duration": "500us", "phase": "-", "atten": "", "tx_lead": "0us", "tx_lag": "0us", "path_lead": "0us", "path_lag": "0us", "on": ["RX"], "loop_from": "2", "loop_times": "16", "loop_gap": ""}
  ],
  "siggen": {"frequency_mhz": "141.518", "level_dbm": "-20", "rf_on": false},
  "siggen_manual": {"frequency_mhz": "17.5", "level_dbm": "0", "rf_on": false},
  "audio": {"i": "10k", "q": "10k", "link": true},
  "audio_manual": {"i": "10k", "q": "10k", "link": true}
}
```
<!-- end generated: setup -->

`mode` records which program tab was active (`manual` or `sequence`, any case; anything else refuses to load). `on`
uses the keys of section 3.1 (a list, or text such as `"RX, AUX"`); `phase` is the text of the Phase field; `after`,
`edge` and `delay` are the timing reference of each pulse and `atten` its attenuator setting (`""` = keep; a missing
`atten` means `"0"`, 0 dB). `loop_from` / `loop_times` / `loop_gap` are the loop, its count and its Gap (section
3.3; files from before 2026-10-07 have no `loop_gap`, which means none). **A missing `phase` means `"0"`, a 0° RF
pulse with TX**: write `"phase": "-"` on every acquisition, RX, TRIG or AUX step of a hand-written file. Files saved
by the GUI always carry `phase`, so they open as they were. Every per-tab setting has a `<key>_manual` twin for the
Manual tab (section 3.3). A tab with an LTC-20 temperature adds `"temp": {"setpoint_k": "77.5", "tolerance_k": "0.1",
"hold": "10"}` and
`"temp_manual": {…}` (both, or neither when no tab sets one). Values are converted to the field's type: `true`/`false` or `0`/`1` for `enabled`, `rf_on`
and `link`, text or numbers for text fields; `null`, lists or objects in a text field make the load fail with a
message naming the field. Missing fields get their defaults (section 3.3: phase `"0"`, trims and attenuator lead 0),
so hand-written files can be short, and files from older versions (no `after`/`delay`, trims set once for the whole
table, `VAR1`/`VAR2`/`ADC`/`SCOPE`) load. Files saved before 2026-10-01 also carry an `"interlock": {"mode": …}`
object (the reset mode of the interlock, since removed); it is ignored on Open and not written again.

Since 2026-10-07 **Save…** also writes the Scope / Data tab's acquisition settings, as a last key (shown wrapped here):

```json
  "scope": {"ch1": true, "ch1_scale": 0.5, "ch1_offset": 0.0, "ch2": true, "ch2_scale": 0.5, "ch2_offset": 0.0,
            "coupling": "DC", "timebase": 0.0001, "delay": 0.0, "trig_source": "EXT", "trig_slope": "POS",
            "trig_level": 1.0, "acq_type": "AVER", "acq_count": 16, "points": 1000}
```

It is optional. Files without it (older ones, `bench/setups`) open as before and leave the Scope tab as it is, and a
setup without scope settings (`Setup.scope == {}`, a script's) is saved without the key, so the example above is still
complete. Open… and every Experiment program put these settings on the Scope tab before the Run arms the scope. Only
they travel with the program: the data folder, file prefix, auto-acquire and VISA resource stay in
`~/.pico-ppg-software/config.json`. A bad value never stops a load: it is left out and logged (sections 3.3 and 5.2e).

**The timing board.** A file saved on the VER 2.0 board starts with `"board": "ver2"`: its ten Manual outputs are in
VER 2.0's GP order and its steps' `on` names VER 2.0 lines. A file without `"board"` (every file from before VER 2.0,
and every file saved on rev1 / VER 1.1, written as before) is for the rev1 lanes. Opening a file saved for the other
board moves it onto the board in use by job (`Setup.from_json`): TX ↔ MIX, RX ↔ RX1, AUX ↔ RX2, for the Manual
outputs and the steps' outputs alike. A Manual output whose job the board in use has not (FIX / VAR on VER 2.0, TX1 /
TX2 on rev1) is left off, and the log names it (`this file was saved for the rev1 / VER 1.1 board: its outputs are
moved to this VER 2.0 board's lanes by job (TX → MIX, RX → RX1, AUX → RX2); Manual output FIX has no lane here and is
left off`); a step's line with no lane here is ignored with the usual note. A `"board"` this version does not know
is refused.

An experiment list (`.exp.json`) is `{"items": [{"path": "…", "repeat": "1", "enabled": true}, …], "settle": "1 s"}`.
A row with a temperature adds `"temperature": "77.5"` (K), `"tolerance": "0.2"` (K, optional) and `"equilibrate": "20"`
(a bare number is minutes), and the
list then has `"t_band": "0.1"` (K); a list without temperatures is written exactly as before. A relative `path` is
looked for beside the list first, then relative to the folder the GUI was started from (the bench lists); Save list…
writes a file in the list's folder or below it relative to it (`"echo.json"`, `"more/t2.json"`), as PICO Pulse Designer
does. A row's `path` may be another `.exp.json` (one level; relative paths inside it are found from its own folder).

---

## 8. Limits and timing numbers

<!-- generated: limits (python3 docs/src/doc_tables.py --write) -->
| quantity | value | where it comes from |
|---|---|---|
| time resolution | 6.667 ns | one system clock at 150 MHz; multiples of 20 ns are exact; multiples of 100 ns (15 clocks) keep a 10 MHz IF phase from scan to scan |
| shortest pulse, shortest step, closest non-coincident edges | 33.3 ns (5 clocks) | `MIN_STATE` = `OVERHEAD` + 1: four clocks of PIO overhead per state plus x ≥ 1 |
| longest single state | 28.6 s | 32-bit hold word; longer holds are split into equal chunks, invisibly |
| longest time any field accepts | 24 h | `MAX_TIME_S`; `parse_time` refuses more (and inf, nan) |
| shortest period | the program + 33.3 ns (5 clocks) | no fixed minimum (the 3 s software minimum was removed with the interlock on 2026-10-01): with an internal start the period must outlast the programmed part by one shortest state; with an external trigger it is a hold-off and may be 0. The sample's and the amplifier's recovery time are the operator's to leave |
| longest period | 24 h | a long idle tail costs one state per 28.6 s: a 2 min period with one pulse is 6 states (12 words) |
| states per pass | 16 384 (32 768 words, 128 kB) | `MAX_WORDS` in the firmware (halved if the allocation fails), reported in `*IDN?`; checked before any word is built |
| pulses per Manual output | 8 192 | n pulses need 2n − 1 states; `MAX_PULSES` is this number for the default buffer |
| steps after unrolling loops | 32 768 | `max_words`, a memory guard; the state budget is the real limit |
| phase cycle length | 64 scans | `MAX_PHASE_CYCLE`; the whole cycle must fit in the buffer |
| scans per run | 2 147 483 647 (0 = until Stop) | `MAX_SCANS` |
| passes per run | any; above 1024 passes each pass must be ≥ 50 µs, or use Scans = 0 | runs of up to 1024 passes are armed in full at RUN; longer ones are refilled by Python (`MIN_SHORT_PASS_US`), and a refill that falls 1022 passes behind ends the run with `FAULT underrun` |
| gap between passes | none: the next pass starts on the next clock | DMA chaining |
| pass count | exact | control list + refill |
| attenuation | 0–42 dB in 1 dB steps, 64 combinations | six TTL lines; lead time default 0 s, idle default 0 dB (none) |
| TX duty cycle | not checked | the 10 % warning was removed with the interlock on 2026-10-01: keep within the amplifier's duty-cycle rating |
| external trigger latency | ≈ 4 clocks (27 ns), ±1 clock | input synchroniser + 2 instructions (the emulator models 2 clocks) |
| skew between outputs | 0 inside the Pico; the '244s add a few hundred ps | one `out pins` for all sixteen pins |
| VER 1.1 gate outputs (J1–J8, J19–J26) and the Driver Board VER 1.0 (J4–J21) | on about 100–145 ns and off about 70–110 ns after TRIG (at the switch pin), by channel and part spread; each gate pulse 37–53 ns shorter at the switch pin than programmed (nominal); the same edge 6–18 ns apart between channels from the J175 threshold spread alone and about 28–33 ns with every part spread, so a common offset cannot fix it. A gate programmed shorter than about 53–100 ns gives no output at all (where in that range depends on the TC4428A delay model); short gates come out as runts and may leak RF. Measure the assert and release delays of every channel on the built board and enter them in Engineer > System > Gate delays (section 5.2c1): the compiler then plays each gate early by its own delays and refuses a gate under 133 ns (20 clocks) as played; without that table program no gate under about 133 ns. Hold −VSW within ±0.2 V of the value you calibrate at (about 4.5–4.8 ns of pulse width per volt) (simulated: bench/zfswha_sim issue 2.2, audit B-01/B-02, re-simulated as audit 2026-10-17 B1-01/B1-02/B1-11, ranges as corrected by the refuters, fix round 2026-10-19) | the switch driver: on edge slower than off edge; compensated per channel and edge from the measured table (section 5.2c1), not without one |
| absolute accuracy | VER 1.1: the 10 MHz reference (HP 8656B time base); rev1: the Pico 2 crystal, typically ±30 ppm | XIN × PLL |
| STOP latency | under about 1 ms after the command arrives; USB adds a millisecond or so | main loop + DMA abort |
| upload time | not yet timed on silicon for a full 32 768-word buffer (expect seconds) | the firmware reads the port byte by byte in Python; `COMMIT` waits up to 20 s |
<!-- end generated: limits -->

The external-trigger latency in the table is the design figure (cycle count plus the emulator); bench case X
(`bench/BENCH_TEST.md`, `X_ext_trigger`) measures it, and its spread, on silicon. With `IF_HZ` set in
`firmware/main.py` (reported as `grid=` in `*IDN?`), set `trigger_grid_ns` in `bench/criteria.json` to one grid step
(100 ns at a 10 MHz IF) before running case X. The table is generated by `docs/src/doc_tables.py`, which must carry
the same text.

---

## 9. Troubleshooting

| symptom | meaning | what to do |
|---|---|---|
| Port list is empty | pyserial missing, or the Pico is not enumerated | `pip install pyserial`; press ↻ after plugging in; on Linux add yourself to `dialout` |
| *Port busy* box: "… is busy: another program has it open …" | another program has the port open for exclusive use (`mpremote`, a second copy of the GUI, …) | close it and connect again. The other way round: while the GUI is connected, `mpremote` fails with *failed to access* — press Disconnect first |
| "No pulse-programmer firmware (PICO-PPG) answering on COM5 …" | MicroPython is running but `main.py` is not, or the Pico sits in the REPL | copy `firmware/main.py` to the Pico as `main.py`, unplug/replug |
| "COM5 is not the timing Pico (it says: …)" | the port is another device: a GPIB adapter, another MicroPython board, or a board still running the removed sensor firmware (`PPG10-SENSOR`) | choose the timing Pico's port |
| "The timing Pico on COM5 reports ch=10 …: its firmware is out of date" | an old 10-channel `main.py` | copy the current `firmware/main.py` again |
| The Connect label's tooltip says `v3.1` or `v3.2`; `*IDN?` may carry `intlk=off` or `intlk=on`, and `STATUS?` an `intlk=` field | the Pico runs firmware from before 2026-10-01, which still has the interlock check | the GUI does not read `intlk=`, but such a Pico may refuse `OE 1` and `RUN` (`ERR interlock open`, below). Copy the current `firmware/main.py` to the Pico to get 3.3 (section 4.7) |
| `ERR checksum mismatch - resend` | a `W` line was corrupted or lost | press Upload again; if it repeats, check the USB cable |
| `ERR busy - STOP first` | a run is in progress | press Stop (the GUI does this by itself before uploading) |
| "TTL stays OFF: the timing board has no +5 V on J4 …" / `ERR no +5V on J4 - outputs stay off` | firmware 3.7 found no +5V at `OE 1`: J4 is unplugged or its supply is off (the USB cable powers only the Pico) | plug in the 5 V supply on J4, then press TTL again (section 4.7) |
| TTL ON is greyed out | a run is playing: the +5V check needs the outputs idle | press Stop, TTL ON, then Run |
| `ERR more than 1024 passes need passes >= 50 us` | very short scans with a very large count | use Scans = 0 and Stop, or a longer period |
| "Edges only 6.667 ns apart at t = …" | two outputs switch within 33 ns of each other but not at the same time | make the times identical or 33 ns apart |
| "The sequence lasts X but the period is only Y" | program longer than the period | increase Period |
| "'…' is too long (at most 24 h)" | a time field holds more than a day (or a number too large to be finite) | type a real time |
| "The attenuator change for step N … cannot come before its RF pulse starts …" | an RF pulse at a different level starts before the earlier attenuated pulse's gates close (its end + the larger of TX lag and FIX/VAR lag, 0 by default), so a visible gap can still be too short | delay the step by the time named, give both the same attenuation, or set its Atten to keep (section 3.4a) |
| "… so both paths would be open during an RF pulse …" | a 0 dB and an attenuated RF pulse are closer than the FIX/VAR lag / lead | delay the step, or shorten the trims named |
| "Step N switches its attenuators only T before its RF pulse …" (warning) | the attenuators get less than the lead time to settle | move the pulse later, or accept it |
| "Step N would start … before the pulse played before it" | a pulse is timed to start earlier than the row above it | change its After, edge or delay, or move the row |
| A setup file does not open ("unknown mode …", "Step 2: delay must be text …") | the file holds something the loader cannot convert | fix the named field (section 7) |
| HP 8656B: "no GPIB adapter answered" / "not a GPIB adapter" | wrong port, or the adapter did not answer `++ver` | choose the adapter's port; a clone that does not answer `++ver` is refused |
| HP 8656B does nothing after Apply | wrong address, adapter not in controller mode, or a code the unit does not accept | check the address on the instrument (default 7), watch its display, try Query HP-IB with `FR 100 MZ` |
| "HP 8656B RF OFF FAILED", `? RF unknown`, `RF ?` | R2 did not reach the generator | switch RF off on the front panel; reconnect |
| HP 8656B (NI GPIB-USB-HS): "no instrument answered at GPIB address 7 …" | the 8656B is off, set to another address, or not cabled; the adapter and the connection are fine | switch it on, check its address and the cable, send again (no reconnect needed) |
| HP 8656B (NI GPIB-USB-HS): "pyusb is not installed …" / "cannot open the NI GPIB-USB-HS: no GPIB-USB-HS (3923:709b) found" / "… NoBackendError …" | pyusb or libusb is missing, or the adapter is not plugged in | `pip install pyusb`, `brew install libusb`; plug the adapter in and press ↻ |
| HP 8656B (NI GPIB-USB-HS): "cannot open …: USBError: [Errno 13] / [Errno 16] … (is another program using it?)" | another program holds the adapter (NI-VISA, a probe script, a second GUI), or on Linux no access to the USB device | close the other program; on Linux add a udev rule for 3923:709b |
| HP 8656B (NI GPIB-USB-HS): "released, REN not cleared …" in the log | the adapter was gone or stopped answering when the link closed | set the 8656B to LOCAL on its front panel; plug the adapter in again and Connect |
| Attenuators sit at 0 dB between scans | the idle attenuation default is 0 dB | choose another *Transmitter Idle* setting in the tab's run settings |
| Attenuators at 0 dB while the board is powered and its outputs are disabled | RN3 (the pull-ups on the six attenuator lines) is not fitted | fit RN3 so that "no drive" means 42 dB. With the board unpowered, 0 dB (or any setting) is expected: RN3 goes to the board's own +5 V (README, Outputs and wiring) |
| The first pulse of a scan looks too strong, weak or ragged | the attenuators were still switching | Pulse sequence tab: raise the Attenuator lead or the first pulse's delay. Manual tab: start VAR-path RF at least 15 µs after the scan start, or set Transmitter Idle to the scan attenuation. The compiler warns in both tabs |
| Outputs stay at 0 V although the diagram shows pulses | the '244s are disabled | press the TTL button (`● TTL ON`, `OE 1`); check that GP16 goes low |
| Outputs are at 3.3 V logic levels | probing the Pico pins, not the '244 outputs | probe the connectors |
| `ERR interlock open`, or `FAULT interlock open …` in the log | a Pico still on firmware 3.1 or 3.2 with its interlock check on (3.2 turns it on by itself in the 10 MHz build) and the loop open: nothing on J15; a timing board of sheet 5.5, where GP20 is not connected; or a timing board from sheet 5.6 on with +5V_DRV off, where GP20 (DRV_STAT) reads high | copy the current `firmware/main.py` (3.3) to it: the interlock is gone (section 4.7) |
| `FAULT underrun after N of M passes` | a run over 1024 passes whose refill loop fell behind | use Scans = 0 and Stop, or longer passes; report it |
| "connection lost" / "timing Pico not answering (REPL?)", and the HP 8656B's RF switched off | USB dropped, the Pico reset, or its program stopped | press Stop: it connects again and switches everything off there (RF off, STOP, OE 0). A USB reset does not stop the PIO: the run may have gone on |
| Status `RUN ?` / `TTL ?` after Disconnect | Disconnect leaves a running program running | connect again to see or stop it |
| `pico: late reply dropped: OK …` in the log | a reply came after its command had timed out; it is not taken as the reply to another command, nor as the Pico's state | harmless when rare; if it comes with `no reply to 'STATUS?'` on every poll, the Pico answers too slowly: check the USB cable and hub |
| "upload stopped before COMMIT: the timing Pico reported a FAULT during it" (or "… the link to the timing Pico was lost") | a `FAULT` during an upload (RF was switched off at once) or a lost link; no `COMMIT` was sent | clear the cause; the next Run uploads the program again |
| Query PICO: "not sent: one command per line …" | the line held a line break or another control character | type one command per line |
| The scan counter lags in continuous mode with very short scans | the count is sampled by Python | cosmetic; the run itself is unaffected |
| The Pico prints `FAULT firmware error …` | an unexpected exception, or a stop that failed inside a command (an `ERR` reply follows it); the outputs were switched off and the sequence halted, and the GUI switched the HP 8656B's RF off | note the text; if `STATUS?` still says `running=1`, press Stop again (it retries the halt); reconnect and please report it |
| Scope / Data: "not connected (pyvisa-py needs pyusb …)" or no USB instrument | the USB backend is missing | README *Scope / Data tab* install line |
| Scope / Data: "not connected (VISA scan off (PPG_NO_VISA))" | `PPG_NO_VISA` is set in the environment (emulator and preview windows set it) | start the GUI without it for the real scope |
| `scope: device clear sent as a USBTMC clear on the open USB session (this VISA has no device clear)`, then `scope error (read after a device clear): +109,"No Data For Operation"` | the scope stopped answering (its parser hung on a waveform query) and was freed with a USBTMC clear, since pyvisa-py has no VISA device clear; +109 is the scope's own note on the aborted waveform query | nothing: the session is kept and the next command works. Three timeouts in a row disconnect the scope (*connection lost*); `device clear failed …` means the clear did not get through: Connect again, or power-cycle the scope |
| "scope did not trigger during the run" | no TRIG edge reached EXT TRIG, or the scope armed too late | check the TRIG cable (J9 → EXT TRIG) and the trigger level |
| "Run cancelled before RUN: …" | Stop, a `FAULT`, a lost link or a reconnect, or a dialog open while the scope armed | press Run again |
| "internal error … - please report it" | a bug | send `~/.pico-ppg-software/errors.log` |

To get back to a REPL for updating the firmware: close the GUI (or press Disconnect), then in Thonny press Stop
(Ctrl-C: the firmware switches the outputs off and halts first), or `mpremote cp firmware/main.py :main.py`; or hold
BOOTSEL while plugging in to reflash MicroPython.

---

## 10. The test suite

```
python3 tests/test_all.py                    # about half a minute (plus about a minute for the PCBs with KiCad); ends "N checks, 0 failures"
python3 tests/test_qt.py                     # the GUI, headless, under PySide6 and PyQt6 (the Pi's binding) side by side
python3 tests/test_qt.py --pyqt6             # one binding only (--pyside6, or --one: the one pico_ppg_software.py picks)
python3 tests/test_qt.py --sequential        # the two bindings one after the other
python3 tests/test_bench.py                  # the bench kit (bench/): under a minute; ends "N checks, 0 failures"
python3 kicad/check_netlist.py --all         # the schematics (needs KiCad's kicad-cli)
python3 docs/src/doc_tables.py               # the tables of this manual against the code (package zip only, not in git)
micropython tests/mpy_spi_check.py           # spi_frame.py and what spi_link.py needs, under MicroPython (unix port)
mpremote mount firmware run tests/mpy_spi_check.py    # the same on a Pico (nothing is written to its flash)
```

`tests/mpy_spi_check.py` is the MicroPython self-test for the SPI framing: it runs `spi_frame.py`, and the builtins
`firmware/spi_link.py` relies on, under MicroPython with no SPI wiring, and ends `PASS <n> checks` (exit 0) or
`FAIL <k> of <n> checks`. Run it from this folder. On a Pico, `mpremote mount` serves `firmware/` from the PC, so
nothing goes to flash, but the running `main.py` is interrupted for the run: use a spare Pico, or the timing Pico with
RF off and the outputs disabled, and reset it afterwards. `test_all.py` runs it under CPython and checks that it
keeps to MicroPython syntax.

`test_all.py` needs only CPython 3.8+ and pyserial (its KiCad section uses kicad-cli when it finds one).
`tests/mocks/` contains stand-ins for the MicroPython modules (`machine`, `rp2`, `uctypes`, `micropython`) so that the
real `firmware/main.py` can be imported on a PC. The `rp2` mock captures the PIO program from the `@rp2.asm_pio`
decorator and `hw.py` runs it with a cycle-accurate interpreter, together with a DMA model that reproduces channel
chaining, the 4 kB ring, null triggers, CTRL.BUSY and the CTRL.EN rule of RP2350-E5, and the atomic XOR / SET / CLR
aliases of SHIFTCTRL. `fw_host.py` runs a firmware file behind a pseudo-terminal (a 0x03 byte acts as Ctrl-C).
`support.py` is the plumbing the scripts share: MicroPython's time functions, the check counter, the condition waits
`wait_until`, `wait_event` and `read_until`, and `FirmwareProcess`, which starts an emulated Pico, waits for its
`EVT ready`, keeps its stderr in a log (shown when a run fails) and kills it however the run ends. `spi_emu.py` models
the PIO, DMA and an SPI master, so the real `firmware/spi_link.py` runs on the PC.

The suite's sections, as it prints them:

1. the PIO program from `firmware/main.py`: reference programs played through the emulator, every word exact;
2. every compiler error and warning with its exact text; 2b referenced delays, no minimum period (a setup file's
   old `interlock` object ignored), HP 8656B commands; 2b2 the instrument drivers' failure paths (Prologix `++ver`,
   busy ports, VISA errors, scope timeouts, empty and short blocks, no trigger, lost links); 2c/2c2 the attenuators
   and the TX / FIX / VAR gates; 2c3 the VER 2.0 board (its lanes against the schematic generator's, each lane alone
   through the PIO, MIX around RF, no path gates, the RX1 / TX1 warnings, a 0 dB pulse holding the attenuators until
   its gates close, files moved between the boards by job); 2d per-tab settings and the audio byte; 2f SPI (frames, `SpiTransport` against a
   byte-level fake slave and dead slaves, `spi_link.py` on the bit-level model, `tests/mpy_spi_check.py` under
   CPython, `SerialTransport`'s exclusive open, the two `spi_frame.py` copies identical); 2h bad numbers, the state
   budget, attenuator and path conflicts, file loading, the config (an older file's interlock keys dropped),
   `PicoLink`;
3. 200 random Manual programs and 200 random sequences against independent reference implementations (plain delay
   arithmetic, and a jump-back sequencer with loop counters and its own attenuator rules), on rev1 and again, the
   same programs, on VER 2.0 (the reference follows the board: no path gates, nothing bypasses the attenuators);
4. the firmware behind a pseudo-terminal driven by `PicoLink`: finite, continuous, phase-cycled, externally triggered
   and 1500-pass runs, `STOP`, `SET`, `OE`, `AUDIO`, corrupted and over-wide words; 4b the firmware's guards, the
   `halt()` order and its FIFO flush through the SHIFTCTRL XOR alias, a failed `halt()` (OE off, `FAULT` before the
   `ERR`), `STOP` halting before any re-arm, `DONE` only once the DMA chain has ended (a stall mid-chain is neither
   `DONE` nor an under-run) and holding the idle pattern, the under-run `FAULT`, Ctrl-C, over-long and non-ASCII
   lines;
5. the KiCad generators: stored outputs up to date, the rev1 sheet (J15 the spare header on GP20), the VER 1.1 draft
   checked net by net against rev1 (the 10 MHz chain, the reference watch, the OE_N fail-safe, R11–R16 220 Ω, RN2,
   the switch driver; no J15, DRV_STAT on GP20), the dropped rev2 option refused, and with kicad-cli a fresh netlist
   export of both sheets;
6. the test scripts themselves: every fixed wait says why. It fails on a bare `time.sleep` in `test_all.py` or a bare
   `pump()` in `test_qt.py`;
7. the VER 1.1 clock: the MicroPython board definition for the 10 MHz reference on XIN;
8. the VER 1.1 PCB: the router tests, then the board rebuilt from its schematic, routed and checked by KiCad's DRC
   (needs KiCad's Python and kicad-cli), its BOM LCSC numbers and CPL rotations.

**How the tests wait.** A wait for something that happens ends as soon as it has: `support.wait_until`, `wait_event`
and `read_until` in `test_all.py`, `wait_for` (a 20 ms step; neither Qt binding wraps `QTest.qWaitFor`) and `settle()`
(posted events drained and the debounced recompile run at once) in `test_qt.py`. A fixed wait is left only where the
time itself is the point (a check that something does NOT happen, a simulated device's own delay, a pace the test
sets, bytes the firmware takes in that nothing outside it shows), and its line carries a comment saying so. A new test
follows the same rule, or section 6 fails. `test_qt.py`'s `settle()` and `io_idle()` read a few private names of
`pico_ppg_software.py` (`_flush_edits`, `_debounce`, `_workers`, `IOWorker.busy()`): rename them in both files together.

`test_qt.py` runs the Qt window headless against the emulated timing Pico, a fake scope and a fake HP 8656B adapter:
connection and per-tab settings, a run, the Scope / Data tab, the Experiment tab, the password and the Engineer
window, a second window on the VER 2.0 board (its rows, each lane's static level on its own GP pin of the emulated
Pico, the CW-RF question, the MIX columns and the Outputs tick list clicked, a rev1 file opened, Engineer > System,
an unknown board, `--board`), a `FAULT` from the timing Pico (RF off, nothing sent to the Pico, nothing latched), the layout, the review
fixes, the device threads and the switch-off path (RF off first, every kind of `FAULT`, a lost link and the Stop after
it, Disconnect, Quit, pasted lines in Query PICO, the CW question, a late `STATUS?` reply, an older Pico's `intlk=`
ignored, a switch-off that did not get through, a `FAULT` queued at Disconnect or Quit, a `FAULT` during an upload). A
plain run tests both Qt bindings, each in its own process; a binding that is not installed is reported and left out
(`PPG_QT=pyqt6` in the environment works like `--pyqt6`). It fails after `TEST_QT_TIMEOUT` seconds (900) instead of
hanging; a message box nobody expected fails the run, and any other modal dialog still open after `TEST_QT_MODAL_S`
seconds (10) fails it at once; `SHOTS=1` writes screenshots. A run takes well under a minute (about 27 s for the
default run of both bindings side by side); most of that is time the GUI itself sets (experiment pauses, lost-link
detection).

`test_bench.py` tests the bench pulse-verification kit in `bench/` (procedure: `bench/BENCH_TEST.md`), in the style of
`test_all.py`. The kit's ten test programs are compiled with this compiler, run from Experiment lists, and recorded
with the DSOX2002A through the Scope / Data tab; `bench/pulse_check.py` compares every recorded edge with the compiled
program and concludes PASS, FAIL or INCOMPLETE. The script checks:

- B1: the generated setup files and Experiment lists are current (`bench/cases.py --check`), and every setup loads,
  compiles as the GUI compiles it and fits its scope window; the long hold's split and fall come after the scope's
  pre-trigger fill; every output has its own pattern in *master*; *sso* keeps the probed
  pair quiet while six outputs of its '244 switch.
- B2: the CSV format round trip, through `dsox.save_csv`, the same way the Scope tab writes it.
- B3: the analyser's expected timeline equals the firmware's, cycle for cycle, for all 45 captures, on the emulator
  (`fw_host.py`) and on the in-process PIO interpreter.
- B4: clean simulated captures (`bench/simulate_capture.py`, the scope armed as on the bench, the edges of a
  source-terminated 1 m coax) give PASS and *the pulses are good*.
- B5: every injected fault gives FAIL on the right check, the long hold's drop-out and lost second word included;
  B5b: the same in a session (the faulty capture analysed with the clean ones of its position, as on the bench),
  where a pulse one clock late on a channel with a single pulse, and a slip between scans, are named on the right
  channel.
- B6: the robustness cases: undersampled and averaged data, a failed channel, an unknown or changed setup,
  incomplete coverage, the ppm limit, a probe on the wrong output, a 50 Ω termination, and a report without
  matplotlib.
- B7: the command lines; no emulator is left running.
- B8: the real GUI, offscreen (`bench/gui_rehearsal.py`), started as `bench/bench_gui.py` starts it: every setup file
  through Open…, every Experiment list through Open list… (every row *ready*), every list run on an
  emulated Pico with a simulated scope, the CSVs saved by the GUI itself, the analysis of them (PASS), and the owner's
  configuration untouched after the bench window closes. Skipped when no Qt binding imports.
- B9: the analyser cannot be fooled: truncated records, a wrong delay or timebase, a missing channel, X with one scan,
  a simulated capture in a bench session, a setup saved over, a re-take on the wrong pins, fsys in the header, and
  the report's end-of-test reminder.
- B10: the physics: the TI IBIS driver corners pass, a 22 Ω or 0 Ω series resistor fails on overshoot, and ground
  bounce on the *sso* case's quiet line.

It needs no scope or Pico. The captures on real hardware are the bench session itself.

**What needs real hardware.** The emulator does not model the RP2350 silicon itself, so the bench checks in the
README are the first real test. Still to confirm on a Pico: the per-state overhead of 4 (section 4.2); `halt()` with
the RP2350-E5 workaround (with a scope on GP0–GP16, `STOP` a run several times: no further states after it and no
all-low pulse; then, with a static level held, `SET` another level, upload and `RUN` again: no all-low pulse, and the
next run starts normally; `SET`, `CLEAR` and `COMMIT` are refused while a run is going, so only `STOP` acts on one);
the FIFO flush through the SHIFTCTRL XOR alias (the idle pattern appears at once after `STOP` and `SET`, with no
stale state words after it); `DONE` after finite runs of 1, 1024 and 1500 passes, which relies on `DMA.active()`
reading CTRL.BUSY and on the control channel's read address; the time a full 32 768-word upload takes; the
byte-level USB reader (`*IDN?`, `PING`, a full upload); and the whole SPI link (`tests/mpy_spi_check.py` checks its
framing under MicroPython first). The register addresses the firmware relies on are defined near the top of
`main.py`: `PIO0_FDEBUG` (stall flag), `PIO0_TXF0`, `PIO0_SM0_SHIFTCTRL` and its XOR alias
`PIO0_SM0_SHIFTCTRL_XOR`, and the `AL3_READ_ADDR_TRIG` alias of the data channel.

---

## 11. Changing things

**Renaming or re-ordering outputs.** Edit `core.OUTPUTS` only; names, colours, bit values, the GUI tables, the
diagram and the JSON keys all follow it. If you change a `key`, old JSON files using that key will no longer tick that
box (add it to `LEGACY_KEYS`).

**Moving the outputs.** The PIO writes GP0–GP15 as one block (`out(pins, 32)` puts the pattern word's low sixteen
bits on the sixteen pins from `OUT_BASE`, set by `out_init` with sixteen entries). You can move `OUT_BASE` in
`main.py`, but the sixteen pins must stay consecutive, the `gpio` numbers in `core.OUTPUTS` must follow, and the
control pins (`OE_N_PIN` 16, `TRIG_PIN` 17, the LEDs, the 74HCT595 pins, and in SPI mode 18, 19, 27, 28) must move out
of the way. GP20 is free on rev1; on VER 1.1 it is DRV_STAT (the +5V_DRV status); on VER 2.0 it is the board-ID strap
(R32 1 kΩ to GND, read once at start-up by firmware 3.6).

**A seventeenth output.** GP16 is OE_N, so a new line first needs OE_N and the trigger input moved to free pins
(`OE_N_PIN`, `TRIG_PIN` in `main.py`; the PIO's `in_base` follows `TRIG_PIN`), then: `PAT_BITS` / `PAT_MASK` in both
`ppg_core.py` and `main.py`, `out_init` and `NCH` in `main.py`, an `Output` in `core.OUTPUTS`, the mocks' pin-count
assertions, and the board. The hold word does not change: it is a whole 32-bit word whatever the pattern width, so
the longest state stays 28.6 s. Run the test suite; it checks that the compiler and the PIO program agree.

**A different per-state overhead.** If the bench shows five clocks per state instead of four, change `OVERHEAD` in
`ppg_core.py`, `STATE_OVERHEAD` in `main.py` and the literal reference values in `tests/test_all.py` together.

**A different system clock.** `machine.freq()` is read at start-up and reported in `*IDN?`; the GUI compiles with
the Pico's actual clock (and `upload` refuses a program compiled for another one), so setting `FSYS_TARGET =
200_000_000` in `main.py` just works; with the 10 MHz reference it must be a whole multiple of 10 MHz (the RP2350 is
specified to 150 MHz; overclocking is your call).

**GP20.** Firmware 3.6 reads GP20 once at start-up with its pull-up on as the **board-ID strap**: LOW = Pico-PPG Timing
Board VER 2.0 (R32 1 kΩ to GND), HIGH = rev1 / VER 1.1 (open); `*IDN?` reports `board=ver2` or `board=rev1` and the GUI
checks it against the board it was told to use. Firmware 3.4 and 3.5 did not touch GP20. On the built rev1 board it comes
out on J15 (pin 1 GP20, pin 2 GND; sheet rev 3.3 labels it *spare GP20*), where the interlock loop came in until
2026-10-01. On the timing board VER 1.1 (sheets 5.6-5.9) it carries the driver-supply status: LOW while +5V_DRV is present
(Q11, R82 1 kΩ, R81 22 kΩ to +3V3), so a VER 1.1 board with its driver supply on would read as `ver2` (no VER 1.1 is
built; change the detection before one is). The GUI does not show the VER 1.1 status (owner, 2026-10-08).

**The Pico-PPG Timing Board VER 1.1 (formerly rev3; draft, not built).** `python3 kicad/ppg10_board_sch.py --rev3` generates
`ppg10_board_rev3.kicad_sch` (sheet rev 5.7): the rev1 board plus the 10 MHz reference input with its reference
watch (README *10 MHz reference*) and the TC4428A switch driver of the separate 8 in / 16 out driver board on the same
PCB. It was drawn from the rev2 draft (sheets 4.0–4.4: the 10 MHz input, the reference watch and the OE_N fail-safe;
never built, dropped on 2026-10-08). GP16 drives OE_N directly, as on rev1, with the fail-safe divider on +5 V, the
'244s' own rail: R33 10 kΩ to +5 V and R83 15 kΩ to GND hold OE_N high (the outputs Hi-Z) whenever GP16 is not
driven, also while +3V3 is absent (plug-in, unplug, a +3V3 fault) or the Pico is held in reset. Lanes 0°–VAR (GP0–GP7) go through U8/U9 (74LS07), a J175 and a TC4428A per channel to OUT (J1–J8) and /OUT
(J19–J26); RN1 is 1 kΩ so a released lane reads LOW; J18 (GND, +5V_DRV, +10V, −VSW, GND, the old driver board's J25
pinout) is a keyed JST XH header. `kicad/ppg10_board_pcb.py` builds the 215 × 120 mm board (VER 1.1 is the
only board it builds; `--rev3` is accepted and changes nothing). The README section
*Pico-PPG Timing Board VER 1.1* has the details. Sheets 5.1 to 5.3 (post-audit) add the power-sequencing circuit (U18
MAX809M, Q9, Q10: the 680 Ω pull-ups run from +10V_G), the J18 clamps D3 (−VSW) and D5 (+5V_DRV) (no +10V clamp), RN4
10 kΩ pull-downs on GP0–GP7, and DRV_OK on GP28 through Q11 (LOW = +5V_DRV present; it does not detect a missing
−VSW or +10V). GP28 is also the SPI link's CS, so in SPI mode Q11 held CS low while J18 was up; sheet 5.6
(2026-10-02) moved the status to **GP20** (net DRV_STAT), and GP28 is the SPI CS only. The firmware does not read
GP20 yet. Sheet 5.4 (the
owner's decisions of 2026-09-30) keeps D4 out, makes the Q9 stage faster (R79 4.7 kΩ, R78 2.2 kΩ, R80 2.2 kΩ and C30
4.7 nF from +10V to Q9's gate), makes J18 a keyed JST XH (B5B-XH-A), and merges the rev2 draft's audit fixes: R33
to +5 V with R83 (the draft's R43) and the reference watch are on VER 1.1 too, with the references U20/U21 (the draft's
U10/U11), R87/R88 (R53/R54) and C26–C29 (C14–C17); it also brought the draft's interlock loop (J15 XH, U19, D6,
R84–R86, C25), which sheet 5.5 (2026-10-01) removed again with U5, C7, R38, R39 and C6, as the draft's sheet 4.4 had:
GP16 drives OE_N directly, R33 and R83 hold it high while GP16 is not driven, and GP20 was left unconnected until
sheet 5.6 gave it the +5V_DRV status.
Bench supply for J18: +5V_DRV 5 V, +10V 10 V, −VSW −6 to −8 V (nominal −7.5 V), current limits 400 mA, 200 mA and
150 mA. Since sheet 5.8 J18 powers the whole board (+5V_DRV feeds the board's +5V through FB1 and the Pico's VSYS
through D7); the USB cable carries data and powers only the Pico, so pulling it does not stop a run. The J18 cable is a JST XHP-5 housing with SXH-001T-P0.6 crimps (the old J25 cable does not fit); check a new
cable with a meter before first use, because a wrong wire order still can harm the board (the +10 V wire on pin 2
puts about 10 V on +5V_DRV). With sheet 5.4 the rails can come up and go down in any order [sim, sheet 5.4; not re-run
for sheet 5.8, where J18's +5V_DRV also feeds the board's +5V and the Pico]: power-up ramps of
0.1 ms or slower leave every switch OFF, power-down at any speed too, also with +5V_DRV switched off alone. Steps of
10 µs or less in the order −VSW, +10V, +5V_DRV, or plugging J18 in live, can switch every channel ON for up to about
40 µs, and a short on +5V_DRV for up to about 90 µs. Switch the RF source on last and off first, and keep it off while
you connect or disconnect J18: with −VSW missing the switches are not off. Never short OUT or /OUT for long (at −VSW
beyond about −7 V the 47 Ω takes more than its 0.75 W); switch −VSW off before you re-plug the output cables. Enter
each channel's measured delays in Engineer > System > Gate delays (section 5.2c1) and hold −VSW within ±0.2 V of the
value you measured at; without that table program no gate under about 133 ns (20 clocks). Without a
10 MHz reference the reference watch holds the Pico in reset: lift R88 to flash it or to run a Pico 2 on its own
crystal.

**Regenerating the schematics.** `python3 kicad/ppg10_board_sch.py [--rev3]` writes the sheet (no option: rev1) and
its intended-net list; `python3 kicad/check_netlist.py` (rev1; `--rev3`, or `--all` for both) exports the netlist
with kicad-cli (installed with KiCad; `--kicad-cli PATH` or `$KICAD_CLI` names it) and compares it with the
intention. `--strict` also fails on ERC errors or footprints missing from the installed library (both timing
sheets pass it); `--save` rewrites `<base>_netlist.xml` and `<base>.net`; `--stored` checks the stored XML only (and
fails if it is older than the sheet); `--no-erc` skips the ERC run. Exit status 0 = match, 1 = mismatch, 2 = could
not check. Without kicad-cli it warns and falls back to the stored XML.

**Using an RP2040 Pico instead.** The code detects the chip and the register offsets it uses are the same; the
RP2040 has 264 kB of RAM, so the buffer may shrink to 16 384 words, and the clock is 125 MHz (8 ns resolution). Not
tested on real hardware.

**Adding a command.** Add a branch to `handle()` in `main.py` that returns one `OK …`/`ERR …` string, and, if the GUI
should use it, a one-line method on `PicoLink` that calls `self.cmd(...)`. Keep changes additive: the PC side must
keep working with older firmware.

**Keeping this manual in step.** `python3 docs/src/doc_tables.py --write` regenerates the tables of sections 3.1,
3.3, 7 and 8 from the code; without `--write` it only checks them, and the version quoted in every `*IDN?` example,
the `ERR` / `FAULT` texts of section 6.1 and the file table of section 1 against the code.
