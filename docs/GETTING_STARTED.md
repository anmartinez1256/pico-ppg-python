# Pico-PPG-Software (formerly PPG-10) — Getting started

A step-by-step path from an empty bench to a running NMR experiment with logged data. Every step names the
file or document that has the detail. Read it top to bottom the first time; afterwards `README.md` is the
wiring and installation reference and `MANUAL.md` explains how the code works.

## 1. What you are building

| Piece | Role | Where it is described |
|---|---|---|
| Raspberry Pi 3B | runs the Qt GUI (`pico_ppg_software.py`); the timing Pico and the instruments hang off its USB ports | README *Raspberry Pi 3B setup*, `pi/` |
| Timing Pico 2 | the pulse engine: 16 TTL outputs (10 pulses on SMA, 6 attenuator steps; VER 1.1 draft: the 8 gates through an on-board −VSW switch driver), trigger in, audio-filter addresses | `firmware/main.py`, `kicad/ppg10_board.*` |
| HP 8656B | RF generator, set from the GUI through a USB-GPIB adapter | `hp8656b.py`, README *HP 8656B panel, and what a FAULT does* |
| Keysight DSOX2002A | acquires and stores the signal, triggered by the timing Pico | `dsox.py`, README *Scope / Data tab* |
| Transmitter attenuators (ZFAT-124 + ZFAT-51020) and the demodulator audio filters | switched by the timing Pico's lines | README *Outputs and wiring*, *Demodulator audio filter* |

**What switches the transmitter off, exactly.** There is no interlock: the sensor Pico, its loop wire into J15
(GP20), the alarm latch and the software limits on the repetition period and the TX duty were removed on 2026-10-01
(firmware 3.3). What is left:

- The timing Pico switches its own outputs off (OE) on an under-run or a firmware error and reports it with a
  `FAULT` line; Ctrl-C also switches them off before the REPL starts. There is no watchdog (removed in firmware 3.4,
  2026-10-08).
- The GUI logs a `FAULT` in red, switches the HP 8656B's RF off and stops an experiment, also in the middle of an
  upload; a lost link to the timing Pico does the same (on the timing board VER 1.1 also when the reference watch
  holds the Pico in reset because the 10 MHz is gone). That needs the GUI running and connected. Nothing is latched:
  Run and RF on work again at once.
- Nothing checks the repetition period or the TX duty cycle: keep within the amplifier's rating and leave the sample
  its recovery time yourself.
- J15 on the built rev1 board is a spare header on GP20. The timing board VER 1.1, a draft that has not been built, has no J15
  and reads the +5V_DRV status on GP20; GP16 drives its output enable directly, and R33 with R83 holds the outputs off
  while GP16 is not driven.

## 2. Build the board

1. Open `kicad/ppg10_board.kicad_sch` (the timing board as built) in KiCad 7 or later. The PDF next to it is the same
   sheet rendered. Its footprints are all standard-library ones (README *Schematic*). `kicad/ppg10_board_rev3.*` is
   the unbuilt draft. The `.kicad_sch` files are not in git: they come with the package zip, or
   `python3 kicad/ppg10_board_sch.py` (rev1; `--rev3` for VER 1.1) writes them.
2. Parts worth ordering exactly as drawn (rev1; for the timing board VER 1.1 order the files in `PICO_PPG/hardware/timing-board/timing-board-ver1.1/project/board_v1.1_2026-10-15/fab/`; for VER 2.0 and
   the driver board, `PICO_PPG/hardware/timing-board/timing-board-ver2.0/fab/` and `PICO_PPG/hardware/driver-board/driver-board-ver1.0/fab/`):
   two SN74ACT244DBR (U1, U2), a 74HCT595 (U3), a 74LVC1G17 (U4), the three bussed resistor networks RN1–RN3 (SIP9,
   SIP4, SIP7), ten SMA sockets and a BNC for the trigger input. (The timing board VER 1.1 is ordered assembled from its own
   BOM: 18 SMA outputs plus two SMA inputs, J16 10 MHz and J14 trigger (an SMA there, no BNC), RN1–RN4, the switch
   driver; see README *Pico-PPG Timing Board VER 1.1*.)
   `docs/chip_selection.pdf` explains each choice.
3. Wire the board to the instrument as in README *Outputs and wiring* (VER 1.1 board: README *Pico-PPG Timing Board VER 1.1*):
   SMA J1–J10 in the order 0°, 90°, 180°, 270°, TX, RX, FIX, VAR, TRIG, AUX; J12 to the six attenuator control inputs
   (with the RN3 pull-ups, so no drive from a powered board means 42 dB); J13 to the audio-filter board's J6 with a
   straight 10-way IDC ribbon (the same 2×5 box header, wired pin for pin; stripe at pin 1 on both sockets; plug it with both boards off and switch
   the filter board on with or before this one: README *Demodulator audio filter*); J14 from the scope's TRIG OUT (optional; any other source 0–5 V into High-Z, never
   above 6 V). On rev1, J15 is a spare header on GP20: leave it open (VER 1.1 has no J15). VER 1.1 board: J18 takes the
   driver supply through a keyed XHP-5 cable
   (SXH-001T-P0.6 crimps; the old J25 pin-header cable does not fit); check each wire with a meter before first use.
4. Leave the timing board's SPI header (J11) unfitted unless you use the SPI link; USB is the tested path. J10 on
   the timing board is the AUX SMA output and must be fitted.

## 3. Put the firmware on the Pico

1. Flash MicroPython by holding BOOTSEL while plugging in and copying the `.uf2` to the drive. **rev1 board:** the
   stock Pico 2 build, 1.24 or newer (`pi/RPI_PICO2-20260824-v1.29.0.uf2` is in the package). **VER 1.1 board:**
   build `PICO_NMR_EXT10MHZ-v1.29.0.uf2` with `firmware/build_micropython.sh` and flash that instead, while
   the Pico still has its crystal X1, before X1 comes off (the stock image would leave a Pico on the 10 MHz reference
   without USB); order of work in README *10 MHz reference*.
2. Nothing needs setting in `firmware/main.py`: it has no interlock and no watchdog any more (firmware 3.4).
3. Install `mpremote` (`pip install mpremote` on a Mac or PC; on Raspberry Pi OS use `pipx install mpremote` or a
   virtual environment), then, with the GUI closed: `mpremote cp firmware/main.py :main.py`, then `mpremote reset`.
4. Check it with a terminal at 115200: `*IDN?` answers `OK PICO-PPG,3.8,ch=16,…,chip=RP2350,grid=0,ref=ext10MHz,board=ver2`
   (`ref=xtal` on the Pico's own crystal, `board=rev1` on the rev1 and VER 1.1 boards); the GUI accepts the Pico only when it says `PICO-PPG` (or `PPG10-PICO`: firmware 3.7 and older) and `ch=16`. A Pico
   that answers `3.1` or `3.2` still runs firmware from before 2026-10-01, which had the interlock, and `3.3` one from
   before 2026-10-08, which had a watchdog: copy `firmware/main.py` to it again. (The GUI talks to it and ignores its `intlk=`, but a 3.2 in the 10 MHz build
   watches GP20, which VER 1.1 uses for the +5V_DRV status, and so refuses `OE 1` and `RUN` whenever GP20 reads
   high.)

## 4. Set up the Raspberry Pi

1. 64-bit Raspberry Pi OS. Unzip the package into your home folder (a folder name without spaces).
2. Plug in the flashed Pico, unplug the GPIB adapter, and run `bash pi/setup.sh` once: it installs the Qt binding
   (`python3-pyside6.qtwidgets` where the OS has it, otherwise `python3-pyqt6`) and `python3-serial`, adds you to
   `dialout`, asks the serial ports for `*IDN?` and writes a udev rule so the timing Pico is always
   `/dev/pico-ppg-timing`, and installs a desktop launcher. Check that the rule it prints names the Pico (it rewrites the
   file with whatever answered). Log out and in.
3. For the scope: `sudo apt install python3-pyvisa python3-pyvisa-py python3-usb` on the Pi (`pip install pyvisa
   pyvisa-py pyusb` plus a libusb backend on a Mac or PC, or Keysight IO Libraries / NI-VISA). For the generator: a
   Prologix GPIB-USB adapter or clone (serial) or an NI/Keysight USB-GPIB box with pyvisa. On an Apple Silicon Mac NI
   has no GPIB driver: choose the adapter type **NI GPIB-USB-HS**. Its driver is built in (`ni_usb_hs.py`, GPL-2.0,
   ported from linux-gpib) and needs only pyusb and libusb (`pip install pyusb`; `brew install libusb`).
4. Start: `python3 pico_ppg_software.py --port /dev/pico-ppg-timing`, or the launcher.
   On a Mac or PC for design work: `python3 -m pip install PySide6 pyserial` and `python3 pico_ppg_software.py`.

## 5. First power-up on the bench

Follow README *First power-up on the bench* with a scope on the outputs: `*IDN?`, `OE 1`, `SET ffff`, then one
output at a time, then the staircase from the Manual tab. Things to look at once:

- Measure one 5 µs pulse. If every state is one clock (6.7 ns) too long, the PIO autopull costs a cycle: change
  `OVERHEAD` in `ppg_core.py`, `STATE_OVERHEAD` in `firmware/main.py` and the reference values in
  `tests/test_all.py` to 5 together (MANUAL 4.2).
- Run with Scans 4: the run must end by itself (*finished: 4 scan(s)* in the log) with the outputs back at the idle
  pattern. The firmware's end-of-run check reads the DMA state, which only the emulator has shown so far (MANUAL 4.5).
- Run, then Stop, a few times over: nothing may play after Stop. Then, with a static level held (RX or an
  attenuator step high), Apply another static level, Upload and Run again: there must be no all-low glitch on any
  line, and the next Run starts normally. (The GUI refuses a static level while a run is going, and Upload stops the
  run first.)
- With the HP 8656B's RF on at a low level (into a 50 Ω load), pull the Pico's USB cable during a run: the log must
  show *connection lost* and *HP 8656B RF off (timing Pico link lost)*, and the generator's RF must go off. Plug it
  back in and press Stop: the GUI connects again and switches everything off. Nothing latches: Run and RF on work at
  once (README step 7).

## 6. The window, tab by tab

- **Top**: the Pico-2 Microcontroller panel (port, Connect, **Query PICO** for raw commands, the **TTL** outputs
  button: `○ TTL OFF` / `● TTL ON`) over the HP 8656B Signal Generator panel (adapter, port, address, Connect, RF
  on/off, Query HP-IB); beside them the **Control** column with Run (F5) and Stop (Esc), and the **Status** panel with
  three chips, TTL, RF and RUN.
- **Pulse sequence**: the run settings (period, scans, start, RF frequency / level, audio filter I/Q, idle
  attenuation, attenuator lead) on the left and the **Pulses** table beside them, with Upload, Save… and Open… in its
  toolbar; one row per pulse: After/edge/Delay, Duration, Phase, Atten, the four gate trims (TX lead / lag, F/V lead
  / Lag), an **Outputs** dropdown (RX, TRIG, AUX), **× times** and **Gap**. The pulse graph is below a grip, with
  ⧉ Graph window in its header. A pulse with a phase opens TX by itself; its attenuation picks FIX (0 dB) or VAR. A
  new row is a 0° RF pulse: set Phase to — on acquisition, RX, TRIG and AUX rows. Set Atten on the first RF pulse and
  keep on the others.
- **Experiment**: a list of saved setup files run one after the other, with a Live box (file, pass, scan, elapsed,
  remaining, finish time) and the diagram below.
- **Scope / Data**: the DSOX2002A settings, the data folder, auto-acquire after each run, the last trace.
- **Manual**: the run settings, one row per pulse output (delay, width, pulses, interval) with the scan-wide
  attenuation, and the pulse graph side by side; static levels below; the log at the bottom.
- **Ctrl+Shift+E**: the Engineer window (password, USB/SPI link, system settings).

Change the default engineer password (admin) in the Engineer window before the instrument leaves the bench.

## 7. Your first experiment

1. Manual tab: set 3 s period, 4 scans, TX 10 µs at 0 delay; Upload; press **○ TTL OFF** so it reads **● TTL ON**;
   Run. The RUN chip in the Status panel counts the scans.
2. Pulse sequence tab: the default row is already a 10 µs pulse at phase 0, 0 dB, with trims and attenuator lead 0.
   Set the *Attenuator lead* to 15 µs (the ZFAT switching time; the compiler warns while it is shorter) and the TX and F/V trims your gates need; give the row an
   attenuation and a delay of 20 µs (so its gates and the attenuator lead fit after t = 0), then add a second row
   with phase 90, `prev`/`end`, delay 95 µs and Atten **keep**, and a third with Phase **—**, Outputs RX, for the
   acquisition window. Set the period, scans and RF frequency/level for the tab; Run. If the line above the diagram
   shows an attenuator error, it names the step and the delay that fixes it.
3. Scope / Data tab: connect the scope, set EXT trigger, choose a folder, tick auto-acquire; Run again and find the
   CSV in the folder.
4. Save… the setup; add it to the Experiment tab twice with a repeat count; Run experiment and watch the Live box.

## 8. When something is off

MANUAL section 9 (troubleshooting) lists the messages and what they mean. After any change to the code, run the
tests (MANUAL section 10):

```
python3 tests/test_all.py                              # firmware emulator, compiler, drivers: "N checks, 0 failures"
python3 tests/test_qt.py                               # the GUI against the emulated timing Pico and a fake scope,
                                                       # under PySide6 and PyQt6 (the Pi's binding); --pyqt6: one
```

After any change to a schematic generator, run `python3 kicad/check_netlist.py --all`, which needs KiCad's
`kicad-cli` (installed with KiCad). Before trying the optional SPI link, run `micropython tests/mpy_spi_check.py`, or
`mpremote mount firmware run tests/mpy_spi_check.py` on a spare Pico (MANUAL 10).

## 9. Files at a glance

The full file list is MANUAL section 1: `README.md` wiring and installation · `MANUAL.md` internals, protocols,
limits, tests · `docs/` the PDF notes · `pico_ppg_software.py` GUI · `ppg_core.py` compiler and link · `hp8656b.py`,
`dsox.py`, `transport.py` instruments and link · `firmware/` the timing Pico · `kicad/` the schematics · `pi/`
Raspberry Pi setup · `tests/` the suites.
