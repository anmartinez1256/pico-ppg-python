# PICO NMR Pulse Programmer: Python GUI and firmware

A pulse programmer for NMR built on a Raspberry Pi Pico 2. The timing Pico runs MicroPython firmware that plays
pulse sequences on 16 TTL outputs (ten pulse outputs, six attenuator steps). The Qt GUI on a computer designs the
sequences, uploads them and runs them, and can also drive an HP 8656B signal generator, a Neocera LTC-20
temperature controller and a Keysight DSOX2002A scope.

This package is the complete Python version: GUI 2026-12-22, firmware 3.8.

**New on 2026-12-22 (Timing Board VER 2.0):** every RF pulse of the Pulse-sequence tab now turns TX1 on by itself (before,
no RF left the transmit board unless TX1 was ticked), and new rows start with MIX lead 12us and MIX lag 7us. An RF row with
less, and a Manual phase pulse without MIX or TX1, is warned. rev1 / VER 1.1 programs play exactly as before. Not yet tried
on the real boards.

## What is in here

| path | what it is |
|---|---|
| `pico_ppg_software.py` | the GUI (start this) |
| `ppg_core.py`, `transport.py`, `spi_frame.py` | the pulse compiler, the Pico link and the settings |
| `hp8656b.py`, `ltc20.py`, `dsox.py`, `ni_usb_hs.py` | instrument drivers: signal generator, temperature controller, scope, NI GPIB-USB-HS |
| `firmware/main.py` | the timing Pico's firmware (copy it onto the Pico as `main.py`) |
| `firmware/spi_link.py`, `firmware/spi_frame.py` | only for the optional SPI link instead of USB |
| `firmware/uf2/` | MicroPython 1.29.0 images for the Pico 2 (see step 2) |
| `firmware/micropython_board/`, `firmware/build_micropython.sh` | the source and script that made the 10 MHz image |
| `try_without_hardware.py` | opens the GUI against an emulated Pico, no board needed |
| `tests/` | the test suites and the Pico emulator |
| `pi/` | one-time setup for a Raspberry Pi running the GUI |
| `docs/` | `GETTING_STARTED.md` (bench bring-up), `MANUAL.md` (full reference), `PROJECT_README.md` (wiring, boards) |

## 1. Install Python packages

Python 3.9 or newer. In a terminal, from this folder:

    python3 -m pip install -r requirements.txt

Only PySide6 and pyserial are needed for the GUI itself. The others are for the instruments and for copying the
firmware. On a Mac, the NI GPIB-USB-HS adapter also needs `brew install libusb`. On Windows use `python` instead of
`python3`.

## 2. Flash the Pico

1. **MicroPython.** Hold BOOTSEL on the Pico 2, plug in USB, and drag a UF2 from `firmware/uf2/` onto the drive that
   appears:
   - `RPI_PICO2-v1.29.0.uf2` for a Pico 2 on its own 12 MHz crystal (rev1 board, or a bare Pico for testing).
   - `PICO_NMR_EXT10MHZ-v1.29.0.uf2` for a Pico clocked from a 10 MHz reference on XIN (Timing Board VER 1.1 /
     VER 2.0, crystal removed). Flash it **before** the crystal comes off: without the crystal BOOTSEL's USB drive no
     longer works. The full procedure is in `docs/PROJECT_README.md`, section *10 MHz reference*.
2. **Firmware.** Copy the firmware onto the Pico and restart it:

       mpremote cp firmware/main.py :main.py
       mpremote reset

   (Thonny works too: open `firmware/main.py`, then *File > Save copy > Raspberry Pi Pico* as `main.py`.)
3. **Check it** (optional): in a serial terminal at 115200, `*IDN?` should answer `OK PICO-PPG,3.8,ch=16,...`.

Only one program can hold the Pico's port at a time: close the GUI before using `mpremote` or Thonny.

## 3. Run the GUI

    python3 pico_ppg_software.py --port PORT [--board ver2|rev1]

The Pico's port name depends on the computer:

| system | port looks like | how to find it |
|---|---|---|
| macOS | `/dev/cu.usbmodem1101` | `ls /dev/cu.usbmodem*` |
| Windows | `COM5` | Device Manager > Ports (COM & LPT) |
| Linux | `/dev/ttyACM0` | `ls /dev/ttyACM*`; your user must be in the `dialout` group |
| Raspberry Pi after `bash pi/setup.sh` | `/dev/pico-ppg-timing` | set up by the script |

`--board` picks the timing board's lane layout: `ver2` for the Timing Board VER 2.0, `rev1` for rev1 and VER 1.1.
Without it the GUI uses the one saved in its settings (rev1 the first time; change it in the Engineer window). You can
also leave out `--port` and pick the port in the GUI. Without a Pico the GUI still works for designing and previewing
programs.

The Engineer window (Ctrl+Shift+E) holds the board choice, gate delays and the link settings. Its default password
is `admin`; the GUI asks you to change it.

## Try it without any hardware

    python3 try_without_hardware.py

This runs the real firmware on an emulated Pico and opens the GUI connected to it, so Run, Upload and the Manual tab
behave as on the bench. macOS and Linux only.

## Tests

    python3 tests/test_all.py      # compiler, firmware under emulation, protocol: ends "N checks, 0 failures"
    python3 tests/test_qt.py       # the GUI against the emulated Pico (needs PySide6 or PyQt6)

## Safety

There is no hardware interlock. If the Pico reports a `FAULT` or the link is lost while running, the GUI turns the HP
8656B's RF off, but nothing checks the repetition period or the transmitter duty cycle: keep within your amplifier's
rating yourself.

## Licence

The project has no licence file of its own yet; ask the author before redistributing it. `ni_usb_hs.py` is a port of
the Linux kernel's GPIB driver and is GPL-2.0-only. The MicroPython images in `firmware/uf2/` are MIT licensed
(`firmware/uf2/MICROPYTHON_LICENSE.txt`).
