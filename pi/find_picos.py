#!/usr/bin/env python3
"""List the Pico-PPG timing Pico on this machine and, with --rules, print the udev rule giving it the fixed name
/dev/pico-ppg-timing (and the PPG-10 name /dev/ppg10-timing, which settings saved before 2026-10-21 may name).  Every
MicroPython board has the same USB vendor/product, so the rule goes by USB serial number."""
import sys, time
try:
    import serial
    from serial.tools import list_ports
except ImportError:
    sys.exit("pip/apt install pyserial first")

IDS = ("PICO-PPG", "PPG10-PICO")             # the timing firmware's *IDN? id: firmware 3.8 on, and 3.7 and older

def probe(dev):
    try:
        s = serial.Serial(dev, 115200, timeout=0.5)
        time.sleep(0.2)
        s.reset_input_buffer()
        s.write(b"*IDN?\n")
        t_end = time.time() + 1.5
        while time.time() < t_end:
            line = s.readline().decode(errors="replace").strip()
            if line.startswith(tuple("OK " + i for i in IDS)):
                s.close()
                return line[3:].split(",")[0]
        s.close()
    except Exception:
        pass
    return None

found = []
for p in list_ports.comports():
    ident = probe(p.device)
    if ident in IDS:
        found.append((p.device, ident, p.serial_number or "?"))
if "--rules" in sys.argv:
    for dev, ident, sn in found:
        print(f'SUBSYSTEM=="tty", ATTRS{{serial}}=="{sn}", SYMLINK+="pico-ppg-timing ppg10-timing", MODE="0660", GROUP="dialout"')
    if not found:
        print("# no Pico-PPG timing Pico answered *IDN? - plug it in and run again", file=sys.stderr)
else:
    for dev, ident, sn in found:
        print(f"{dev}  {ident}  serial {sn}")
    if not found:
        print("no Pico-PPG timing Pico found")
