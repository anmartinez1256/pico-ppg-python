#!/bin/bash
# Pico-PPG-Software (formerly PPG-10) on a Raspberry Pi 3B (64-bit Raspberry Pi OS): install the GUI's dependencies,
# serial-port permissions, a fixed name for the timing Pico and a desktop launcher.   Run once:  bash pi/setup.sh
# (again on a Pi set up before 2026-10-21: it replaces the PPG-10 udev rule and launcher with the new ones)
set -e
HERE="$(cd "$(dirname "$0")/.." && pwd)"
echo "== packages"
sudo apt-get update
if apt-cache show python3-pyside6.qtwidgets >/dev/null 2>&1; then
    sudo apt-get install -y python3-pyside6.qtwidgets python3-pyside6.qtgui python3-pyside6.qtcore python3-serial
else
    sudo apt-get install -y python3-pyqt6 python3-serial          # Bookworm: PyQt6 is the packaged Qt 6 binding
fi
echo "== serial port permission (log out and in again afterwards)"
sudo usermod -aG dialout "$USER"
echo "== fixed device name: /dev/pico-ppg-timing (and the old /dev/ppg10-timing, for settings saved with it)"
python3 "$HERE/pi/find_picos.py" --rules | sudo tee /etc/udev/rules.d/99-pico-ppg.rules
sudo rm -f /etc/udev/rules.d/99-ppg10.rules                   # the PPG-10 rule: the new one makes both names
sudo udevadm control --reload-rules && sudo udevadm trigger
echo "== desktop launcher"
mkdir -p "$HOME/.local/share/applications"
sed "s#@DIR@#$HERE#g" "$HERE/pi/pico-ppg-software.desktop" > "$HOME/.local/share/applications/pico-ppg-software.desktop"
rm -f "$HOME/.local/share/applications/ppg10.desktop"         # the PPG-10 launcher
echo "done.  Start with:  python3 $HERE/pico_ppg_software.py --port /dev/pico-ppg-timing"
