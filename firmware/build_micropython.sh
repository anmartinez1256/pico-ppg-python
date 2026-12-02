#!/bin/bash
# build_micropython.sh - builds MicroPython for the rev2 timing Pico (10 MHz reference on XIN):
# firmware/micropython_board/PICO_NMR_EXT10MHZ on MicroPython v1.29.0, the version in pi/.
#
# Needs git, cmake, python3 and the Arm GNU toolchain (arm-none-eabi-gcc).  On macOS:
#     brew install cmake && brew install --cask gcc-arm-embedded
# Result: build_mpy/PICO_NMR_EXT10MHZ-v1.29.0.uf2 next to this script.  Flash it BEFORE the crystal comes off
# (see README, "10 MHz reference"): without the crystal the chip's BOOTSEL USB drive does not work.
set -euo pipefail
MPY_TAG=v1.29.0
HERE="$(cd "$(dirname "$0")" && pwd)"
WORK="${MPY_WORK:-$HOME/build/micropython-$MPY_TAG}"      # outside iCloud: the tree is large and full of small files
OUT="$HERE/build_mpy"

if [ ! -d "$WORK/.git" ]; then
    git clone --depth 1 --branch "$MPY_TAG" https://github.com/micropython/micropython.git "$WORK"
fi
# make cannot take a path with spaces (this project lives in iCloud Drive), so the board goes into the tree
rm -rf "$WORK/ports/rp2/boards/PICO_NMR_EXT10MHZ"
cp -R "$HERE/micropython_board/PICO_NMR_EXT10MHZ" "$WORK/ports/rp2/boards/"
make -C "$WORK/mpy-cross" -j
make -C "$WORK/ports/rp2" BOARD=PICO_NMR_EXT10MHZ submodules
make -C "$WORK/ports/rp2" BOARD=PICO_NMR_EXT10MHZ -j
mkdir -p "$OUT"
cp "$WORK/ports/rp2/build-PICO_NMR_EXT10MHZ/firmware.uf2" "$OUT/PICO_NMR_EXT10MHZ-$MPY_TAG.uf2"
echo "built $OUT/PICO_NMR_EXT10MHZ-$MPY_TAG.uf2"
