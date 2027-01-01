#!/usr/bin/env bash
# Builds docs/radar.wasm from both firmware projects.
# Needs: git, and `pip install ziglang==0.17.1` (a C++ compiler that targets WebAssembly).
set -euo pipefail
cd "$(dirname "$0")"
TFT="${TFT_ESPI:-.cache/TFT_eSPI}"
[ -d "$TFT" ] || git clone -q --depth 1 -b V2.5.43 https://github.com/Bodmer/TFT_eSPI "$TFT"

python3 -m ziglang c++ -target wasm32-wasi -mexec-model=reactor -std=c++17 -Os -s \
  -fno-exceptions -fno-rtti -w -Wl,--export-dynamic \
  -Ishim -I../shared/RadarLink -I../radar-unit/include -I"$TFT" \
  -DUSER_SETUP_LOADED=1 -DDISABLE_ALL_LIBRARY_WARNINGS=1 -DILI9341_DRIVER=1 \
  -DTFT_MISO=12 -DTFT_MOSI=13 -DTFT_SCLK=14 -DTFT_CS=15 -DTFT_DC=2 -DTFT_RST=-1 \
  -DLOAD_GLCD=1 -DLOAD_FONT2=1 -DLOAD_FONT4=1 -DLOAD_GFXFF=1 \
  -DSPI_FREQUENCY=40000000 '-DCYD_DRIVER_NAME="ILI9341 std"' \
  host.cpp radar_unit.cpp display_unit.cpp "$TFT/TFT_eSPI.cpp" -o "${1:-../docs/radar.wasm}"
ls -l "${1:-../docs/radar.wasm}"
