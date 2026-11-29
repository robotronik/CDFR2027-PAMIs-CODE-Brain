#!/bin/sh
# Builds both firmwares and serves them to the robots over HTTP (port 8000).
# Run from the Brain repo, with the IDF (. /opt/esp-idf/export.sh) and espup environments already sourced.
set -e
idf.py build
(cd ../CDFR2027-PAMIs-CODE-Control && cargo build --release)
mkdir -p build/ota
cp build/brain.bin build/ota/brain.bin
espflash save-image --chip esp32s3 ../CDFR2027-PAMIs-CODE-Control/target/xtensa-esp32s3-none-elf/release/pami-control build/ota/control.bin
# "<crc32> <size>": the Brain skips control.bin when it matches the image it pushed last
python3 -c 'import sys, zlib; d = open(sys.argv[1], "rb").read(); print(zlib.crc32(d), len(d))' build/ota/control.bin > build/ota/control.crc
cd build/ota && exec python3 -m http.server 8000
