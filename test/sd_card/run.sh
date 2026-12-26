#!/bin/sh
# Tests Src/diskio.c against a simulated SPI1 and SD card on the host. usage: run.sh [rounds]
# SD_SRC=<file> tests another driver file.
set -e
cd "$(dirname "$0")/../.."
OUT=${OUT:-.pio/host/sd_card}
rm -rf "$OUT/inc"
mkdir -p "$OUT/inc/grbl"
for h in driver.h main.h grbl/state_machine.h grbl/stepper.h; do echo '#include "stubs.h"' > "$OUT/inc/$h"; done
cp "${SD_SRC:-Src/diskio.c}" "$OUT/inc/diskio.c"
cp Src/sd_stats.h "$OUT/inc/"
gcc -std=gnu11 -Wall -Wno-unused-function -g -O2 -fsanitize=address,undefined $CFLAGS \
    -I "$OUT/inc" -I test/sd_card -I FatFs test/sd_card/test_sd.c "$OUT/inc/diskio.c" -o "$OUT/test"
exec "$OUT/test" "$@"
