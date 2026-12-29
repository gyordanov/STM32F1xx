#!/bin/sh
# Runs the $450 cleaning code from boards/himill_d1s.c on the host and checks every move it makes.
set -e
cd "$(dirname "$0")/../.."
OUT=.pio/host/toolsetter_clean
mkdir -p "$OUT"
sed -n '/^#define HIMILL_CLEAN_RPM/,/^#define HIMILL_PROBE_TOOL/p;/^\/\/ Tool measured by the last tool change/,/^static void on_report_options_himill/p' boards/himill_d1s.c | sed '$d' > "$OUT/clean.inc"
gcc -std=gnu11 -Wall -Werror -g -fsanitize=address,undefined -I "$OUT" test/toolsetter_clean/test_clean.c -lm -o "$OUT/test"
exec "$OUT/test"
