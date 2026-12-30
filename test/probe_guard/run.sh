#!/bin/sh
# Runs the probe protection code from boards/himill_d1s.c on the host against touch scenarios.
set -e
cd "$(dirname "$0")/../.."
OUT=.pio/host/probe_guard
mkdir -p "$OUT"
{ sed -n '/^#define D1S_PROBE_PROTECT_/p;/^static uint32_t d1s_probe_protect_last_ms/p' boards/himill_d1s.c
  echo 'typedef struct {'
  sed -n '/^    bool armed; /,/^static void esp_tunnel_reset/p' boards/himill_d1s.c | sed '$d'
} > "$OUT/guard.inc"
gcc -std=gnu11 -Wall -Werror -g -fsanitize=address,undefined -I "$OUT" test/probe_guard/test_guard.c -o "$OUT/test"
exec "$OUT/test"
