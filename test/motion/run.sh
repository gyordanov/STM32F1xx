#!/bin/sh
# Runs grbl/stepper.c and grbl/planner.c on this computer with the D1S numbers: moves with limited jerk must stop
# without creeping, and only a step buffer that really ran dry may raise the alarm. usage: run.sh
# From the Flexi-HAL tests, with the waits scaled to the 10 segment buffer here (80 to 100 ms).
cd "$(dirname "$0")/../.." || exit 1
OUT=${OUT:-.pio/host/motion}
mkdir -p "$OUT"
build() { gcc -std=gnu11 -g -w -I . -I grbl -D OVERRIDE_MY_MACHINE -D N_AXIS=4 -D SEGMENT_BUFFER_SIZE=10 \
    -D ACCELERATION_TICKS_PER_SECOND=100 -D ENABLE_ACCELERATION_PROFILES=1 -D ENABLE_BACKLASH_COMPENSATION=1 "$@" \
    grbl/stepper.c grbl/planner.c grbl/nuts_bolts.c -Wl,--unresolved-symbols=ignore-all -no-pie -lm; }
one() { "$OUT/$1" $2 > "$OUT/$1.log" 2>&1; echo $? > "$OUT/$1.rc"; }
build -O2 -D ENABLE_JERK_ACCELERATION=1 test/motion/test_stop.c -o "$OUT/stop" || exit 1
for J in 0 1; do build -O1 -fsanitize=address -D ENABLE_JERK_ACCELERATION=$J test/motion/test_feed.c -o "$OUT/feed$J" || exit 1; done
one stop & one feed0 & one feed1 & wait
rc=0
for t in stop feed0 feed1; do echo "== $t"; tail -5 "$OUT/$t.log"; [ "$(cat "$OUT/$t.rc")" = 0 ] || rc=1; done
[ $rc = 0 ] && echo PASS || echo FAIL
exit $rc
