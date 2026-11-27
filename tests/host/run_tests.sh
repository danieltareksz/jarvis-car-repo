#!/bin/sh
set -eu
HERE="$(cd "$(dirname "$0")" && pwd)"
CAR="$HERE/../../jarvis-car/Core"
GLOVE="$HERE/../../jarvis-glove/Core"
OUT_DIR="${TMPDIR:-/tmp}"
CFLAGS="-std=c11 -Wall -Wextra -Werror -pedantic -O1"
FAILED=0

build_and_run() {
    name="$1"; inc="$2"; shift 2
    exe="$OUT_DIR/jarvis_$name"
    ${CC:-cc} $CFLAGS -I"$inc" "$@" -o "$exe"
    if ! "$exe"; then
        FAILED=1
    fi
}

build_and_run test_drive_logic "$CAR/Inc" \
    "$HERE/test_drive_logic.c" "$CAR/Src/drive_logic.c"

build_and_run test_robot_sensing "$CAR/Inc" \
    "$HERE/test_robot_sensing.c" "$CAR/Src/echo_logic.c" \
    "$CAR/Src/packet_logic.c" "$CAR/Src/drive_logic.c"

build_and_run test_gesture_logic "$GLOVE/Inc" \
    "$HERE/test_gesture_logic.c" "$GLOVE/Src/gesture_logic.c" -lm

build_and_run test_link_frame "$CAR/Inc" \
    "$HERE/test_link_frame.c" "$CAR/Src/link_frame.c" "$CAR/Src/packet_logic.c"

for f in Inc/protocol.h Inc/nrf24.h Src/nrf24.c Inc/link_frame.h Src/link_frame.c; do
    if ! cmp -s "$CAR/$f" "$GLOVE/$f"; then
        echo "FAIL: $f differs between jarvis-car and jarvis-glove"
        FAILED=1
    fi
done

if [ "$FAILED" -ne 0 ]; then
    echo "SOME HOST TESTS FAILED"
    exit 1
fi
echo "ALL HOST TESTS PASSED"
