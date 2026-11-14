#!/bin/sh
# Host (PC) unit tests for the robot's pure logic. Not part of the STM32 build.
# Usage (from the repo root or anywhere):  sh tests/host/run_tests.sh
# Needs a C compiler (cc / gcc / clang; on macOS: xcode-select --install).
set -eu
HERE="$(cd "$(dirname "$0")" && pwd)"
CAR="$HERE/../../jarvis-car/Core"
OUT="${TMPDIR:-/tmp}/jarvis_test_drive_logic"
${CC:-cc} -std=c11 -Wall -Wextra -Werror -pedantic -O1 -I"$CAR/Inc" \
    "$HERE/test_drive_logic.c" "$CAR/Src/drive_logic.c" -o "$OUT"
"$OUT"
