#!/usr/bin/env bash
# Host-side tests for navigation, GPS/IBUS parsing and altitude control.
# Usage: ./run_tests.sh   (needs g++)
set -euo pipefail
cd "$(dirname "$0")"
SRC=../src
mkdir -p build
g++ -std=gnu++17 -O1 -Wall -Wextra -Wno-unused-parameter -I stubs -I "$SRC" \
    tests.cpp \
    "$SRC"/navigation/nav_math.cpp "$SRC"/navigation/l1_controller.cpp \
    "$SRC"/navigation/rtl.cpp "$SRC"/navigation/auto_mode.cpp \
    "$SRC"/navigation/loiter.cpp "$SRC"/navigation/navigation.cpp \
    "$SRC"/sensors/gps.cpp "$SRC"/io/ibus.cpp \
    "$SRC"/control/altitude_controller.cpp \
    -o build/tests
./build/tests
