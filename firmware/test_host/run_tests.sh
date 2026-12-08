#!/usr/bin/env bash
# Host-side tests: navigation, GPS/IBUS parsing, altitude control, battery monitor,
# parameters, command router, RTL landing and the MAVLink link.
# Usage: ./run_tests.sh   (needs g++)
set -euo pipefail
cd "$(dirname "$0")"
SRC=../src
mkdir -p build
g++ -std=gnu++17 -O1 -Wall -Wextra -Wno-unused-parameter -Wno-address-of-packed-member \
    -I stubs -I "$SRC" -I ../lib/mavlink \
    tests.cpp tests_safety.cpp \
    "$SRC"/sensors/battery.cpp "$SRC"/sensors/accel_cal.cpp "$SRC"/params/params.cpp "$SRC"/comms/command_router.cpp \
    "$SRC"/comms/mavlink_link.cpp "$SRC"/comms/cli.cpp "$SRC"/system/log.cpp \
    "$SRC"/navigation/nav_math.cpp "$SRC"/navigation/l1_controller.cpp \
    "$SRC"/navigation/rtl.cpp "$SRC"/navigation/auto_mode.cpp \
    "$SRC"/navigation/loiter.cpp "$SRC"/navigation/mission_store.cpp "$SRC"/navigation/navigation.cpp "$SRC"/navigation/wind_estimator.cpp \
    "$SRC"/sensors/gps.cpp "$SRC"/io/ibus.cpp "$SRC"/io/rc_switches.cpp \
    "$SRC"/control/altitude_controller.cpp \
    -o build/tests
./build/tests
