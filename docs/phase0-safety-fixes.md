# Phase 0: flight-safety fixes

Branch `phase0/flight-safety-fixes`. Fixes findings 1-8 of the December 2026 review
(see `RESUME_CONTEXT.md` section 2), plus the seams the later phases build on.

## What changed

| # | Finding | Fix | Verified by |
|---|---|---|---|
| 1 | No battery monitoring; RTL circles forever | `BatteryMonitor` (ADC1 GPIO34/35, divider ratio param, auto cell count, filtered + timed LOW/CRITICAL latches). LOW -> RTL, CRITICAL -> RTL and land. RTL gains LAND (spiral at `LAND_SINK`) and FLARE (motor off, wings level), also after `RTL_AUTOLAND` s over home; disarms after touchdown | host tests; sim 13 (was XFAIL, now PASS: low -> RTL -> critical -> landing -> disarm, no crash) |
| 2 | Frozen IMU not detected | Health = time since the last *fresh* sample (identical 14-byte reads count as stale) | sim 11 (was XFAIL, now PASS: MANUAL within 100 ms) |
| 3 | Receiver failsafe = HOLD undetectable | Pre-arm check `RC_FS_VERIFIED`: the FC must see the link drop once while disarmed (switch the TX off). HOLD receivers can never pass it | sim 06 (now PASS: arming refused); sim 07 |
| 4 | Compass can tilt the attitude; never calibrated | AHRS IMU-only by default (`AHRS_USE_MAG 0`), compass not even read; accelerometer correction faded out away from 1 g | sim suite; seed sweep below |
| 5 | IMU failure counted loop passes | Time-based (`IMU_STALE_MS` 100 ms), `Wire` timeout 3 ms, I2C bus recovery (9 clocks + STOP) and sensor re-wake, 0.5 s of fresh data before trusting it again. Gyro calibration rejects motion and retries; MPU6500/9250 clones accepted | sim 08, 11; host tests |
| 6 | Wi-Fi AP in flight next to the 2.4 GHz receiver | Wi-Fi only in `esp32_bench`, switched off for good when armed; compiled out of `esp32_flight`. Web page reads attitude under the right mutex | build envs |
| 7 | Servo/ESC on strapping pins | Elevator 12 -> 27, throttle 15 -> 18; pin maps per board in `src/boards/` | ESP32 pin validator (0 errors) |
| 8 | GCS buttons do nothing (firmware side) | MAVLink v2 link (generic autopilot, ArduPlane mode numbers): telemetry streams, params, missions, commands, calibration, shell. All commands go through the `CommandRouter` | host tests (fake port: heartbeat identity, params, arm/mode acks, mission up/download, shell) |

Also: parameters system (replaces `FlashManager`), log queue (no task writes the port except
the link task), CLI moved to `comms/cli.cpp`, legacy 64-byte telemetry removed, three build
envs (`esp32_flight`, `esp32_bench`, `xiao_s3`), `tools/calibrate.py`.

## Results

- Host tests: 206 checks, 0 failures (`firmware/test_host/run_tests.sh`).
- Sim: 11 PASS, 2 XFAIL (09 loiter in strong wind, 12 severe turbulence climb-out: both
  marginal by design and seed dependent).
  Seed sweep over 8 seeds: 09 passes 6/8 (baseline firmware 6/8), 12 passes 6/8 (baseline 4/8).
- Builds: `esp32_flight` RAM 9.7 % / flash 30.6 %, `esp32_bench` 16.9 % / 70.2 %, `xiao_s3` 8.8 % / 11.9 %.
- **Not yet run on hardware.**

## Bench checklist (props off)

1. Flash `esp32_bench`, open the monitor (115200). Expect "Gyro bias ... noise x deg/s"; move the
   board during boot and check that it says "aircraft moving, retrying".
2. `STATUS`: imu=1 gyro_cal=1 baro=1. `BATT`: voltage within 0.2 V of a multimeter, else
   `CAL BATT <volts>`. No divider fitted: `PARAM SET BATT_MONITOR 0`.
3. Switch the transmitter off and on: expect "RC failsafe verified". If not, fix the receiver
   failsafe (throttle below 950 µs, or no output) before going further.
4. `CAL LEVEL` with the aircraft in its level-flight attitude.
5. Arm with the sticks; tilt the aircraft in FBWA and check surface directions.
6. Connect QGroundControl (Comm Links -> Serial 115200): horizon moves the right way,
   parameters load, arm/disarm and mode change work, Analyze -> MAVLink Console runs `HELP`.
7. Flash `esp32_flight`, connect the SBC to GPIO25/26 at 921600:
   `mavproxy.py --master /dev/ttyAMA0 --baud 921600` or MAVROS `fcu_url:=/dev/ttyAMA0:921600`.

## Ground tests before the first flight

IMU orientation, surface directions in MANUAL and FBWA, RX failsafe with the TX off (props off),
range test, motor run-up while logging vibration, GPS lock and home, battery thresholds
(`BATT` under load), reboot-while-armed behaviour.

## Open items (next phases)

- Phase 1: topics bus instead of the snapshot, HAL interfaces, onboard log.
- ~~GPS: configure the module to 5 Hz over UBX (finding 10)~~ done (3dc348e). ~~RTL/AUTO/LOITER on a
  transmitter switch (finding 9)~~ done (f404977). ~~Waypoints are RAM only~~ saved to flash (7a92a02).
- Verify QGroundControl's MAVLink Console with a Generic vehicle on real hardware.
- ~~Accelerometer 6-point calibration~~ done (f329c84); compass calibration if `AHRS_USE_MAG` is ever used.
- ~~The sim's GCS WebSocket bridge still decodes the old packet~~ carries MAVLink both ways; the web GCS
  speaks MAVLink (`gcs/README.md`).
- Bench: check the web GCS over Web Serial, and that the u-blox module on the aircraft ACKs the configuration
  (`GPS` command shows "u-blox configured").
