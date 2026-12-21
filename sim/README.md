# OpenWing SITL simulator

Software-in-the-loop simulator for the OpenWing flight controller. It compiles the
**unmodified firmware** (`firmware/src`, including `main.cpp` with its FreeRTOS tasks,
the real sensor drivers, the IBUS and NMEA parsers and the PWM code) for your PC.
The firmware talks to simulated hardware at the register and byte level. That
hardware is driven by a 6-DOF flight model of a small trainer with wind, turbulence
and sensor errors.

```
                 firmware/src (unchanged)                           sim/
 ┌──────────────────────────────────────────────┐   ┌────────────────────────────────────────┐
 │ main.cpp tasks: 500 Hz control, 50 Hz nav,   │   │ hal/  Arduino · FreeRTOS · ESP-IDF     │
 │ 10 Hz CLI/telemetry, loop()                  │──▶│       lockstep scheduler, virtual clock│
 │ drivers: mpu6050 bmp280 qmc5883 gps ibus pwm │   │ src/devices.cpp                         │
 │ AHRS · flight control · L1 nav · RTL/AUTO    │   │   MPU6050  I2C registers, DLPF, noise   │
 └──────────────────────────────────────────────┘   │   BMP280   I2C registers, Bosch trim    │
          ▲ Wire / uart_* / ledc_* / Serial         │   QMC5883L I2C registers, motor field   │
          └─────────────────────────────────────────│   GPS      NMEA bytes @9600 on GPIO 32  │
                                                    │   IBUS RX  frames @115200 on GPIO 16    │
                                                    │   servos/ESC read LEDC pulses on pins   │
                                                    │ src/aircraft.cpp  6-DOF + ground + LiPo │
                                                    │ src/environment.cpp wind, Dryden, gusts │
                                                    │ src/simulation.cpp scenario + pilot     │
                                                    └────────────────────────────────────────┘
```

Peripherals are wired **by GPIO pin, like the real harness**. A UART/pin conflict, a
wrong baud rate, a driver installed twice, a register byte-order mistake or a missing
sensor configuration therefore behaves in the simulator the way it would on the bench.

## Quick start

```bash
cd sim
make                                   # builds build/openwing_sim (needs g++ with C++17)
./run_all.sh                           # every scenario, PASS/FAIL table
./build/openwing_sim scenarios/02_auto_mission.scn
xdg-open out/02_auto_mission/report.html
```

Each run writes into `out/<scenario>/`:

| file | contents |
|---|---|
| `report.html` | Self-contained interactive report that works offline. It has a ground track coloured by flight mode, a replay with an attitude indicator, truth-vs-firmware-estimate charts, the mode/event timeline, the checks, the event log and the firmware console. |
| `log.csv` | 25 Hz time series: truth, firmware estimate, outputs, surfaces, RC, mode, flags, battery and more |
| `console.log` | Everything the firmware printed on `Serial`, with timestamps |
| `events.log` | Simulator events: mode changes, faults, triggers, crashes |
| `summary.json` | Machine-readable verdict, checks and warnings |

Exit codes: `0` pass, `1` fail, `3` XFAIL (a known issue was reproduced), `4` XPASS (a known
issue no longer reproduces), `2` usage error.

### Options

```
openwing_sim [options] <scenario.scn>
  -o, --out DIR        output directory (default sim/out/<scenario>)
  -s, --seed N         override the random seed (runs are bit-for-bit reproducible per seed)
  -d, --duration S     override the duration
  -v, --verbose        echo firmware console + events live
  -q, --quiet          only print the verdict line
  -r, --realtime [X]   run at X times wall-clock speed
  -i, --interactive    real-time with commands from stdin (see below)
      --ws PORT        MAVLink for the web GCS on ws://localhost:PORT (both directions)
      --viz [HOST:]PORT  stream live state as JSON over UDP (RViz2, see tools/viz.sh)
      --mavlink [HOST:]PORT  MAVLink over UDP to a ground station (QGroundControl: 14550)
      --nvs FILE       keep the simulated flash between runs (SAVE/LOAD)
      --no-report      skip report.html
```

### QGroundControl (MAVLink over UDP)

```bash
./build/openwing_sim -i --mavlink 14550                       # or: tools/viz.sh --qgc --no-rviz -i
tools/viz.sh --qgc scenarios/02_auto_mission.scn              # RViz and QGC together
```

Start QGroundControl; it listens on UDP 14550 and connects by itself. The firmware's own
MAVLink link (the one on the telemetry port) talks to it: map, HUD, parameters, mission
upload/download, arm, mode changes, RTL, messages. The simulator just moves the bytes
between the firmware's Serial port and UDP, like a telemetry radio. Until a GCS answers, the
simulator injects a GCS heartbeat so the firmware stays in MAVLink mode (it only switches to
MAVLink after hearing a peer). Firmware log lines arrive as STATUSTEXT and are still shown on the
console and checked by `assert log`. Use `-r`/`-i`: faster than real time, the GCS times out.
The arming checks still apply: toggle `!rc_link off` / `!rc_link on` once before arming.

### Interactive flying + live GCS

```bash
./build/openwing_sim -i --ws 8080          # optional scenario file sets up the world
```

Typed lines go to the firmware CLI (`HELP`, `ARM`, `WP ADD …`, `RTL`, `STATUS`, …).
Lines starting with `!` are simulator actions (listed below), for example:

```
!switch fbwa
!arm_gesture
!throttle 1750 over 1
!launch
!pilot heading 90 alt 60
!rc_link off
!wind 6 270
!end
```

To watch it live, start the GCS (`cd gcs && npm run dev`), pick **Simulator** in the
connection menu and connect to `ws://localhost:8080`. The bridge carries the firmware's
telemetry-port MAVLink to the browser and the browser's MAVLink back, so the GCS can command,
set parameters and upload missions, as over a telemetry radio.

## Scenario language

A scenario is a text file, one statement per line, `#` starts a comment. See
`scenarios/` for complete examples.

```
name        RC link lost far from home -> RTL
description free text (several lines are joined)
known_issue optional. If present, a failure is expected (XFAIL) and the text explains why
duration    210            # seconds
seed        3
set wind 4 200             # configuration, applied before boot (list below)

at 12   arm_gesture                         # timed actions; ';' separates several
at 16   throttle 1700 over 1
at 17.5 launch 11 8
when dist_home > 450 : rc_link off          # fires once, the first time the condition holds
when after 60 alt < 10 : mark low pass      # 'after T' delays arming the trigger

assert log "RC FAILSAFE"                    # firmware printed it (optionally: "text" t0 t1)
assert nolog "IMU failure"
assert always 25 end alt > 20               # holds at every check in the window
assert eventually 60 170 circle_dist < 80 and mode == RTL
assert at 45 roll > 15
assert no_crash
```

Conditions are `var op value` terms joined by `and` / `or`, evaluated left to right.
`op` is one of `< <= > >= == !=`. Values can be numbers, mode names (`RTL`, `AUTO`, …)
or `true`/`false`. Checks are evaluated every 10 ms of simulated time.

### Variables

| variable | meaning |
|---|---|
| `t` | simulated time, s |
| `alt` | true height above the launch point, m |
| `airspeed`, `groundspeed`, `vs` | m/s (`vs` = climb rate, up +) |
| `roll`, `pitch`, `heading` | true attitude, deg (roll right +, pitch up +, heading 0–360) |
| `est_roll`, `est_pitch`, `est_yaw` | firmware AHRS estimate in body frame, deg |
| `roll_err`, `pitch_err` | estimate − truth, deg |
| `est_alt`, `alt_err` | firmware barometric altitude and its error, m |
| `north`, `east`, `dist_home` | true position relative to the launch point, m |
| `dist_fw_home` | distance to the home position the firmware stored, m |
| `circle_dist` | distance to the centre the firmware is circling (RTL: home, LOITER: loiter centre) |
| `target_alt` | navigation target altitude (RTL/AUTO/LOITER) |
| `mode`, `armed`, `throttle`, `fs_override` | firmware state / throttle output (0–1) |
| `rc_fs`, `rc_lost`, `gps_fs`, `gps_valid`, `home_set`, `imu_ok`, `baro_ok`, `mag_ok` | firmware flags |
| `wp`, `mission_complete`, `rtl_state` | navigation progress |
| `alpha`, `load`, `motor`, `bat_v`, `bat_mah` | angle of attack (deg), load factor (g), motor rpm (0–1), battery |
| `crashed`, `on_ground`, `airborne` | 0/1 |
| `telemetry_packets`, `gps_bytes` | valid telemetry packets decoded by the radio, NMEA bytes delivered to the FC |
| `gps_module_rate`, `gps_module_baud`, `gps_dyn_model` | the GPS module's current settings (after the FC's UBX configuration) |

### Actions (`at`, `when`, or `!` in interactive mode)

| action | effect |
|---|---|
| `cli <text>` | send a line to the firmware's serial CLI |
| `wp <north> <east> <alt>` | `WP ADD` with lat/lon computed from metres relative to the launch point |
| `launch [speed=11] [pitch=8] [height=1.8]` | hand launch |
| `sticks <ail> <ele> <thr> <rud>` | set the four sticks (µs) |
| `roll\|pitch\|throttle\|yaw <us> [over <s>]` | move one stick, optionally ramped |
| `ch <n> <us> [over <s>]` | any IBUS channel (1-based) |
| `center` | centre aileron, elevator and rudder |
| `switch manual\|fbwa\|stabilize\|high\|<us>` | mode switch (CH6: 1000 / 1400 / 1600 / 1900 us; modes per `FLTMODE1-6`) |
| `joystick <x> <y> <z> <r>`, `joystick off` | GCS joystick: MANUAL_CONTROL at 10 Hz (x pitch forward, y roll right, z throttle 0..1000, r yaw), used by the FC with `RC_GCS_JOY 1` and no RC link |
| `channel <1-14> <us>` | any transmitter channel, e.g. an RTL switch (`RTL_SW_CH`) |
| `pilot heading <deg> [alt <m>]` / `pilot off` | simple human-pilot model that flies FBWA sticks to a heading/altitude |
| `arm_gesture` / `disarm_gesture` | throttle low + full right / left rudder for 2.6 s |
| `rc_link on\|off` | transmitter link (what the receiver then sends: `set rx_failsafe`) |
| `gps on\|nofix\|silent`, `gps_glitch <n> <e>` | GPS outage (no fix / no data) or a position jump |
| `bench_pose <roll> <pitch>` | turn the aircraft before launch (e.g. `bench_pose 180 0` inverted, `0 90` nose up) for CAL ACCEL |
| `gps_power_cycle` | GPS module restarts at its defaults (9600 baud, 1 Hz, all NMEA sentences) |
| `imu\|baro\|mag fail\|freeze\|ok` | sensor stops ACKing on I2C / keeps ACKing with frozen data / recovers |
| `wind <spd> <from_deg>`, `turbulence none\|light\|moderate\|severe` | change the weather |
| `gust <spd> <from_deg> <dur> [vertical]` | 1-cosine gust |
| `thermal <n> <e> <radius> <strength>` | Gaussian updraft |
| `set <key> <values>` | change a setting mid-run |
| `mark <text>` | label in the report timeline |
| `end` | stop the run |

Stick convention: CH2 above 1500 µs means **nose up** and CH1 above 1500 µs means **roll
right**, which is what the firmware expects. Set the transmitter's channel reversing so
the real sticks match.

### Settings (`set …`)

| setting | default | meaning |
|---|---|---|
| `origin <lat> <lon>` | 47.397742 8.545594 | launch point |
| `field_elevation <m>` | 400 | MSL elevation of the field |
| `heading <deg>` | 0 | launch heading |
| `wind <spd> <from>` / `wind_shear on` / `turbulence <level>` | calm | weather (shear: power law, `wind` given at 50 m) |
| `qnh <hPa>`, `pressure_drift <Pa/min>`, `temperature_offset <C>` | ISA | atmosphere; drift shows up as baro altitude error |
| `gps_rate <Hz>`, `gps_baud`, `gps_fix_time <s>`, `gps_sats`, `gps_latency <s>`, `gps_noise <h> [v]`, `gps_talker GN\|GP`, `gps_model m8\|m10\|nmea` | 1 Hz, 9600, 8 s, 10, 0.12 s, 1.2/2.5 m, GN, m8 | GPS module (power-on state; the FC reconfigures a u-blox to 115200 / `GPS_RATE_HZ`) |
| `rx_failsafe silent\|throttle\|hold [thr_us]` | throttle 900 | what the receiver sends after link loss |
| `ibus_errors <p>` | 0 | probability that each IBUS byte has a bit flipped |
| `imu_rotation <r> <p> <y>`, `mag_rotation …` | 0 0 0 | board mounted rotated relative to "X forward, components up" |
| `vibration <g>`, `gyro_bias <dps>` | 0.35, 1.0 | IMU error model |
| `servo_reverse ail\|ele\|rud`, `servo_trim <surface> <us>` | — | servo linkage set up wrong / mechanically trimmed |
| `mass <kg>`, `thrust <N>`, `cg_shift <dCm>` | 1.2, 14, 0 | airframe |
| `battery <mAh>`, `battery_used <mAh>` | 2200, 0 | 3S LiPo with sag and ESC low-voltage cutoff |
| `baro_qbar_coef <k>` | −0.03 | static-port error (Pa per Pa of dynamic pressure) |
| `stop_on_crash 0\|1`, `log_rate <Hz>` | 1, 25 | run control |

## Included scenarios

| # | scenario | checks |
|---|---|---|
| 01 | FBWA hand launch, climb, turns | stabilised flight, commanded bank, AHRS error < 8–10° |
| 02 | AUTO square mission in wind → RTL | waypoint sequencing, altitude hold, RTL loiter radius |
| 03 | RC lost 450 m out → RTL → link restored | RC failsafe, return, loiter ≥ 30 m, switch takes back control |
| 04 | RC lost without GPS | FBWA failsafe circle |
| 05 | GPS lost in AUTO | GPS failsafe → FBWA, no false RC failsafe |
| 06 | Receiver failsafe = HOLD | arming refused: the pre-flight check never sees the link drop |
| 07 | Arming & ground safety | arming refusals, motor never spins disarmed, flash/AUTO refusals |
| 08 | IMU stops ACKing in flight | MANUAL within 100 ms |
| 09 | LOITER in 8 m/s wind + moderate turbulence | bounded circle, altitude held |
| 10 | Mode switch logic | edge-triggered switch, CLI modes stick |
| 11 | IMU data freezes | unchanged samples count as an IMU failure → MANUAL |
| 12 | ⚠ Severe turbulence, gusts, thermal | no upset, AHRS error bounded. **Known issue (XFAIL)**: the climb-out is sometimes too slow for the 25 m at 25 s check |
| 13 | Battery runs low in LOITER | low → RTL, critical → land at home and disarm |
| 14 | u-blox GPS configuration | found at 9600 baud, set to 115200 / 5 Hz, reconfigured after a power cycle |
| 15 | NMEA-only GPS | configuration given up after two attempts, flies on 1 Hz fixes |
| 16 | RTL and LOITER from switches | `FLTMODE4`/`FLTMODE6` bands, separate RTL switch on `RTL_SW_CH` |
| 17 | Six-position accel calibration | offsets and scales recovered within 0.01, then level trim and flight |
| 18 | GCS joystick, no receiver | flies with `RC_GCS_JOY 1`; joystick lost → RC failsafe, RTL |
| demo | AUTO mission, then RC link lost | short flight for screen recordings, ends circling home |

## What the simulator found (fixed in the firmware)

The first runs of these scenarios found defects that the host unit tests could not see.
Each would have caused a crash or a non-working system on the real aircraft:

1. **Madgwick AHRS diverged.** The gradient terms were garbled: x and y were swapped and
   signs were wrong. With a perfectly still, perfect IMU the attitude estimate rolled
   away at about 11°/s (the full 2β correction rate, applied in the wrong direction).
   The filter has been rewritten from the derivation.
2. **Pitch sign.** The AHRS works in the sensor frame (X forward, Y left, Z up), where
   positive pitch is nose *down*. FBWA, the stall limiter and navigation assume nose-up
   positive, so the pitch loop was positive feedback: the plane looped into the ground
   just after launch. Fix: `ahrs/body_frame.h` converts to the body frame in one place.
3. **GPS never received data.** The GPS and telemetry both used UART2, and telemetry
   moved the RX pin. Telemetry (TX only) now shares UART1 with the RX-only IBUS input.
4. **QMC5883L byte order.** The data registers are little-endian; the driver read them
   big-endian. The garbage mag data tilted the attitude estimate by about 20°.
5. **AHRS drifted to wings-level in turns.** There was no centripetal compensation, so
   commanded banks overshot (18° commanded, 47° actual) and level flight became a slow
   spiral. ω × V, with V from GPS ground speed, is now removed from the accelerometer.
6. `invSqrt` type-punned through `long` (undefined behaviour). It now uses `memcpy` + `int32_t`.

## Model fidelity and limits

The model is detailed, but it is not your aircraft. Use the simulator to catch logic,
sign, wiring and failsafe errors, and to compare changes against each other. Don't use
it to tune final gains.

- **Airframe:** a generic 1.2 kg, 1.4 m trainer. Stability-derivative aerodynamics with
  a blended stall (Beard & McLain), servo rate limit with a 50 Hz frame latch, an ESC
  that arms on low throttle, a propeller thrust curve, a 3S LiPo with internal
  resistance and low-voltage cutoff, and spring-damper belly contact with crash
  classification.
- **Sensors:**
  - MPU6050: per-run bias, noise, scale error, motor vibration, DLPF, full-scale
    saturation.
  - BMP280: Bosch trimming and integer compensation inverted exactly, oversampling
    noise, IIR filter, static-port error.
  - QMC5883L: hard iron plus motor-current interference.
  - GPS: Gauss-Markov errors, latency, cold-start fix time, real 9600-baud byte timing
    (10 Hz NMEA at 9600 baud overflows, as it does on real hardware).
- **Scheduling:** firmware tasks execute in zero virtual time, so CPU load, priority
  inversion and stack overflows are **not** modelled. Wi-Fi/web server is stubbed.
  GPIO 12 strapping at boot is not modelled.
- **Timing:** one global 1 ms tick. Jitter below 1 ms is not represented.

## Extending

- New scenario: copy one from `scenarios/`, then run it with `./run_all.sh <name>`.
- New sensor or fault: add a device in `src/devices.*` and attach it in
  `Simulation::attachHardware()`.
- New firmware source files are picked up automatically by the `Makefile`
  (`firmware/src/*/*.cpp`, except `io/webserver.cpp`, which is stubbed).
