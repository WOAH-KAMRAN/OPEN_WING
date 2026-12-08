# OpenWing knowledge base

A guide to the whole project: what each part is, how the parts connect, why they were built that way, and
how to run them. Read it from top to bottom once. After that, use it as a reference.
Last updated 2026-12-07, branch `phase0/flight-safety-fixes`.

---

## 1. The project in one picture

OpenWing is a **flight controller for a small fixed-wing RC plane**. The firmware runs on an **ESP32**.
Around it are the tools to develop it safely without crashing real aircraft: a **simulator** that runs the
*real* firmware on a PC, **visualisation** in RViz2, and a **ground station** connection (QGroundControl).

```
                 ON THE AIRCRAFT                                 ON YOUR PC (development)
 ┌──────────────────────────────────────────┐     ┌─────────────────────────────────────────────────┐
 │ ESP32  (firmware/src)                     │     │ openwing_sim (sim/)  = the SAME firmware code   │
 │  sensors ─► AHRS ─► controllers ─► servos │     │  compiled for Linux + simulated sensors, servos,│
 │  RC receiver, GPS, battery, MAVLink link  │     │  receiver, GPS, wind and physics                 │
 └──────────────────────────────────────────┘     │   │ UDP JSON              │ UDP MAVLink          │
                                                   │   ▼                       ▼                      │
                                                   │ ROS2 bridge ─► RViz2    QGroundControl           │
                                                   └─────────────────────────────────────────────────┘
```

Status: **simulation only. Nothing has flown on hardware yet.** Phase 0 (safety fixes) is done, the JSBSim
physics backend is done, and visualisation plus QGC work. Estimator and navigation improvements are in progress.

---

## 2. Glossary (read this first)

| Term | Meaning |
|---|---|
| **AHRS** | Attitude and Heading Reference System. It works out the aircraft's roll, pitch and yaw from the gyro and accelerometer. Ours is a *Madgwick* filter. |
| **Attitude** | Which way the aircraft is tilted: roll (bank), pitch (nose up/down), yaw (heading). |
| **FBWA** | "Fly By Wire A", a stabilised mode. The sticks command a *bank and pitch angle*, not the control surfaces directly. Let go and the plane levels itself. |
| **MANUAL** | Sticks go straight to the servos. The firmware does no stabilisation. |
| **AUTO / RTL / LOITER** | Navigation modes. AUTO flies a waypoint mission. RTL (Return To Launch) flies home and circles. LOITER circles the point where you engaged it. |
| **L1 guidance** | The algorithm that turns "where am I vs. the line I should fly" into "how much to bank". The same method ArduPlane uses. |
| **PID** | Proportional-Integral-Derivative controller, the basic feedback loop. |
| **Failsafe** | Automatic action when something is lost: RC link, GPS, IMU or battery. |
| **Arming** | Enabling the motor. Disarmed means the motor can't spin. |
| **SITL** | Software In The Loop. The real firmware runs on a PC against a simulated aircraft. |
| **HIL** | Hardware In The Loop. The real ESP32 is connected to a PC that simulates the world. Planned, not built yet. |
| **FDM** | Flight Dynamics Model, the physics. We have two: the in-house model and **JSBSim**. |
| **MAVLink** | The standard binary protocol between drones and ground stations (QGC, Mission Planner, MAVROS). |
| **QGC** | QGroundControl, the ground station app: map, HUD, missions, parameters. |
| **GCS** | Ground Control Station, meaning QGC or our own web app in `gcs/`. |
| **iBUS** | FlySky's serial protocol from the RC receiver to the flight controller. |
| **NED / ENU** | Coordinate conventions. NED = North-East-Down (aerospace, used by the sim). ENU = East-North-Up (ROS). |
| **TAS / airspeed** | Speed through the air. **Ground speed** is speed over the ground. They differ by the wind. |
| **Scenario** | A scripted simulated flight with pass/fail checks (`sim/scenarios/*.scn`). |
| **XFAIL / XPASS** | A known issue that still fails (expected) / a known issue that now passes. |

---

## 3. Repository map

```
openwing/
├── firmware/                 the flight controller (PlatformIO, Arduino framework, ESP32)
│   ├── src/
│   │   ├── main.cpp          tasks, mode logic, failsafes, arming: the "glue"
│   │   ├── boards/           pin maps: board_esp32_devkit.h, board_xiao_esp32s3.h
│   │   ├── config/config.h   constants (loop rates, limits, failsafe timings, L1 settings)
│   │   ├── params/           runtime parameters (saved in flash, editable from QGC/CLI)
│   │   ├── sensors/          MPU6050 (IMU), BMP280 (baro), QMC5883 (compass), GPS (NMEA), battery
│   │   ├── ahrs/             Madgwick filter + body_frame.h (axis conversion, accel compensation)
│   │   ├── control/          PID, FlightControl (attitude loops), AltitudeController (TECS: present, unused)
│   │   ├── navigation/       L1, AUTO, LOITER, RTL (+ landing), WindEstimator, Navigation (waypoints)
│   │   ├── comms/            MAVLink link, text CLI, CommandRouter
│   │   ├── io/               iBUS, PWM (servos), I2C bus recovery, web server (bench build only)
│   │   └── system/           log queue, vehicle snapshot
│   ├── test_host/            unit tests on the PC (./run_tests.sh, needs only g++)
│   └── lib/mavlink/          vendored MAVLink v2 C headers
├── sim/                      SITL simulator (see section 6)
│   ├── hal/                  FAKE Arduino/FreeRTOS/ESP-IDF headers: how the firmware runs on Linux
│   ├── src/                  sensors, aircraft physics, scenario engine, outputs, UDP links
│   ├── jsbsim/               JSBSim aircraft definitions (openwing_trainer)
│   ├── scenarios/            13 scripted test flights
│   ├── tools/                viz.sh, fire_test.sh, get_jsbsim.sh
│   └── run_all.sh            run every scenario, print PASS/FAIL
├── ros2_ws/src/openwing_viz/ ROS2 package: sim → RViz2 bridge
├── gcs/                      older web ground station (custom protocol; MAVLink migration planned)
├── docs/                     phase0-safety-fixes.md, gcs-mavlink-plan.md
├── tools/calibrate.py        sensor calibration helper
├── RESUME_CONTEXT.md         running session log: decisions, history, open questions
└── knowledgebase.md          this file
```

---

## 4. The firmware: how one control cycle works

### 4.1 Hardware (classic ESP32 devkit pin map)

| Function | Pin | Notes |
|---|---|---|
| Aileron / Elevator / Throttle / Rudder servo | 4 / 27 / 18 / 13 | 50 Hz PWM, 1000–2000 µs. Moved off "strapping" pins 12 and 15, which can stop boot or twitch the ESC. |
| I2C SDA / SCL (IMU, baro, compass) | 21 / 22 | 400 kHz |
| iBUS receiver | RX 16 | 115200 baud |
| GPS | RX 32 / TX 33 | NMEA |
| MAVLink link (telemetry radio / companion computer) | TX 25 / RX 26 | 115200 baud, shared with the text console |
| Battery voltage / current | 34 / 35 | ADC1 |
| Status LED | 2 | |

There is **no airspeed sensor**, and the compass is **off by default** (`AHRS_USE_MAG 0`) because an
uncalibrated compass tilts the attitude estimate.

### 4.2 Three tasks (FreeRTOS)

| Task | Rate | Core | Job |
|---|---|---|---|
| **HighFreq** | 500 Hz | 1 | Read IMU → AHRS → attitude/rate PIDs → servo PWM |
| **MedFreq** | 50 Hz | 0 | RC input, arming, **mode decisions**, failsafes, GPS, baro, battery, navigation (L1, altitude), wind estimate |
| **Link** | 100 Hz | 0 | MAVLink + text CLI. It's the *only* task that writes the serial port. |

Rule: **only MedFreq changes modes, arms or triggers failsafes.** The CLI and MAVLink post *requests*
through the `CommandRouter`, and MedFreq decides. Tasks never hold two mutexes at once.

### 4.3 From sensor to servo (FBWA)

```
MPU6050 (gyro+accel, 500 Hz)
   │ minus gyro bias (calibrated at boot, plane must be still for 2 s)
   │ minus motion acceleration: turn (centripetal) + speed change      ← airspeed from WindEstimator
   ▼
Madgwick AHRS ──► roll, pitch (and gyro-integrated yaw)
   ▼
Stick → target angle (±30° roll, ±30° pitch; bank limit shrinks when the nose is high: stall guard)
   ▼
Angle PID  (angle error → target rotation rate)
   ▼
Rate PID   (rate error → aileron / elevator command)          ← "dual-loop" / cascaded control
   ▼
PWM to servos (throttle slewed: 0→100% in 0.8 s)
```

### 4.4 Navigation modes add an outer layer

```
AUTO / RTL / LOITER (50 Hz)
  L1 guidance:  position vs. track line (or circle) ─► desired bank angle  (max ROLL_LIMIT_DEG, 30°)
  Altitude:     altitude error ─► climb-rate demand ─► pitch + throttle  (AltitudeController)
        └────────── both feed the same attitude loops as FBWA ──────────┘
```

- **AUTO** flies leg by leg: the line from the previous waypoint to the current one. When the mission
  ends it switches to RTL.
- **Turn anticipation** (new): when the next waypoint is known, the turn starts *before* the corner. The
  distance is computed from the turn radius, the corner angle and the wind (section 5.3).
- **LOITER** circles where it was engaged, 60 m radius, clockwise.
- **RTL** flies home at max(current altitude, 50 m), circles, steps down to 30 m, and keeps circling.
  It **lands** (spiral down, then motor off and a gentle glide) only on critical battery, on request,
  or after `RTL_AUTOLAND` seconds (default 600).
- Navigation modes need IMU + GPS fix + baro, and RTL also needs home. Otherwise the request is refused.
- Altitudes are **metres above the arming point**: the barometer is re-zeroed at arming.

> Altitude is handled by the `AltitudeController`. The unused TECS code was removed.

### 4.5 Arming (deliberately strict)

- Arm: **throttle low + rudder right for 2 s**, or `ARM` from the CLI or QGC.
- Required: RC link, healthy IMU, battery OK, and **`RC_FS_VERIFIED`**. The flight controller must have
  seen the receiver lose the link once while disarmed: switch the transmitter off and on. This proves
  the receiver's failsafe is set up so the FC can detect it. Receivers set to "HOLD" can never pass.
- Home is set at arming (GPS fix with ≥ 6 satellites). Arming also re-zeroes the barometer.
- Disarm: throttle low + rudder left for 2 s (refused while moving above 3 m/s), or `DISARM`.

### 4.6 Failsafes

| Event | Detection | Action |
|---|---|---|
| **RC link lost** | No valid iBUS frame for 300 ms, or throttle < 950 µs | Immediately: gentle circle. After 1.5 s: **RTL** if GPS + home + baro are OK, else a 15° circle at 45% throttle. When the link returns, the mode switch takes over again. |
| **GPS lost** | No valid fix for 5 s | Navigation modes drop to FBWA (gentle circle if RC is also lost) |
| **IMU failed or frozen** | No *fresh* sample for 100 ms (identical repeated reads count as frozen) | MANUAL. With RC also lost: surfaces neutral, motor off. I2C bus recovery is attempted. |
| **Battery low / critical** | Filtered per-cell voltage with timed latches | LOW → RTL. CRITICAL → RTL and land at home |

### 4.7 RC channels and mode switch

CH1 aileron, CH2 elevator, CH3 throttle, CH4 rudder. The **mode switch** is on `FLTMODE_CH` (default CH6) and
has six positions like ArduPilot's (PWM bands split at 1230/1360/1490/1620/1749 µs). `FLTMODE1`–`FLTMODE6` set
the mode for each band (default MANUAL, FBWA, FBWA, STABILIZE, STABILIZE, FBWA; any of MANUAL, STABILIZE, FBWA,
AUTO, RTL, LOITER). An optional **RTL switch** (`RTL_SW_CH`, 0 = off) triggers RTL above 1800 µs; moving it back
below 1200 µs restores the mode switch's mode. Both are **edge-triggered**: a mode set from the CLI or a GCS stays
until you *move* a switch.

With no receiver link and `RC_GCS_JOY 1`, a GCS joystick (MANUAL_CONTROL, e.g. QGC's virtual joystick) flies the
plane. Modes then come from the GCS, and if the joystick stops for 0.5 s the RC-loss failsafe runs.

### 4.8 Parameters

These are defined in `firmware/src/params/params.h`, saved in flash (NVS), and editable from QGC, the CLI
(`PARAM SET name value`), the web GCS or MAVROS. There are 59: PID gains, AHRS trims, accelerometer
calibration, battery setup, navigation, RTL/landing, arming, transmitter switches, GPS, system. Some can't change while armed (`PF_LOCK_ARMED`) or need a reboot (`PF_REBOOT`).
Notable ones: `MAV_GCS_COMPAT` (report as ArduPilot so QGC names the modes), `RTL_AUTOLAND`,
`BATT_*`, `RC_FS_VERIFIED`.

Navigation tuning (ArduPilot names, so QGC shows its descriptions; all can change in flight):

| Param | Default | What it does |
|---|---|---|
| `NAVL1_PERIOD` | 17 s | How quickly L1 corrects onto the track. Lower = tighter, but too low weaves. Retune per airframe, 1–2 s at a time. |
| `NAVL1_DAMPING` | 0.75 | Damping of the track capture. Raise it if the plane overshoots the line. |
| `NAVL1_XTRACK_I` | 0.02 | Integrator that removes steady cross-track error on straight legs (e.g. crosswind). |
| `ROLL_LIMIT_DEG` | 30° | Bank limit for both the stick in FBWA/STABILIZE and navigation. Turn anticipation plans at 80% of it. |
| `WP_RADIUS` | 30 m | Waypoint counts as reached inside this radius (turn anticipation usually switches earlier). |
| `WP_LOITER_RAD` | 60 m | Circle radius for LOITER and RTL. Keep it above the turn radius V²/(g·tan(bank)): about 40 m at 15 m/s and 30°. |

In the simulated square mission, period 12 s cut the first-corner overshoot from 49 to 41 m. A 40° bank limit
also helped the first corner, but made the later corners worse (3 → 15 m), so the defaults stay until the real
airframe is tuned.

### 4.9 Talking to the aircraft

One serial port carries both:
- **Text CLI** (`HELP`, `ARM`, `RTL`, `AUTO`, `WP ADD lat lon alt`, `WP LIST`, `STATUS`, `PARAM GET/SET`,
  `SAVE`, …). Any serial terminal works on the bench.
- **MAVLink v2.** The link switches to MAVLink as soon as it hears a ground station heartbeat. It streams
  attitude, position, GPS, airspeed/altitude, battery, RC, servos, home and mission progress. It supports
  parameters, mission upload/download, arm, mode changes, RTL, calibration commands and a shell. Log
  lines go out as STATUSTEXT messages.
- **Identity:** fixed-wing, ArduPlane mode numbers, reported as ArduPilot (`MAV_GCS_COMPAT 1`) so QGC
  shows mode names. It also sends AVAILABLE_MODES / CURRENT_MODE, listing the six modes it supports
  (MANUAL, STABILIZE, FBWA, AUTO, RTL, LOITER). Any other mode number is refused, and the plane stays in its mode.
- **Missions** are saved to flash (only while disarmed) and restored at boot.
- **GPS:** with `GPS_TYPE 1` the FC finds the module's baud rate, switches it to 115200, and sets
  `GPS_RATE_HZ` (default 5 Hz) and the airborne model over UBX (M8 and M9/M10). Plain NMEA modules still work.

---

## 5. The attitude estimator and the wind estimator (the subtle part)

### 5.1 Why it's hard

An accelerometer measures gravity **plus** the aircraft's own acceleration. The AHRS treats the
accelerometer as "down". That's only true when the plane isn't accelerating:
- **In a turn**, centripetal acceleration plus gravity point along the wings' "floor". The filter slowly
  decides the plane is level while it's actually banked.
- **When speeding up** (after launch), forward acceleration looks like the nose pitched up. 0.3 g reads
  as 17°, and FBWA then pushes the nose into the ground. That's what crashed the Rascal model in the sim.

### 5.2 The fix (`ahrs/body_frame.h` → `compensateAcceleration`)

Before each AHRS update, subtract the predicted motion acceleration:
- turn: `rotation rate × airspeed`;
- speed change: `d(airspeed)/dt` along the nose.

Both need **airspeed**, which we don't measure. Using GPS ground speed instead (the old code) is wrong by
the wind. Downwind it over-corrects and upwind it under-corrects: 10–15° roll error in turns.

### 5.3 WindEstimator (`navigation/wind_estimator.*`)

It gets airspeed from GPS velocity alone. With constant wind **W** and airspeed **TAS**, every GPS
velocity **V** satisfies `|V − W| = TAS`. Rearranged, that's linear in (Wn, We, TAS² − |W|²), so a
3-state Kalman filter solves it. The wind is modelled as slowly varying and the airspeed term as fast,
since throttle and climbs change it.
- It only learns during **turns** (course changes). In straight flight it holds its estimate, but straight
  flight is also when the correction doesn't matter.
- **AHRS use** has a strict confidence threshold (wind std below about 1 m/s). Until it's reached, the AHRS
  falls back to ground speed. So the **first turn in wind is still uncorrected**.
- **Navigation use** (turn planning) has a looser threshold (about 2 m/s).
- Outputs: wind N/E, airspeed (per sample: `|V − W|`), and airspeed rate (smoothed; before the wind is
  known, only from straight-line ground-speed changes).

Results in the sim: roll-error RMS in wind dropped 25–55%. Loiter in strong wind went from 6/8 to 8/8 seeds
passing. The Rascal's post-launch pitch error went from 16.8° to 3.1°, and it no longer crashes.

### 5.4 Turn anticipation (`navigation/l1_controller.cpp` → `turnLead`)

Before: the next leg started only within 30 m of the waypoint, so the plane overshot by 25–120 m.
Now the turn is modelled as a circle **in the air** (radius TAS²/(g·tan(80% of the bank limit))), from
the air heading that holds this leg to the one that holds the next, **plus the wind drift** during the turn.
The switch happens when the remaining distance equals the lead that ends the turn exactly on the next leg.
In the simulated square mission, the worst overshoot fell from 119 to 38, 60 to 37, 59 to 42 and
40 to 3 m (four seeds). In the idealised unit test it fell from 40.7 to 5.8 m. The remaining error comes
from roll dynamics, L1's slow 17 s period (`NAVL1_PERIOD`), and the wind not being known yet at the first corners.

---

## 6. The simulator (`sim/`)

### 6.1 How the real firmware runs on Linux

`sim/Makefile` compiles **every firmware `.cpp` unchanged** plus the simulator. The trick is the
include path: when the firmware includes `<Arduino.h>`, `<Wire.h>` or FreeRTOS headers, it gets the
fake versions in `sim/hal/`.

- **Fake FreeRTOS** (`hal/rtos_sim.cpp`): each firmware task is a thread, but only one runs at a time,
  on a **virtual clock** stepped 1 ms at a time. So runs are **deterministic** (same seed, same flight)
  and can run 50× faster than real time.
- **Register-level hardware** (`src/devices.cpp`): the firmware's real MPU6050 driver reads real I2C
  registers, and the simulated chip answers with true motion plus noise, bias and vibration. GPS sends
  real NMEA text over a simulated UART. The receiver sends real iBUS frames. Servo positions are read
  back from the PWM the firmware generates. Drivers, parsers and timing are all exercised.
- **Serial port**: plain text goes to the console log. MAVLink frames are recognised and sent to UDP
  when `--mavlink` is on, and status-text messages are turned back into console lines.
- `src/fw_access.h` lets the simulator *read* firmware variables (attitude estimate, mode, wind estimate)
  for logging and asserts.

### 6.2 Physics backends

| Backend | Build | Use |
|---|---|---|
| **In-house** 6-DOF trainer (`src/aircraft.cpp`) | `make` → `build/openwing_sim` | Default. Fast. |
| **JSBSim** v1.3.3, linked in (`src/fdm_jsbsim.cpp`) | `tools/get_jsbsim.sh` once, then `make JSBSIM=1` → `build-jsbsim/` | Industry-standard aerodynamics. `openwing_trainer` = a twin of the in-house model (matches within about 0.2 m). `rascal110` = a different, faster airframe. |

Either way, servos, ESC, battery, the hand launch, wind/turbulence/gusts/thermals, sensors and crash
detection stay in our code, so the firmware sees an identical world.

### 6.3 Scenarios (automated flight tests)

Each `.scn` file is a timed script. Abridged example:
```
set wind 5 270                      # 5 m/s from the west
at 12   arm_gesture
at 17.5 launch 11 8                 # hand launch, 11 m/s, 8° up
when alt > 30 : cli AUTO
assert eventually 20 160 wp >= 3    # must reach waypoint 3 between t=20 and t=160 s
assert no_crash
```
The 18 scenarios cover FBWA flight, an AUTO mission, RC loss → RTL, RC loss without GPS, GPS loss, a HOLD
receiver, arming safety, IMU failure, IMU frozen, loiter in strong wind, mode-switch logic, severe
turbulence, battery depletion → land, u-blox GPS configuration (and a GPS power cycle), a plain NMEA GPS,
RTL/LOITER from transmitter switches, six-position accelerometer calibration, and flying with a GCS
joystick (then losing it → RTL). Each run writes `out/<scenario>/` with `report.html` (interactive
plots), `log.csv` (about 55 columns, truth next to the firmware's estimates), `console.log`, `events.log`
and `summary.json`.

### 6.4 Current results

| Suite | Result |
|---|---|
| Host unit tests (`firmware/test_host`) | 338 checks, 0 failures |
| In-house sim | 17 PASS, 1 XFAIL (12, severe turbulence: seed dependent) |
| Web GCS (`gcs/`, `npm test` / `npm run test:sim`) | 54 unit checks; 20 end-to-end checks against the sim, direct and via the UDP bridge |
| JSBSim trainer | same as in-house (last run 2026-12-07, scenarios 01–13) |
| JSBSim Rascal | 4 PASS, 1 XFAIL (12), 8 FAIL. Five are altitude thresholds tuned for the slower trainer (01, 02, 03, 05, 09). Three crash: 08 and 11 (IMU dies, plane drops to MANUAL with nobody flying), 13 (battery-critical landing at 23 m/s). |
| ESP32 build (`pio run`) | OK |

---

## 7. Visualisation and ground station

### 7.1 RViz2 (`ros2_ws/src/openwing_viz`)
1. The sim with `--viz PORT` sends one **JSON UDP packet per log row**: truth, the firmware's estimate,
   mode, waypoints, home, loiter circle, wind and battery. It's fire-and-forget, so the sim never waits.
2. The ROS2 node `openwing_sim_bridge` (Python) converts NED to ROS ENU and publishes:
   - TF frames `map → ow/truth` (grey plane) and `map → ow/estimate` (orange plane: where the firmware *thinks* it is);
   - markers (planes, waypoints, home, circle, wind arrow, HUD with attitude errors);
   - two paths (true track and GPS track).

   If several sims send at once, it follows the newest.
3. RViz2 loads `rviz/openwing.rviz`, with a camera that follows the plane.

**Grey vs orange is the most useful thing on screen.** Where they diverge, the estimator is wrong.

### 7.2 QGroundControl (MAVLink over UDP)
The sim with `--mavlink 14550` moves the firmware's serial bytes to and from UDP, like a telemetry radio.
QGC listens on 14550 and connects by itself. Until QGC talks, the sim injects a ground-station heartbeat
so the firmware switches to MAVLink (otherwise each side would wait for the other).
QGC is at `~/Applications/QGroundControl-x86_64.AppImage` (v5.1.5).

### 7.3 Web GCS (`gcs/`)
A React/Vite app that speaks MAVLink v2, like QGC. Pages: Flight (arm/disarm, modes, RTL, with the FC's
ACK), Map & Mission, Parameters (ranges and notes from `params.h`), Calibration (gyro, 6-position accel,
level), Messages & Console (the FC's CLI over SERIAL_CONTROL). Connects to the sim (`openwing_sim --ws 8080`),
to the aircraft over USB (Web Serial, Chrome/Edge), or over UDP through `node gcs/bridge/bridge.mjs`.
`cd gcs && npm run dev`, details in `gcs/README.md`.

---

## 8. Cookbook: commands you'll actually use

```bash
# tests
firmware/test_host/run_tests.sh                     # unit tests, seconds
cd sim && make && ./run_all.sh                      # all 18 scenarios, in-house physics
cd gcs && npm test && npm run test:sim              # web GCS (needs the sim built)
FDM=jsbsim ./run_all.sh                             # same on JSBSim trainer
FDM=jsbsim AIRCRAFT=rascal110 ./run_all.sh          # Rascal

# one scenario, with report
./build/openwing_sim scenarios/02_auto_mission.scn  # then open out/02_auto_mission/report.html

# watch it (from the repo root)
sim/tools/viz.sh scenarios/02_auto_mission.scn      # RViz, real time
sim/tools/viz.sh --qgc scenarios/02_auto_mission.scn          # RViz + QGC
sim/tools/viz.sh --qgc --no-rviz -i                 # QGC only, fly interactively
sim/tools/fire_test.sh                              # ALL scenarios in order, RViz + QGC, 2x speed

# firmware
cd firmware && pio run                              # build (esp32_flight)
pio run -t upload                                   # flash
```

**Flying interactively** (`-i`): lines starting with `!` are pilot/world actions, others go to the firmware CLI.
```
!rc_link off      then   !rc_link on     # failsafe check, needed before arming
!switch fbwa      !arm_gesture      !throttle 1750 over 1      !launch      !pitch 1650
!roll 1700  /  !center      !pilot heading 270 alt 60      !wp 200 0 60   then AUTO
!wind 6 270   !turbulence moderate   !gps nofix   !imu fail   !end
```

**Stopping everything** (if something's left over):
`pkill -f openwing_sim; pkill -x rviz2; pkill -f sim_bridge; pkill -f QGroundControl`

---

## 9. Known limitations and open items

| Item | Effect | Planned fix |
|---|---|---|
| Not flown on hardware | Everything is simulation-verified only | Bench tests → HIL → ground tests → flights (section 10) |
| First turn in wind before the wind estimate is trusted | AHRS uses ground speed; roll error up to about 14° in that turn | Accept, or use a pitot tube |
| Corner overshoot 20–40 m in wind remains | L1 period 17 s and 30° bank limit are conservative | Retune `NAVL1_PERIOD` / `ROLL_LIMIT_DEG` on the real airframe (period 12 s helped in sim) |
| GCS joystick only without a receiver | `MANUAL_CONTROL` is used only when `RC_GCS_JOY 1` and the RC link is lost | By design: the transmitter always wins |
| Web GCS not tried against hardware or in a real browser session yet | Tested with Node against the sim (same code paths) | Bench check: Web Serial at 115200 |
| Rascal scenario thresholds | Tuned for the trainer | Per-aircraft thresholds or scenario variants |
| Compass off, yaw not north-referenced | Fine for flying (nothing needs true heading yet) | Compass calibration (plan in RESUME_CONTEXT section 11) |

---

## 10. Why things are the way they are (key decisions)

- **Run the real firmware in the sim, not a model of it.** Bugs in drivers, parsers, timing and task
  interaction are caught, not just control-law bugs.
- **Deterministic virtual time.** A failing scenario is reproducible from its seed.
- **JSBSim for aerodynamics, our code for everything else.** Credible physics without losing control of
  sensors and faults. Gazebo is planned only for ROS/world work later, because its fixed-wing aero is weak.
- **RViz over FlightGear for visualisation.** It's already in the ROS stack, it can show estimate vs
  truth, and it's cheap to extend. FlightGear can be added later for pretty visuals.
- **MAVLink + ArduPlane mode numbers.** Standard tools (QGC, MAVROS, pymavlink) work without custom code.
- **Strict arming and failsafes.** Most RC-plane losses come from receiver failsafe misconfiguration,
  bad sensors or a link loss. The firmware refuses to arm rather than fly unsafe.
- **Compass off by default.** A bad compass corrupts attitude, and nothing yet needs true heading.
- **UART0 remapped to GPIO25/26 for the link.** This frees the serial port for a companion computer
  (reasoning in RESUME_CONTEXT section 3).

## 11. Road map (phase gates)

0. ✅ Flight-safety fixes (battery, frozen IMU, receiver failsafe, compass, IMU health, Wi-Fi, pins, MAVLink)
1. ◻ Modular seams: HAL, internal topics, more parameters, onboard logging
2. ✅ JSBSim backend (tuning against the real airframe's model still to do)
3. ◻ HIL bench: real ESP32 + servos + receiver, PC simulates the world
4. ◻ Ground tests: IMU orientation, surface directions, receiver failsafe with TX off, range, motor run-up
5. ◻ Flights: MANUAL → FBWA → RTL → failsafe → LOITER → AUTO → companion computer

Each gate has a written test card and a log review, then a go/no-go decision. Follow local drone rules.

## 12. Where to look when…

| You want to… | Look at |
|---|---|
| Change a gain or limit | `params/params.h` (runtime) or `config/config.h` (compile-time) |
| Understand a mode switch or failsafe | `firmware/src/main.cpp` (MedFreq task) |
| Change how the plane holds angles | `control/flight_control.cpp` |
| Change path following | `navigation/l1_controller.cpp`, `auto_mode.cpp`, `loiter.cpp`, `rtl.cpp` |
| Change the attitude estimate | `ahrs/madgwick.cpp`, `ahrs/body_frame.h`, `navigation/wind_estimator.cpp` |
| Add a MAVLink feature | `comms/mavlink_link.cpp` |
| Write a new test flight | copy a file in `sim/scenarios/`; the language is in `sim/README.md` |
| Add a simulated fault or sensor | `sim/src/devices.cpp`, `sim/src/simulation.cpp` (`doAction`) |
| See what happened in a run | `sim/out/<scenario>/report.html` and `log.csv` |
| Find past decisions | `RESUME_CONTEXT.md`, `docs/` |
