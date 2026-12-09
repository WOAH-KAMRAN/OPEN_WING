# OpenWing — Session Context (resume point)

Saved: 2026-12-05. Purpose: resume the "fix the fatal flaws" work later without re-deriving anything.

---

## 1. What happened so far

1. **Full review of the repo** (firmware, GCS, sim) for fatal flaws.
   - Verified state at the time: firmware **builds** for ESP32 (`pio run -e esp32`), host tests **56/56 pass**
     (`firmware/test_host/run_tests.sh`), sim `sim/run_all.sh`: **10 PASS, 3 XFAIL** (known hazards 06, 11, 13).
   - Nothing has been tested on real hardware.
2. **Assessment of the previous coding agent:** good software hygiene (documented concurrency, honest
   XFAIL hazards, real SITL sim that caught serious bugs), weak on hardware/systems judgment and priorities
   (GCS polished but its controls don't work, sim tests 5 Hz GPS the firmware never configures, dead code).
3. **User goal now:** fix firmware items **1–8**, write a **GCS fix plan (do NOT implement yet)**, and keep the
   code **adaptable for a future ROS2 integration via an SBC** (Raspberry Pi / Jetson class).
4. No code has been changed yet. No implementation plan has been written yet (was blocked on decisions below).

---

## 2. The review findings (numbered as discussed)

### Could crash the aircraft
1. **No battery monitoring, and RTL never ends.** No ADC/voltage code exists. `RTL_DESCEND`
   (`firmware/src/navigation/rtl.cpp`) circles home at 30 m forever → plane flies until the battery dies (sim 13).
2. **Frozen IMU not detected.** Health = "I2C read succeeded" only (`main.cpp` ~L333). MPU6050 clones can keep
   ACKing with identical data → attitude frozen while FBWA/RTL steer on it (sim 11).
3. **Receiver failsafe = HOLD is undetectable.** Link loss is only seen if frames stop or throttle < 950 µs
   (`io/ibus.cpp` ~L126). Many FlySky RX default to HOLD → flyaway (sim 06). Needs at least a pre-arm check / setup enforcement.
4. **Magnetometer can tilt the attitude estimate; no way to calibrate it.** Mag is fused in full MARG Madgwick
   (`main.cpp` ~L323). `Magnetometer::calibrate()` is never called; nothing sets `mag_calibrated`; no mag→IMU axis
   rotation. Sim README finding #4 shows bad mag data tilting attitude ~20°. No controller needs heading (nav uses
   GPS course) → plan: use `updateIMU` only (keep mag for logging/heading display).
5. **IMU failure detection counts loop passes, not time.** `IMU_FAIL_LIMIT = 50` assumes 2 ms/pass; a hung I2C bus
   (Wire timeout tens of ms per read) can freeze servos for seconds before MANUAL. No I2C bus recovery.
6. **2.4 GHz Wi-Fi AP runs in flight** next to a 2.4 GHz FlySky receiver (`web_server.start()` every boot, never
   stopped when armed). Plan: Wi-Fi off when armed (or only on with a bench flag/jumper).
7. **Servo outputs on ESP32 strapping pins:** elevator GPIO12 (flash-voltage strap → can prevent boot),
   throttle/ESC GPIO15 (toggles during boot).

### Features that don't work as presented
8. **GCS control buttons do nothing.** GCS sends a binary "new protocol" (`encodeSetPid` etc.) the firmware never
   parses; GCS Wi-Fi mode expects a WebSocket the firmware doesn't serve (firmware only serves HTTP `/data`);
   telemetry has no GPS/alt/battery so the map never shows the aircraft. → firmware side fixed via MAVLink (see §3);
   GCS side = plan only.
9. RTL/AUTO/LOITER not selectable from the transmitter (`switchModeFromRC` → only MANUAL/FBWA/STABILIZE);
   waypoints only via USB CLI, RAM only.
10. Sim uses `gps_rate 5` everywhere, but firmware leaves the GPS at 9600 baud / module default (1 Hz for u-blox),
    no UBX config sent.

### Smaller
- In-air disarm possible without GPS (rudder-left + throttle low 2 s; ground-speed check skipped when no fix).
- No integral / feed-forward in attitude loops (needs mechanical trim; altitude loss in turns).
- Centripetal comp uses GPS ground speed as airspeed (overcorrects downwind).
- TECS and dead reckoning are dead code (written, not wired in).
- `platformio.ini`: unused Adafruit BMP280 lib; `esp32dev` env sets PSRAM flags on a board without PSRAM.
- Web server reads `shared_data.attitude` under `control_mutex` instead of `attitude_mutex`.
- IMU init accepts only `WHO_AM_I == 0x68` (MPU6500/clones rejected → "MANUAL only").

**Priority before any real flight:** 1, 2, 4, 6, 7 + receiver-failsafe check from 3. Items 8–10 decide whether the
GCS and autonomous modes are usable.

---

## 3. Decisions made

| Topic | Decision |
|---|---|
| Message protocol (GCS + future ROS2) | **MAVLink** (ROS2 via MAVROS on the SBC; QGroundControl usable as a GCS for free; own GCS can speak it too) |
| Board | Leaning **classic ESP32 (WROOM devkit)** — user has only two boards: classic ESP32 and **XIAO ESP32-S3**. Not formally confirmed yet. |
| SBC link (classic ESP32) | Leaning **Option 1: remap UART0 to GPIO25 (TX) / GPIO26 (RX)** at startup, MAVLink on it. Awaiting user's "yes". |
| Adaptability | Put all pins/board details in one header per board (`board_esp32_devkit.h`, `board_xiao_s3.h`) selected by a PlatformIO env. Keep classic ESP32 and XIAO both buildable. Route all commands (RC switch, CLI, MAVLink/SBC) through one mode/arm arbitration path (the existing `g_mode_request` / `g_arm_request` pattern) so a ROS2 bridge is just another command source. |

### Why UART0 remap (key reasoning, so it isn't re-litigated)
- Classic ESP32 has 3 UARTs: UART0 = USB bridge, UART1 = IBUS RX (+ telemetry TX), UART2 = GPS. The SBC needs RX **and** TX.
- **A UART RX pin cannot be shared** between IBUS and the SBC: two push-pull drivers contend electrically, and
  IBUS (32 B every 7 ms, line busy ~40%) would collide with SBC traffic → corrupted/dropped RC frames.
- The existing telemetry wire is TX-only (UART1's RX is IBUS) → fine for monitoring, not for ROS2 control
  (arm/mode/waypoints/setpoints/params; MAVROS expects two-way).
- UART0 remap: ROM bootloader always uses GPIO1/3 at reset, so **USB flashing still works even with the SBC
  connected**. Cost: no text console over USB while the app runs → debug goes to MAVLink STATUSTEXT; add a bench
  build flag that keeps UART0 on USB for the text CLI. ESP-IDF log/panic output would also go out UART0 → set
  `CORE_DEBUG_LEVEL=0` in the flight build (MAVLink parsers skip junk anyway).
- ESP32 is 3.3 V: wire TX↔RX, RX↔TX, GND↔GND to the Pi/Jetson UART. Never to a 5 V UART.

### Alternatives considered (classic ESP32)
| # | Option | Verdict |
|---|---|---|
| 1 | UART0 → GPIO25/26 | **Recommended** |
| 2 | SBC on the micro-USB port | DTR/RTS auto-reset can **reboot the FC in flight** when the SBC opens the port (Linux asserts DTR on open). Mitigable (`stty -hupcl`, cut auto-reset) but one slip = crash. |
| 3 | RC receiver on PPM via RMT (frees UART1) | Viable fallback: 8 ch instead of 14, no checksum, more latency, RC input rewrite. |
| 4 | IBUS decoded with RMT | Fiddly custom code in the most safety-critical input. No. |
| 5 | GPS over I2C | Only if the module exposes the GPS's own I2C (most cheap ones expose only the compass); loads the IMU bus. |
| 6 | SPI link to SBC | Robust, but non-standard → custom bridge instead of MAVROS. |
| 7 | Wi-Fi MAVLink/UDP | Conflicts with fix #6. Ground laptop only, not SBC link. |
| 8 | XIAO ESP32-S3 | Native USB to SBC, 3 UARTs free, no DTR auto-reset circuit. But **0 spare pins** (11 GPIOs all used). |

---

## 4. Pin maps

### Classic ESP32 (WROOM devkit) — proposed, validated with the ESP32 plugin (0 errors; only warning: GPIO2 strap = status LED, fine)
| GPIO | Use | Change |
|---|---|---|
| 4 | Aileron | same |
| **27** | Elevator | was 12 (strapping) |
| **18** | Throttle / ESC | was 15 (strapping, boot glitches) |
| 13 | Rudder | same |
| 21 / 22 | I2C SDA / SCL | same |
| 16 | IBUS RX (UART1, now alone) | same |
| 32 / 33 | GPS RX / TX (UART2; TX used to set 5 Hz) | same |
| **25 / 26** | SBC TX / RX (UART0 remapped, MAVLink) | 25 was telemetry TX, 26 unused |
| **34** | Battery voltage (ADC1 — works with Wi-Fi) | new |
| **35** | Battery current (ADC1, optional) | new |
| 2 | Status LED | same |

Free for later: 5, 14, 17, 19, 23, 36, 39.

### XIAO ESP32-S3 — alternative, validated (0 errors; warnings GPIO3 strap / 43-44 "UART0" are harmless on XIAO since USB is native on GPIO19/20)
| XIAO | GPIO | Use |
|---|---|---|
| D0 | 1 | Battery voltage (ADC1) |
| D1 | 2 | Aileron |
| D2 | 3 | Battery current (ADC1) |
| D3 | 4 | Elevator |
| D4 / D5 | 5 / 6 | I2C SDA / SCL |
| D6 | 43 | GPS TX (boot ROM junk to GPS at power-on, harmless) |
| D7 | 44 | IBUS RX |
| D8 | 7 | Throttle |
| D9 | 8 | Rudder |
| D10 | 9 | GPS RX |
| USB-C | – | SBC/GCS MAVLink + flashing + console |

XIAO notes: flash via USB (unplug SBC or flash from SBC over SSH); BOOT+RESET for download mode; set HWCDC TX
timeout to 0 so `Serial` writes don't block when no host is reading; runs warm with Wi-Fi.

---

## 5. Open questions (answer these to resume)

1. **Confirm board + link:** classic ESP32 with UART0 → GPIO25/26 (option 1)? (or PPM fallback / XIAO)
2. **Battery hardware:** voltage divider only on GPIO34 / power module V+I on GPIO34+35 / nothing yet
   (code a configurable divider ratio).
3. **End of RTL:** (recommended) circle home at 30 m, then on critical battery or after a max loiter time,
   spiral down over home with reduced throttle and cut the motor near the ground (baro) / glide down immediately
   on reaching home / keep circling and only warn.

---

## 6. Next steps once answered

1. Write the implementation plan (superpowers writing-plans format) at
   `docs/superpowers/plans/2026-12-XX-flight-safety-fixes.md` covering fixes 1–8:
   - Board headers + PlatformIO envs (classic ESP32 flight/bench, XIAO S3); pin remap (#7).
   - Battery monitor (ADC1, configurable divider/cells, low/critical thresholds) + low-battery RTL + RTL end
     behaviour (#1). Add sim battery checks so scenario 13 flips XFAIL → PASS.
   - Frozen-IMU detection (identical-sample run + gyro/accel consistency) (#2); sim 11 → PASS.
   - Receiver-failsafe pre-arm check / documented setup step (#3); keep sim 06 honest.
   - AHRS IMU-only by default; mag kept for logging (#4).
   - Time-based sensor health + I2C bus recovery (#5).
   - Wi-Fi off when armed / bench-only (#6).
   - MAVLink on UART0 (remapped): HEARTBEAT, ATTITUDE, GLOBAL_POSITION_INT, SYS_STATUS (battery), STATUSTEXT;
     commands COMMAND_LONG arm/disarm, SET_MODE, PARAM_* for PID gains, MISSION_* for waypoints — all routed via
     `g_mode_request` / `g_arm_request` (#8 firmware side; ROS2/MAVROS-ready). Consider also fixing #10 (UBX 5 Hz config)
     since the GPS TX pin is wired.
   - Each step: host tests + `sim/run_all.sh` + `pio run` for every env.
2. Write a **separate GCS plan (not implemented now):** switch GCS to MAVLink (serial + WebSocket/UDP bridge),
   real command buttons, map from GLOBAL_POSITION_INT, battery/failsafe display, mission upload.
3. Later: ROS2 on the SBC via MAVROS over the UART0 link.

## 7. Useful commands
```bash
cd firmware && pio run -e esp32                 # firmware build
cd firmware/test_host && ./run_tests.sh         # host unit tests (56 checks)
cd sim && ./run_all.sh                          # 13 SITL scenarios, PASS/XFAIL table
```

---

## 8. Deep-dive: SBC link option 1 (UART0 moved to GPIO25/26) — 2026-12-06

### Boot timeline (verified against installed Arduino-ESP32 core 2.0.17: `uartSetPins` → `_uartDetachPins`)
| Phase | UART0 pins | On the wires |
|---|---|---|
| Reset / ROM bootloader | GPIO1/3 (USB) | boot msgs to USB; esptool flashing happens here |
| 2nd-stage bootloader / early app | GPIO1/3 | boot log to USB; GPIO25/26 still unconfigured inputs |
| `setup()` first line: `Serial.begin(921600, SERIAL_8N1, 26, 25)` | moves to 25/26 | core detaches GPIO1/3 (plain GPIO) → USB goes silent |
| Flight | 25 TX / 26 RX | MAVLink to/from SBC |
Flashing works with the SBC attached: esptool resets into ROM bootloader (GPIO1/3) before the app remaps. GPIO25/26 are not strapping pins.

### Wiring
ESP32 GPIO25 (TX) → SBC RX; SBC TX → **1 kΩ series** → ESP32 GPIO26 (RX); GND↔GND only (no 5V/3V3 unless intentionally powering).
Pi: GPIO14/TXD pin 8 → ESP32 26; GPIO15/RXD pin 10 ← ESP32 25; GND pin 6. Use `/dev/ttyAMA0` (PL011) with
`dtoverlay=disable-bt`, serial console off. Jetson: `/dev/ttyTHS1`, disable `nvgetty`. 3.3 V only.

### Baud
Default 921600 (configurable in board header), 460800 fallback. 2 KB RX buffer, drained every cycle (no flow control).

### Firmware structure
- `io/byte_stream.h` — `read/write/available` interface; `UartStream` impl (also USB on XIAO, UDP in sim).
- `comms/mavlink_link.{h,cpp}` — FreeRTOS task, core 0, prio 2. TX: HEARTBEAT 1 Hz, ATTITUDE 25 Hz,
  GLOBAL_POSITION_INT 5 Hz, SYS_STATUS 2 Hz, STATUSTEXT. RX: COMMAND_LONG (arm/disarm), SET_MODE/DO_SET_MODE,
  PARAM_*, MISSION_*.
- `comms/command_router` — single gate turning CLI/MAVLink/(later ROS2) requests into `g_mode_request` /
  `g_arm_request` + param/mission queues. Medium task stays sole decision maker.
- `log/log.h` — `LOG_INFO(...)` replaces ~60 `Serial.printf`; bench → text on USB, flight → STATUSTEXT (rate-limited, non-blocking).
- MAVLink: official `c_library_v2`, `common` dialect, header-only (~20–40 KB flash; flash at 67%).
- Safety rules: RC switch always wins; MAVLink arming requires RC link + same pre-arm checks; SBC link loss = no
  action in this phase (later offboard mode gets its own heartbeat timeout → RTL); no flash writes while armed.

### Build envs
`esp32_bench` (UART0 on USB, text CLI + MAVLink) and `esp32_flight` (UART0 → 25/26, STATUSTEXT only, `CORE_DEBUG_LEVEL=0`).

### Testing
Sim: bridge the MAVLink UART to UDP so `openwing_sim` + QGC/MAVROS talks to real firmware code; scenarios
"MAVLink arm refused without RC", "RC switch overrides SBC mode". Host tests: MAVLink round-trip, router rules,
param bounds. Bench: 25↔26 loopback → 3.3 V USB-TTL + QGC → Pi + mavproxy/MAVROS. Reset-reason reporting
(flag "rebooted while armed").

### Risks
Log/panic output on GPIO25 (→ `CORE_DEBUG_LEVEL=0`, parsers skip junk); no flight-build console (bench env +
STATUSTEXT); SBC flooding (rate limits, bounded queues, own low-prio task); bad params (min/max, safety params
locked while armed); Pi UART misconfig (README + loopback/adapter tests).

### Open decision raised
MAVLink identity: **recommended** = `MAV_AUTOPILOT_GENERIC` + ArduPlane mode numbers in `custom_mode`
(MANUAL=0, STABILIZE=2, FBWA=5, AUTO=10, RTL=11, LOITER=12). Alternatives: own numbering; or claim
`MAV_AUTOPILOT_ARDUPILOTMEGA` (nicer QGC/MAVROS mode names but they'd expect ArduPilot params/calibration/mission quirks).

---

## 9. Long-term architecture, simulation tiers and path to flight (proposed 2026-12-06, not yet agreed)

### Target repo layout (reach it incrementally, no big-bang rewrite)
```
firmware/
  core/        platform-free C++: estimation/ control/ navigation/ modes/ failsafe/ params/ topics/
  drivers/     MPU6050, BMP280, QMC5883, GPS (NMEA+UBX), IBUS, battery — written against hal/ interfaces
  hal/         interfaces: I2CBus, SerialPort, PwmOut, AnalogIn, Clock, Mutex/Task
  platform/esp32/   HAL impl, board headers (board_esp32_devkit.h, board_xiao_s3.h), main, tasks
  platform/sitl/    HAL impl for host builds (replaces today's fake-Arduino stubs)
  comms/       mavlink_link, command_router, cli
  log/         LOG_* macros + onboard binary flight log
  test/        host unit tests
sim/
  engine/      scenario DSL, fault injection, asserts, reports (today's sim, kept)
  backends/    inhouse/ (current model)  jsbsim/  gazebo/
  hil/         PC-side HIL bridge (MAVLink HIL_* over the SBC UART)
  scenarios/
ros2_ws/       openwing_bringup (MAVROS launch, params), later mission/perception nodes
gcs/
docs/          adr/ (decision records), ops/ (checklists, test cards, procedures)
tools/         log analysis/plots, param files
```
Key seams: (1) HAL so core/ + drivers/ build anywhere; (2) internal topics (latest-value, timestamped,
publish/subscribe — uORB-like but tiny) replacing ad-hoc shared_data so MAVLink, logger, ROS bridge just
subscribe; (3) parameter system (name, type, default, min/max, persisted, PARAM_* over MAVLink) replacing
#defines over time; (4) one SimBackend interface (lockstep: sim → sensor state, firmware → actuators).
Later option: move Arduino → ESP-IDF native (watchdogs, partitions, menuconfig); the HAL makes it cheap.

### Simulation / test tiers
| Tier | What | Catches | Runs |
|---|---|---|---|
| 0 Unit | host tests per module | math, parsers, logic | every commit (CI) |
| 1 In-house SITL | current sim, fast, deterministic, fault injection | logic, signs, failsafes, regressions | every commit (CI) |
| 2 JSBSim SITL | JSBSim linked as FDM backend (lockstep); start with Rascal110 model, then a model of the real airframe | control tuning, envelope, wind, energy | nightly / before gain changes |
| 3 Gazebo SITL | gz-sim (Harmonic) world + sensors, ros_gz bridge, firmware via lockstep UDP plugin; ROS2 + MAVROS on the "SBC" side | ROS2 integration, missions, perception | when working on SBC software |
| 4 HIL | real ESP32 + real servos + real RC RX; PC runs JSBSim, feeds HIL_SENSOR/HIL_GPS over the UART link, reads HIL_ACTUATOR_CONTROLS; build flag HIL_MODE swaps drivers for a HIL source | timing/CPU load, task priorities, real UART/PWM/flash, Wi-Fi effects, watchdog | before every flight-software release |
Gazebo's fixed-wing aero (LiftDrag) is low fidelity → JSBSim for flight dynamics, Gazebo for world/ROS.
FlightGear can visualise JSBSim cheaply. HIL bandwidth: ~500 Hz IMU × ~64 B ≈ 32 kB/s, fits 921600 baud.

### Path to flight (phase gates)
0. Fixes 1–8, all tiers that exist green.
1. Modular seams (HAL, topics, params, logging, MAVLink).
2. JSBSim backend; tune gains there; scenarios pass on both backends.
3. HIL bench rig; scenario suite on HIL.
4. Ground tests: IMU orientation, surface directions in MANUAL and FBWA (tilt the plane), RX failsafe with TX off
   (prop off), range test, motor run-up + vibration log, GPS lock/home, battery thresholds, reboot-while-armed check.
5. Flights: MANUAL trim flight → FBWA at altitude with MANUAL bail-out → log review/tuning → RTL via switch →
   failsafe (TX off) at safe altitude → LOITER → AUTO → SBC passive (ROS monitoring/logging) → offboard.
Each gate: written test card, logs reviewed, go/no-go. Follow local drone regulations (registration, VLOS, altitude).

---

## 10. Later: custom OpenWing FC board + QGroundControl connectivity (discussed 2026-12-06)

### Custom FC board (after HIL phase, when requirements are stable)
- The board-header + HAL seams make it "one new board header + drivers for any new sensors".
- Suggested direction: ESP32-S3 module (e.g. WROOM-1 N8R8) → native USB for PC/flashing AND 3 UARTs
  (RC, GPS, SBC/telemetry) — removes today's UART shortage. IMU on SPI (e.g. ICM-42688-P class) instead of
  I2C MPU6050; modern baro (BMP388/DPS310 class); onboard V/I sensing; SD card; separate servo power rail;
  buzzer + safety switch + LED; Pixhawk-style JST-GH ports (TELEM, GPS+I2C compass); no outputs on strapping
  pins; IMU vibration isolation. Bring-up via the same HIL rig.

### QGroundControl with MAVLink identity "GENERIC + ArduPlane mode numbers"
- QGC picks a firmware plugin from HEARTBEAT.autopilot: PX4 / ArduPilot / Generic.
- Generic works for: connection, attitude/HUD, map + home, battery, arm/disarm (MAV_CMD_COMPONENT_ARM_DISARM),
  parameter editor (PARAM_*), mission plan upload (MISSION_*_INT), messages (STATUSTEXT), MAVLink inspector.
- Generic lacks: vehicle setup/calibration pages and named flight-mode selection (mode shown/sent as number).
  Newer MAVLink AVAILABLE_MODES/CURRENT_MODE could advertise names — QGC support to be verified on the installed version.
- Messages firmware must send for QGC: HEARTBEAT, SYS_STATUS, ATTITUDE, GLOBAL_POSITION_INT, GPS_RAW_INT,
  VFR_HUD, HOME_POSITION, STATUSTEXT, PARAM_VALUE, MISSION_* ; answer AUTOPILOT_VERSION / REQUEST_MESSAGE.
- How to connect: bench USB → QGC Comm Links → Serial, 921600 (CP210x/CH340 aren't auto-connected); sim → UDP
  14550 (auto-connect); flight with SBC → mavlink-router (or MAVROS gcs_url) forwards UDP to the laptop;
  flight without SBC → 3.3 V SiK telemetry radio on GPIO25/26 instead of the SBC.
- Claiming ArduPilot would give mode names + setup pages, but those pages expect ArduPilot params/calibration → broken pages.

---

## 11. Sensor calibration plan (discussed 2026-12-06)

Mechanism: one calibration module in firmware, triggered by standard MAVLink MAV_CMD_PREFLIGHT_CALIBRATION
(param1 gyro, param3 baro, param4 radio, param5 accel: 1 = 6-point, 2 = level trim), plus the text CLI (bench).
Front-ends: tools/calibrate.py (pymavlink, first), own GCS wizard (GCS plan), ROS2 service later. QGC Generic
has no setup pages; QGC "MAVLink Console" (SERIAL_CONTROL) could carry our CLI — to verify. Results stored as
params in NVS, versioned, locked while armed. Pre-arm refuses: accel uncal / level not set, orientation unset,
RC uncal, battery scale unset.

| What | How | Notes |
|---|---|---|
| Board orientation | param (90° rotations enum) | verify in QGC horizon; sim imu_rotation tests it |
| Gyro bias | at boot, only if still (variance check, retry); optional re-cal at arm if still | today's code doesn't check motion; MPU6050 drifts with temperature |
| Accel | 6-point (each face, avg ~2 s): offset/scale per axis | one-time per board |
| Level trim | aircraft in level-flight attitude → roll/pitch trim params | important: FBWA loops have no integrator |
| Magnetometer | optional (AHRS IMU-only); if used: rotate ~60 s, ellipsoid fit (hard+soft iron), axis rotation param, field-strength sanity 0.25–0.65 G | |
| Baro | auto zero at arm (exists) | no user cal |
| Battery | measure V with multimeter → BATT_V_MULT; current offset at 0 A + scale vs known load | |
| RC | min/mid/max per channel, reversal, failsafe detection check | |
| Servos/ESC | trim, endpoints, reversal params; ESC throttle-range cal (prop off) | |
SITL: scenarios for "calibration rejected under motion", "wrong orientation caught by pre-arm/horizon check".

### 11b. Calibration triggers (how the user starts them)
All paths call the same firmware calibration module; all refused while armed.
1. `tools/calibrate.py` (pymavlink) over any MAVLink link (USB bench, SBC, SiK radio) — primary, guided.
2. Text CLI on bench USB build: `CAL GYRO | CAL ACCEL | CAL LEVEL | CAL RC | CAL BATT <volts>`.
3. QGC "MAVLink Console" → SERIAL_CONTROL → same CLI (only if QGC enables it for Generic vehicles — verify in SITL).
4. Field, no computer: TX stick gesture while disarmed (e.g. both sticks bottom-right 5 s → level trim), LED/buzzer confirm.
5. ROS2: `ros2 service call /mavros/cmd/command` with MAV_CMD_PREFLIGHT_CALIBRATION (241).
6. Own GCS calibration wizard (GCS plan).
Gyro bias stays automatic at boot (still-check).

**Decision (2026-12-06): calibration triggers = option 1 (`tools/calibrate.py` via pymavlink) + option 3 (QGC MAVLink
Console → SERIAL_CONTROL → firmware CLI `CAL ...` commands).** Dropped: stick gesture, separate bench-only CAL path,
GCS wizard (may return with the GCS plan). ROS2 (`/mavros/cmd/command`, cmd 241) works anyway since the script
uses the same standard command. Option 3 is unverified for Generic vehicles → verify early in SITL; if QGC hides the
console, option 1 alone covers every calibration.

---

## 12. Progress: Phase 0 implemented (2026-12-06)

User approved the architecture ("lets complete the work and get shit done"). Defaults taken for the
open decisions: MAVLink GENERIC + ArduPlane mode numbers; battery = configurable divider on GPIO34
(+ optional current on 35, `BATT_MONITOR`); end of RTL = spiral-land on critical battery or after
`RTL_AUTOLAND` (600 s) over home.

Branch `phase0/flight-safety-fixes` pushed to GitHub over SSH (HTTPS has no credentials here; `gh` not installed). PR to open: https://github.com/WOAH-KAMRAN/OPEN_WING/pull/new/phase0/flight-safety-fixes

Done: fixes 1-8, params system, CommandRouter, MAVLink link (+ SERIAL_CONTROL shell), log queue,
board headers + envs `esp32_flight` / `esp32_bench` / `xiao_s3`, `tools/calibrate.py`, docs
(`docs/phase0-safety-fixes.md`, `docs/gcs-mavlink-plan.md`). Results: host tests 206/206; sim 11 PASS +
2 XFAIL (09/12 marginal, seed-dependent, documented); all 3 envs build. Not run on hardware.

Next: bench checklist in `docs/phase0-safety-fixes.md` on the real ESP32; then Phase 1 (topics bus,
HAL, onboard log), GPS UBX 5 Hz (finding 10), RTL on a TX switch (finding 9), GCS plan.

---

## 13. Progress: Phase 2 JSBSim backend (2026-12-06, uncommitted on phase0/flight-safety-fixes)

Built: `sim/tools/get_jsbsim.sh` (JSBSim v1.3.3 static lib + root in sim/third_party, not committed; now builds all
targets because `cmake --install` needs them), `make JSBSIM=1` -> `build-jsbsim/openwing_sim`, `--set "fdm jsbsim"`,
`--set "aircraft rascal110"`, `FDM=jsbsim [AIRCRAFT=..] ./run_all.sh` (outputs to out-jsbsim[-aircraft]/).
Fixed in backend: (1) lat/lon reference read back after RunIC (geodetic vs geocentric = 21 km home error);
(2) JSBSim FGPropeller one-step torque impulse (EnginePower / max(0.01, omega) with prop omega=0 after set-running)
-> engine pre-run 1 s at launch throttle, then FGPropagate::SetInitialState; (3) stub build (complete FGFDMExec type).
Results: in-house 11 PASS + 2 XFAIL; JSBSim openwing_trainer twin 11 PASS + 2 XFAIL (tracks in-house within ~0.2 m);
Rascal110 7 FAIL.
Finding from Rascal110: AHRS has no linear/centripetal acceleration compensation (only |a|~1 g gating). Launch
acceleration ~3 m/s^2 -> est pitch +13 deg while true pitch falls -> FBWA pushes into the ground. Other Rascal
fails: scenario assumptions tuned to the trainer (MANUAL neutral-stick trim in 08/11, landing in 13, climb windows).
Open decision: add acceleration compensation to the AHRS (GPS-velocity-derivative like ArduPilot DCM, or
groundspeed x body rates centripetal + dV/dt), then re-run Rascal; per-aircraft scenario trims.

## 14. RViz2 visualisation (2026-12-07, uncommitted)

`openwing_sim --viz [HOST:]PORT` streams JSON state over UDP (sim/src/viz_out.*; truth + firmware estimate +
mission/home/circle/wind, `run` id = process start). ROS 2 Humble package `ros2_ws/src/openwing_viz`
(ament_python): `sim_bridge` node -> TF map->ow/truth, map->ow/estimate (ENU/FLU), /openwing/markers,
/openwing/path_truth, /openwing/path_gps; `sim_viz.launch.py` (+ rviz/openwing.rviz, closing RViz ends launch).
One command: `sim/tools/viz.sh [--jsbsim] [-r X] <scenario>`. colcon --symlink-install copies here -> rebuild after edits.
Verified: topics/TF headless, RViz screenshot, overlapping runs (follows newest), in-house suite unchanged.
FlightGear later: same stream or JSBSim <output type="FLIGHTGEAR">.

## 15. QGC link, AHRS/wind estimator, turn anticipation (2026-12-07, committed)

- dcd4737 sim `--mavlink` (UDP 14550, QGC auto-connects; sim injects a GCS heartbeat until QGC talks).
- 6ceb4f1 WindEstimator (GPS-only KF on |V-W| = TAS) feeds AHRS airspeed + dV/dt compensation.
  Roll error RMS in wind -25..55%; 09 loiter now 8/8 seeds (known_issue removed); Rascal no longer
  crashes after launch.
- 482d5a7 `MAV_GCS_COMPAT` (default 1): HEARTBEAT reports ArduPilot so QGC names the modes.
- dcb7676 `sim/tools/fire_test.sh`: all scenarios live with RViz (port 14670) + QGC.
- 58f9e4e Turn anticipation in L1 (air-frame arc + wind drift). Worst corner overshoot in 02 over
  4 seeds: 119->38, 60->37, 59->42, 40->3 m.
- Correction: TECS (`control/tecs.cpp`) is NOT used; nav altitude = AltitudeController.
- knowledgebase.md: project explainer for the user.
- Next candidates: L1 period / bank limit / loiter radius as params and retune (L1 period 12 s helped);
  Rascal per-aircraft scenario thresholds; AVAILABLE_MODES for QGC; MANUAL_CONTROL / gamepad.

## 16. Navigation tuning parameters (2026-12-07)

- New params (42 total): NAVL1_PERIOD, NAVL1_DAMPING, NAVL1_XTRACK_I, ROLL_LIMIT_DEG, WP_RADIUS, WP_LOITER_RAD.
  Defaults equal the old config.h #defines, so behaviour is unchanged until someone tunes.
- `L1Tuning` struct + `L1Controller::setTuning` (not cleared by reset). applyParams() in main.cpp pushes it to
  auto/loiter/rtl modes (all in the medium task) and the bank limit to FlightControl::setMaxRoll (it also scales
  the FBWA stick). LoiterMode::enter radius 0 = configured; RtlConfig::loiter_radius.
- Sim summary.json loiter_radius / rtl_alt_min and the RViz circle now read the configured values.
- Sim, scenario 02 worst overshoot per corner: default 49/3/4 m, period 12 → 41/4/2, bank 40° → 41/15/10.
- Branch pushed over SSH (the https remote has no credentials here): git push git@github.com:WOAH-KAMRAN/OPEN_WING.git

## 17. Remaining Phase 0 gaps, QGC polish, web GCS on MAVLink (2026-12-08/09, pushed 2026-12-10)

- 3dc348e GPS (finding 10): baud detection 9600/115200/38400/57600/230400, UBX config to 115200 + `GPS_RATE_HZ`
  + airborne model (M8 CFG-* and M9/M10 VALSET), retried until ACK, NMEA fallback, re-detect after 2 s silence.
  Params `GPS_TYPE`, `GPS_RATE_HZ` (reboot). Sim GPS module answers UBX (`set gps_model m8|m10|nmea`,
  `gps_power_cycle`); scenarios 14, 15.
- f404977 Switches (finding 9): `FLTMODE_CH`, `FLTMODE1-6` (six PWM bands), `RTL_SW_CH`; edge-triggered
  (`io/rc_switches.*`). Scenario 16.
- 7a92a02 Mission saved to NVS while disarmed (`navigation/mission_store.*`), restored at boot. TECS and dead
  reckoning removed (unused).
- f329c84 Six-position accel cal (`sensors/accel_cal.*`, `INS_ACCOFFS_*`/`INS_ACCSCAL_*`, CLI `CAL ACCEL`,
  MAVLink PREFLIGHT_CALIBRATION p5=1); AVAILABLE_MODES/CURRENT_MODE; MANUAL_CONTROL joystick only with
  `RC_GCS_JOY 1` and no RC link. Scenarios 17, 18.
- c2417eb Sim `--ws` bridge carries raw MAVLink both ways (sim_main serial tap feeds UDP link and WebSocket).
- 6182c7d Web GCS (`gcs/`) rewritten on MAVLink: generated `messages.js`/`param_meta.js` from the firmware's headers and
  params.h (`npm run gen`), own codec + `Vehicle` store, pages Flight/Map & Mission/Parameters/Calibration/
  Messages & Console, `bridge/bridge.mjs` (UDP 14550 <-> ws 8765). Old protocol removed.
- Results: host 338/0, sim 17 PASS + 1 XFAIL, `npm test` 54/0, `npm run test:sim` 20/0 direct and via bridge,
  `npm run build` OK, firmware envs build. JSBSim suites not re-run.
- Not done (needs hardware or a person at a browser): web GCS over Web Serial on the bench, real u-blox ACK,
  accel cal on the airframe, QGC virtual joystick by hand.
- 8491bae docs; da21813 `sim/scenarios/demo_mission_failsafe.scn` (115 s: launch, AUTO 250 m square at 25 s,
  RC link cut at WP 2 ~48 s -> RTL, circling home ~88 s) for a LinkedIn screen recording:
  `sim/tools/viz.sh --qgc sim/scenarios/demo_mission_failsafe.scn` (start QGC first; viz.sh does not launch it,
  fire_test.sh does).

## 18. GitHub state and publishing (2026-12-10)

- Repo WOAH-KAMRAN/OPEN_WING is public. Push over SSH only (https remote has no credentials):
  `git push git@github.com:WOAH-KAMRAN/OPEN_WING.git phase0/flight-safety-fixes`. No `gh` CLI installed.
- Public `main` (cb4d6db) is far behind the branch; plan is a PR branch -> main opened/merged by the user on GitHub
  (never open the PR on main ourselves without asking).
- Open before a public "open-source" post: no LICENSE file (user has not chosen; suggested MIT or GPL-3.0).
  Commit cb4d6db on main says "Geran-2 aircraft" (Russian name of the Shahed-136); rewording needs a force-push of
  main = user's decision, not done. `.vscode/c_cpp_properties.json` tracked with local paths (minor). No repo topics.
- Secrets scan of files and history: clean (only the documented default AP password in config.h).
- LinkedIn framing agreed: present as software-in-the-loop simulation; nothing has flown on hardware yet.
