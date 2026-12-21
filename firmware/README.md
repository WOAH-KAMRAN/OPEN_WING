# Fixed-Wing Flight Controller Firmware
<p align="center">
  <img src="assets/banner.png" alt="Banner" width="100%">
</p>
A modular, real-time flight controller firmware for ESP32 designed for fixed-wing aircraft.

> **Status:** runs in the SITL simulator and host tests; **not yet tested on real hardware.**
> Follow the bench and ground tests in `docs/phase0-safety-fixes.md` before any flight.

## Hardware Target

- **MCU**: classic ESP32 (WROOM-32 devkit), or Seeed XIAO ESP32-S3
- **IMU**: MPU6050 (also MPU6500/9250/9255 register-compatible clones), I2C
- **Barometer**: BMP280, I2C
- **Magnetometer** (optional, off by default): QMC5883L / HMC5883L, I2C
- **GPS**: NMEA on UART2
- **RC input**: FlySky IBUS on UART1
- **Battery**: voltage divider (and optional current sensor) on ADC1
- **Link**: MAVLink v2 to a ground station or companion computer (Raspberry Pi / Jetson, ROS 2 via MAVROS)

## Build environments

| Env | Board | Link port | Wi-Fi | Use |
|---|---|---|---|---|
| `esp32_flight` (default) | ESP32 devkit | MAVLink on GPIO25 (TX) / GPIO26 (RX), 921600 baud | compiled out | flight |
| `esp32_bench` | ESP32 devkit | USB: text CLI, MAVLink once a GCS connects, 115200 | AP + web page, **off once armed** | bench only, never fly |
| `xiao_s3` | XIAO ESP32-S3 | native USB: text CLI + MAVLink | compiled out | alternative board |

```bash
cd firmware
pio run -e esp32_flight -t upload      # USB flashing works with the companion computer attached
pio run -e esp32_bench -t upload && pio device monitor -e esp32_bench
```

The flight build moves UART0 (normally the USB console) to GPIO25/26 at start-up. The ROM
bootloader still uses GPIO1/3 at reset, so USB flashing is unaffected. Wire the companion
computer's 3.3 V UART: ESP32 TX 25 -> SBC RX, ESP32 RX 26 <- SBC TX, GND <-> GND (Raspberry Pi
`/dev/ttyAMA0` with `dtoverlay=disable-bt`, Jetson `/dev/ttyTHS1`). Never connect a 5 V UART.

## Pin map (classic ESP32, `src/boards/board_esp32_devkit.h`)

| GPIO | Function | Note |
|---|---|---|
| 4 | Aileron servo | |
| 27 | Elevator servo | moved from 12 (flash-voltage strap: could stop the board booting) |
| 18 | Throttle / ESC | moved from 15 (strap pin, toggles at boot: ESC twitch) |
| 13 | Rudder servo | |
| 21 / 22 | I2C SDA / SCL | IMU, baro, compass |
| 16 | IBUS RX (UART1) | |
| 32 / 33 | GPS RX / TX (UART2) | |
| 25 / 26 | MAVLink TX / RX (UART0, flight build) | companion computer or telemetry radio |
| 34 | Battery voltage (ADC1) | divider, ratio in `BATT_V_MULT` (default 11) |
| 35 | Battery current (ADC1, optional) | `BATT_MONITOR 2`, `BATT_A_PER_V` |
| 2 | Status LED | |

Free: 5, 14, 17 (idle IBUS TX), 19, 23, 36, 39. GPIO 34/35/36/39 are input-only.
The XIAO ESP32-S3 map is in `src/boards/board_xiao_esp32s3.h` (all pins used; USB is the link).

## Architecture

```
firmware/src/
├── main.cpp          # tasks, mode arbitration, failsafes, vehicle interface
├── boards/           # one pin-map header per board
├── config/           # constants, FlightMode
├── params/           # parameter table (NVS + MAVLink PARAM_*)
├── comms/            # CommandRouter, MAVLink link, text CLI
├── system/           # log queue, vehicle snapshot interface
├── sensors/          # MPU6050, BMP280, GPS, compass, battery monitor
├── ahrs/             # Madgwick AHRS, sensor->body frame
├── control/          # attitude/rate loops, altitude controller
├── navigation/       # L1, RTL (with landing), AUTO, LOITER
└── io/               # IBUS, PWM, I2C bus recovery, web server (bench)
lib/mavlink/          # vendored MAVLink v2 C headers (common dialect)
```

### Tasks

- **High (500 Hz, core 1)**: IMU -> AHRS -> attitude/rate loops -> servos.
- **Medium (50 Hz, core 0)**: RC, commands, arming, mode arbitration, failsafes, GPS, baro,
  battery, navigation. Only this task changes modes, arms or runs calibrations.
- **Link (100 Hz, core 0)**: MAVLink and text console; the only task that writes to the port.

### One gate for commands

Every command source - text CLI, QGroundControl, MAVROS / ROS 2, `tools/calibrate.py` - posts to
the `CommandRouter`. The medium task takes commands out and applies the same checks to all of them.
Arbitration order: failsafes > IMU failure > RC mode switch (edge-triggered) > commands.

## Flight modes

- **MANUAL**: direct RC passthrough.
- **FBWA / STABILIZE**: stabilized flight (angle + rate loops).
- **RTL**: fly home at max(current alt, `RTL_ALT`), circle home, step down to `RTL_ALT_MIN`.
  Lands when asked (`LAND`, `MAV_CMD_NAV_LAND`), on critical battery, or after `RTL_AUTOLAND`
  seconds over home (default 600, 0 = never): spiral down at `LAND_SINK` m/s, below
  `LAND_FLARE_ALT` motor off, wings level, gentle nose-up glide; disarms 3 s after it stops.
- **AUTO**: fly the waypoints (CLI `WP ADD` or MAVLink mission upload) with L1 guidance, then RTL.
- **LOITER**: circle where LOITER was engaged.

Mode switch (`FLTMODE_CH`, default CH6): six PWM bands, like ArduPilot (`src/io/rc_switches.*`).

| Band | PWM (µs) | Parameter | Default |
|---|---|---|---|
| 1 | <= 1230 | `FLTMODE1` | 0 MANUAL |
| 2 | 1231-1360 | `FLTMODE2` | 5 FBWA |
| 3 | 1361-1490 | `FLTMODE3` | 5 FBWA |
| 4 | 1491-1620 | `FLTMODE4` | 2 STABILIZE |
| 5 | 1621-1749 | `FLTMODE5` | 2 STABILIZE |
| 6 | >= 1750 | `FLTMODE6` | 5 FBWA |

Values are ArduPlane mode numbers (MANUAL 0, STABILIZE 2, FBWA 5, AUTO 10, RTL 11, LOITER 12).
RTL / AUTO / LOITER can be put on a band, or come from the CLI or MAVLink. `RTL_SW_CH` (default 0 =
none) adds a separate RTL switch, which overrides the mode switch while it is on. The mode switch is
edge-triggered: a mode set by command stays until the switch moves to a band with a different mode.

## Arming and pre-arm checks

Throttle low + rudder right for 2 s, or `ARM` (CLI / MAVLink). Refused when:

- no RC link, or throttle not low;
- gyro not calibrated (boot calibration retries until the aircraft is still), IMU unhealthy,
  or a calibration is running;
- **receiver failsafe not verified** (`RC_FS_VERIFIED`): switch the transmitter off once while
  disarmed. The FC must see the link drop (frames stop or throttle < 950 µs). A receiver left at
  "hold" never shows this, and could never trigger the RC failsafe in flight;
- battery monitor enabled but no pack detected, or battery low.

`ARMING_CHECK 0` skips the receiver and battery checks (bench only).
Disarm: throttle low + rudder left for 2 s, or `DISARM`. Refused above 3 m/s GPS ground speed
unless forced (`DISARM FORCE`, MAVLink param2 = 21196).

## Failsafes

- **RC link loss** (no IBUS frame for 300 ms or throttle < 950 µs): stabilized modes hold a gentle
  circle at once; after 1.5 s RTL (needs GPS, home, baro), otherwise FBWA circle (15° bank,
  45 % throttle). An RTL already in progress (possibly landing) is kept.
- **IMU failure**: no *fresh* sample for 100 ms, so a dead bus and a sensor returning frozen data
  are both caught -> MANUAL. The I2C bus is recovered (9 clock pulses + STOP) and the sensor
  re-woken automatically; it is trusted again after 0.5 s of fresh data.
- **Battery low** (`BATT_LOW_CELL`, filtered, 10 s): RTL. **Critical** (`BATT_CRT_CELL`, 5 s): RTL
  and land at home. With RC the pilot can still take over with the mode switch.
- **GPS loss** (5 s) in a nav mode -> FBWA.

## Attitude estimate

Madgwick AHRS, **IMU-only by default** (`AHRS_USE_MAG 0`): an uncalibrated or motor-disturbed
compass tilts the attitude, and no controller needs magnetic heading (navigation uses GPS course).
The accelerometer correction is faded out while the measured specific force is far from 1 g
(gusts, pull-ups). Level trim (`AHRS_TRIM_ROLL/PTCH`) comes from `CAL LEVEL`.

## Parameters

All tunables are parameters (`src/params/params.h`): PID gains, battery, RTL/landing, arming,
system id. Change them with `PARAM SET <name> <value>`, QGroundControl's parameter editor, or
MAVROS. Changes are saved to flash automatically once the aircraft is disarmed (flash writes stall
both cores, so never while armed).

## Calibration

| What | How |
|---|---|
| Gyro bias | automatic at boot (waits until still); `CAL GYRO` or `tools/calibrate.py gyro` |
| Level | aircraft in level-flight attitude: `CAL LEVEL` or `tools/calibrate.py level` |
| Battery voltage | measure the pack with a multimeter: `CAL BATT 12.47` or `tools/calibrate.py batt 12.47` |
| Receiver failsafe | switch the transmitter off once while disarmed |
| Baro | zeroed at arming |

`tools/calibrate.py` uses standard `MAV_CMD_PREFLIGHT_CALIBRATION`, so ROS 2
(`/mavros/cmd/command`, command 241) and QGroundControl's MAVLink Console (`CAL ...`) work too.

## CLI (USB on the bench build, or QGroundControl -> Analyze -> MAVLink Console)

```
ARM / DISARM [FORCE]          MANUAL FBWA STABILIZE RTL AUTO LOITER     LAND
PARAM LIST | GET <n> | SET <n> <v>          SAVE / LOAD / RESET
SET <AXIS> <KP> <KI> <KD> / GET             PID shortcut (ROLL_RATE..PITCH_ANGLE)
CAL GYRO | CAL LEVEL | CAL BATT <volts>
WP ADD <lat> <lon> <alt> | WP LIST | WP CLEAR
STATUS / GPS / BARO / BATT                  HELP
```

## MAVLink

Identity: `MAV_AUTOPILOT_GENERIC`, `MAV_TYPE_FIXED_WING`, ArduPlane mode numbers. Sent:
HEARTBEAT, SYS_STATUS, ATTITUDE (20 Hz), GLOBAL_POSITION_INT, GPS_RAW_INT, VFR_HUD,
HOME_POSITION, BATTERY_STATUS, RC_CHANNELS, SERVO_OUTPUT_RAW, MISSION_CURRENT, STATUSTEXT,
AUTOPILOT_VERSION. Handled: PARAM_*, MISSION_* (waypoints, relative altitude),
SET_MODE, COMMAND_LONG/INT (arm/disarm, set mode, RTL, land, calibration, storage, reboot,
request message, set message interval), SERIAL_CONTROL (shell).

Connect QGroundControl: bench USB -> Comm Links -> Serial, 115200 (CP210x/CH340 are not
auto-connected). Through a companion computer: `mavlink-router` or MAVROS `gcs_url` forwarding UDP.
QGroundControl shows the vehicle as "Generic": no setup pages, modes shown as numbers.

## Tests

```bash
firmware/test_host/run_tests.sh     # host unit tests (338 checks)
sim/run_all.sh                      # SITL scenarios
```
