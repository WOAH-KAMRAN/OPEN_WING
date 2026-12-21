# Fixed-Wing Flight Controller Firmware
<p align="center">
  <img src="firmware/assets/banner.png" alt="Banner" width="100%">
</p>
A modular, real-time flight controller firmware for ESP32 designed for fixed-wing aircraft.

**New here? Start with [knowledgebase.md](knowledgebase.md)**: the whole project explained, with commands.

## Hardware Target

- **MCU**: ESP32 (dual core, FreeRTOS)
- **IMU**: MPU6050 (I2C)
- **Magnetometer**: QMC5883L or HMC5883L (I2C)
- **RC Input**: IBUS (UART)
- **Servo Output**: PWM via ESP32 LEDC
- **Battery**: voltage divider / power module on ADC1
- **Link**: MAVLink v2 (QGroundControl, MAVROS / ROS 2 on a companion computer)

## Architecture

The firmware follows a modular architecture with clear separation of concerns:

```
firmware/src/
├── boards/          # Pin map per board (ESP32 devkit, XIAO ESP32-S3)
├── config/          # Constants, FlightMode
├── params/          # Parameters (NVS + MAVLink PARAM_*)
├── comms/           # CommandRouter, MAVLink link, text CLI
├── system/          # Log queue, vehicle snapshot interface
├── sensors/         # MPU6050, BMP280, GPS, compass, battery monitor
├── ahrs/            # Attitude estimation (Madgwick, IMU-only by default)
├── control/         # Flight control (PID, mode logic, altitude)
├── navigation/      # L1, RTL with landing, AUTO, LOITER
└── io/              # IBUS, PWM, I2C bus recovery, web server (bench build)
```

## FreeRTOS Task Architecture

- **High-frequency task (500 Hz)**: IMU + AHRS + attitude/rate control + servos (Core 1, away from Wi-Fi)
- **Medium-frequency task (50 Hz)**: RC, arming, mode arbitration, failsafes, GPS, baro, navigation (Core 0)
- **Link task (100 Hz)**: MAVLink + text CLI, the only writer of the port (Core 0)

Only the medium task changes modes, arms, calibrates or triggers failsafes; the CLI and MAVLink
(GCS, companion computer) post commands to it through the `CommandRouter`.
Tasks never hold more than one mutex at a time, and the I2C bus has its own mutex.
See the comment block at the top of `main.cpp`.

## Flight Modes

- **MANUAL**: Direct RC passthrough to servos
- **FBWA** (Fly By Wire A): Stabilized flight with attitude control
- **STABILIZE**: Attitude stabilization (same as FBWA in current implementation)
- **RTL**: Fly home at max(current alt, 50 m) along the entry→home line, circle home, then step down to 30 m and keep circling. **Lands by itself** (spiral down, motor off, gentle glide) on critical battery, on request (`LAND`), or after `RTL_AUTOLAND` seconds over home (default 600; set 0 to disable the timer).
- **AUTO**: Follow waypoints (`WP ADD`) with L1 guidance, holding the line between waypoints. Then RTL.
- **LOITER**: Circle the point where LOITER was engaged, at the altitude it was engaged.

Altitudes are metres above the arming point (barometer re-zeroed at arming). RTL/AUTO/LOITER
require IMU, GPS fix and barometer; RTL also requires home. Requests that fail these checks are refused.

### Arming

The motor is disabled until armed. Arm with **throttle low + rudder right for 2 s** (or CLI `ARM`).
Arming requires an RC link and a healthy IMU, re-zeroes the barometer and sets home to the current
GPS position when the fix has at least 6 satellites. Disarm with throttle low + rudder left for 2 s
(refused while GPS ground speed > 3 m/s) or CLI `DISARM`.

### Failsafes

- **RC link loss**: no valid IBUS frame for 300 ms, *or* throttle below 950 µs (set your receiver's
  failsafe so throttle goes below 950 µs — many FlySky receivers keep sending frames on signal loss).
  Stabilized modes immediately hold a gentle circle; after 1.5 s, if armed: **RTL** when GPS + home +
  baro are available, otherwise a gentle circle in FBWA (15° bank, 45% throttle). When the link comes
  back, the mode switch is re-applied.
- **GPS loss** (no valid fix for 5 s) in a nav mode → FBWA (gentle circle if RC is also lost).
- **IMU failure** (100 ms of failed reads) → MANUAL. With RC also lost: surfaces neutral, motor off.

## Control System

### Dual-Loop Control

- **Outer loop**: Angle PID (roll/pitch angle control)
- **Inner loop**: Rate PID (roll/pitch rate control)

### PID Tuning

Default PID gains are defined in the parameter table, `firmware/src/params/params.h`, and applied at boot
(they override the initial values in `flight_control.cpp`). These should be tuned for your specific airframe:

| Loop | Parameters | P | I | D |
|---|---|---|---|---|
| Roll rate | `RLL_RATE_P/I/D` | 0.15 | 0 | 0.005 |
| Pitch rate | `PTCH_RATE_P/I/D` | 0.15 | 0 | 0.005 |
| Roll angle | `RLL_ANG_P/I/D` | 4.5 | 0 | 0 |
| Pitch angle | `PTCH_ANG_P/I/D` | 5.0 | 0 | 0 |

### Serial CLI

```
SET <AXIS> <KP> <KI> <KD>    Set PID gains (axis required)
  Axes: ROLL_RATE, PITCH_RATE, ROLL_ANGLE, PITCH_ANGLE
GET                           Print current PID gains
SAVE / LOAD / RESET           Save to flash / load from flash / factory defaults (disarmed only)
ARM / DISARM                  Arm (throttle low, RC + IMU OK) / disarm
RTL | AUTO | LOITER | FBWA | STABILIZE | MANUAL    Request a mode
WP ADD <lat> <lon> <alt>      Add waypoint (alt in metres above home)
WP LIST / WP CLEAR            Waypoint management
GPS / BARO / STATUS           Sensor and failsafe status
HELP                          Show this help
```

The RC mode switch is edge-triggered: a CLI-requested mode stays active until the switch is moved.

### Parameters

PID gains, battery, RTL/landing and arming settings are parameters (`firmware/src/params/params.h`),
stored in NVS and editable from the CLI (`PARAM SET`), QGroundControl or MAVROS. They are saved
automatically while disarmed.

## Pin Configuration

See `firmware/README.md` (classic ESP32: elevator GPIO27, throttle GPIO18, MAVLink link on
GPIO25/26, battery sense on GPIO34/35; no servo output on a strapping pin). Board pin maps live in
`firmware/src/boards/`.

## RC Channel Mapping

- **CH1**: Aileron
- **CH2**: Elevator
- **CH3**: Throttle
- **CH4**: Rudder
- **CH5**: Aux
- **CH6**: Mode selection (`FLTMODE_CH`)

### Mode Selection

Six PWM bands, each set by a parameter (`FLTMODE1`–`FLTMODE6`). Defaults:

- **≤ 1230**: MANUAL
- **1231–1490**: FBWA
- **1491–1749**: STABILIZE
- **≥ 1750**: FBWA

Any band can also be AUTO, RTL or LOITER, and `RTL_SW_CH` adds a separate RTL switch.

## Host Tests (no hardware)

`firmware/test_host/run_tests.sh` compiles the navigation, NMEA/IBUS parsers and altitude
controller for your PC and flies them against a simple kinematic plane model (waypoint capture,
crosswind tracking, loiter both directions, RTL, a square AUTO mission). Needs only `g++`.

```bash
firmware/test_host/run_tests.sh
```

## Simulator (SITL)

`sim/` runs the unmodified firmware on your PC against register-level sensor models, a
simulated receiver, GPS and servos, and a 6-DOF flight model with wind and turbulence.
18 scenarios cover FBWA, AUTO missions, RC/GPS/IMU failsafes, arming safety, rough
air, GPS configuration, transmitter switches, calibration and GCS joystick flying. Each
run produces an interactive HTML flight report. It can also be flown interactively and
watched or commanded from the web GCS (`gcs/`, MAVLink).

```bash
cd sim && make && ./run_all.sh
./build/openwing_sim -i --ws 8080      # fly it; GCS -> "Simulator"
```

See [sim/README.md](sim/README.md).

## Building and Flashing

### Requirements

- PlatformIO
- ESP32 development board
- Arduino framework

### Build

```bash
cd firmware
pio run
```

### Upload

```bash
cd firmware
pio run --target upload
```

### Monitor Serial Output

```bash
cd firmware
pio device monitor
```

## Ground Control Station (GCS)

There are two ways to interact with the flight controller:

### 1. Onboard Web UI (Phone/Laptop Browser)

The ESP32 runs a lightweight web server that provides a real-time flight dashboard — no app installation needed.

1. Power on the flight controller
2. Connect to the **OpenWing_FC** WiFi network (WPA2 password `WIFI_AP_PASSWORD` in `config.h` — change it)
3. Open a browser and navigate to **http://192.168.4.1**
4. View attitude, flight mode, and PID values in real-time

### 2. Desktop PWA (USB Serial or WiFi)

A full-featured React PWA is available under `gcs/`. It provides an advanced ground control interface with:

- Flight dashboard with artificial horizon and compass
- PID tuning panel with read/write controls
- GPS map with CartoDB dark tiles
- Serial or WebSocket connection

```bash
cd gcs
npm install   # first time only
npm run dev   # starts at http://localhost:3000
```

## Calibration

### Gyro Calibration

Gyro bias calibration is performed automatically at startup. Keep the sensor still during initialization. Bias values are stored in flash after calibration but recalibrated every boot (bias drifts with temperature).

### Magnetometer Calibration

To calibrate the magnetometer:

1. Uncomment the calibration code in `firmware/src/main.cpp`
2. Flash the firmware
3. Move the sensor in a figure-8 pattern
4. The calibration values will be printed to serial
5. Store the values via the Serial CLI `SAVE` command

## Telemetry

The legacy 64-byte UART packet was replaced by **MAVLink v2** (see `firmware/README.md`): connect
QGroundControl over USB (bench build) or through the companion computer. The React GCS in `gcs/`
still speaks the old packet and is being moved to MAVLink (`docs/gcs-mavlink-plan.md`).

## Safety Features

- **Arming**: motor output is zero until armed (see Arming)
- **RC / GPS / IMU failsafes**: see Failsafes
- **Output limiting**: Prevents servo saturation
- **Anti-windup**: Integral term management in PID controllers
- **Mutex protection**: Thread-safe data sharing between tasks
- **Magnetometer failure fallback**: After 3 consecutive read failures, AHRS falls back to IMU-only mode (`updateIMU()`); background retry attempts re-init every ~1s

## LED Status Indicators

The built-in LED (GPIO 2) provides visual feedback:

### Initialization Sequence

- **3 blinks (100ms)**: Firmware initialization started
- **5 blinks (200ms)**: MPU6050 initialization failed (error state)
- **3 blinks (200ms)**: IBUS RC initialization failed (error state)
- **5 blinks (50ms)**: Flight controller ready for operation

### Error States

- **5 blinks (200ms) repeating**: MPU6050 sensor not detected
- **3 blinks (200ms) repeating**: IBUS RC receiver not detected

## Key Design Decisions

1. **Modular Architecture**: Clear separation of concerns for maintainability
2. **Deterministic Timing**: Fixed-frequency loops with `vTaskDelayUntil`
3. **Core Assignment**: High-frequency task on core 1, medium-frequency and link tasks on core 0
4. **Quaternion-based AHRS**: Madgwick filter for robust attitude estimation
5. **Dual-loop Control**: Inner rate loop for stability, outer angle loop for attitude

## Extending the Firmware

### Adding New Flight Modes

1. Add mode to `FlightMode` enum in `firmware/src/config/config.h`
2. Implement mode logic in `firmware/src/control/flight_control.cpp`
3. Add mode selection logic in `firmware/src/main.cpp`

### Adding New Sensors

1. Create driver in `firmware/src/sensors/`
2. Integrate sensor reading in high-frequency task
3. Update AHRS filter if needed

### Adding New Telemetry Fields

Add a message to `firmware/src/comms/mavlink_link.cpp` (a stream entry plus a `send...()` that
reads from `VehicleSnapshot`), or a field to `VehicleSnapshot` in `firmware/src/system/vehicle.h`.

## Troubleshooting

### MPU6050 Not Detected

- Check I2C wiring (SDA/SCL)
- Verify I2C address (0x68 or 0x69)
- Check pull-up resistors on I2C bus

### Magnetometer Not Detected

- Try both QMC5883L (0x0D) and HMC5883L (0x1E) addresses
- Check I2C wiring
- Verify sensor is powered

### Servos Not Responding

- Check PWM pin assignments
- Verify servo power supply
- Check servo signal connections

### RC Signal Lost

- Verify IBUS receiver connection
- Check baud rate (115200)
- Verify RC transmitter is bound
- `STATUS` on the CLI shows `rc_lost`; frames with a bad checksum are dropped

## Project Structure

```
openwing/
├── firmware/              # ESP32 flight controller firmware (PlatformIO)
│   ├── src/               # C++ source
│   ├── platformio.ini     # Build configuration
│   └── README.md          # Firmware-specific docs
├── gcs/                   # Ground Control Station (React PWA)
│   ├── gcs/               # App source
│   ├── protocol/          # Telemetry protocol spec
│   └── package.json       # Node dependencies
└── README.md              # This file
```

## License

This project is provided as-is for educational and hobby use. Use at your own risk.

## Contributing

Contributions are welcome! Please ensure code follows the existing style and includes appropriate documentation.
