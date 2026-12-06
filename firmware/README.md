# Fixed-Wing Flight Controller Firmware
<p align="center">
  <img src="assets/banner.png" alt="Banner" width="100%">
</p>
A modular, real-time flight controller firmware for ESP32 designed for fixed-wing aircraft.

## Hardware Target

- **MCU**: ESP32 (dual core, FreeRTOS)
- **IMU**: MPU6050 (I2C)
- **Magnetometer**: QMC5883L or HMC5883L (I2C)
- **RC Input**: IBUS (UART)
- **Servo Output**: PWM via ESP32 LEDC
- **Telemetry**: UART (custom protocol)

## Architecture

The firmware follows a modular architecture with clear separation of concerns:

```
src/
├── config/          # Configuration and pin definitions
├── sensors/         # Sensor drivers (MPU6050, Magnetometer)
├── ahrs/            # Attitude estimation (Madgwick filter)
├── control/         # Flight control (PID, mode logic)
├── navigation/      # Navigation functions
├── storage/         # Flash-backed persistent configuration
├── io/              # I/O systems (IBUS, PWM, WebServer)
└── telemetry/       # Telemetry protocol
```

## FreeRTOS Task Architecture

- **High-frequency task (500 Hz)**: IMU + AHRS + attitude/rate control + servos (Core 1, away from Wi-Fi)
- **Medium-frequency task (50 Hz)**: RC, arming, mode arbitration, failsafes, GPS, baro, navigation (Core 0)
- **Low-frequency task (10 Hz)**: Serial CLI + telemetry (Core 0)

Only the medium task changes modes, arms or triggers failsafes; the CLI posts requests to it.
Tasks never hold more than one mutex at a time, and the I2C bus has its own mutex.
See the comment block at the top of `main.cpp`.

## Flight Modes

- **MANUAL**: Direct RC passthrough to servos
- **FBWA** (Fly By Wire A): Stabilized flight with attitude control
- **STABILIZE**: Attitude stabilization (same as FBWA in current implementation)
- **RTL**: Fly home at max(current alt, 50 m) along the entry→home line, circle home, then step down to 30 m and keep circling. Never descends below 30 m or cuts throttle — the pilot lands.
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

Default PID gains are defined in `flight_control.cpp`. These should be tuned for your specific airframe:

```cpp
// Rate PID gains
ROLL_RATE_KP  = 0.15
ROLL_RATE_KI  = 0.0
ROLL_RATE_KD  = 0.005

// Angle PID gains
ROLL_ANGLE_KP = 4.5
ROLL_ANGLE_KI = 0.0
ROLL_ANGLE_KD = 0.0
```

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

### Flash Storage

PID gains, gyro bias, magnetometer calibration, and home position are stored in ESP32 non-volatile memory via the `Preferences` library:

- **`config/pins.h`** — Hardware pin definitions
- **`config/config.h`** — System configuration and `FlightMode` enum
- **`storage/flash_manager.h`** — `PersistentConfig` struct and `FlashManager` class
- **`control/flight_control.cpp`** — `loadFromFlash()` / `saveToFlash()` methods

## Pin Configuration

Default pin assignments (configurable in `config/config.h`):

- **I2C SDA**: GPIO 21
- **I2C SCL**: GPIO 22
- **IBUS TX**: unused (IBUS is receive-only; UART1 TX is routed to telemetry)
- **IBUS RX**: GPIO 16
- **Telemetry TX**: GPIO 25 (UART1 TX, shared with IBUS RX on GPIO 16; UART2 is the GPS)
- **Telemetry RX**: unused (telemetry is transmit-only)
- **Servo Aileron**: GPIO 4
- **Servo Elevator**: GPIO 12
- **Servo Throttle**: GPIO 15
- **Built-in LED**: GPIO 2 (status indication)

## Host Tests (no hardware)

`firmware/test_host/run_tests.sh` compiles the navigation, NMEA/IBUS parsers and altitude
controller for your PC and flies them against a simple kinematic plane model (waypoint capture,
crosswind tracking, loiter both directions, RTL, a square AUTO mission). Needs only `g++`.

```bash
firmware/test_host/run_tests.sh
```

## Building and Flashing

### Requirements

- PlatformIO
- ESP32 development board
- Arduino framework

### Build

```bash
pio run
```

### Upload

```bash
pio run --target upload
```

### Monitor Serial Output

```bash
pio device monitor
```

## Calibration

### Gyro Calibration

Gyro bias calibration is performed automatically at startup. Keep the sensor still during initialization. Bias values are stored in flash after calibration but recalibrated every boot (bias drifts with temperature).

### Magnetometer Calibration

To calibrate the magnetometer:

1. Uncomment the calibration code in `main.cpp`
2. Flash the firmware
3. Move the sensor in a figure-8 pattern
4. The calibration values will be printed to serial
5. Store the values via the Serial CLI `SAVE` command

## Telemetry Protocol

Custom binary protocol over UART at 115200 baud (v2, 64-byte fixed packet):

```
Offset  Size  Field
─────────────────────────────────
 0      2     Header (0xAA 0x55)
 2      1     Version (0x02)
 3      1     Heartbeat (incremented each packet)
 4      4     Roll (float, degrees)
 8      4     Pitch (float, degrees)
12      4     Yaw (float, degrees)
16     12     6x RC channels (uint16_t each)
28      1     Flight mode (uint8_t)
29      1     Flags (bitmask)
30      2     Checksum (uint16 LE, sum of bytes 0..29)
32     32     Reserved (future use: GPS, battery, nav)
─────────────────────────────────
Total:  64 bytes
```

### Flags byte

| Bit | Mask | Meaning       |
|-----|------|---------------|
| 0   | 0x01 | Mag healthy   |
| 1   | 0x02 | Home set      |
| 2   | 0x04 | GPS fix       |
| 3   | 0x08 | RC failsafe   |
| 4   | 0x10 | GPS failsafe  |
| 5   | 0x20 | Armed         |
| 6   | 0x40 | IMU healthy   |
| 7   | —    | Reserved      |

## RC Channel Mapping

- **CH1**: Aileron
- **CH2**: Elevator
- **CH3**: Throttle
- **CH4**: Rudder
- **CH5**: Aux
- **CH6**: Mode selection

### Mode Selection

- **< 1300**: MANUAL
- **1300-1700**: FBWA
- **> 1700**: STABILIZE

## Safety Features

- **Arming**: motor output is zero until armed (see Arming)
- **RC / GPS / IMU failsafes**: see Failsafes
- **Output limiting**: Prevents servo saturation
- **Anti-windup**: Integral term management in PID controllers
- **Mutex protection**: Thread-safe data sharing between tasks
- **Magnetometer failure fallback**: After 3 consecutive read failures, AHRS falls back to IMU-only mode (`updateIMU()`); background retry attempts re-init every ~1s

## Onboard Ground Control Station (Web UI)

The firmware includes a lightweight web server that runs directly on the ESP32, providing a real-time flight dashboard accessible from any phone or laptop browser — no app installation needed.

### Connecting

1. Power on the flight controller
2. Connect your phone or laptop to the **OpenWing_FC** WiFi network (WPA2 password `WIFI_AP_PASSWORD` in `config.h` — change it)
3. Open a browser and navigate to **http://192.168.4.1**
4. The dashboard displays:
   - **Attitude**: Roll, Pitch, Yaw in real-time (updated every 300ms)
   - **Flight Mode**: Current operating mode
   - **PID Values**: Gains for all four controllers (Roll Rate, Pitch Rate, Roll Angle, Pitch Angle)

The web server is always active at boot and runs on the background idle task, with minimal impact on flight performance.

### Technical Details

- The web server reads flight data directly from shared memory (mutex-protected)
- Serves a minimal (~3KB) HTML page with dark theme, no external dependencies
- Data endpoint: `GET /data` returns JSON with attitude, PID values, and flight mode
- The ESP32 operates as a WiFi Access Point — no router needed

## LED Status Indicators

The built-in LED (GPIO 2, shared with `SERVO_ELEVATOR_PIN` in earlier revisions — now moved to GPIO 12) provides visual feedback during initialization and operation:

### Initialization Sequence

- **3 blinks (100ms)**: Firmware initialization started
- **5 blinks (200ms)**: MPU6050 initialization failed (error state)
- **3 blinks (200ms)**: IBUS RC initialization failed (error state)
- **5 blinks (50ms)**: Flight controller ready for operation

### Error States

- **5 blinks (200ms) repeating**: MPU6050 sensor not detected
- **3 blinks (200ms) repeating**: IBUS RC receiver not detected

### Normal Operation

- **LED off**: Normal operation (no continuous indication)
- **Future**: Consider adding heartbeat blink or mode-specific patterns

## Key Design Decisions

1. **Modular Architecture**: Clear separation of concerns for maintainability
2. **Deterministic Timing**: Fixed-frequency loops with `vTaskDelayUntil`
3. **Core Assignment**: High-frequency tasks on core 0, others on core 1
4. **Quaternion-based AHRS**: Madgwick filter for robust attitude estimation
5. **Dual-loop Control**: Inner rate loop for stability, outer angle loop for attitude

## Extending the Firmware

### Adding New Flight Modes

1. Add mode to `FlightMode` enum in `config.h`
2. Implement mode logic in `flight_control.cpp`
3. Add mode selection logic in `main.cpp`

### Adding New Sensors

1. Create driver in `sensors/` directory
2. Integrate sensor reading in high-frequency task
3. Update AHRS filter if needed

### Adding New Telemetry Fields

1. Update `TelemetryPacket` struct in `telemetry.h`
2. Update packet construction in `telemetry.cpp`
3. Update checksum calculation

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

## License

This firmware is provided as-is for educational and hobby use. Use at your own risk.

## Contributing

Contributions are welcome! Please ensure code follows the existing style and includes appropriate documentation.
