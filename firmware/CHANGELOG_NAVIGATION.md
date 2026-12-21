# Firmware Changelog — ArduPilot-Inspired Enhancements

> **Historical record.** The sections up to "Safety & correctness fixes (2026-11-14)" describe the first
> version and no longer match the code: the RTL CLIMB state, 50 m loiter radius, dead reckoning, TECS,
> 400 Hz loop, old core assignment and home saved to flash are all gone. Later sections were correct when
> written, but some items have changed since. For current behaviour see `README.md` and `../knowledgebase.md`.

Overview of all changes made to the OpenWing firmware. Adds ArduPilot-inspired navigation, failsafe, and energy management systems. **RAM: 14.6%, Flash: 69.2%** after changes.

---

## New Files (10)

### Navigation

| File | Purpose |
|------|---------|
| `navigation/nav_math.h/.cpp` | Geodetic utilities: Haversine distance, bearing, cross-track error, along-track distance |
| `navigation/l1_controller.h/.cpp` | L1 navigation controller (Park/Deyst/How algorithm) — outputs desired bank angle from cross-track error |
| `navigation/rtl.h/.cpp` | RTL state machine: CLIMB → NAVIGATE → LOITER → DESCEND |
| `navigation/auto_mode.h/.cpp` | AUTO waypoint following via L1 controller, sequential waypoint execution |
| `navigation/loiter.h/.cpp` | LOITER circle hold mode using L1 around a center point |
| `navigation/dead_reckoning.h/.cpp` | GPS loss position estimation via velocity integration |

### Sensors

| File | Purpose |
|------|---------|
| `sensors/barometer.h/.cpp` | BMP280 I2C driver — raw compensation, altitude calculation, complementary-filtered vertical speed |

### Control

| File | Purpose |
|------|---------|
| `control/altitude_controller.h/.cpp` | Cascaded altitude PID: altitude error → desired vertical speed → pitch + throttle |
| `control/tecs.h/.cpp` | Simplified TECS (Total Energy Control System) — coordinates pitch and throttle as unified energy management, no airspeed sensor required |

---

## Modified Files (7)

### `config/config.h`

Added 30+ parameter defines:

```
RC failsafe:      RC_FAILSAFE_TIMEOUT_MS (1500ms)
GPS failsafe:     GPS_FAILSAFE_TIMEOUT_MS (5000ms)
Dead reckoning:   DEAD_RECKONING_TIMEOUT_MS (30000ms)
Throttle slew:    THROTTLE_SLEW_RATE (120/s)
Stall prevention: STALL_PITCH_THRESHOLD_DEG (10°), STALL_MAX_PITCH_DEG (30°)
L1 navigation:    L1_PERIOD (17s), L1_DAMPING (0.75), L1_XTRACK_I (0.02)
RTL:              RTL_ALT_MIN (30m), RTL_ALT_DEFAULT (50m), RTL_CLIMB_RATE (3m/s),
                  RTL_DESCENT_RATE (2m/s), RTL_LOITER_TIME (10s), RTL_LOITER_RADIUS (50m)
Altitude hold:    ALT_HOLD_KP/KI/KD, ALT_HOLD_MAX_CLIMB (5m/s), ALT_HOLD_MAX_DESCENT (3m/s)
TECS:             TECS_TIME_CONST (5s), TECS_THR_DAMP (0.5), TECS_PTCH_DAMP (0.3),
                  TECS_CRUISE_SPEED (15m/s), TECS_INTEG_GAIN (0.3)
BMP280:           BMP280_I2C_ADDR (0x76)
```

### `config/pins.h`

Added `BMP280_I2C_ADDR` define (0x76).

### `control/flight_control.h` / `control/flight_control.cpp`

- **Failsafe override**: `setFailsafeOverride(bool)` — forces level flight with cruise throttle when active
- **Throttle slew rate limiter**: `applyThrottleSlew()` — max 0.3 per 2.5ms cycle (~0.8s full range)
- **Stall prevention**: `applyStallPrevention()` — reduces max bank angle proportionally when pitch exceeds threshold
- **Navigation mode updates**: `updateRTL()`, `updateAUTO()`, `updateLOITER()` — run PID loops with outputs from nav modules
- **Navigation output accessors**: `getRTLMode()`, `getAutoMode()`, `getLoiterMode()`, `getAltController()`, `getTECS()`
- Removed hard `while(1)` on IMU failure — graceful degradation to MANUAL mode

### `navigation/navigation.h` / `navigation/navigation.cpp`

- Added GPS data storage: `setGPSData()`, `getGPSData()`
- Added barometric altitude storage: `setBaroAltitude()`, `getBaroAltitude()`
- Added vertical speed storage: `setVerticalSpeed()`, `getVerticalSpeed()`
- Added waypoint count/index getters: `getNumWaypoints()`, `getCurrentIndex()`

### `telemetry/telemetry.h`

- Added `#include "../sensors/gps.h"`
- Added flag bits: `TELEMETRY_FLAG_RC_FS` (0x08), `TELEMETRY_FLAG_GPS_FS` (0x10)

### `main.cpp`

Major rewrite of all tasks and initialization:

**Initialization:**
- GPS and BMP280 barometer initialization at startup
- Home position restored from flash on boot
- IMU failure no longer causes infinite loop — enters MANUAL mode

**High-frequency task (400 Hz, Core 0):**
- Feeds baro altitude/vertical speed into Navigation
- Updated mag_fail_count scope fix

**Medium-frequency task (50 Hz, Core 1):**
- **RC failsafe state machine**: Detects RC loss → 1.5s timeout → forces FBWA + level flight
- **GPS update + failsafe**: Reads GPS, sets home on first 3D fix, 5s GPS loss → forces FBWA from nav modes
- **GPS failsafe → dead reckoning**: Activates dead reckoning on GPS loss, 30s expiry
- **Barometer update**: Reads BMP280 at 50Hz
- **Navigation mode updates**: Calls RTL/AUTO/LOITER `.update()` with current GPS + baro data
- **AUTO → RTL transition**: Auto-switches to RTL when mission is complete
- Extended mode switch to include STABILIZE position on CH5

**Low-frequency task (10 Hz, Core 1):**
- Debug print now includes GPS status and baro altitude

**New `nav_mutex`**: Fourth mutex protecting navigation state

**New CLI commands:**
- `RTL` / `AUTO` / `LOITER` / `FBWA` / `MANUAL` — mode switching
- `WP ADD <lat> <lon> <alt>` — add waypoint
- `WP LIST` / `WP CLEAR` — waypoint management
- `GPS` — show GPS fix/sats/position/speed/heading
- `BARO` — show baro altitude/vertical speed
- `FAILSAFE` — show failsafe status (rc/gps/imu)

### `platformio.ini`

Added `adafruit/Adafruit BMP280 Library` to `lib_deps` for both env sections.

---

## Flight Mode Behavior

| Mode | Before | After |
|------|--------|-------|
| MANUAL | RC passthrough | RC passthrough (unchanged) |
| FBWA | RC → angle PID → rate PID → servo | RC → angle PID → rate PID → servo (unchanged) |
| STABILIZE | Same as FBWA | RC → angle PID → rate PID → servo (unchanged) |
| RTL | Stub (fell through to FBWA) | **Full implementation**: CLIMB → NAVIGATE (L1 to home) → LOITER (circle home 10s) → DESCEND |
| AUTO | Stub | **Full implementation**: L1 waypoint following, 30m radius acceptance, auto-RTL on mission complete |
| LOITER | Stub | **Full implementation**: L1 circle around home/current position, 50m radius |

## Safety Features Added

| Feature | Behavior |
|---------|----------|
| RC failsafe | 1.5s timeout → forced FBWA with wings level + cruise throttle |
| GPS failsafe | 5s timeout → forced FBWA from RTL/AUTO/LOITER |
| IMU failure | Graceful degradation to MANUAL (no more infinite hang) |
| Dead reckoning | Velocity integration on GPS loss, 30s timeout |
| Throttle slew | Max change rate limited to ~0.8s full range |
| Stall prevention | Bank angle reduced proportionally at high pitch angles |
| Home auto-set | Home captured on first 3D GPS fix, persisted to flash |

## Key Algorithms

### L1 Navigation Controller

Based on ArduPilot's implementation (Park, Deyst, How, AIAA-2004-4900):

```
L1_distance = (1/π) × damping × period × groundspeed
cross_track_error = perpendicular distance from track line AB
Nu1 = arcsin(cross_track / L1_dist)          // clamped ±45°
Nu2 = atan2(perp_velocity, along_velocity)    // velocity tracking
Nu = Nu1 + Nu2 + xtrack_integral
lat_acc = 4·damping² × V² / L1_dist × sin(Nu)
desired_roll = atan(lat_acc / g)
```

### TECS (Simplified, No Airspeed)

```
SPE_error = (target_alt - actual_alt) × g
STE_error = SPE_error                                    // no airspeed term
throttle = cruise + (STE_error + dSTE/dt × thr_damp) / K + integrator
pitch = (SPE_rate + pitch_damp × SPE_rate_error) / (TAS × g) + integrator
```

### RTL State Machine

```
CLIMB:     throttle=0.8, pitch=+0.1, wings level → until alt ≥ return_alt
NAVIGATE:  L1 steering toward home, linear alt profile, throttle=0.5-0.8 → until 30m of home
LOITER:    L1 circle around home at 50m radius, throttle=0.5 → for 10 seconds
DESCEND:   L1 circle + pitch=-0.1, throttle=0.3 → until alt < 2m
```

## Configuration Parameters Summary

All tunable via `#define` in `config/config.h`:

| Category | Parameters |
|----------|------------|
| Failsafe | `RC_FAILSAFE_TIMEOUT_MS`, `GPS_FAILSAFE_TIMEOUT_MS`, `DEAD_RECKONING_TIMEOUT_MS` |
| Throttle | `THROTTLE_SLEW_RATE` |
| Stall | `STALL_PITCH_THRESHOLD_DEG`, `STALL_MAX_PITCH_DEG` |
| L1 | `L1_PERIOD_DEFAULT`, `L1_DAMPING_DEFAULT`, `L1_XTRACK_I_DEFAULT`, `NAV_REACHED_RADIUS_M` |
| RTL | `RTL_ALT_MIN_M`, `RTL_ALT_DEFAULT_M`, `RTL_CLIMB_RATE_MS`, `RTL_DESCENT_RATE_MS`, `RTL_LOITER_TIME_MS`, `RTL_LOITER_RADIUS_M` |
| Alt hold | `ALT_HOLD_KP/KI/KD`, `ALT_HOLD_MAX_CLIMB_MS`, `ALT_HOLD_MAX_DESCENT_MS` |
| TECS | `TECS_TIME_CONST`, `TECS_THR_DAMP`, `TECS_PTCH_DAMP`, `TECS_CRUISE_SPEED_MS`, `TECS_INTEG_GAIN` |
| Baro | `BMP280_I2C_ADDR` |

---

## Safety & correctness fixes (2026-11-14)

Fixes from a full code review. Nothing here has been flown yet: bench-test first (checklist below).

### Would have crashed / never worked
- **PWM**: duty-cycle math overflowed `uint32` above ~1310 µs (center stick → ~190 µs pulse). Now 64-bit.
- **IBUS**: checksum was compared as a plain sum, big-endian; spec is `0xFFFF - sum`, little-endian. Frames were never accepted.
- **RC link loss**: was only detected when every channel read 0/0xFFFF. Now: 300 ms without a valid frame, out-of-range channels, or throttle < 950 µs (receiver failsafe value).
- **Failsafe override** wrote variables nothing read. It now drives the outputs (gentle circle), and RC failsafe enters RTL when possible.
- **Telemetry task deadlock**: took 3 mutexes with `&&`; a timeout on the 2nd left the 1st held forever, freezing the control loop. Tasks now never nest locks.
- **L1 guidance signs were inverted** (turned away from the track/target). Rewritten in a local NE frame; loiter rewritten as a proper circle tracker. Verified in the host simulator, and a mutation test confirms the old sign fails it.
- **Mode switch** overwrote RTL/AUTO/LOITER every 20 ms. It is now edge-triggered; one arbiter in the medium task owns all mode changes.
- **UART stack overflows**: IBUS/GPS read up to 1024 bytes into 128/256-byte stack buffers.
- **IMU sample rate** was 50 Hz (divider assumed 8 kHz base with DLPF on). Now matches the loop; gyro ±1000 °/s, accel ±8 g (were ±250 °/s / ±2 g, saturating in normal flight).
- **Flash** was never opened (`flash_manager.begin()` missing), so SAVE/LOAD silently did nothing.
- **Startup** overwrote IMU-failure state with "healthy / FBWA".
- **Arming** added; motor output is zero until armed.

### Serious
- GPS: accepts `$GN`/`$GL`/... talkers; empty NMEA fields no longer shift parsing; correct GGA fix-quality semantics; GPS failsafe timer only refreshed by real fixes.
- Home is no longer persisted/restored from flash (would RTL to the previous field); set from first good fix and re-set at arming. RTL refused without home.
- Barometer: altitude relative to arming point (was MSL vs relative constants), 0.5 ms standby instead of 1000 ms, single burst read.
- I2C bus mutex (IMU/mag on one core, baro on the other).
- No flash writes from the flight loop; SAVE/LOAD/RESET refused while armed.
- AUTO/RTL hold the track line (previously reset to current position every cycle).
- RTL no longer spirals down and cuts the motor at "2 m" (which was 2 m MSL); it loiters at ≥ 30 m.
- Measured `dt` in the control loop; control task on core 1 away from Wi-Fi.
- Throttle slew was 120/s (no-op); now 1.25/s on increases only — cuts are immediate.
- Stall prevention limits the bank *setpoint* instead of scaling aileron output.
- Wi-Fi AP has a WPA2 password; web server no longer builds strings while holding the control mutex.
- CLI: `SET` without an axis (silently set all four axes) removed; waypoints parsed as double.
- GCS: firmware packet parser matched a 29-byte layout; now decodes the 64-byte v2 packet and armed/failsafe flags.
- Nav pitch/throttle now come from `AltitudeController` (rewritten: climb-rate demand with flight-path feed-forward) instead of fixed bang-bang values.

### Not changed — still to do
- **GPIO 12 (elevator) is a strapping pin**: a servo pulling it high at boot can stop the ESP32 booting. Move it (e.g. GPIO 27) or burn the flash-voltage eFuse.
- GPS runs at the module default (usually 1 Hz). Configure 5–10 Hz for better navigation.
- No airspeed sensor (centripetal compensation uses GPS ground speed, so it is approximate in wind).
- TECS and dead reckoning are still unused. (Removed 2026-12-09: never wired in; nav altitude is `AltitudeController`. Recover from git history if an airspeed sensor makes TECS worthwhile.)
- GCS Wi-Fi link targets `ws://…:8080`, which the firmware doesn't serve (the simulator does: GCS connection "Simulator").

### Bench checklist before flying
1. Props off. Boot: servos centered, motor silent. `STATUS` shows `rc_lost=0` with the TX on.
2. MANUAL: every surface moves the right way.
3. FBWA: tilt the plane right → ailerons command left roll; nose up → elevator commands down. In FBWA a positive roll/pitch setpoint must be right-bank / nose-up (nav code assumes this).
4. Arm (throttle low + rudder right 2 s), then switch the TX off: within 1.5 s the mode changes (RTL with GPS, else FBWA circle), throttle goes to the failsafe value. TX on → back to switch mode.
5. Set the receiver failsafe so throttle < 950 µs and repeat step 4.
6. Outdoors with GPS: `GPS` shows `valid=1`, home set, then test LOITER/RTL at altitude with a pilot ready on MANUAL.

## Fixes found by the SITL simulator (2026-11-15)

`sim/` runs this firmware unmodified against register/byte-level hardware models and a
6-DOF flight model (see `sim/README.md`). Its first runs found:

### Fatal
- **Madgwick AHRS diverged** (`ahrs/madgwick.cpp`). The gradient terms in `update()` and `updateIMU()` were garbled (x/y gravity terms swapped, wrong signs): a perfectly still IMU rolled the estimate away at ~11°/s. Rewritten from the derivation; gradient normalisation is skipped at the optimum.
- **Pitch sign inverted** for everything downstream of the AHRS. The filter runs in the sensor frame (X fwd, Y left, Z up → pitch nose-down positive); FBWA, the stall limiter and nav assume nose-up positive, so the pitch loop was positive feedback. New `ahrs/body_frame.h` converts attitude and gyro to the body frame once in the control task.
- **GPS never received data**: GPS and telemetry were both on UART2 and telemetry's `begin()` moved the RX pin. Telemetry now shares UART1 with IBUS (IBUS uses RX 16, telemetry TX 25, both 115200).
- **QMC5883L read big-endian**; its registers are little-endian. The garbage field tilted the attitude estimate ~20°. Also: scale is 3000 LSB/G at the configured 8 G range, and the recommended SET/RESET register is written.

### Serious
- **Centripetal compensation** added before the AHRS (ω × V with GPS ground speed; cruise speed if GPS is lost while armed). Without it the estimate leveled in turns: FBWA over-banked (18° commanded → 47°) and "wings level" slowly spiraled.
- `invSqrt` type-punned through `long` (UB, 64-bit on hosts) → `memcpy` + `int32_t`.

### Known issues reproduced by the simulator (scenarios marked XFAIL)
- Receiver failsafe left at "hold": link loss is undetectable (configure RX throttle < 950 µs).
- Frozen IMU data (sensor ACKs but stops sampling) is not detected.
- No battery voltage monitoring / low-battery RTL.
- AHRS error reaches ~12° in severe turbulence (no accelerometer-magnitude gating), and LOITER in 8 m/s wind drifts to ~170 m before recapturing.

### Bench checklist addendum
- Mount the IMU flat with its X arrow forward and components up (what `body_frame.h` assumes); otherwise edit the two conversion functions.
- Wire the telemetry radio's RX to GPIO 25 (UART1 TX); GPIO 26 is unused.
