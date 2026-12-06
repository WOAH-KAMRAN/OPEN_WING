#ifndef CONFIG_H
#define CONFIG_H

#include <Arduino.h>
#include <freertos/FreeRTOS.h>
#include <freertos/task.h>

// System frequencies
#define HIGH_FREQ_RATE_HZ    500    // IMU + AHRS + control loop (must divide 1000 evenly: tick = 1 ms)
#define MED_FREQ_RATE_HZ     50     // Navigation + RC processing
#define LOW_FREQ_RATE_HZ     10     // Telemetry

#define HIGH_FREQ_PERIOD_MS  (1000 / HIGH_FREQ_RATE_HZ)
#define MED_FREQ_PERIOD_MS   (1000 / MED_FREQ_RATE_HZ)
#define LOW_FREQ_PERIOD_MS   (1000 / LOW_FREQ_RATE_HZ)
#define LINK_PERIOD_MS       10     // MAVLink / console task (100 Hz)

// Pins: see src/boards/ (selected by the PlatformIO env). Bus settings:
#define I2C_FREQ             400000
#define I2C_TIMEOUT_MS       3       // a hung I2C transaction may stall the control loop at most this long

#define IBUS_UART_NUM        UART_NUM_1
#define IBUS_BAUD_RATE       115200

// MAVLink / console link on UART0 (Serial). The flight build moves it to PIN_LINK_TX/RX.
#ifndef OW_LINK_BAUD
#define OW_LINK_BAUD         115200
#endif

// PWM configuration
#define PWM_FREQ             50
#define PWM_RESOLUTION       16
#define PWM_MIN_US           1000
#define PWM_MAX_US           2000

// Flight modes
enum FlightMode {
    MANUAL,
    FBWA,
    STABILIZE,
    RTL,
    AUTO,
    LOITER
};

// Mag failure threshold (consecutive read failures before fallback)
#define MAG_FAIL_THRESHOLD    3

// Sensor health (time based, independent of loop rate)
#define IMU_STALE_MS          100     // no fresh IMU sample for this long = IMU failed -> MANUAL
#define IMU_BUS_RECOVER_MS    20      // try I2C bus recovery after this long without a good read
#define GYRO_CAL_SAMPLES      1000    // 2 s at 500 Hz
#define GYRO_CAL_MAX_STD_DPS  0.6f    // calibration rejected if the gyro moves more than this (rms)
#define GYRO_CAL_RETRIES      10

// WiFi config (for webserver, bench build only; switched off when armed)
#define WEBSERVER_PORT        80
#define WIFI_AP_SSID          "OpenWing_FC"
#define WIFI_AP_PASSWORD      "openwing-fc"   // WPA2, min 8 chars - CHANGE THIS
#define WIFI_AP_CHANNEL       1

// RC link / failsafe
#define IBUS_SIGNAL_TIMEOUT_MS      300     // no valid IBUS frame for this long = link lost
#define RC_FS_THROTTLE_US           950     // throttle below this = receiver failsafe (set RX failsafe throttle below it)
#define RC_VALID_MIN_US             800
#define RC_VALID_MAX_US             2200
#define RC_FAILSAFE_TIMEOUT_MS      1500    // link lost this long before failsafe action
#define GPS_FAILSAFE_TIMEOUT_MS     5000    // no valid fix this long before nav modes fall back
#define GPS_HOME_MIN_SATS           6       // sats required before home is set
#define DEAD_RECKONING_TIMEOUT_MS   30000

// Failsafe fallback when RTL is impossible (no GPS/home): gentle circle, not straight-and-level
#define FS_ROLL_RAD                 0.26f   // ~15 deg right bank
#define FS_PITCH_RAD                0.03f
#define FS_THROTTLE                 0.45f

// Arming (rudder stick: throttle low + rudder right held)
#define ARM_THROTTLE_MAX_US         1100
#define ARM_RUDDER_ARM_US           1900
#define ARM_RUDDER_DISARM_US        1100
#define ARM_HOLD_MS                 2000
#define DISARM_MAX_GROUNDSPEED_MS   3.0f    // rudder-disarm only refused above this GPS speed

// Throttle slew (fraction of full range per second, applied to increases in stabilized/nav modes)
#define THROTTLE_SLEW_RATE          1.25f   // 0 -> 100% in 0.8 s

// Stall prevention: bank limit shrinks as pitch rises from threshold to max
#define STALL_PITCH_THRESHOLD_DEG   10.0f
#define STALL_MAX_PITCH_DEG         30.0f

// Navigation (L1)
#define L1_PERIOD_DEFAULT           17.0f
#define L1_DAMPING_DEFAULT          0.75f
#define L1_XTRACK_I_DEFAULT         0.02f
#define NAV_REACHED_RADIUS_M        30.0f
#define NAV_MAX_ROLL_RAD            0.5236f // 30 deg
#define LOITER_RADIUS_M             60.0f
#define LOITER_DIRECTION            1       // 1 = clockwise, -1 = counter-clockwise

// RTL (altitudes are metres above home / arming point)
#define RTL_ALT_MIN_M               30.0f   // final loiter altitude, never descends below this
#define RTL_ALT_DEFAULT_M           50.0f   // return altitude (or current alt if higher)
#define RTL_LOITER_TIME_MS          10000   // loiter at return alt before descending to RTL_ALT_MIN_M
#define RTL_LOITER_RADIUS_M         LOITER_RADIUS_M

// Altitude controller used by nav modes (no airspeed sensor)
#define NAV_CRUISE_SPEED_MS         15.0f
#define NAV_CRUISE_THROTTLE         0.50f
#define NAV_THR_MIN                 0.25f
#define NAV_THR_MAX                 0.90f
#define NAV_PITCH_MAX_RAD           0.26f   // +15 deg
#define NAV_PITCH_MIN_RAD           -0.17f  // -10 deg
#define ALT_HOLD_KP                 0.20f   // (m/s climb) per m of altitude error
#define ALT_VS_KP                   0.05f   // rad pitch per m/s climb-rate error
#define ALT_VS_KI                   0.02f
#define ALT_THR_PER_MS              0.06f   // throttle feed-forward per m/s demanded climb
#define ALT_HOLD_MAX_CLIMB_MS       4.0f
#define ALT_HOLD_MAX_DESCENT_MS     3.0f

// TECS parameters (TECS is currently not wired in; nav modes use AltitudeController)
#define TECS_TIME_CONST             5.0f
#define TECS_THR_DAMP               0.5f
#define TECS_PTCH_DAMP              0.3f
#define TECS_CLIMB_MAX_MS           5.0f
#define TECS_SINK_MAX_MS            3.0f
#define TECS_CRUISE_SPEED_MS        NAV_CRUISE_SPEED_MS
#define TECS_INTEG_GAIN             0.3f

// BMP280 I2C address
#define BMP280_I2C_ADDR             0x76

// Control parameters
struct ControlConfig {
    // Rate PID gains
    float roll_rate_kp, roll_rate_ki, roll_rate_kd;
    float pitch_rate_kp, pitch_rate_ki, pitch_rate_kd;
    
    // Angle PID gains
    float roll_angle_kp, roll_angle_ki, roll_angle_kd;
    float pitch_angle_kp, pitch_angle_ki, pitch_angle_kd;
    
    // Limits
    float max_roll_angle, max_pitch_angle;
    float max_roll_rate, max_pitch_rate;
};

extern ControlConfig control_config;

#endif
