#include <Arduino.h>
#include <string.h>
#include <atomic>
#include <freertos/FreeRTOS.h>
#include <freertos/task.h>
#include <freertos/semphr.h>
#include <Wire.h>

#include "config/config.h"
#include "config/pins.h"
#include "sensors/mpu6050.h"
#include "sensors/gyro_cal.h"
#include "sensors/magnetometer.h"
#include "sensors/gps.h"
#include "sensors/barometer.h"
#include "sensors/battery.h"
#include "sensors/accel_cal.h"
#include "ahrs/madgwick.h"
#include "ahrs/body_frame.h"
#include "control/flight_control.h"
#include "control/altitude_controller.h"
#include "io/ibus.h"
#include "io/pwm.h"
#include "io/i2c_bus.h"
#include "io/rc_switches.h"
#include "navigation/navigation.h"
#include "navigation/rtl.h"
#include "navigation/auto_mode.h"
#include "navigation/wind_estimator.h"
#include "navigation/loiter.h"
#include "navigation/mission_store.h"
#include "params/params.h"
#include "comms/command_router.h"
#include "comms/mavlink_link.h"
#include "system/log.h"
#include "system/vehicle.h"
#if OW_WIFI
#include "io/webserver.h"
#endif

/*
 * Concurrency model
 * -----------------
 *  attitude_mutex : shared_data.attitude, shared_data.rates
 *  rc_mutex       : shared_data.rc_data
 *  control_mutex  : flight_control, shared_data.control_output, shared_data.current_mode
 *  nav_mutex      : navigation (GPS, baro altitude, waypoints, home)
 *  i2c_mutex      : the Wire bus (IMU, magnetometer, barometer)
 *  battery_mutex  : battery monitor
 *
 *  RULE: never hold more than one of these at a time (no lock ordering = no deadlock).
 *
 *  Status flags are std::atomic and need no lock.
 *  Mode changes, arming, calibration and failsafe decisions are made ONLY by the medium task.
 *  Every other source (CLI, MAVLink: GCS / companion computer) posts to the CommandRouter.
 *  The nav mode objects and alt_ctrl are owned by the medium task.
 *
 *  Tasks
 *   high   500 Hz core 1 prio 5: IMU -> AHRS -> attitude/rate loops -> servos
 *   medium  50 Hz core 0 prio 3: RC, commands, arming, modes, failsafes, GPS, baro, battery, nav
 *   link   100 Hz core 0 prio 2: MAVLink + text console (the only writer of the Serial port)
 */

// Hardware / subsystems
MPU6050 imu;
Magnetometer mag;
GPS gps;
Barometer baro;
MadgwickAHRS ahrs;            // high task only
FlightControl flight_control; // control_mutex
IBUS rc_input;                // medium task only
PWMOutput pwm_output;         // high task only (after setup)
Navigation navigation;        // nav_mutex
BatteryMonitor battery;       // battery_mutex
MavlinkLink mav_link;         // link task only
#if OW_WIFI
WebServerHandler web_server;  // loop() only
#endif

// Navigation modes: medium task only
RTLMode rtl_mode;
AutoMode auto_mode;
LoiterMode loiter_mode;
AltitudeController alt_ctrl;

TaskHandle_t high_freq_task_handle;
TaskHandle_t med_freq_task_handle;
TaskHandle_t link_task_handle;

struct SharedData {
    AttitudeData attitude;
    float rates[3];            // body rates, rad/s
    IBUSData rc_data;
    ControlOutput control_output;
    FlightMode current_mode;
} shared_data;

SemaphoreHandle_t attitude_mutex;
SemaphoreHandle_t rc_mutex;
SemaphoreHandle_t control_mutex;
SemaphoreHandle_t nav_mutex;
SemaphoreHandle_t i2c_mutex;
SemaphoreHandle_t battery_mutex;

std::atomic<bool> g_imu_present{false};   // init succeeded at boot
std::atomic<bool> g_gyro_calibrated{false};
std::atomic<bool> g_imu_healthy{false};   // present, calibrated, fresh samples
std::atomic<uint32_t> g_imu_last_fresh_ms{0};
std::atomic<bool> g_mag_healthy{false};
std::atomic<bool> g_baro_healthy{false};
std::atomic<bool> g_armed{false};
std::atomic<bool> g_rc_lost{true};        // raw link state
std::atomic<bool> g_rc_failsafe{false};   // link lost > RC_FAILSAFE_TIMEOUT_MS
std::atomic<bool> g_gps_valid{false};
std::atomic<bool> g_gps_failsafe{false};
// GPS serial link (written by the medium task, read by the snapshot)
std::atomic<uint32_t> g_gps_baud{0};
std::atomic<uint16_t> g_gps_rate_x10{0};
std::atomic<uint8_t> g_gps_link{0};
std::atomic<bool> g_gps_cfg_ok{false};
std::atomic<bool> g_home_set{false};
std::atomic<float> g_home_alt_msl{0.0f};
// AHRS acceleration compensation. Speed, m/s: estimated airspeed (WindEstimator) once
// it has converged, ground speed before that, cruise speed without GPS.
std::atomic<float> g_ahrs_speed{0.0f};
std::atomic<float> g_ahrs_dvdt{0.0f};   // m/s^2, airspeed rate (forward acceleration)
WindEstimator wind_est;   // medium-frequency task only (GPS block)
std::atomic<uint32_t> g_mission_version{0};  // bumped on every mission change (save when disarmed)
RcSwitches rc_switches;
// GCS joystick (MANUAL_CONTROL), written by the link task
std::atomic<uint32_t> g_joy_ms{0};
std::atomic<int16_t> g_joy_x{0}, g_joy_y{0}, g_joy_z{0}, g_joy_r{0};
const uint32_t JOY_TIMEOUT_MS = 500;   // older than this = no joystick (then the RC failsafe timer runs)   // medium-frequency task only (applyParams runs there too)
std::atomic<int>  g_mode{MANUAL};         // mirror of the active mode for other tasks
std::atomic<float> g_target_alt{0.0f};
std::atomic<uint8_t> g_rtl_state{0};

// Runtime gyro calibration handshake (medium task <-> high task)
enum GyroCalState : int { GCAL_IDLE, GCAL_REQUESTED, GCAL_RUNNING, GCAL_DONE_OK, GCAL_DONE_FAIL };
std::atomic<int> g_gyro_cal{GCAL_IDLE};
float g_accel_raw[3] = {0, 0, 0};   // g, sensor frame, before calibration (attitude_mutex)

template <typename F>
static bool withLock(SemaphoreHandle_t m, TickType_t timeout, F fn) {
    if (xSemaphoreTake(m, timeout) != pdTRUE) return false;
    fn();
    xSemaphoreGive(m);
    return true;
}

static const char *modeName(FlightMode m) {
    switch (m) {
        case MANUAL: return "MANUAL";
        case FBWA: return "FBWA";
        case STABILIZE: return "STABILIZE";
        case RTL: return "RTL";
        case AUTO: return "AUTO";
        case LOITER: return "LOITER";
    }
    return "?";
}

static bool isNavMode(FlightMode m) { return m == RTL || m == AUTO || m == LOITER; }

static float clampf(float v, float lo, float hi) { return v < lo ? lo : (v > hi ? hi : v); }

void blinkLED(int count, int delay_ms) {
    for (int i = 0; i < count; i++) {
        digitalWrite(PIN_LED_STATUS, HIGH);
        delay(delay_ms);
        digitalWrite(PIN_LED_STATUS, LOW);
        delay(delay_ms);
    }
}

static float readAdcVolts(int pin) {
    if (pin < 0) return 0.0f;
    return analogReadMilliVolts(pin) / 1000.0f;
}

// ---------------------------------------------------------------------------
// High-frequency task: IMU -> AHRS -> attitude/rate control -> servos
// ---------------------------------------------------------------------------
void highFrequencyTask(void *parameter) {
    TickType_t last_wake_time = xTaskGetTickCount();
    MPU6050Data imu_data = {};
    MagnetometerData mag_data = {};
    IBUSData rc = shared_data.rc_data;  // safe defaults: throttle low, failsafe
    ControlOutput out = {};
    uint32_t last_us = micros();
    uint32_t last_good_read_ms = millis();
    uint32_t last_recovery_ms = 0;
    uint32_t fresh_streak = 0;
    uint8_t mag_div = 0;
    uint8_t mag_fail_count = 0;
    GyroCalAccumulator gyro_cal;

    while (1) {
        uint32_t now = micros();
        uint32_t now_ms = millis();
        float dt = clampf((now - last_us) * 1e-6f, 0.0005f, 0.02f);
        last_us = now;
        bool use_mag = params::getInt(P_AHRS_USE_MAG) == 1;

        bool imu_ok = false, fresh = false, mag_read = false, mag_ok = false;
        if (g_imu_present) {
            withLock(i2c_mutex, pdMS_TO_TICKS(1), [&] {
                imu_ok = imu.readScaled(imu_data);
                fresh = imu_ok && imu.lastSampleFresh();
                if (imu_ok && use_mag && g_mag_healthy && ++mag_div >= 5) {  // mag at 100 Hz
                    mag_div = 0;
                    mag_read = true;
                    mag_ok = mag.readScaled(mag_data);
                }
            });
        }

        if (imu_ok) {
            // Raw (uncalibrated) accel for CAL ACCEL, then the six-position correction.
            withLock(attitude_mutex, pdMS_TO_TICKS(1), [&] {
                g_accel_raw[0] = imu_data.accel_x;
                g_accel_raw[1] = imu_data.accel_y;
                g_accel_raw[2] = imu_data.accel_z;
            });
            imu_data.accel_x = (imu_data.accel_x - params::get(P_INS_ACCOFFS_X)) * params::get(P_INS_ACCSCAL_X);
            imu_data.accel_y = (imu_data.accel_y - params::get(P_INS_ACCOFFS_Y)) * params::get(P_INS_ACCSCAL_Y);
            imu_data.accel_z = (imu_data.accel_z - params::get(P_INS_ACCOFFS_Z)) * params::get(P_INS_ACCSCAL_Z);
        }

        if (mag_read) {
            if (mag_ok) mag_fail_count = 0;
            else if (++mag_fail_count >= MAG_FAIL_THRESHOLD) g_mag_healthy = false;
        }

        // ---- IMU health: time based, so a slow or hung bus cannot stretch the limit ----
        if (imu_ok) last_good_read_ms = now_ms;
        if (fresh) {
            g_imu_last_fresh_ms = now_ms;
            if (fresh_streak < 0xFFFFFFFF) fresh_streak++;
        } else {
            fresh_streak = 0;
        }
        bool stale = now_ms - g_imu_last_fresh_ms.load() > IMU_STALE_MS;
        if (stale || !g_gyro_calibrated) {
            g_imu_healthy = false;
        } else if (!g_imu_healthy && fresh_streak >= HIGH_FREQ_RATE_HZ / 2) {
            g_imu_healthy = true;  // 0.5 s of continuously fresh data before trusting it again
        }
        // Recovery: clock out a stuck bus, or re-wake a sensor that reset into sleep.
        if (g_imu_present && now_ms - last_recovery_ms > 200) {
            if (now_ms - last_good_read_ms > IMU_BUS_RECOVER_MS) {
                last_recovery_ms = now_ms;
                withLock(i2c_mutex, pdMS_TO_TICKS(1), [&] { i2c_bus::recover(); imu.wake(); });
            } else if (stale) {
                last_recovery_ms = now_ms;
                withLock(i2c_mutex, pdMS_TO_TICKS(1), [&] { imu.wake(); });
            }
        }

        // ---- Runtime gyro calibration (requested by the medium task, disarmed only) ----
        int gc = g_gyro_cal.load();
        if (gc == GCAL_REQUESTED) {
            gyro_cal.reset();
            g_gyro_cal = GCAL_RUNNING;
        } else if (gc == GCAL_RUNNING && fresh) {
            int16_t gx, gy, gz;
            imu.getLastGyroRaw(gx, gy, gz);
            gyro_cal.add(gx, gy, gz);
            if (gyro_cal.count() >= GYRO_CAL_SAMPLES) {
                if (gyro_cal.still(GYRO_CAL_MAX_STD_DPS * imu.gyroLsbPerDps())) {
                    imu.setGyroBiasRaw(gyro_cal.mean(0), gyro_cal.mean(1), gyro_cal.mean(2));
                    g_gyro_calibrated = true;
                    g_gyro_cal = GCAL_DONE_OK;
                } else {
                    g_gyro_cal = GCAL_DONE_FAIL;
                }
            }
        }

        if (imu_ok) {
            MPU6050Data a = imu_data;
            compensateAcceleration(a, g_ahrs_speed, g_ahrs_dvdt);
            // Magnetometer fusion is off by default (AHRS_USE_MAG): an uncalibrated or
            // motor-disturbed compass tilts the attitude, and no controller needs heading.
            if (use_mag && g_mag_healthy) {
                ahrs.update(a.gyro_x, a.gyro_y, a.gyro_z,
                            a.accel_x, a.accel_y, a.accel_z,
                            mag_data.mag_x, mag_data.mag_y, mag_data.mag_z,
                            a.timestamp);
            } else {
                ahrs.updateIMU(a.gyro_x, a.gyro_y, a.gyro_z,
                               a.accel_x, a.accel_y, a.accel_z,
                               a.timestamp);
            }
        }

        // AHRS runs in the sensor frame; control/nav/telemetry use the body frame.
        AttitudeData att = attitudeToBody(ahrs.getAttitude());
        att.roll -= params::get(P_AHRS_TRIM_ROLL);    // level calibration
        att.pitch -= params::get(P_AHRS_TRIM_PTCH);
        MPU6050Data imu_body = imuToBody(imu_data);
        withLock(attitude_mutex, pdMS_TO_TICKS(1), [&] {
            shared_data.attitude = att;
            shared_data.rates[0] = imu_body.gyro_x;
            shared_data.rates[1] = imu_body.gyro_y;
            shared_data.rates[2] = imu_body.gyro_z;
        });
        withLock(rc_mutex, pdMS_TO_TICKS(1), [&] { rc = shared_data.rc_data; });

        bool rc_lost = g_rc_lost;
        withLock(control_mutex, pdMS_TO_TICKS(1), [&] {
            flight_control.update(att, imu_body, rc, rc_lost, dt);
            out = flight_control.getOutput();
            shared_data.control_output = out;
        });

        pwm_output.writeServo(LEDC_CHANNEL_0, out.aileron);
        pwm_output.writeServo(LEDC_CHANNEL_1, out.elevator);
        pwm_output.writeServo(LEDC_CHANNEL_2, out.throttle);
        pwm_output.writeServo(LEDC_CHANNEL_3, out.rudder);

        vTaskDelayUntil(&last_wake_time, pdMS_TO_TICKS(HIGH_FREQ_PERIOD_MS));
    }
}

// ---------------------------------------------------------------------------
// Medium-frequency task: RC, commands, arming, mode arbitration, failsafes,
// GPS, baro, battery, nav
// ---------------------------------------------------------------------------
static FlightMode active_mode = MANUAL;  // medium task's view; mirrors shared_data.current_mode
static BatteryState batt_state = BatteryState::BATT_NOT_PRESENT;

static const char *sourceName(CmdSource s) { return s == CmdSource::MAVLINK ? "MAVLink" : "CLI"; }

static void applyParams() {
    withLock(control_mutex, pdMS_TO_TICKS(10), [&] {
        flight_control.setRollRateGains(params::get(P_RLL_RATE_P), params::get(P_RLL_RATE_I), params::get(P_RLL_RATE_D));
        flight_control.setPitchRateGains(params::get(P_PTCH_RATE_P), params::get(P_PTCH_RATE_I), params::get(P_PTCH_RATE_D));
        flight_control.setRollAngleGains(params::get(P_RLL_ANG_P), params::get(P_RLL_ANG_I), params::get(P_RLL_ANG_D));
        flight_control.setPitchAngleGains(params::get(P_PTCH_ANG_P), params::get(P_PTCH_ANG_I), params::get(P_PTCH_ANG_D));
        flight_control.setMaxRoll(params::get(P_ROLL_LIMIT_DEG) * (float)(M_PI / 180.0));
    });
    // Navigation runs in this (medium) task, so no lock is needed for the nav modes.
    L1Tuning l1t;
    l1t.period = params::get(P_NAVL1_PERIOD);
    l1t.damping = params::get(P_NAVL1_DAMPING);
    l1t.xtrack_i = params::get(P_NAVL1_XTRACK_I);
    l1t.max_roll = params::get(P_ROLL_LIMIT_DEG) * (float)(M_PI / 180.0);
    l1t.reached_radius = params::get(P_WP_RADIUS);
    auto_mode.setL1Tuning(l1t);
    loiter_mode.setL1Tuning(l1t);
    rtl_mode.setL1Tuning(l1t);
    loiter_mode.setDefaultRadius(params::get(P_WP_LOITER_RAD));
    RtlConfig rc;
    rc.return_alt = params::get(P_RTL_ALT);
    rc.alt_min = params::get(P_RTL_ALT_MIN);
    rc.autoland_s = params::get(P_RTL_AUTOLAND);
    rc.land_sink = params::get(P_LAND_SINK);
    rc.flare_alt = params::get(P_LAND_FLARE_ALT);
    rc.flare_pitch = params::get(P_LAND_FLARE_PTCH);
    rc.loiter_radius = params::get(P_WP_LOITER_RAD);
    rtl_mode.setConfig(rc);
    RcSwitchConfig sc;
    sc.mode_ch = (uint8_t)params::getInt(P_FLTMODE_CH);
    const ParamId fm[6] = {P_FLTMODE1, P_FLTMODE2, P_FLTMODE3, P_FLTMODE4, P_FLTMODE5, P_FLTMODE6};
    for (int i = 0; i < 6; i++) sc.band_mode[i] = (int8_t)params::getInt(fm[i]);
    sc.rtl_ch = (uint8_t)params::getInt(P_RTL_SW_CH);
    rc_switches.configure(sc);
    BatteryConfig bc;
    bc.monitor = params::getInt(P_BATT_MONITOR);
    bc.v_mult = params::get(P_BATT_V_MULT);
    bc.a_per_v = params::get(P_BATT_A_PER_V);
    bc.a_offset_v = params::get(P_BATT_A_OFFSET);
    bc.cells = params::getInt(P_BATT_CELLS);
    bc.capacity_mah = params::get(P_BATT_CAPACITY);
    bc.low_cell_v = params::get(P_BATT_LOW_CELL);
    bc.crit_cell_v = params::get(P_BATT_CRT_CELL);
    withLock(battery_mutex, pdMS_TO_TICKS(10), [&] { battery.configure(bc); });
}

static bool enterMode(FlightMode m, const char *reason) {
    GPSData g = {};
    float alt = 0.0f;
    HomePosition home = {};
    uint8_t n_wp = 0;
    bool mission_done = false;
    if (!withLock(nav_mutex, pdMS_TO_TICKS(5), [&] {
            g = navigation.getGPSData();
            alt = navigation.getBaroAltitude();
            home = navigation.getHome();
            n_wp = navigation.getNumWaypoints();
            mission_done = !navigation.hasMoreWaypoints();
        })) {
        return false;
    }

    const char *refuse = nullptr;
    if (m != MANUAL && !g_imu_healthy) refuse = "IMU not healthy";
    else if (isNavMode(m) && !g_gps_valid) refuse = "no GPS fix";
    else if (isNavMode(m) && !g_baro_healthy) refuse = "no barometer";
    else if (m == RTL && !home.set) refuse = "home not set";
    else if (m == AUTO && n_wp == 0) refuse = "no waypoints";
    if (refuse) {
        LOG_WARN("Mode %s refused (%s): %s", modeName(m), reason, refuse);
        return false;
    }

    switch (m) {
        case RTL:
            rtl_mode.enter(g, alt, home.latitude, home.longitude);
            if (batt_state == BatteryState::BATT_CRITICAL && params::getInt(P_BATT_FS_CRT_ACT) == 1) {
                rtl_mode.requestLand();
            }
            break;
        case AUTO:
            if (mission_done) {
                withLock(nav_mutex, pdMS_TO_TICKS(5), [&] { navigation.restartMission(); });
            }
            auto_mode.enter(g, alt);
            break;
        case LOITER:
            loiter_mode.enter(g.latitude, g.longitude, alt);
            break;
        default:
            break;
    }
    alt_ctrl.reset();

    bool done = withLock(control_mutex, pdMS_TO_TICKS(5), [&] {
        flight_control.setMode(m);
        if (isNavMode(m)) flight_control.setNavOutputs(0.0f, 0.0f, NAV_CRUISE_THROTTLE);
        shared_data.current_mode = m;
    });
    if (done) {
        if (m != active_mode) LOG_NOTICE("Mode -> %s (%s)", modeName(m), reason);
        active_mode = m;
        g_mode = m;
    }
    return done;
}

static void setFailsafeOverride(bool on) {
    withLock(control_mutex, pdMS_TO_TICKS(5), [&] { flight_control.setFailsafeOverride(on); });
}

static void failsafeAction(const char *why) {
    if (!g_imu_healthy) {
        enterMode(MANUAL, why);  // MANUAL + lost RC = neutral surfaces, motor off
        return;
    }
    if (active_mode == RTL) return;  // already returning (possibly landing): don't restart it
    if (g_home_set && g_gps_valid && g_baro_healthy && enterMode(RTL, why)) {
        return;
    }
    enterMode(FBWA, why);
    setFailsafeOverride(true);  // circle gently, ignore RC
    LOG_CRIT("Failsafe: RTL unavailable, circling in FBWA");
}

// Battery failsafe: RTL when possible, otherwise only warn. Unlike the RC failsafe it never
// takes the sticks away from a pilot who still has a link.
static void batteryAction(const char *why, bool land) {
    if (!g_imu_healthy) return;
    bool in_rtl = active_mode == RTL;
    if (!in_rtl && !(g_home_set && g_gps_valid && g_baro_healthy && enterMode(RTL, why))) {
        LOG_CRIT("%s: RTL unavailable - land now", why);
        return;
    }
    if (land) rtl_mode.requestLand();
}


static bool tryArm(const IBUSData &rc, bool rc_lost) {
    const bool checks = params::getInt(P_ARMING_CHECK) == 1;
    BatteryState bs = BatteryState::BATT_DISABLED;
    withLock(battery_mutex, pdMS_TO_TICKS(5), [&] { bs = battery.state(); });

    const char *refuse = nullptr;
    if (rc_lost) refuse = "no RC link";
    else if (rc.channels[2] >= ARM_THROTTLE_MAX_US) refuse = "throttle not low";
    else if (!g_gyro_calibrated) refuse = "gyro not calibrated (CAL GYRO, keep still)";
    else if (g_gyro_cal != GCAL_IDLE) refuse = "calibration running";
    else if (!g_imu_healthy) refuse = "IMU not healthy";
    else if (checks && params::getInt(P_RC_FS_VERIFIED) != 1)
        refuse = "RC failsafe not verified: switch the transmitter off once";
    else if (checks && bs == BatteryState::BATT_NOT_PRESENT)
        refuse = "battery not detected (BATT_MONITOR 0 if not wired)";
    else if (checks && (bs == BatteryState::BATT_LOW || bs == BatteryState::BATT_CRITICAL)) refuse = "battery low";
    if (refuse) {
        LOG_WARN("Arm refused: %s", refuse);
        return false;
    }

    // Altitude zero = arming point. Home = arming position when GPS is good.
    baro.setGroundReference();
    GPSData g = {};
    withLock(nav_mutex, pdMS_TO_TICKS(5), [&] {
        navigation.setBaroAltitude(0.0f);
        g = navigation.getGPSData();
        if (g_gps_valid && g.satellites >= GPS_HOME_MIN_SATS) {
            navigation.setHome(g.latitude, g.longitude, 0.0f);
            g_home_alt_msl = g.altitude;
            g_home_set = true;
        }
    });

    if (!withLock(control_mutex, pdMS_TO_TICKS(5), [&] { flight_control.setArmed(true); })) {
        return false;
    }
    g_armed = true;
    LOG_NOTICE("ARMED (home %s)", g_home_set ? "set" : "NOT set - RTL unavailable");
    return true;
}

static void disarm(const char *why) {
    withLock(control_mutex, pdMS_TO_TICKS(5), [&] { flight_control.setArmed(false); });
    g_armed = false;
    LOG_NOTICE("DISARMED (%s)", why);
}

static bool movingFast() {
    float gs = 0.0f;
    withLock(nav_mutex, pdMS_TO_TICKS(5), [&] { gs = navigation.getGPSData().ground_speed; });
    return g_gps_valid && gs > DISARM_MAX_GROUNDSPEED_MS;
}

static void handleArmingSticks(const IBUSData &rc, bool rc_lost) {
    static uint32_t arm_hold_start = 0;
    static uint32_t disarm_hold_start = 0;

    bool thr_low = !rc_lost && rc.channels[2] < ARM_THROTTLE_MAX_US;
    uint32_t now = millis();

    if (!g_armed) {
        disarm_hold_start = 0;
        if (thr_low && rc.channels[3] > ARM_RUDDER_ARM_US) {
            if (!arm_hold_start) arm_hold_start = now | 1;
        } else {
            arm_hold_start = 0;
        }
        if (arm_hold_start && (now - arm_hold_start > ARM_HOLD_MS)) {
            arm_hold_start = 0;
            tryArm(rc, rc_lost);
        }
    } else {
        arm_hold_start = 0;
        if (thr_low && rc.channels[3] < ARM_RUDDER_DISARM_US) {
            if (!disarm_hold_start) disarm_hold_start = now | 1;
        } else {
            disarm_hold_start = 0;
        }
        if (disarm_hold_start && (now - disarm_hold_start > ARM_HOLD_MS)) {
            disarm_hold_start = 0;
            if (movingFast()) LOG_WARN("Disarm refused: moving (use DISARM FORCE)");
            else disarm("rudder");
        }
    }
}

// Level calibration: average the (trimmed) attitude for 2 s, add it to the trim.
struct LevelCal {
    bool active = false;
    uint32_t ticket = 0;
    int n = 0;
    double sr = 0, sp = 0, srr = 0, spp = 0;
};
static LevelCal level_cal;
static uint32_t gyro_cal_ticket = 0;
static AccelCal accel_cal;
static uint32_t accel_cal_ticket = 0;

static void processCommand(const Command &c, const IBUSData &rc, bool rc_lost) {
    const char *src = sourceName(c.source);
    CmdResult res = CmdResult::DENIED;
    bool disarmed_only = c.type == CmdType::CAL_GYRO || c.type == CmdType::CAL_LEVEL || c.type == CmdType::CAL_ACCEL ||
                         c.type == CmdType::CAL_BATT || c.type == CmdType::PARAMS_SAVE ||
                         c.type == CmdType::PARAMS_LOAD || c.type == CmdType::PARAMS_RESET;
    if (disarmed_only && g_armed) {
        LOG_WARN("Refused: disarm first (flash access stalls both cores)");
        g_commands.complete(c.ticket, CmdResult::DENIED);
        return;
    }

    switch (c.type) {
        case CmdType::SET_MODE:
            res = enterMode((FlightMode)c.arg, src) ? CmdResult::ACCEPTED : CmdResult::DENIED;
            break;
        case CmdType::ARM:
            res = (g_armed || tryArm(rc, rc_lost)) ? CmdResult::ACCEPTED : CmdResult::DENIED;
            break;
        case CmdType::DISARM:
            if (!g_armed) res = CmdResult::ACCEPTED;
            else if (c.arg != 1 && movingFast()) LOG_WARN("Disarm refused: moving (use DISARM FORCE)");
            else { disarm(src); res = CmdResult::ACCEPTED; }
            break;
        case CmdType::RTL_LAND:
            if (active_mode == RTL || enterMode(RTL, src)) {
                rtl_mode.requestLand();
                LOG_NOTICE("RTL: landing at home");
                res = CmdResult::ACCEPTED;
            }
            break;
        case CmdType::PARAMS_SAVE:
            if (params::save()) { LOG_INFO("Config saved to flash"); res = CmdResult::ACCEPTED; }
            else { LOG_ERR("Parameter save failed"); res = CmdResult::FAILED; }
            break;
        case CmdType::PARAMS_LOAD: {
            int n = params::begin();
            LOG_INFO(n > 0 ? "Config loaded from flash" : "No valid config in flash - defaults loaded");
            res = CmdResult::ACCEPTED;
            break;
        }
        case CmdType::PARAMS_RESET:
            params::resetToDefaults();
            LOG_INFO("Parameters reset to defaults (saved on next disarmed idle)");
            res = CmdResult::ACCEPTED;
            break;
        case CmdType::CAL_GYRO:
            if (g_gyro_cal != GCAL_IDLE || level_cal.active) { LOG_WARN("Calibration already running"); break; }
            if (!g_imu_present) { LOG_WARN("Gyro calibration: no IMU"); break; }
            LOG_INFO("Gyro calibration: keep the aircraft still (2 s)");
            gyro_cal_ticket = c.ticket;
            g_gyro_cal = GCAL_REQUESTED;
            return;  // completed later
        case CmdType::CAL_LEVEL:
            if (g_gyro_cal != GCAL_IDLE || level_cal.active) { LOG_WARN("Calibration already running"); break; }
            if (!g_imu_healthy) { LOG_WARN("Level calibration: IMU not healthy"); break; }
            LOG_INFO("Level calibration: hold the aircraft in level flight attitude (2 s)");
            level_cal = LevelCal();
            level_cal.active = true;
            level_cal.ticket = c.ticket;
            return;  // completed later
        case CmdType::CAL_ACCEL:
            if (g_gyro_cal != GCAL_IDLE || level_cal.active || accel_cal.state() == AccelCal::State::RUNNING) {
                LOG_WARN("Calibration already running");
                break;
            }
            if (!g_imu_present) { LOG_WARN("Accel calibration: no IMU"); break; }
            accel_cal.start((float)MED_FREQ_RATE_HZ, millis());
            accel_cal_ticket = c.ticket;
            LOG_INFO("Accel calibration: place the aircraft on each of its 6 sides (any order), hold each still ~3 s");
            return;  // completed later
        case CmdType::CAL_BATT: {
            float v = 0;
            withLock(battery_mutex, pdMS_TO_TICKS(5), [&] { v = battery.voltage(); });
            if (v < 1.0f || c.farg <= 0) { LOG_WARN("Battery calibration: no voltage reading"); break; }
            float mult = params::get(P_BATT_V_MULT) * c.farg / v;
            ParamSetResult r = params::set(P_BATT_V_MULT, mult, false);
            if (r == ParamSetResult::OK) {
                LOG_INFO("BATT_V_MULT = %.3f (read %.2f V, measured %.2f V)", mult, v, c.farg);
                res = CmdResult::ACCEPTED;
            } else {
                LOG_WARN("Battery calibration: BATT_V_MULT %.3f %s", mult, params::resultText(r));
            }
            break;
        }
        case CmdType::NONE:
            break;
    }
    g_commands.complete(c.ticket, res);
}

static void updateCalibrations() {
    int gc = g_gyro_cal.load();
    if (gc == GCAL_DONE_OK || gc == GCAL_DONE_FAIL) {
        if (gc == GCAL_DONE_OK) LOG_INFO("Gyro calibration done");
        else LOG_WARN("Gyro calibration failed: aircraft moved");
        g_commands.complete(gyro_cal_ticket, gc == GCAL_DONE_OK ? CmdResult::ACCEPTED : CmdResult::FAILED);
        g_gyro_cal = GCAL_IDLE;
    }

    if (accel_cal.state() == AccelCal::State::RUNNING) {
        float a[3];
        bool ok = withLock(attitude_mutex, pdMS_TO_TICKS(2), [&] { a[0] = g_accel_raw[0]; a[1] = g_accel_raw[1]; a[2] = g_accel_raw[2]; });
        int face = (ok && !g_armed) ? accel_cal.add(a[0], a[1], a[2], millis()) : -1;
        if (g_armed) accel_cal.cancel();
        if (face >= 0 && accel_cal.state() == AccelCal::State::RUNNING) {
            char left[48] = "";
            for (int f = 0; f < AccelCal::FACE_COUNT; f++) {
                if (!accel_cal.captured(f)) { strncat(left, " ", sizeof left - strlen(left) - 1); strncat(left, AccelCal::faceName(f), sizeof left - strlen(left) - 1); }
            }
            LOG_INFO("Accel cal: %s captured (%d/6), next:%s", AccelCal::faceName(face), accel_cal.capturedCount(), left);
        }
        AccelCal::State st = accel_cal.state();
        if (st == AccelCal::State::DONE) {
            const ParamId po[3] = {P_INS_ACCOFFS_X, P_INS_ACCOFFS_Y, P_INS_ACCOFFS_Z};
            const ParamId ps[3] = {P_INS_ACCSCAL_X, P_INS_ACCSCAL_Y, P_INS_ACCSCAL_Z};
            bool set_ok = true;
            for (int i = 0; i < 3; i++) {
                set_ok &= params::set(po[i], accel_cal.offset(i), false) == ParamSetResult::OK;
                set_ok &= params::set(ps[i], accel_cal.scale(i), false) == ParamSetResult::OK;
            }
            LOG_INFO("Accel cal done: offsets %.3f %.3f %.3f g, scales %.3f %.3f %.3f - put it level, wait ~10 s, then CAL LEVEL",
                     accel_cal.offset(0), accel_cal.offset(1), accel_cal.offset(2),
                     accel_cal.scale(0), accel_cal.scale(1), accel_cal.scale(2));
            g_commands.complete(accel_cal_ticket, set_ok ? CmdResult::ACCEPTED : CmdResult::FAILED);
            accel_cal.cancel();
        } else if (st == AccelCal::State::FAILED || (st == AccelCal::State::IDLE && accel_cal_ticket)) {
            LOG_WARN("Accel calibration failed: %s", st == AccelCal::State::FAILED ? accel_cal.failReason() : "armed");
            g_commands.complete(accel_cal_ticket, CmdResult::FAILED);
            accel_cal.cancel();
            accel_cal_ticket = 0;
        }
        if (st == AccelCal::State::DONE) accel_cal_ticket = 0;
    }

    if (!level_cal.active) return;
    if (g_armed) {
        level_cal.active = false;
        g_commands.complete(level_cal.ticket, CmdResult::DENIED);
        return;
    }
    AttitudeData a = {};
    withLock(attitude_mutex, pdMS_TO_TICKS(2), [&] { a = shared_data.attitude; });
    level_cal.sr += a.roll; level_cal.sp += a.pitch;
    level_cal.srr += a.roll * a.roll; level_cal.spp += a.pitch * a.pitch;
    if (++level_cal.n < MED_FREQ_RATE_HZ * 2) return;
    level_cal.active = false;
    double n = level_cal.n;
    double mr = level_cal.sr / n, mp = level_cal.sp / n;
    double sdr = sqrt(fmax(0.0, level_cal.srr / n - mr * mr)), sdp = sqrt(fmax(0.0, level_cal.spp / n - mp * mp));
    if (sdr > 0.01 || sdp > 0.01) {  // > ~0.6 deg wobble
        LOG_WARN("Level calibration failed: aircraft moved");
        g_commands.complete(level_cal.ticket, CmdResult::FAILED);
        return;
    }
    float tr = params::get(P_AHRS_TRIM_ROLL) + (float)mr, tp = params::get(P_AHRS_TRIM_PTCH) + (float)mp;
    if (params::set(P_AHRS_TRIM_ROLL, tr, false) != ParamSetResult::OK ||
        params::set(P_AHRS_TRIM_PTCH, tp, false) != ParamSetResult::OK) {
        LOG_WARN("Level calibration failed: more than 20 deg off - check board orientation");
        g_commands.complete(level_cal.ticket, CmdResult::FAILED);
        return;
    }
    LOG_INFO("Level trim: roll %.2f deg, pitch %.2f deg", tr * 57.2958f, tp * 57.2958f);
    g_commands.complete(level_cal.ticket, CmdResult::ACCEPTED);
}

void mediumFrequencyTask(void *parameter) {
    TickType_t last_wake_time = xTaskGetTickCount();
    const float dt = MED_FREQ_PERIOD_MS / 1000.0f;
    uint32_t rc_lost_since = 0;
    bool rc_lost_timing = false;
    bool rc_prev_lost = true, rc_ever_valid = false;
    uint32_t gps_last_valid_time = 0;
    bool gps_ever_valid = false;
    uint32_t last_mag_retry = 0;
    uint8_t baro_fail_count = 0;
    uint32_t params_seen = params::version();
    uint32_t params_saved = params_seen;
    uint32_t params_changed_at = 0;
    uint32_t mission_seen = g_mission_version, mission_saved = mission_seen, mission_changed_at = 0;
    bool imu_was_healthy = g_imu_healthy;
    uint32_t landed_since = 0;

    while (1) {
        uint32_t now = millis();

        // ---- Parameters: apply changes, persist them once disarmed ------------
        uint32_t pv = params::version();
        if (pv != params_seen) {
            params_seen = pv;
            params_changed_at = now;
            applyParams();
        }
        if (pv != params_saved && !g_armed && now - params_changed_at > 1000) {
            if (params::save()) params_saved = pv;
        }
        // ---- Mission: persist changes once disarmed -----------------------------
        uint32_t mv = g_mission_version;
        if (mv != mission_seen) {
            mission_seen = mv;
            mission_changed_at = now;
        }
        if (mv != mission_saved && !g_armed && now - mission_changed_at > 1000) {
            static Waypoint copy[MAX_WAYPOINTS];
            int n = 0;
            if (withLock(nav_mutex, pdMS_TO_TICKS(5), [&] {
                    n = navigation.getNumWaypoints();
                    for (int i = 0; i < n; i++) copy[i] = navigation.getWaypoint(i);
                })) {
                mission_saved = mv;  // also on failure: don't retry every cycle
                if (mission_store::save(copy, n)) LOG_INFO("Mission saved (%d waypoints)", n);
                else LOG_WARN("Mission save failed");
            }
        }

        // ---- RC input -------------------------------------------------------
        rc_input.update();
        IBUSData rc = rc_input.getData();
        if (rc_input.hasNewData()) {
            withLock(rc_mutex, pdMS_TO_TICKS(2), [&] { shared_data.rc_data = rc; });
        }
        bool rc_lost = rc_input.isFailsafe();
        // GCS joystick: only when enabled and the receiver has no link. Throttle low
        // whenever the joystick does not send a throttle axis.
        bool rc_from_gcs = false;
        if (rc_lost && params::getInt(P_RC_GCS_JOY) == 1 && g_joy_ms != 0 && now - g_joy_ms < JOY_TIMEOUT_MS) {
            auto ax = [](int16_t v, int lo) { return v == INT16_MAX ? 0 : (v < lo ? lo : (v > 1000 ? 1000 : v)); };
            rc.channels[0] = (uint16_t)(1500 + ax(g_joy_y, -1000) / 2);   // roll right +
            rc.channels[1] = (uint16_t)(1500 - ax(g_joy_x, -1000) / 2);   // stick forward = nose down
            rc.channels[2] = (uint16_t)(1000 + ax(g_joy_z, 0));           // throttle 0..1000
            rc.channels[3] = (uint16_t)(1500 + ax(g_joy_r, -1000) / 2);
            rc.failsafe = false;
            rc_lost = false;
            rc_from_gcs = true;
            withLock(rc_mutex, pdMS_TO_TICKS(2), [&] { shared_data.rc_data = rc; });
        }
        {
            static bool was_gcs = false;
            if (rc_from_gcs != was_gcs) {
                if (rc_from_gcs) LOG_NOTICE("GCS joystick in control (no RC link)");
                else LOG_NOTICE("GCS joystick released");
                was_gcs = rc_from_gcs;
            }
        }
        g_rc_lost = rc_lost;

        // Receiver failsafe check: the link must be seen to drop (frames stop, or throttle
        // goes below RC_FS_THROTTLE_US) at least once. A receiver set to "hold" never does,
        // and the FC could not detect a real link loss in flight.
        if (!rc_lost) rc_ever_valid = true;
        if (rc_lost && !rc_prev_lost && rc_ever_valid && !g_armed && params::getInt(P_RC_FS_VERIFIED) != 1) {
            params::set(P_RC_FS_VERIFIED, 1.0f, false);
            LOG_NOTICE("RC failsafe verified: receiver reports link loss");
        }
        rc_prev_lost = rc_lost;

        if (rc_lost) {
            if (!rc_lost_timing) {
                rc_lost_since = now;
                rc_lost_timing = true;
            }
            if (!g_rc_failsafe && now - rc_lost_since > RC_FAILSAFE_TIMEOUT_MS) {
                g_rc_failsafe = true;
                LOG_CRIT("RC FAILSAFE");
                if (g_armed) failsafeAction("RC failsafe");
            }
        } else {
            rc_lost_timing = false;
            if (g_rc_failsafe) {
                g_rc_failsafe = false;
                setFailsafeOverride(false);
                rc_switches.invalidate();  // pilot regains control via the mode switch
                LOG_NOTICE("RC restored");
            }
        }

        // ---- Arming (sticks) --------------------------------------------------
        handleArmingSticks(rc, rc_lost);

        // ---- Mode arbitration -----------------------------------------------
        // Priority: failsafe > IMU failure > RC switch change > commands (CLI/MAVLink).
        // The switch is edge-triggered, so commanded/auto modes stick until it moves.
        bool imu_ok = g_imu_healthy;
        if (imu_ok != imu_was_healthy) {
            if (!imu_ok) LOG_CRIT("IMU FAILURE (no fresh data for %d ms)", IMU_STALE_MS);
            else LOG_NOTICE("IMU recovered");
            imu_was_healthy = imu_ok;
        }
        if (!imu_ok && active_mode != MANUAL) {
            enterMode(MANUAL, "IMU failure");
        }
        if (!rc_lost && !g_rc_failsafe && !rc_from_gcs) {  // joystick: modes come from the GCS
            FlightMode sw = MANUAL;
            switch (rc_switches.update(rc.channels, &sw)) {
                case RcSwitches::Event::MODE: enterMode(sw, "RC switch"); break;
                case RcSwitches::Event::RTL_ON: if (active_mode != RTL) enterMode(RTL, "RTL switch"); break;
                case RcSwitches::Event::RTL_OFF: enterMode(sw, "RTL switch off"); break;
                case RcSwitches::Event::NONE: break;
            }
        }
        Command cmd;
        for (int i = 0; i < 4 && g_commands.take(cmd); i++) processCommand(cmd, rc, rc_lost);
        updateCalibrations();

        // ---- GPS --------------------------------------------------------------
        gps.update();
        {
            static GpsLinkState last_link = GpsLinkState::DETECT;
            GpsLinkState link = gps.linkState();
            if (link != last_link && link == GpsLinkState::RUNNING) {
                LOG_INFO("GPS: %lu baud%s", (unsigned long)gps.baud(),
                         gps.configAcked() ? ", u-blox configured" :
                         (params::getInt(P_GPS_TYPE) == GPS_TYPE_UBLOX ? ", no UBX ACK (module rate unchanged)" : ""));
            } else if (link != last_link && last_link == GpsLinkState::RUNNING) {
                LOG_WARN("GPS: no data, searching baud rates");
            }
            last_link = link;
            g_gps_link = (uint8_t)link;
            g_gps_baud = gps.baud();
            g_gps_rate_x10 = (uint16_t)(gps.measuredRateHz() * 10.0f + 0.5f);
            g_gps_cfg_ok = gps.configAcked();
        }
        if (gps.hasNewData()) {
            GPSData g = gps.getData();
            bool valid = g.fix_valid && g.satellites >= 4;
            g_gps_valid = valid;
            if (valid) {
                gps_last_valid_time = now;
                gps_ever_valid = true;
                static uint32_t last_wind_ms = 0;
                if (g_armed) {
                    wind_est.update(g.ground_speed, g.course, last_wind_ms ? (now - last_wind_ms) * 1e-3f : 0.0f);
                    last_wind_ms = now;
                } else {
                    last_wind_ms = 0;
                    wind_est.clearSpeedRate();
                }
                g_ahrs_speed = wind_est.airspeedOr(g.ground_speed);
                g_ahrs_dvdt = wind_est.speedRate();
            }
            withLock(nav_mutex, pdMS_TO_TICKS(2), [&] {
                navigation.setGPSData(g);
                // Home from the first good fix of this boot (re-set at arming).
                // Never restored from flash: that would RTL to a previous field.
                if (valid && !g_home_set && !g_armed && g.satellites >= GPS_HOME_MIN_SATS) {
                    navigation.setHome(g.latitude, g.longitude, 0.0f);
                    g_home_alt_msl = g.altitude;
                    g_home_set = true;
                    LOG_INFO("Home set: %.7f %.7f", g.latitude, g.longitude);
                }
            });
        }

        if (now - gps_last_valid_time > GPS_FAILSAFE_TIMEOUT_MS) {
            g_gps_valid = false;
            // No speed measurement: last airspeed estimate, else cruise speed, while armed
            g_ahrs_speed = g_armed ? wind_est.airspeedOr(NAV_CRUISE_SPEED_MS) : 0.0f;
            g_ahrs_dvdt = 0.0f;
            wind_est.clearSpeedRate();
            if (!g_gps_failsafe) {
                g_gps_failsafe = true;
                if (gps_ever_valid) LOG_CRIT("GPS FAILSAFE");
                if (isNavMode(active_mode)) {
                    enterMode(FBWA, "GPS failsafe");
                    if (g_rc_failsafe) setFailsafeOverride(true);
                    else rc_switches.invalidate();
                }
            }
        } else if (g_gps_valid) {
            g_gps_failsafe = false;
        }

        // ---- Barometer ---------------------------------------------------------
        if (baro.isInitialized()) {
            bool ok = false;
            withLock(i2c_mutex, pdMS_TO_TICKS(2), [&] { ok = baro.read(); });
            if (ok) {
                baro_fail_count = 0;
                g_baro_healthy = true;
                float alt = baro.getAltitude(), vs = baro.getVerticalSpeed();
                withLock(nav_mutex, pdMS_TO_TICKS(2), [&] {
                    navigation.setBaroAltitude(alt);
                    navigation.setVerticalSpeed(vs);
                });
            } else if (baro_fail_count < 255 && ++baro_fail_count > 25) {
                g_baro_healthy = false;
            }
        }

        // ---- Battery -----------------------------------------------------------
        {
            float av = readAdcVolts(PIN_BATT_VOLTAGE), ai = readAdcVolts(PIN_BATT_CURRENT);
            BatteryState bs = batt_state;
            float cell = 0;
            withLock(battery_mutex, pdMS_TO_TICKS(2), [&] {
                battery.update(av, ai, dt, g_armed);
                bs = battery.state();
                cell = battery.cellVoltage();
            });
            if (bs != batt_state) {
                if (bs == BatteryState::BATT_LOW) {
                    LOG_CRIT("BATTERY LOW (%.2f V/cell)", cell);
                    if (g_armed && params::getInt(P_BATT_FS_LOW_ACT) == 1) batteryAction("battery low", false);
                } else if (bs == BatteryState::BATT_CRITICAL) {
                    LOG_CRIT("BATTERY CRITICAL (%.2f V/cell): land", cell);
                    if (g_armed && params::getInt(P_BATT_FS_CRT_ACT) == 1) batteryAction("battery critical", true);
                }
                batt_state = bs;
            }
            // New pack while disarmed: re-arm the latches.
            if (!g_armed && (bs == BatteryState::BATT_LOW || bs == BatteryState::BATT_CRITICAL) && cell > params::get(P_BATT_LOW_CELL) + 0.1f) {
                withLock(battery_mutex, pdMS_TO_TICKS(2), [&] { battery.resetLatches(); });
            }
        }

        // ---- Navigation --------------------------------------------------------
        if (isNavMode(active_mode)) {
            float roll = 0.0f, alt = 0.0f, vs = 0.0f, target_alt = 0.0f, gs = 0.0f;
            bool got = false, complete = false, flare = false;
            withLock(nav_mutex, pdMS_TO_TICKS(2), [&] {
                GPSData g = navigation.getGPSData();
                alt = navigation.getBaroAltitude();
                vs = navigation.getVerticalSpeed();
                gs = g.ground_speed;
                switch (active_mode) {
                    case RTL:
                        rtl_mode.update(g, alt, g.ground_speed, g.course, dt);
                        roll = rtl_mode.getDesiredRoll();
                        target_alt = rtl_mode.getTargetAltitude();
                        flare = rtl_mode.isFlaring();
                        break;
                    case AUTO:
                        auto_mode.setWind(wind_est.usableForNav(), wind_est.windN(), wind_est.windE(), wind_est.airspeed());
                        auto_mode.update(g, alt, g.ground_speed, g.course, dt);
                        roll = auto_mode.getDesiredRoll();
                        target_alt = auto_mode.getTargetAltitude();
                        complete = auto_mode.isMissionComplete();
                        break;
                    case LOITER:
                        loiter_mode.update(g, g.ground_speed, g.course);
                        roll = loiter_mode.getDesiredRoll();
                        target_alt = loiter_mode.getTargetAltitude();
                        break;
                    default:
                        break;
                }
                got = true;
            });
            g_target_alt = target_alt;
            g_rtl_state = (uint8_t)rtl_mode.getState();

            if (complete) {
                LOG_INFO("AUTO: mission complete");
                if (!enterMode(RTL, "mission complete")) enterMode(LOITER, "mission complete");
            } else if (got && flare) {
                // Final glide: motor off, wings level, slight nose up. Disarm once stopped.
                withLock(control_mutex, pdMS_TO_TICKS(2), [&] {
                    flight_control.setNavOutputs(0.0f, rtl_mode.getFlarePitch(), 0.0f);
                });
                bool stopped = alt < 1.5f && (!g_gps_valid || gs < 2.0f);
                if (!stopped) landed_since = 0;
                else if (!landed_since) landed_since = now | 1;
                else if (g_armed && now - landed_since > 3000) disarm("landed");
            } else if (got) {
                alt_ctrl.update(target_alt, alt, vs, dt);
                float pitch = alt_ctrl.getDesiredPitch();
                float thr = alt_ctrl.getDesiredThrottle();
                withLock(control_mutex, pdMS_TO_TICKS(2), [&] {
                    flight_control.setNavOutputs(roll, pitch, thr);
                });
            }
        }

        // ---- Magnetometer recovery (disarmed only: configure() blocks the bus) --
        if (params::getInt(P_AHRS_USE_MAG) == 1 && !g_mag_healthy && !g_armed && now - last_mag_retry > 1000) {
            last_mag_retry = now;
            bool ok = false;
            withLock(i2c_mutex, pdMS_TO_TICKS(5), [&] { ok = mag.detectDevice() && mag.configure(); });
            if (ok) {
                g_mag_healthy = true;
                LOG_INFO("Magnetometer re-initialized");
            }
        }

        vTaskDelayUntil(&last_wake_time, pdMS_TO_TICKS(MED_FREQ_PERIOD_MS));
    }
}

// ---------------------------------------------------------------------------
// Link task: MAVLink + text console. The only task that writes to Serial.
// ---------------------------------------------------------------------------
class SerialLinkPort : public LinkPort {
public:
    int available() override { return Serial.available(); }
    int read() override { return Serial.read(); }
    size_t write(const uint8_t *data, size_t n) override { return Serial.write(data, n); }
};
static SerialLinkPort serial_port;

void linkTask(void *parameter) {
    TickType_t last_wake_time = xTaskGetTickCount();
    log_set_direct(false);
    while (1) {
        mav_link.update(millis());
        vTaskDelayUntil(&last_wake_time, pdMS_TO_TICKS(LINK_PERIOD_MS));
    }
}

// ---------------------------------------------------------------------------
// Vehicle interface for the link / CLI (see system/vehicle.h)
// ---------------------------------------------------------------------------
namespace vehicle {

void snapshot(VehicleSnapshot &v) {
    memset(&v, 0, sizeof(v));
    v.time_ms = millis();
    withLock(attitude_mutex, pdMS_TO_TICKS(2), [&] {
        v.roll = shared_data.attitude.roll;
        v.pitch = shared_data.attitude.pitch;
        v.yaw = shared_data.attitude.yaw;
        v.roll_rate = shared_data.rates[0];
        v.pitch_rate = shared_data.rates[1];
        v.yaw_rate = shared_data.rates[2];
    });
    withLock(control_mutex, pdMS_TO_TICKS(2), [&] {
        v.mode = shared_data.current_mode;
        v.out_aileron = shared_data.control_output.aileron;
        v.out_elevator = shared_data.control_output.elevator;
        v.out_throttle = shared_data.control_output.throttle;
        v.out_rudder = shared_data.control_output.rudder;
    });
    withLock(rc_mutex, pdMS_TO_TICKS(2), [&] {
        for (int i = 0; i < 8; i++) v.rc[i] = shared_data.rc_data.channels[i];
    });
    withLock(nav_mutex, pdMS_TO_TICKS(2), [&] {
        v.gps = navigation.getGPSData();
        v.home = navigation.getHome();
        v.alt_rel = navigation.getBaroAltitude();
        v.climb_rate = navigation.getVerticalSpeed();
        v.wp_current = navigation.getCurrentIndex();
        v.wp_count = navigation.getNumWaypoints();
    });
    withLock(battery_mutex, pdMS_TO_TICKS(2), [&] {
        v.batt_v = battery.voltage();
        v.batt_a = battery.current();
        v.batt_mah = battery.consumedMah();
        v.batt_remaining = (int8_t)battery.remainingPercent();
        v.batt_state = (uint8_t)battery.state();
        v.batt_cells = (uint8_t)battery.cells();
        v.batt_has_current = battery.hasCurrent();
    });
    v.armed = g_armed;
    v.home_alt_msl = g_home_alt_msl;
    v.gps_valid = g_gps_valid;
    v.gps_failsafe = g_gps_failsafe;
    v.gps_link_state = g_gps_link;
    v.gps_baud = g_gps_baud;
    v.gps_rate_hz = g_gps_rate_x10 * 0.1f;
    v.gps_cfg_ok = g_gps_cfg_ok;
    v.target_alt = g_target_alt;
    v.rc_lost = g_rc_lost;
    v.rc_failsafe = g_rc_failsafe;
    v.imu_ok = g_imu_healthy;
    v.mag_ok = g_mag_healthy && params::getInt(P_AHRS_USE_MAG) == 1;
    v.baro_ok = g_baro_healthy;
    v.gyro_calibrated = g_gyro_calibrated;
    v.rc_fs_verified = params::getInt(P_RC_FS_VERIFIED) == 1;
    v.rtl_state = g_rtl_state;
}

int missionCount() {
    int n = 0;
    withLock(nav_mutex, pdMS_TO_TICKS(5), [&] { n = navigation.getNumWaypoints(); });
    return n;
}

bool missionGet(int index, Waypoint &out) {
    bool ok = false;
    withLock(nav_mutex, pdMS_TO_TICKS(5), [&] {
        if (index >= 0 && index < navigation.getNumWaypoints()) {
            out = navigation.getWaypoint(index);
            ok = true;
        }
    });
    return ok;
}

bool missionReplace(const Waypoint *wps, int n, const char **why) {
    if (g_mode == AUTO) { *why = "switch out of AUTO first"; return false; }
    if (n < 0 || n > MAX_WAYPOINTS) { *why = "too many waypoints"; return false; }
    bool ok = true;
    if (!withLock(nav_mutex, pdMS_TO_TICKS(10), [&] {
            navigation.clearWaypoints();
            for (int i = 0; i < n && ok; i++) ok = navigation.addWaypoint(wps[i].latitude, wps[i].longitude, wps[i].altitude);
            if (!ok) navigation.clearWaypoints();
        })) {
        *why = "busy";
        return false;
    }
    g_mission_version++;
    if (!ok) *why = "invalid waypoint";
    return ok;
}

bool missionSetCurrent(int index) {
    bool ok = false;
    withLock(nav_mutex, pdMS_TO_TICKS(5), [&] { ok = index >= 0 && navigation.setCurrentIndex((uint8_t)index); });
    return ok;
}

void manualControl(int16_t x, int16_t y, int16_t z, int16_t r, uint16_t buttons) {
    (void)buttons;
    g_joy_x = x; g_joy_y = y; g_joy_z = z; g_joy_r = r;
    uint32_t t = millis();
    g_joy_ms = t ? t : 1;
}

void reboot() {
#ifdef ARDUINO
    delay(100);
    ESP.restart();
#endif
}

}  // namespace vehicle

// ---------------------------------------------------------------------------
void setup() {
    // Outputs first: servos neutral, throttle at minimum, as early as possible.
    pwm_output.begin();
    ServoConfig aileron_config  = {SERVO_AILERON_PIN,  LEDC_CHANNEL_0, PWM_MIN_US, PWM_MAX_US, -1.0f, 1.0f};
    ServoConfig elevator_config = {SERVO_ELEVATOR_PIN, LEDC_CHANNEL_1, PWM_MIN_US, PWM_MAX_US, -1.0f, 1.0f};
    ServoConfig throttle_config = {SERVO_THROTTLE_PIN, LEDC_CHANNEL_2, PWM_MIN_US, PWM_MAX_US, 0.0f, 1.0f};
    ServoConfig rudder_config   = {PIN_SERVO_RUDDER,   LEDC_CHANNEL_3, PWM_MIN_US, PWM_MAX_US, -1.0f, 1.0f};
    pwm_output.configureServo(aileron_config);
    pwm_output.configureServo(elevator_config);
    pwm_output.configureServo(throttle_config);
    pwm_output.configureServo(rudder_config);
    pwm_output.writeServo(LEDC_CHANNEL_0, 0.0f);
    pwm_output.writeServo(LEDC_CHANNEL_1, 0.0f);
    pwm_output.writeServo(LEDC_CHANNEL_2, 0.0f);
    pwm_output.writeServo(LEDC_CHANNEL_3, 0.0f);

    // Console / MAVLink port. The flight build moves UART0 from the USB bridge (GPIO1/3)
    // to the companion-computer header; the ROM bootloader still flashes over USB.
#ifdef ARDUINO
    Serial.setRxBufferSize(2048);
#endif
#if OW_LINK_UART0_REMAP
    Serial.begin(OW_LINK_BAUD, SERIAL_8N1, PIN_LINK_RX, PIN_LINK_TX);
#else
    Serial.begin(OW_LINK_BAUD);
#endif
    log_init();
    log_set_direct(true);

    delay(1000);
    LOG_INFO("OpenWing flight controller (%s) initializing", BOARD_NAME);

    pinMode(PIN_LED_STATUS, OUTPUT);
    blinkLED(3, 100);

    attitude_mutex = xSemaphoreCreateMutex();
    rc_mutex = xSemaphoreCreateMutex();
    control_mutex = xSemaphoreCreateMutex();
    nav_mutex = xSemaphoreCreateMutex();
    i2c_mutex = xSemaphoreCreateMutex();
    battery_mutex = xSemaphoreCreateMutex();
    if (!attitude_mutex || !rc_mutex || !control_mutex || !nav_mutex || !i2c_mutex || !battery_mutex) {
        LOG_CRIT("ERROR: Mutex creation failed!");
        while (1) blinkLED(1, 50);
    }
    g_commands.begin();

    int restored = params::begin();
    LOG_INFO("Parameters: %d restored from flash, %d total", restored, params::count());
    {
        static Waypoint wps[MAX_WAYPOINTS];
        int n = mission_store::load(wps, MAX_WAYPOINTS);
        for (int i = 0; i < n; i++) navigation.addWaypoint(wps[i].latitude, wps[i].longitude, wps[i].altitude);
        if (n > 0) LOG_INFO("Mission: %d waypoints restored from flash (check them before AUTO)", n);
    }

    i2c_bus::begin(I2C_SDA_PIN, I2C_SCL_PIN, I2C_FREQ, I2C_TIMEOUT_MS);

    if (!imu.begin()) {
        LOG_ERR("ERROR: IMU init failed - MANUAL only");
    } else if (!imu.configure(HIGH_FREQ_RATE_HZ)) {
        LOG_ERR("ERROR: IMU config failed - MANUAL only");
    } else {
        g_imu_present = true;
        LOG_INFO("IMU (WHO_AM_I 0x%02X) at %d Hz. Calibrating gyro - keep the aircraft still...",
                 imu.whoAmI(), HIGH_FREQ_RATE_HZ);
        if (imu.calibrateGyro(GYRO_CAL_SAMPLES, GYRO_CAL_MAX_STD_DPS, GYRO_CAL_RETRIES)) {
            g_gyro_calibrated = true;
            g_imu_healthy = true;
            g_imu_last_fresh_ms = millis();
        } else {
            LOG_ERR("Gyro not calibrated: arming refused until CAL GYRO succeeds");
        }
    }

    if (params::getInt(P_AHRS_USE_MAG) == 1) {
        if (mag.begin()) {
            g_mag_healthy = true;
            LOG_INFO("Magnetometer initialized (fused in AHRS)");
        } else {
            LOG_WARN("WARNING: Magnetometer init failed");
        }
    }

    ahrs.reset();

    flight_control.begin();
    applyParams();

    if (baro.begin()) {
        g_baro_healthy = true;
        LOG_INFO("BMP280 barometer initialized (altitude zeroed here, re-zeroed at arming)");
    } else {
        LOG_WARN("WARNING: BMP280 init failed - nav modes unavailable");
    }

    if (gps.begin((uint8_t)params::getInt(P_GPS_TYPE), (uint8_t)params::getInt(P_GPS_RATE_HZ))) {
        LOG_INFO("GPS port open (baud detection%s)", params::getInt(P_GPS_TYPE) == GPS_TYPE_UBLOX ? ", u-blox config" : "");
    } else {
        LOG_WARN("WARNING: GPS init failed");
    }

    if (!rc_input.begin()) {
        LOG_CRIT("ERROR: IBUS init failed!");
        while (1) {
            blinkLED(3, 200);
            delay(1000);
        }
    }

    shared_data.rc_data = rc_input.getData();  // throttle low + failsafe until real frames
    shared_data.current_mode = MANUAL;
    shared_data.control_output = flight_control.getOutput();
    auto_mode.setNavigation(&navigation);

#if OW_WIFI
    if (params::getInt(P_WIFI_ENABLE) == 1) {
        web_server.begin(&shared_data.attitude, &flight_control, &shared_data.current_mode, control_mutex, attitude_mutex);
        web_server.start();
    }
#endif

#if OW_LINK_MAVLINK_ONLY
    const bool mavlink_only = true;
#else
    const bool mavlink_only = false;
#endif
    mav_link.begin(&serial_port, (uint8_t)params::getInt(P_SYSID_THISMAV), mavlink_only);

    // Wi-Fi runs on core 0, so the control loop gets core 1 to itself (above loopTask).
    xTaskCreatePinnedToCore(highFrequencyTask, "HighFreq", 4096, NULL, 5, &high_freq_task_handle, 1);
    xTaskCreatePinnedToCore(mediumFrequencyTask, "MedFreq", 6144, NULL, 3, &med_freq_task_handle, 0);
    xTaskCreatePinnedToCore(linkTask, "Link", 8192, NULL, 2, &link_task_handle, 0);

    LOG_INFO("Flight Controller Ready - DISARMED. Control %d Hz (core 1), nav 50 Hz, link %s %d baud",
             HIGH_FREQ_RATE_HZ, mavlink_only ? "MAVLink" : "text/MAVLink", OW_LINK_BAUD);
    LOG_INFO("Arm: throttle low + rudder right for 2 s, or ARM (CLI / MAVLink). Type HELP");

    blinkLED(5, 50);
}

void loop() {
#if OW_WIFI
    // The 2.4 GHz AP must not run next to the RC receiver in flight: off for good once armed.
    if (g_armed && web_server.isRunning()) web_server.stop();
    web_server.handleClient();
#endif
    vTaskDelay(pdMS_TO_TICKS(10));
}
