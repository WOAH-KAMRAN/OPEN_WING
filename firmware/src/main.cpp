#include <Arduino.h>
#include <string.h>
#include <atomic>
#include <freertos/FreeRTOS.h>
#include <freertos/task.h>
#include <Wire.h>

#include "config/config.h"
#include "config/pins.h"
#include "sensors/mpu6050.h"
#include "sensors/magnetometer.h"
#include "sensors/gps.h"
#include "sensors/barometer.h"
#include "ahrs/madgwick.h"
#include "ahrs/body_frame.h"
#include "control/flight_control.h"
#include "control/altitude_controller.h"
#include "io/ibus.h"
#include "io/pwm.h"
#include "telemetry/telemetry.h"
#include "navigation/navigation.h"
#include "navigation/rtl.h"
#include "navigation/auto_mode.h"
#include "navigation/loiter.h"
#include "storage/flash_manager.h"
#include "io/webserver.h"

/*
 * Concurrency model
 * -----------------
 *  attitude_mutex : shared_data.attitude
 *  rc_mutex       : shared_data.rc_data
 *  control_mutex  : flight_control, shared_data.control_output, shared_data.current_mode
 *  nav_mutex      : navigation (GPS, baro altitude, waypoints, home)
 *  i2c_mutex      : the Wire bus (IMU, magnetometer, barometer)
 *
 *  RULE: never hold more than one of these at a time (no lock ordering = no deadlock).
 *
 *  Status flags are std::atomic and need no lock.
 *  Mode changes, arming and failsafe decisions are made ONLY by the medium task.
 *  Other tasks (CLI) post requests via g_mode_request / g_arm_request.
 *  The nav mode objects and alt_ctrl are owned by the medium task.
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
Telemetry telemetry;          // low task only
Navigation navigation;        // nav_mutex
FlashManager flash_manager;
WebServerHandler web_server;

// Navigation modes: medium task only
RTLMode rtl_mode;
AutoMode auto_mode;
LoiterMode loiter_mode;
AltitudeController alt_ctrl;

TaskHandle_t high_freq_task_handle;
TaskHandle_t med_freq_task_handle;
TaskHandle_t low_freq_task_handle;

struct SharedData {
    AttitudeData attitude;
    IBUSData rc_data;
    ControlOutput control_output;
    FlightMode current_mode;
} shared_data;

SemaphoreHandle_t attitude_mutex;
SemaphoreHandle_t rc_mutex;
SemaphoreHandle_t control_mutex;
SemaphoreHandle_t nav_mutex;
SemaphoreHandle_t i2c_mutex;

std::atomic<bool> g_imu_present{false};   // init succeeded at boot
std::atomic<bool> g_imu_healthy{false};
std::atomic<bool> g_mag_healthy{false};
std::atomic<bool> g_baro_healthy{false};
std::atomic<bool> g_armed{false};
std::atomic<bool> g_rc_lost{true};        // raw link state
std::atomic<bool> g_rc_failsafe{false};   // link lost > RC_FAILSAFE_TIMEOUT_MS
std::atomic<bool> g_gps_valid{false};
std::atomic<bool> g_gps_failsafe{false};
std::atomic<bool> g_home_set{false};
std::atomic<float> g_ground_speed{0.0f};  // m/s, for AHRS centripetal compensation
std::atomic<int>  g_mode_request{-1};     // FlightMode posted by CLI
std::atomic<int>  g_arm_request{-1};      // 1 = arm, 0 = disarm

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

// ---------------------------------------------------------------------------
// Serial CLI (runs in the low-frequency task)
// ---------------------------------------------------------------------------
static void printGains() {
    float g[4][3];
    withLock(control_mutex, pdMS_TO_TICKS(20), [&] {
        const PID *p[4] = {&flight_control.getRollRatePID(), &flight_control.getPitchRatePID(),
                           &flight_control.getRollAnglePID(), &flight_control.getPitchAnglePID()};
        for (int i = 0; i < 4; i++) {
            g[i][0] = p[i]->getKp(); g[i][1] = p[i]->getKi(); g[i][2] = p[i]->getKd();
        }
    });
    const char *names[4] = {"RollRate ", "PitchRate", "RollAngle", "PitchAngle"};
    for (int i = 0; i < 4; i++) {
        Serial.printf("%s Kp=%.4f Ki=%.4f Kd=%.4f\n", names[i], g[i][0], g[i][1], g[i][2]);
    }
}

static void handleCommand(char *line) {
    char cmd[16] = {0}, arg1[32] = {0};
    double d1 = 0, d2 = 0, d3 = 0;
    int parsed = sscanf(line, "%15s %31s %lf %lf %lf", cmd, arg1, &d1, &d2, &d3);
    for (char *p = cmd; *p; p++) *p = toupper(*p);
    for (char *p = arg1; *p; p++) *p = toupper(*p);

    if (strcmp(cmd, "SET") == 0) {
        if (parsed != 5) {
            Serial.println("Usage: SET <ROLL_RATE|PITCH_RATE|ROLL_ANGLE|PITCH_ANGLE> <KP> <KI> <KD>");
            return;
        }
        float kp = d1, ki = d2, kd = d3;
        bool known = true;
        withLock(control_mutex, pdMS_TO_TICKS(20), [&] {
            if (strcmp(arg1, "ROLL_RATE") == 0) flight_control.setRollRateGains(kp, ki, kd);
            else if (strcmp(arg1, "PITCH_RATE") == 0) flight_control.setPitchRateGains(kp, ki, kd);
            else if (strcmp(arg1, "ROLL_ANGLE") == 0) flight_control.setRollAngleGains(kp, ki, kd);
            else if (strcmp(arg1, "PITCH_ANGLE") == 0) flight_control.setPitchAngleGains(kp, ki, kd);
            else known = false;
        });
        if (known) Serial.printf("SET %s: %.4f %.4f %.4f\n", arg1, kp, ki, kd);
        else Serial.printf("Unknown axis: %s\n", arg1);
    }
    else if (strcmp(cmd, "GET") == 0) {
        printGains();
    }
    else if (strcmp(cmd, "SAVE") == 0 || strcmp(cmd, "LOAD") == 0 || strcmp(cmd, "RESET") == 0) {
        if (g_armed) {
            Serial.println("Refused: disarm first (flash access stalls both cores)");
            return;
        }
        bool ok = true;
        withLock(control_mutex, pdMS_TO_TICKS(100), [&] {
            if (cmd[0] == 'S') { flight_control.saveToFlash(flash_manager); }
            else if (cmd[0] == 'L') { ok = flash_manager.load(); flight_control.loadFromFlash(flash_manager); }
            else { flight_control.resetGainsToDefaults(); }
        });
        if (cmd[0] == 'S') Serial.println("Config saved to flash");
        else if (cmd[0] == 'L') Serial.println(ok ? "Config loaded from flash" : "No valid config in flash - defaults loaded");
        else Serial.println("Gains reset to factory defaults (not saved)");
    }
    else if (strcmp(cmd, "RTL") == 0)       { g_mode_request = RTL; }
    else if (strcmp(cmd, "AUTO") == 0)      { g_mode_request = AUTO; }
    else if (strcmp(cmd, "LOITER") == 0)    { g_mode_request = LOITER; }
    else if (strcmp(cmd, "FBWA") == 0)      { g_mode_request = FBWA; }
    else if (strcmp(cmd, "STABILIZE") == 0) { g_mode_request = STABILIZE; }
    else if (strcmp(cmd, "MANUAL") == 0)    { g_mode_request = MANUAL; }
    else if (strcmp(cmd, "ARM") == 0)       { g_arm_request = 1; }
    else if (strcmp(cmd, "DISARM") == 0)    { g_arm_request = 0; }
    else if (strcmp(cmd, "WP") == 0) {
        if (strcmp(arg1, "ADD") == 0 && parsed == 5) {
            bool ok = false;
            withLock(nav_mutex, pdMS_TO_TICKS(20), [&] { ok = navigation.addWaypoint(d1, d2, (float)d3); });
            if (ok) Serial.printf("Waypoint added: %.7f %.7f %.1fm (above home)\n", d1, d2, d3);
            else Serial.println("Waypoint rejected (list full or invalid lat/lon)");
        }
        else if (strcmp(arg1, "LIST") == 0) {
            Waypoint wps[MAX_WAYPOINTS];
            uint8_t n = 0, cur = 0;
            withLock(nav_mutex, pdMS_TO_TICKS(20), [&] {
                n = navigation.getNumWaypoints();
                cur = navigation.getCurrentIndex();
                for (uint8_t i = 0; i < n; i++) wps[i] = navigation.getWaypoint(i);
            });
            Serial.printf("Waypoints: %d (current: %d)\n", n, cur);
            for (uint8_t i = 0; i < n; i++) {
                Serial.printf("  %c%d: %.7f %.7f %.1fm\n", i == cur ? '>' : ' ', i,
                              wps[i].latitude, wps[i].longitude, wps[i].altitude);
            }
        }
        else if (strcmp(arg1, "CLEAR") == 0) {
            withLock(nav_mutex, pdMS_TO_TICKS(20), [&] { navigation.clearWaypoints(); });
            Serial.println("Waypoints cleared");
        }
        else {
            Serial.println("Usage: WP ADD <lat> <lon> <alt_above_home> | WP LIST | WP CLEAR");
        }
    }
    else if (strcmp(cmd, "GPS") == 0) {
        GPSData g = {};
        HomePosition h = {};
        withLock(nav_mutex, pdMS_TO_TICKS(20), [&] { g = navigation.getGPSData(); h = navigation.getHome(); });
        Serial.printf("GPS: valid=%d q=%d sats=%d lat=%.7f lon=%.7f alt=%.1fm spd=%.1fm/s crs=%.1f\n",
                      g.fix_valid, g.fix_quality, g.satellites, g.latitude, g.longitude,
                      g.altitude, g.ground_speed, g.course);
        Serial.printf("Home: set=%d %.7f %.7f\n", h.set, h.latitude, h.longitude);
    }
    else if (strcmp(cmd, "BARO") == 0) {
        float alt = 0, vs = 0;
        withLock(nav_mutex, pdMS_TO_TICKS(20), [&] { alt = navigation.getBaroAltitude(); vs = navigation.getVerticalSpeed(); });
        Serial.printf("Baro: alt=%.2fm (above arming point) vspeed=%.2fm/s healthy=%s\n",
                      alt, vs, g_baro_healthy ? "yes" : "no");
    }
    else if (strcmp(cmd, "STATUS") == 0 || strcmp(cmd, "FAILSAFE") == 0) {
        Serial.printf("armed=%d rc_lost=%d rc_fs=%d gps_valid=%d gps_fs=%d home=%d imu=%d mag=%d baro=%d\n",
                      (int)g_armed, (int)g_rc_lost, (int)g_rc_failsafe, (int)g_gps_valid,
                      (int)g_gps_failsafe, (int)g_home_set, (int)g_imu_healthy,
                      (int)g_mag_healthy, (int)g_baro_healthy);
    }
    else if (strcmp(cmd, "HELP") == 0) {
        Serial.println("--- Serial CLI Commands ---");
        Serial.println("SET <AXIS> <KP> <KI> <KD>  Set PID gains (axis required)");
        Serial.println("GET                        Print PID gains");
        Serial.println("SAVE / LOAD / RESET        Config management (disarmed only)");
        Serial.println("ARM / DISARM               Arm (throttle low, RC + IMU OK) / disarm");
        Serial.println("RTL / AUTO / LOITER / FBWA / STABILIZE / MANUAL  Mode request");
        Serial.println("WP ADD <lat> <lon> <alt>   Add waypoint (alt metres above home)");
        Serial.println("WP LIST / WP CLEAR         Waypoint management");
        Serial.println("GPS / BARO / STATUS        Sensor and failsafe status");
    }
    else {
        Serial.printf("Unknown: %s (type HELP)\n", cmd);
    }
}

void processSerialCommands() {
    static char line[96];
    static uint8_t pos = 0;

    while (Serial.available() > 0) {
        char c = Serial.read();
        if (c == '\n' || c == '\r') {
            line[pos] = '\0';
            if (pos > 0) handleCommand(line);
            pos = 0;
        } else if (pos < sizeof(line) - 1) {
            line[pos++] = c;
        }
    }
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
    uint16_t imu_fail_count = 0;
    uint8_t mag_div = 0;
    uint8_t mag_fail_count = 0;
    const uint16_t IMU_FAIL_LIMIT = HIGH_FREQ_RATE_HZ / 10;  // 100 ms

    Serial.printf("High frequency task started (%d Hz)\n", HIGH_FREQ_RATE_HZ);

    while (1) {
        uint32_t now = micros();
        float dt = clampf((now - last_us) * 1e-6f, 0.0005f, 0.02f);
        last_us = now;

        bool imu_ok = false, mag_read = false, mag_ok = false;
        if (g_imu_present) {
            withLock(i2c_mutex, pdMS_TO_TICKS(1), [&] {
                imu_ok = imu.readScaled(imu_data);
                if (imu_ok && g_mag_healthy && ++mag_div >= 5) {  // mag at 100 Hz
                    mag_div = 0;
                    mag_read = true;
                    mag_ok = mag.readScaled(mag_data);
                }
            });
        }

        if (mag_read) {
            if (mag_ok) mag_fail_count = 0;
            else if (++mag_fail_count >= MAG_FAIL_THRESHOLD) g_mag_healthy = false;
        }

        if (imu_ok) {
            imu_fail_count = 0;
            g_imu_healthy = true;
            MPU6050Data a = imu_data;
            removeCentripetal(a, g_ground_speed);
            if (g_mag_healthy) {
                ahrs.update(a.gyro_x, a.gyro_y, a.gyro_z,
                            a.accel_x, a.accel_y, a.accel_z,
                            mag_data.mag_x, mag_data.mag_y, mag_data.mag_z,
                            a.timestamp);
            } else {
                ahrs.updateIMU(a.gyro_x, a.gyro_y, a.gyro_z,
                               a.accel_x, a.accel_y, a.accel_z,
                               a.timestamp);
            }
        } else if (g_imu_present && imu_fail_count < 0xFFFF && ++imu_fail_count > IMU_FAIL_LIMIT) {
            g_imu_healthy = false;  // medium task will drop to MANUAL
        }

        // AHRS runs in the sensor frame; control/nav/telemetry use the body frame.
        AttitudeData att = attitudeToBody(ahrs.getAttitude());
        MPU6050Data imu_body = imuToBody(imu_data);
        withLock(attitude_mutex, pdMS_TO_TICKS(1), [&] { shared_data.attitude = att; });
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
// Medium-frequency task: RC, arming, mode arbitration, failsafes, GPS, baro, nav
// ---------------------------------------------------------------------------
static FlightMode active_mode = MANUAL;  // medium task's view; mirrors shared_data.current_mode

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
        Serial.printf("Mode %s refused (%s): %s\n", modeName(m), reason, refuse);
        return false;
    }

    switch (m) {
        case RTL:
            rtl_mode.enter(g, alt, home.latitude, home.longitude);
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
        if (m != active_mode) Serial.printf("Mode -> %s (%s)\n", modeName(m), reason);
        active_mode = m;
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
    if (g_home_set && g_gps_valid && g_baro_healthy && enterMode(RTL, why)) {
        return;
    }
    enterMode(FBWA, why);
    setFailsafeOverride(true);  // circle gently, ignore RC
    Serial.println("Failsafe: RTL unavailable, circling in FBWA");
}

static FlightMode switchModeFromRC(uint16_t ch) {
    if (ch < 1300) return MANUAL;
    if (ch < 1500) return FBWA;
    if (ch < 1700) return STABILIZE;
    return FBWA;
}

static bool tryArm(const IBUSData &rc, bool rc_lost) {
    const char *refuse = nullptr;
    if (rc_lost) refuse = "no RC link";
    else if (rc.channels[2] >= ARM_THROTTLE_MAX_US) refuse = "throttle not low";
    else if (!g_imu_healthy) refuse = "IMU not healthy";
    if (refuse) {
        Serial.printf("Arm refused: %s\n", refuse);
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
            g_home_set = true;
        }
    });

    if (!withLock(control_mutex, pdMS_TO_TICKS(5), [&] { flight_control.setArmed(true); })) {
        return false;
    }
    g_armed = true;
    Serial.printf("ARMED (home %s)\n", g_home_set ? "set" : "NOT set - RTL unavailable");
    return true;
}

static void disarm(const char *why) {
    withLock(control_mutex, pdMS_TO_TICKS(5), [&] { flight_control.setArmed(false); });
    g_armed = false;
    Serial.printf("DISARMED (%s)\n", why);
}

static void handleArming(const IBUSData &rc, bool rc_lost) {
    static uint32_t arm_hold_start = 0;
    static uint32_t disarm_hold_start = 0;
    int req = g_arm_request.exchange(-1);

    bool thr_low = !rc_lost && rc.channels[2] < ARM_THROTTLE_MAX_US;
    uint32_t now = millis();

    if (!g_armed) {
        disarm_hold_start = 0;
        if (thr_low && rc.channels[3] > ARM_RUDDER_ARM_US) {
            if (!arm_hold_start) arm_hold_start = now | 1;
        } else {
            arm_hold_start = 0;
        }
        bool gesture = arm_hold_start && (now - arm_hold_start > ARM_HOLD_MS);
        if (req == 1 || gesture) {
            arm_hold_start = 0;
            tryArm(rc, rc_lost);
        }
    } else {
        arm_hold_start = 0;
        if (req == 0) {
            disarm("CLI");
            return;
        }
        if (thr_low && rc.channels[3] < ARM_RUDDER_DISARM_US) {
            if (!disarm_hold_start) disarm_hold_start = now | 1;
        } else {
            disarm_hold_start = 0;
        }
        if (disarm_hold_start && (now - disarm_hold_start > ARM_HOLD_MS)) {
            disarm_hold_start = 0;
            float gs = 0.0f;
            withLock(nav_mutex, pdMS_TO_TICKS(5), [&] { gs = navigation.getGPSData().ground_speed; });
            if (g_gps_valid && gs > DISARM_MAX_GROUNDSPEED_MS) {
                Serial.println("Disarm refused: moving (use CLI DISARM to force)");
            } else {
                disarm("rudder");
            }
        }
    }
}

void mediumFrequencyTask(void *parameter) {
    TickType_t last_wake_time = xTaskGetTickCount();
    const float dt = MED_FREQ_PERIOD_MS / 1000.0f;
    uint32_t rc_lost_since = 0;
    bool rc_lost_timing = false;
    int last_switch_mode = -1;  // -1 = re-apply switch position on next valid RC
    uint32_t gps_last_valid_time = 0;
    bool gps_ever_valid = false;
    uint32_t last_mag_retry = 0;
    uint8_t baro_fail_count = 0;

    Serial.println("Medium frequency task started (50 Hz)");

    while (1) {
        // ---- RC input -------------------------------------------------------
        rc_input.update();
        IBUSData rc = rc_input.getData();
        if (rc_input.hasNewData()) {
            withLock(rc_mutex, pdMS_TO_TICKS(2), [&] { shared_data.rc_data = rc; });
        }
        bool rc_lost = rc_input.isFailsafe();
        g_rc_lost = rc_lost;

        if (rc_lost) {
            if (!rc_lost_timing) {
                rc_lost_since = millis();
                rc_lost_timing = true;
            }
            if (!g_rc_failsafe && millis() - rc_lost_since > RC_FAILSAFE_TIMEOUT_MS) {
                g_rc_failsafe = true;
                Serial.println("RC FAILSAFE");
                if (g_armed) failsafeAction("RC failsafe");
            }
        } else {
            rc_lost_timing = false;
            if (g_rc_failsafe) {
                g_rc_failsafe = false;
                setFailsafeOverride(false);
                last_switch_mode = -1;  // pilot regains control via the mode switch
                Serial.println("RC restored");
            }
        }

        // ---- Arming ---------------------------------------------------------
        handleArming(rc, rc_lost);

        // ---- Mode arbitration -----------------------------------------------
        // Priority: failsafe > IMU failure > RC switch change > CLI request.
        // The switch is edge-triggered, so CLI/auto modes stick until it moves.
        if (!g_imu_healthy && active_mode != MANUAL) {
            enterMode(MANUAL, "IMU failure");
        }
        if (!rc_lost && !g_rc_failsafe) {
            FlightMode sw = switchModeFromRC(rc.channels[5]);
            if ((int)sw != last_switch_mode) {
                last_switch_mode = sw;
                enterMode(sw, "RC switch");
            }
        }
        int req = g_mode_request.exchange(-1);
        if (req >= 0) {
            enterMode((FlightMode)req, "CLI");
        }

        // ---- GPS --------------------------------------------------------------
        gps.update();
        if (gps.hasNewData()) {
            GPSData g = gps.getData();
            bool valid = g.fix_valid && g.satellites >= 4;
            g_gps_valid = valid;
            if (valid) {
                gps_last_valid_time = millis();
                gps_ever_valid = true;
                g_ground_speed = g.ground_speed;
            }
            withLock(nav_mutex, pdMS_TO_TICKS(2), [&] {
                navigation.setGPSData(g);
                // Home from the first good fix of this boot (re-set at arming).
                // Never restored from flash: that would RTL to a previous field.
                if (valid && !g_home_set && !g_armed && g.satellites >= GPS_HOME_MIN_SATS) {
                    navigation.setHome(g.latitude, g.longitude, 0.0f);
                    g_home_set = true;
                    Serial.printf("Home set: %.7f %.7f\n", g.latitude, g.longitude);
                }
            });
        }

        if (millis() - gps_last_valid_time > GPS_FAILSAFE_TIMEOUT_MS) {
            g_gps_valid = false;
            // No speed measurement: assume cruise speed while armed (better than none in turns)
            g_ground_speed = g_armed ? NAV_CRUISE_SPEED_MS : 0.0f;
            if (!g_gps_failsafe) {
                g_gps_failsafe = true;
                if (gps_ever_valid) Serial.println("GPS FAILSAFE");
                if (isNavMode(active_mode)) {
                    enterMode(FBWA, "GPS failsafe");
                    if (g_rc_failsafe) setFailsafeOverride(true);
                    else last_switch_mode = -1;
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

        // ---- Navigation --------------------------------------------------------
        if (isNavMode(active_mode)) {
            float roll = 0.0f, alt = 0.0f, vs = 0.0f, target_alt = 0.0f;
            bool got = false, complete = false;
            withLock(nav_mutex, pdMS_TO_TICKS(2), [&] {
                GPSData g = navigation.getGPSData();
                alt = navigation.getBaroAltitude();
                vs = navigation.getVerticalSpeed();
                switch (active_mode) {
                    case RTL:
                        rtl_mode.update(g, alt, g.ground_speed, g.course, dt);
                        roll = rtl_mode.getDesiredRoll();
                        target_alt = rtl_mode.getTargetAltitude();
                        break;
                    case AUTO:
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

            if (complete) {
                Serial.println("AUTO: mission complete");
                if (!enterMode(RTL, "mission complete")) enterMode(LOITER, "mission complete");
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
        if (!g_mag_healthy && !g_armed && millis() - last_mag_retry > 1000) {
            last_mag_retry = millis();
            bool ok = false;
            withLock(i2c_mutex, pdMS_TO_TICKS(5), [&] { ok = mag.detectDevice() && mag.configure(); });
            if (ok) {
                g_mag_healthy = true;
                Serial.println("Magnetometer re-initialized");
            }
        }

        vTaskDelayUntil(&last_wake_time, pdMS_TO_TICKS(MED_FREQ_PERIOD_MS));
    }
}

// ---------------------------------------------------------------------------
// Low-frequency task: CLI + telemetry + status print
// ---------------------------------------------------------------------------
void lowFrequencyTask(void *parameter) {
    TickType_t last_wake_time = xTaskGetTickCount();
    uint32_t loop_count = 0;

    Serial.println("Low frequency task started (10 Hz)");

    while (1) {
        processSerialCommands();

        // Snapshot each piece under its own lock - never nest.
        AttitudeData att = {};
        IBUSData rc = {};
        ControlOutput out = {};
        FlightMode mode = MANUAL;
        withLock(attitude_mutex, pdMS_TO_TICKS(2), [&] { att = shared_data.attitude; });
        withLock(rc_mutex, pdMS_TO_TICKS(2), [&] { rc = shared_data.rc_data; });
        withLock(control_mutex, pdMS_TO_TICKS(2), [&] {
            out = shared_data.control_output;
            mode = shared_data.current_mode;
        });

        uint8_t flags = 0;
        if (g_mag_healthy)  flags |= TELEMETRY_FLAG_MAG_HEALTHY;
        if (g_home_set)     flags |= TELEMETRY_FLAG_HOME_SET;
        if (g_gps_valid)    flags |= TELEMETRY_FLAG_GPS_FIX;
        if (g_rc_failsafe)  flags |= TELEMETRY_FLAG_RC_FS;
        if (g_gps_failsafe) flags |= TELEMETRY_FLAG_GPS_FS;
        if (g_armed)        flags |= TELEMETRY_FLAG_ARMED;
        if (g_imu_healthy)  flags |= TELEMETRY_FLAG_IMU_HEALTHY;

        telemetry.update(att, rc, out, mode, flags);
        telemetry.sendPacket();

        if (++loop_count >= LOW_FREQ_RATE_HZ) {
            loop_count = 0;
            float alt = 0.0f;
            withLock(nav_mutex, pdMS_TO_TICKS(2), [&] { alt = navigation.getBaroAltitude(); });
            Serial.printf("Roll: %.1f, Pitch: %.1f, Yaw: %.1f, Mode: %s, %s, Mag: %s, GPS: %s, Alt: %.1fm\n",
                          att.roll * 180.0f / M_PI, att.pitch * 180.0f / M_PI, att.yaw * 180.0f / M_PI,
                          modeName(mode), g_armed ? "ARMED" : "disarmed",
                          g_mag_healthy ? "OK" : "FALLBACK",
                          g_gps_valid ? "OK" : "NO_FIX", alt);
        }

        vTaskDelayUntil(&last_wake_time, pdMS_TO_TICKS(LOW_FREQ_PERIOD_MS));
    }
}

// ---------------------------------------------------------------------------
void setup() {
    Serial.begin(115200);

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

    delay(1000);
    Serial.println("========================================");
    Serial.println("OpenWing Flight Controller Initializing");
    Serial.println("========================================");

    pinMode(PIN_LED_STATUS, OUTPUT);
    blinkLED(3, 100);

    attitude_mutex = xSemaphoreCreateMutex();
    rc_mutex = xSemaphoreCreateMutex();
    control_mutex = xSemaphoreCreateMutex();
    nav_mutex = xSemaphoreCreateMutex();
    i2c_mutex = xSemaphoreCreateMutex();
    if (!attitude_mutex || !rc_mutex || !control_mutex || !nav_mutex || !i2c_mutex) {
        Serial.println("ERROR: Mutex creation failed!");
        while (1) blinkLED(1, 50);
    }

    if (flash_manager.begin()) {
        Serial.println("Config loaded from flash");
    } else {
        Serial.println("No valid config in flash - using defaults");
    }
    PersistentConfig &cfg = flash_manager.getConfig();

    Wire.begin(I2C_SDA_PIN, I2C_SCL_PIN, I2C_FREQ);
    Serial.println("I2C initialized");

    if (!imu.begin()) {
        Serial.println("ERROR: MPU6050 init failed - MANUAL only");
    } else if (!imu.configure(HIGH_FREQ_RATE_HZ)) {
        Serial.println("ERROR: MPU6050 config failed - MANUAL only");
    } else {
        Serial.printf("MPU6050 configured at %d Hz\n", HIGH_FREQ_RATE_HZ);
        Serial.println("Calibrating gyro - keep the aircraft still...");
        if (imu.calibrateGyro(500)) {
            g_imu_present = true;
            g_imu_healthy = true;
        } else {
            Serial.println("ERROR: gyro calibration failed - MANUAL only");
        }
    }

    if (!mag.begin()) {
        Serial.println("WARNING: Magnetometer init failed");
        g_mag_healthy = false;
    } else {
        Serial.println("Magnetometer initialized");
        if (cfg.mag_calibrated) {
            MagCalibration mag_cal;
            mag_cal.offset_x = cfg.mag_offset_x;
            mag_cal.offset_y = cfg.mag_offset_y;
            mag_cal.offset_z = cfg.mag_offset_z;
            mag_cal.scale_x = cfg.mag_scale_x;
            mag_cal.scale_y = cfg.mag_scale_y;
            mag_cal.scale_z = cfg.mag_scale_z;
            mag_cal.calibrated = cfg.mag_calibrated;
            mag.loadCalibration(mag_cal);
        }
        g_mag_healthy = true;
    }

    ahrs.reset();
    Serial.println("AHRS initialized");

    flight_control.begin();
    flight_control.loadFromFlash(flash_manager);  // defaults if flash was empty
    Serial.println("Flight control initialized");

    if (baro.begin()) {
        g_baro_healthy = true;
        Serial.println("BMP280 barometer initialized (altitude zeroed here, re-zeroed at arming)");
    } else {
        Serial.println("WARNING: BMP280 init failed - nav modes unavailable");
    }

    if (gps.begin()) {
        Serial.println("GPS initialized");
    } else {
        Serial.println("WARNING: GPS init failed");
    }

    if (!rc_input.begin()) {
        Serial.println("ERROR: IBUS init failed!");
        while (1) {
            blinkLED(3, 200);
            delay(1000);
        }
    }
    Serial.println("IBUS RC input initialized");

    if (!telemetry.begin()) {
        Serial.println("WARNING: Telemetry init failed");
    } else {
        Serial.println("Telemetry initialized (v2, 64B)");
    }

    shared_data.rc_data = rc_input.getData();  // throttle low + failsafe until real frames
    shared_data.current_mode = MANUAL;
    shared_data.control_output = flight_control.getOutput();
    auto_mode.setNavigation(&navigation);

    web_server.begin(&shared_data.attitude, &flight_control, &shared_data.current_mode, control_mutex);
    web_server.start();
    Serial.println("Web server started");

    Serial.println("Creating FreeRTOS tasks...");
    // Wi-Fi runs on core 0, so the control loop gets core 1 to itself (above loopTask).
    xTaskCreatePinnedToCore(highFrequencyTask, "HighFreq", 4096, NULL, 5, &high_freq_task_handle, 1);
    xTaskCreatePinnedToCore(mediumFrequencyTask, "MedFreq", 6144, NULL, 3, &med_freq_task_handle, 0);
    xTaskCreatePinnedToCore(lowFrequencyTask, "LowFreq", 4096, NULL, 1, &low_freq_task_handle, 0);

    Serial.println("========================================");
    Serial.println("Flight Controller Ready - DISARMED");
    Serial.printf("Control loop: %d Hz (core 1), nav: 50 Hz, telemetry: 10 Hz\n", HIGH_FREQ_RATE_HZ);
    Serial.println("Arm: throttle low + rudder right for 2 s, or CLI ARM");
    Serial.println("========================================");

    blinkLED(5, 50);
}

void loop() {
    web_server.handleClient();
    vTaskDelay(pdMS_TO_TICKS(10));
}
