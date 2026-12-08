// Parameter system: one table of named float values with defaults and limits, persisted
// in NVS and exposed over MAVLink (PARAM_*) and the CLI (PARAM ...).
//
// Thread safety: values are 32-bit floats (single aligned load/store on ESP32), so any task
// may read them. Writes come from the link task (MAVLink / CLI) or the medium task (calibration
// results). Consumers that cache derived values poll params::version() and re-apply on change.
#pragma once
#include <stdint.h>

// X(name, default, min, max, flags). Names are MAVLink param ids: at most 16 characters.
#define OW_PARAM_TABLE(X)                                                                   \
    /* Attitude loops (FlightControl) */                                                    \
    X(RLL_RATE_P,      0.15f,   0.0f,    2.0f,   0)                                         \
    X(RLL_RATE_I,      0.0f,    0.0f,    2.0f,   0)                                         \
    X(RLL_RATE_D,      0.005f,  0.0f,    0.2f,   0)                                         \
    X(PTCH_RATE_P,     0.15f,   0.0f,    2.0f,   0)                                         \
    X(PTCH_RATE_I,     0.0f,    0.0f,    2.0f,   0)                                         \
    X(PTCH_RATE_D,     0.005f,  0.0f,    0.2f,   0)                                         \
    X(RLL_ANG_P,       4.5f,    0.0f,    20.0f,  0)                                         \
    X(RLL_ANG_I,       0.0f,    0.0f,    5.0f,   0)                                         \
    X(RLL_ANG_D,       0.0f,    0.0f,    1.0f,   0)                                         \
    X(PTCH_ANG_P,      5.0f,    0.0f,    20.0f,  0)                                         \
    X(PTCH_ANG_I,      0.0f,    0.0f,    5.0f,   0)                                         \
    X(PTCH_ANG_D,      0.0f,    0.0f,    1.0f,   0)                                         \
    /* Attitude estimate */                                                                 \
    X(AHRS_USE_MAG,    0.0f,    0.0f,    1.0f,   PF_LOCK_ARMED)                             \
    X(AHRS_TRIM_ROLL,  0.0f,   -0.35f,   0.35f,  0) /* rad, set by CAL LEVEL */             \
    X(AHRS_TRIM_PTCH,  0.0f,   -0.35f,   0.35f,  0) /* rad, set by CAL LEVEL */             \
    X(INS_ACCOFFS_X,   0.0f,   -0.35f,   0.35f,  PF_LOCK_ARMED) /* g, set by CAL ACCEL */ \
    X(INS_ACCOFFS_Y,   0.0f,   -0.35f,   0.35f,  PF_LOCK_ARMED)                         \
    X(INS_ACCOFFS_Z,   0.0f,   -0.35f,   0.35f,  PF_LOCK_ARMED)                         \
    X(INS_ACCSCAL_X,   1.0f,    0.8f,    1.2f,   PF_LOCK_ARMED)                         \
    X(INS_ACCSCAL_Y,   1.0f,    0.8f,    1.2f,   PF_LOCK_ARMED)                         \
    X(INS_ACCSCAL_Z,   1.0f,    0.8f,    1.2f,   PF_LOCK_ARMED)                         \
    /* Battery monitor */                                                                   \
    X(BATT_MONITOR,    1.0f,    0.0f,    2.0f,   PF_LOCK_ARMED) /* 0 off, 1 V, 2 V+I */     \
    X(BATT_V_MULT,     11.0f,   1.0f,    100.0f, 0) /* pack V per ADC V (divider ratio) */  \
    X(BATT_A_PER_V,    36.6f,   0.0f,    500.0f, 0) /* amps per ADC volt (current sensor) */\
    X(BATT_A_OFFSET,   0.0f,   -5.0f,    5.0f,   0) /* ADC volts at 0 A */                  \
    X(BATT_CELLS,      0.0f,    0.0f,    14.0f,  PF_LOCK_ARMED) /* 0 = detect at boot */    \
    X(BATT_CAPACITY,   2200.0f, 0.0f,    50000.0f, 0) /* mAh */                             \
    X(BATT_LOW_CELL,   3.5f,    3.0f,    4.0f,   0) /* V per cell, filtered */              \
    X(BATT_CRT_CELL,   3.3f,    2.8f,    3.9f,   0)                                         \
    X(BATT_FS_LOW_ACT, 1.0f,    0.0f,    1.0f,   0) /* 0 warn, 1 RTL */                     \
    X(BATT_FS_CRT_ACT, 1.0f,    0.0f,    1.0f,   0) /* 0 warn, 1 RTL and land at home */    \
    /* Navigation (L1 guidance, bank limit) */                                              \
    X(NAVL1_PERIOD,    17.0f,   5.0f,    40.0f,  0) /* s: lower = tighter tracking, too low weaves */ \
    X(NAVL1_DAMPING,   0.75f,   0.6f,    1.0f,   0)                                         \
    X(NAVL1_XTRACK_I,  0.02f,   0.0f,    0.1f,   0) /* cross-track integrator (straight legs) */ \
    X(ROLL_LIMIT_DEG,  30.0f,   15.0f,   50.0f,  0) /* bank limit: FBWA/STABILIZE stick and nav */ \
    X(WP_RADIUS,       30.0f,   5.0f,    200.0f, 0) /* m: waypoint acceptance radius */     \
    X(WP_LOITER_RAD,   60.0f,   20.0f,   500.0f, 0) /* m: LOITER and RTL circle radius */   \
    /* Return to launch and landing */                                                      \
    X(RTL_ALT,         50.0f,   20.0f,   300.0f, 0) /* m above home */                      \
    X(RTL_ALT_MIN,     30.0f,   15.0f,   300.0f, 0) /* loiter altitude over home */         \
    X(RTL_AUTOLAND,    600.0f,  0.0f,    3600.0f, 0) /* s loitering at home, 0 = never */   \
    X(LAND_SINK,       1.5f,    0.5f,    4.0f,   0) /* m/s spiral descent */                \
    X(LAND_FLARE_ALT,  4.0f,    1.0f,    15.0f,  0) /* m: motor off, wings level */         \
    X(LAND_FLARE_PTCH, 0.05f,  -0.1f,    0.2f,   0) /* rad pitch while gliding in */        \
    /* Transmitter switches (mode numbers: 0 MANUAL 2 STABILIZE 5 FBWA 10 AUTO 11 RTL 12 LOITER) */ \
    X(FLTMODE_CH,      6.0f,    1.0f,    14.0f,  0) /* mode switch channel */           \
    X(FLTMODE1,        0.0f,    0.0f,    12.0f,  0) /*        <= 1230 us */                \
    X(FLTMODE2,        5.0f,    0.0f,    12.0f,  0) /* 1231 - 1360 us */                   \
    X(FLTMODE3,        5.0f,    0.0f,    12.0f,  0) /* 1361 - 1490 us */                   \
    X(FLTMODE4,        2.0f,    0.0f,    12.0f,  0) /* 1491 - 1620 us */                   \
    X(FLTMODE5,        2.0f,    0.0f,    12.0f,  0) /* 1621 - 1749 us */                   \
    X(FLTMODE6,        5.0f,    0.0f,    12.0f,  0) /*        >= 1750 us */                \
    X(RC_GCS_JOY,      0.0f,    0.0f,    1.0f,   0) /* 1: GCS joystick (MANUAL_CONTROL) flies when no RC link */ \
    X(RTL_SW_CH,       0.0f,    0.0f,    14.0f,  0) /* RTL switch channel (>1800 us), 0 none */ \
    /* GPS */                                                                               \
    X(GPS_TYPE,        1.0f,    0.0f,    1.0f,   PF_REBOOT) /* 0 NMEA as-is, 1 u-blox: configure */ \
    X(GPS_RATE_HZ,     5.0f,    1.0f,    10.0f,  PF_REBOOT) /* u-blox navigation rate */    \
    /* Arming */                                                                            \
    X(ARMING_CHECK,    1.0f,    0.0f,    1.0f,   PF_LOCK_ARMED) /* 0 = skip optional checks */ \
    X(RC_FS_VERIFIED,  0.0f,    0.0f,    1.0f,   PF_LOCK_ARMED) /* set when RX failsafe seen */ \
    /* System */                                                                            \
    X(SYSID_THISMAV,   1.0f,    1.0f,    250.0f, PF_REBOOT)                                 \
    X(MAV_GCS_COMPAT,  1.0f,    0.0f,    1.0f,   0) /* 1: report ArduPilot (GCS mode names), 0: generic */ \
    X(WIFI_ENABLE,     1.0f,    0.0f,    1.0f,   PF_REBOOT) /* bench build only */

enum ParamFlags : uint8_t {
    PF_LOCK_ARMED = 1,  // refused while armed
    PF_REBOOT = 2,      // takes effect after reboot
};

enum ParamId : uint16_t {
#define OW_PARAM_ENUM(name, def, lo, hi, flags) P_##name,
    OW_PARAM_TABLE(OW_PARAM_ENUM)
#undef OW_PARAM_ENUM
    PARAM_COUNT
};

enum class ParamSetResult : uint8_t { OK, UNKNOWN, OUT_OF_RANGE, LOCKED_ARMED, NOT_FINITE };

namespace params {

// Load stored values (unknown or out-of-range entries fall back to defaults).
// Returns the number of values restored from NVS.
int begin();
float get(ParamId id);
inline int getInt(ParamId id) { return (int)(get(id) + (get(id) >= 0 ? 0.5f : -0.5f)); }

// set() checks range and the armed lock. armed = current arming state.
ParamSetResult set(ParamId id, float value, bool armed);
ParamSetResult setByName(const char *name, float value, bool armed);

int count();
int find(const char *name);   // -1 if unknown (case-insensitive)
const char *name(ParamId id);
float defaultValue(ParamId id);
float minValue(ParamId id);
float maxValue(ParamId id);
uint8_t flags(ParamId id);

bool save();                  // write all values to NVS (call only while disarmed)
void resetToDefaults();       // RAM only; call save() to persist
uint32_t version();           // increments on every change

const char *resultText(ParamSetResult r);

}  // namespace params
