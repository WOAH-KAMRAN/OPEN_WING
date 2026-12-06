#pragma once
#include <string>
#include "environment.h"
#include "math3d.h"
#include "rng.h"

class JsbsimFdm;

// 6-DOF rigid-body model of a ~1.2 kg, 1.4 m span foam trainer (hand launched,
// belly landed), with servo and ESC/motor/propeller/battery dynamics and ground contact.
//
// Frames: NED world (origin = launch point on the ground), FRD body (x forward,
// y right wing, z down). Control surface "effect" convention used internally:
//   aileron  > 0 -> right roll,  elevator > 0 -> nose up,  rudder > 0 -> nose right.
// The servo pulse -> surface mapping (incl. reversal) lives in ServoSetup.
struct AircraftParams {
    double mass = 1.20;                        // kg
    double Jx = 0.040, Jy = 0.050, Jz = 0.085, Jxz = 0.002;  // kg m^2
    double S = 0.30, b = 1.40, c = 0.22;       // wing area, span, chord
    double e = 0.80;                           // Oswald efficiency

    // Longitudinal
    double CL0 = 0.25, CLa = 4.8, CLq = 6.5, CLde = -0.25;
    double CD0 = 0.030, CDde = 0.02;
    double Cm0 = 0.03, Cma = -0.55, Cmq = -11.0, Cmde = 0.85;
    double alpha_stall = 0.25, stall_sharpness = 40.0;  // rad, blending steepness
    // Lateral / directional
    double CYb = -0.35, CYr = 0.15, CYdr = -0.15;
    double Clb = -0.10, Clp = -0.48, Clr = 0.12, Clda = 0.22;
    double Cnb = 0.065, Cnp = -0.035, Cnr = -0.10, Cnda = -0.012, Cndr = 0.055;

    // Propulsion: T = Tmax * (V/Vfull)^2 * (n^2 - n * u / Vpitch)
    double thrust_max = 14.0;                  // N static at full throttle, full battery
    double prop_pitch_speed = 50.0;            // m/s at full rpm
    double motor_tau_up = 0.06, motor_tau_down = 0.12;  // s
    double prop_torque_per_N = 0.012;          // N m of roll torque per N of thrust
    // Battery (3S LiPo)
    double bat_capacity_mah = 2200, bat_cells = 3, bat_r_int = 0.03;
    double current_max = 28.0, current_avionics = 0.5;  // A

    // Actuators
    double servo_rate = 10.0;                  // rad/s of surface travel (~0.1 s / 60 deg)
    double ail_max = 20 * kDeg, ele_max = 20 * kDeg, rud_max = 25 * kDeg;

    // Ground contact
    double contact_k = 1500.0, contact_c = 30.0, ground_mu = 0.45;
    double crash_sink_rate = 4.0;              // m/s vertical impact = crash
    double crash_speed = 18.0;                 // m/s impact speed = crash
};

struct ServoSetup {
    // GPIO pins the servos/ESC are wired to (firmware config.h defaults)
    int pin_ail = 4, pin_ele = 12, pin_thr = 15, pin_rud = 13;
    // Linkage direction: +1 = pulse above 1500 moves the surface in the firmware's
    // positive sense (stick right / stick back / right rudder), -1 = reversed.
    int dir_ail = 1, dir_ele = 1, dir_rud = 1;
    double trim_ail_us = 0, trim_ele_us = 0, trim_rud_us = 0;  // mechanical trim
};

struct ActuatorPulses { double ail = 0, ele = 0, thr = 0, rud = 0; };  // us, 0 = no signal

class Aircraft {
public:
    AircraftParams p;
    ServoSetup servo;

    // --- state ---
    Vec3 pos;          // NED, m
    Vec3 vel;          // NED, m/s
    Quat q;            // body -> NED
    Vec3 omega;        // body rates p,q,r (rad/s)
    double motor = 0;  // normalised rpm 0..1
    double d_ail = 0, d_ele = 0, d_rud = 0;          // actual surface deflections (rad)
    double cmd_ail = 0, cmd_ele = 0, cmd_rud = 0;    // servo targets (rad)
    double esc_cmd = 0;
    bool esc_armed = false;
    double esc_low_time = 0;
    double bat_used_mah = 0, bat_voltage = 12.6, bat_current = 0;

    bool held = true;        // sitting still / held by the pilot before launch
    bool on_ground = true;
    bool crashed = false;
    std::string crash_reason;
    double crash_time = -1;
    double airborne_time = -1;

    // --- derived each step (sensors, logging) ---
    Vec3 specific_force;     // body, m/s^2 (what an ideal accelerometer measures)
    Vec3 air_body;           // airspeed vector in body axes
    Vec3 wind;               // NED wind at the aircraft
    double airspeed = 0, alpha = 0, beta = 0, qbar = 0, thrust = 0;

    // Flight dynamics backend: nullptr = the in-house model below, else JSBSim (`set fdm jsbsim`).
    JsbsimFdm *jsbsim = nullptr;

    void placeOnGround(double heading_deg);
    void launch(double t, double speed, double pitch_deg, double height);
    void step(double t, double dt, const ActuatorPulses &u, const Environment &env);

    double roll() const { double r, p_, y; q.toEuler(r, p_, y); return r; }
    double pitch() const { double r, p_, y; q.toEuler(r, p_, y); return p_; }
    double yaw() const { double r, p_, y; q.toEuler(r, p_, y); return y; }
    double height() const { return -pos.z; }
    double groundspeed() const { return std::sqrt(vel.x * vel.x + vel.y * vel.y); }

private:
    struct State { Vec3 pos, vel; Quat q; Vec3 omega; };
    struct Deriv { Vec3 dpos, dvel; Quat dq; Vec3 domega; };
    Deriv derivative(const State &s, double t, const Environment &env, Vec3 *sf_out, bool record);
    void updateActuators(double t, double dt, const ActuatorPulses &u);
    void updateBattery(double dt);
    double last_servo_sample_t_ = -1;
    double rest_height_ = 0.08;
};
