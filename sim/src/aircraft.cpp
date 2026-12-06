#include "aircraft.h"
#include <algorithm>
#include <cstdio>
#include "fdm_jsbsim.h"

namespace {
// Contact points in body FRD (m): belly front, belly rear, nose, tail, wing tips.
const Vec3 kContacts[] = {
    {0.15, 0.0, 0.08}, {-0.45, 0.0, 0.08}, {0.45, 0.0, 0.05}, {-0.75, 0.0, 0.03},
    {-0.05, -0.70, 0.0}, {-0.05, 0.70, 0.0},
};

double approach(double cur, double target, double rate, double dt) {
    double d = target - cur, m = rate * dt;
    return cur + (d > m ? m : (d < -m ? -m : d));
}
}  // namespace

void Aircraft::placeOnGround(double heading_deg) {
    q = Quat::fromEuler(0, 0, heading_deg * kDeg);
    pos = Vec3(0, 0, -rest_height_);
    vel = Vec3();
    omega = Vec3();
    held = true;
    on_ground = true;
    specific_force = Vec3(0, 0, -kG);
}

void Aircraft::launch(double t, double speed, double pitch_deg, double height) {
    double r, p_, y;
    q.toEuler(r, p_, y);
    q = Quat::fromEuler(0, pitch_deg * kDeg, y);
    pos = Vec3(pos.x, pos.y, -height);
    vel = q.toMat() * Vec3(speed, 0, 0);
    omega = Vec3();
    held = false;
    on_ground = false;
    airborne_time = t;
    if (jsbsim) jsbsim->launch(pos, q, speed, motor, 0.001);
}

void Aircraft::updateActuators(double t, double dt, const ActuatorPulses &u) {
    // Analog/digital servos latch one pulse per 20 ms frame.
    if (last_servo_sample_t_ < 0 || t - last_servo_sample_t_ >= 0.02 - 1e-9) {
        last_servo_sample_t_ = t;
        auto map = [](double us, double trim, int dir, double max) {
            if (us < 500 || us > 2500) return std::nan("");  // no / invalid signal: hold position
            return clampd((us + trim - 1500.0) / 500.0, -1.0, 1.0) * dir * max;
        };
        double a = map(u.ail, servo.trim_ail_us, servo.dir_ail, p.ail_max);
        double e = map(u.ele, servo.trim_ele_us, servo.dir_ele, p.ele_max);
        double r = map(u.rud, servo.trim_rud_us, servo.dir_rud, p.rud_max);
        if (!std::isnan(a)) cmd_ail = a;
        if (!std::isnan(e)) cmd_ele = e;
        if (!std::isnan(r)) cmd_rud = r;

        // ESC: arms after ~1 s of low-throttle signal; no signal = motor stop.
        if (u.thr < 500 || u.thr > 2500) {
            esc_cmd = 0;
            esc_low_time = 0;
        } else {
            double thr = clampd((u.thr - 1000.0) / 1000.0, 0.0, 1.0);
            if (!esc_armed) {
                esc_low_time = thr < 0.05 ? esc_low_time + 0.02 : 0;
                if (esc_low_time >= 1.0) esc_armed = true;
                esc_cmd = 0;
            } else {
                esc_cmd = thr < 0.03 ? 0.0 : thr;
            }
        }
    }
    // ESC low-voltage cutoff: power is cut progressively below ~3.2 V/cell under load
    double v_cell = bat_voltage / p.bat_cells;
    double lvc = clampd((v_cell - 3.0) / 0.2, 0.0, 1.0);
    double esc_out = esc_cmd * lvc;
    d_ail = approach(d_ail, cmd_ail, p.servo_rate, dt);
    d_ele = approach(d_ele, cmd_ele, p.servo_rate, dt);
    d_rud = approach(d_rud, cmd_rud, p.servo_rate, dt);
    double tau = esc_out > motor ? p.motor_tau_up : p.motor_tau_down;
    motor += (esc_out - motor) * (1.0 - std::exp(-dt / tau));
    if (crashed) motor = 0;
}

void Aircraft::updateBattery(double dt) {
    double cap = p.bat_capacity_mah;
    double soc = clampd(1.0 - bat_used_mah / cap, 0.0, 1.0);
    // Open-circuit voltage per cell: 4.2 V full, ~3.7 V plateau, cliff below 10 %
    double v_cell = soc > 0.1 ? 3.6 + 0.6 * (soc - 0.1) / 0.9
                  : (soc > 0.02 ? 3.0 + 0.6 * (soc - 0.02) / 0.08 : 2.7 + 15.0 * soc);
    bat_current = p.current_avionics + p.current_max * motor * motor * motor;
    bat_voltage = p.bat_cells * v_cell - bat_current * p.bat_r_int;
    bat_used_mah += bat_current * dt / 3.6;
}

Aircraft::Deriv Aircraft::derivative(const State &s, double t, const Environment &env, Vec3 *sf_out, bool record) {
    (void)t;
    Mat3 R = s.q.toMat();
    Mat3 Rt = R.transpose();
    Vec3 va = Rt * (s.vel - wind);
    double V = va.norm();
    double rho = env.density(t, -s.pos.z);
    double qb = 0.5 * rho * V * V;
    double alpha_ = std::atan2(va.z, va.x);
    double beta_ = V > 0.1 ? std::asin(clampd(va.y / V, -1, 1)) : 0.0;
    double Vn = std::max(V, 3.0);  // for non-dimensional rates
    double ph = s.omega.x * p.b / (2 * Vn), qh = s.omega.y * p.c / (2 * Vn), rh = s.omega.z * p.b / (2 * Vn);

    // Lift with stall blending (Beard & McLain)
    double M = p.stall_sharpness, a0 = p.alpha_stall;
    double e1 = std::exp(-M * (alpha_ - a0)), e2 = std::exp(M * (alpha_ + a0));
    double sigma = (1 + e1 + e2) / ((1 + e1) * (1 + e2));
    double sa = std::sin(alpha_), ca = std::cos(alpha_);
    double CL_lin = p.CL0 + p.CLa * alpha_;
    double CL_alpha = (1 - sigma) * CL_lin + sigma * 2.0 * (alpha_ >= 0 ? 1 : -1) * sa * sa * ca;
    double AR = p.b * p.b / p.S;
    double CD_alpha = (1 - sigma) * (p.CD0 + CL_lin * CL_lin / (kPi * p.e * AR)) + sigma * (p.CD0 + 1.2 * sa * sa);
    double CL = CL_alpha + p.CLq * qh + p.CLde * d_ele;
    double CD = CD_alpha + p.CDde * std::fabs(d_ele) + 0.3 * beta_ * beta_;
    double Cm = p.Cm0 + p.Cma * alpha_ + p.Cmq * qh + p.Cmde * d_ele - sigma * 0.3 * sa;  // nose drops in stall
    double CY = p.CYb * beta_ + p.CYr * rh + p.CYdr * d_rud;
    double Cl = p.Clb * beta_ + p.Clp * ph + p.Clr * rh + p.Clda * d_ail;
    double Cn = p.Cnb * beta_ + p.Cnp * ph + p.Cnr * rh + p.Cnda * d_ail + p.Cndr * d_rud;

    Vec3 F_aero(qb * p.S * (-CD * ca + CL * sa), qb * p.S * CY, qb * p.S * (-CD * sa - CL * ca));
    Vec3 M_aero(qb * p.S * p.b * Cl, qb * p.S * p.c * Cm, qb * p.S * p.b * Cn);

    // Propulsion
    double vfac = bat_voltage / (4.2 * p.bat_cells);
    double T = p.thrust_max * vfac * vfac * (motor * motor - motor * std::max(va.x, 0.0) / p.prop_pitch_speed);
    T = std::max(T, -0.1 * p.thrust_max * motor);
    Vec3 F_thrust(T, 0, 0);
    Vec3 M_thrust(-p.prop_torque_per_N * T, 0, 0);

    // Ground contact
    Vec3 F_gnd, M_gnd;
    bool touching = false;
    for (const Vec3 &r : kContacts) {
        Vec3 pw = s.pos + R * r;
        if (pw.z <= 0) continue;
        touching = true;
        Vec3 vp = s.vel + R * s.omega.cross(r);
        double Fn = p.contact_k * pw.z + p.contact_c * vp.z;
        if (Fn < 0) Fn = 0;
        double vh = std::sqrt(vp.x * vp.x + vp.y * vp.y);
        double denom = std::sqrt(vh * vh + 0.05 * 0.05);
        Vec3 Fw(-p.ground_mu * Fn * vp.x / denom, -p.ground_mu * Fn * vp.y / denom, -Fn);
        Vec3 Fb = Rt * Fw;
        F_gnd += Fb;
        M_gnd += r.cross(Fb);
    }

    Vec3 F_body = F_aero + F_thrust + F_gnd;
    Vec3 sf = F_body / p.mass;
    if (sf_out) *sf_out = sf;
    if (record) {
        air_body = va; airspeed = V; alpha = alpha_; beta = beta_; qbar = qb; thrust = T;
        on_ground = touching;
    }

    Deriv d;
    d.dpos = s.vel;
    d.dvel = R * sf + Vec3(0, 0, kG);
    d.dq = s.q.derivative(s.omega);
    // J * omega_dot = M - omega x (J omega)
    Vec3 Mtot = M_aero + M_thrust + M_gnd;
    const Vec3 &w = s.omega;
    Vec3 Jw(p.Jx * w.x - p.Jxz * w.z, p.Jy * w.y, -p.Jxz * w.x + p.Jz * w.z);
    Vec3 rhs = Mtot - w.cross(Jw);
    double det = p.Jx * p.Jz - p.Jxz * p.Jxz;
    d.domega = Vec3((p.Jz * rhs.x + p.Jxz * rhs.z) / det, rhs.y / p.Jy, (p.Jxz * rhs.x + p.Jx * rhs.z) / det);
    return d;
}

void Aircraft::step(double t, double dt, const ActuatorPulses &u, const Environment &env) {
    updateActuators(t, dt, u);
    updateBattery(dt);
    wind = env.windNED(t, pos);

    if (held) {
        Vec3 va = q.toMat().transpose() * (vel - wind);
        airspeed = va.norm();
        air_body = va;
        specific_force = q.toMat().transpose() * Vec3(0, 0, -kG);
        on_ground = true;
        return;
    }

    bool was_on_ground = on_ground;
    Vec3 vel_before = vel;
    if (jsbsim) {
        // Same propulsion model as below unless the JSBSim aircraft has its own engine.
        double vfac = bat_voltage / (4.2 * p.bat_cells);
        double T = p.thrust_max * vfac * vfac * (motor * motor - motor * std::max(air_body.x, 0.0) / p.prop_pitch_speed);
        T = std::max(T, -0.1 * p.thrust_max * motor);
        FdmInputs in;
        in.ail = d_ail; in.ele = d_ele; in.rud = d_rud;
        in.ail_max = p.ail_max; in.ele_max = p.ele_max; in.rud_max = p.rud_max;
        in.throttle = motor;
        in.thrust_n = T;
        in.roll_torque_nm = -p.prop_torque_per_N * T;
        in.wind_ned = wind;
        FdmState st;
        jsbsim->step(in, st);
        pos = st.pos; vel = st.vel; q = st.q; omega = st.omega;
        specific_force = st.specific_force;
        airspeed = st.airspeed; alpha = st.alpha; beta = st.beta; qbar = st.qbar; thrust = st.thrust_n;
        air_body = q.toMat().transpose() * (vel - wind);
        on_ground = st.on_ground;
    } else {
    State s0{pos, vel, q, omega};
    auto add = [](const State &s, const Deriv &d, double h) {
        State r{s.pos + d.dpos * h, s.vel + d.dvel * h, s.q + d.dq * h, s.omega + d.domega * h};
        r.q.normalize();
        return r;
    };
    Deriv k1 = derivative(s0, t, env, &specific_force, true);
    Deriv k2 = derivative(add(s0, k1, dt / 2), t, env, nullptr, false);
    Deriv k3 = derivative(add(s0, k2, dt / 2), t, env, nullptr, false);
    Deriv k4 = derivative(add(s0, k3, dt), t, env, nullptr, false);
    pos = s0.pos + (k1.dpos + k2.dpos * 2 + k3.dpos * 2 + k4.dpos) * (dt / 6);
    vel = s0.vel + (k1.dvel + k2.dvel * 2 + k3.dvel * 2 + k4.dvel) * (dt / 6);
    omega = s0.omega + (k1.domega + k2.domega * 2 + k3.domega * 2 + k4.domega) * (dt / 6);
    q = s0.q + (k1.dq + k2.dq * 2 + k3.dq * 2 + k4.dq) * (dt / 6);
    q.normalize();
    }

    // Touchdown / crash classification on first contact
    if (on_ground && !was_on_ground && !crashed && airborne_time >= 0 && t - airborne_time > 1.0) {
        double sink = vel_before.z;
        double spd = vel_before.norm();
        double r_, p_, y_;
        q.toEuler(r_, p_, y_);
        char buf[160];
        if (sink > p.crash_sink_rate) {
            snprintf(buf, sizeof buf, "hit the ground at %.1f m/s sink rate", sink);
        } else if (spd > p.crash_speed) {
            snprintf(buf, sizeof buf, "hit the ground at %.1f m/s", spd);
        } else if (std::fabs(r_) > 45 * kDeg) {
            snprintf(buf, sizeof buf, "wing-tip strike at %.0f deg bank", r_ / kDeg);
        } else if (p_ < -25 * kDeg) {
            snprintf(buf, sizeof buf, "nose-in at %.0f deg pitch", p_ / kDeg);
        } else {
            buf[0] = 0;
        }
        if (buf[0]) {
            crashed = true;
            crash_reason = buf;
            crash_time = t;
        }
    }
    if (pos.z > 0.5) pos.z = 0.5;  // numerical safety: never tunnel through the ground
}
