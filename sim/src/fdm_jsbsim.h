#pragma once
// JSBSim flight-dynamics backend (build with `make JSBSIM=1`).
//
// The simulator keeps everything around the dynamics - servo latching and slew, ESC, battery,
// hand launch, crash classification, wind/turbulence, sensors, the firmware - and hands only
// the rigid-body dynamics (aerodynamics, propulsion, ground contact, integration) to JSBSim.
// Each 1 ms step: our surface deflections, throttle (or thrust) and wind go in; position,
// velocity, attitude, rates and specific force come out.
#include <memory>
#include <string>
#include "math3d.h"

namespace JSBSim { class FGFDMExec; }

struct FdmInputs {
    double ail = 0, ele = 0, rud = 0;   // surface deflection, rad, internal effect convention
    double ail_max = 1, ele_max = 1, rud_max = 1;  // rad at full travel (to normalise)
    double throttle = 0;                // 0..1, engine-driven models
    double thrust_n = 0;                // N along body x, models driven by an external thrust force
    double roll_torque_nm = 0;          // N m about body x (propeller torque)
    Vec3 wind_ned;                      // m/s, air velocity incl. turbulence
};

struct FdmState {
    Vec3 pos, vel, omega, specific_force;
    Quat q;
    double airspeed = 0, alpha = 0, beta = 0, qbar = 0, thrust_n = 0;
    bool on_ground = false;
};

class JsbsimFdm {
public:
    JsbsimFdm();
    ~JsbsimFdm();
    // root: JSBSim root dir (aircraft/, engine/, systems/). Returns false with a message on error.
    bool load(const std::string &root, const std::string &model, double field_elevation_m, std::string &err);
    // Start flying at the given NED position (origin = launch point), attitude, body speed and
    // throttle (0..1, engine-driven models start with the engine running at that setting).
    void launch(const Vec3 &pos_ned, const Quat &q, double speed_body_x, double throttle, double dt);
    void step(const FdmInputs &in, FdmState &out);
    bool loaded() const { return (bool)fdm_; }
    bool externalThrust() const { return external_thrust_; }
    const std::string &model() const { return model_; }

private:
    std::unique_ptr<JSBSim::FGFDMExec> fdm_;
    std::string model_;
    bool external_thrust_ = false;
    double lat0_ = 0, lon0_ = 0, field_ft_ = 0;
    Vec3 pos0_;
    void read(FdmState &out);
};

// True when the simulator was built with JSBSim.
bool jsbsim_available();
