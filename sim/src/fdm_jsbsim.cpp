#include "fdm_jsbsim.h"
#include <cmath>

#ifdef OW_JSBSIM
#include <FGFDMExec.h>
#include <initialization/FGInitialCondition.h>
#include <models/FGPropagate.h>
#include <simgear/misc/sg_path.hxx>

namespace {
const double kFt = 0.3048;          // m per ft
const double kLbf = 4.4482216152605; // N per lbf
const double kEarthR = 6378137.0;
}

bool jsbsim_available() { return true; }

JsbsimFdm::JsbsimFdm() = default;
JsbsimFdm::~JsbsimFdm() = default;

bool JsbsimFdm::load(const std::string &root, const std::string &model, double field_elevation_m, std::string &err) {
    fdm_.reset(new JSBSim::FGFDMExec());
    fdm_->SetDebugLevel(0);
    fdm_->SetRootDir(SGPath(root));
    fdm_->SetAircraftPath(SGPath("aircraft"));
    fdm_->SetEnginePath(SGPath("engine"));
    fdm_->SetSystemsPath(SGPath("systems"));
    if (!fdm_->LoadModel(model)) {
        err = "JSBSim could not load aircraft '" + model + "' from " + root + "/aircraft";
        fdm_.reset();
        return false;
    }
    model_ = model;
    field_ft_ = field_elevation_m / kFt;
    // Models without an engine get their thrust from the simulator's propulsion model through
    // an external force named "thrust" (see sim/jsbsim/aircraft/openwing_trainer).
    external_thrust_ = fdm_->GetPropertyManager()->HasNode("external_reactions/thrust/magnitude");
    return true;
}

void JsbsimFdm::launch(const Vec3 &pos_ned, const Quat &q, double speed_body_x, double throttle, double dt) {
    double r, p, y;
    q.toEuler(r, p, y);
    lat0_ = 47.397742;
    lon0_ = 8.545594;
    pos0_ = pos_ned;
    fdm_->Setdt(dt);
    auto ic = fdm_->GetIC();
    ic->SetTerrainElevationFtIC(field_ft_);
    ic->SetLatitudeDegIC(lat0_);
    ic->SetLongitudeDegIC(lon0_);
    ic->SetAltitudeASLFtIC(field_ft_ - pos_ned.z / kFt);
    ic->SetPhiRadIC(r);
    ic->SetThetaRadIC(p);
    ic->SetPsiRadIC(y);
    ic->SetUBodyFpsIC(speed_body_x / kFt);
    ic->SetVBodyFpsIC(0);
    ic->SetWBodyFpsIC(0);
    ic->SetPRadpsIC(0);
    ic->SetQRadpsIC(0);
    ic->SetRRadpsIC(0);
    fdm_->SetPropertyValue("position/terrain-elevation-asl-ft", field_ft_);
    fdm_->RunIC();
    // Reference for the NED mapping in read(): the exact properties read() uses, so geodetic vs
    // geocentric latitude conventions cancel (they differ by ~0.19 deg = 21 km at 47 deg).
    lat0_ = fdm_->GetPropertyValue("position/lat-geod-deg");
    lon0_ = fdm_->GetPropertyValue("position/long-gc-deg");
    if (external_thrust_) return;
    // Engine-driven models: start the engine and hold it running.
    fdm_->SetPropertyValue("fcs/mixture-cmd-norm", 1.0);
    fdm_->SetPropertyValue("propulsion/magneto_cmd", 3);
    fdm_->SetPropertyValue("propulsion/starter_cmd", 1);
    fdm_->SetPropertyValue("propulsion/set-running", -1);
    fdm_->SetPropertyValue("fcs/throttle-cmd-norm", throttle);
    // On the first step after set-running the engine already delivers power but the propeller's
    // omega is still 0, and FGPropeller divides the reaction torque by max(0.01, omega): a one-step
    // roll impulse of ~1e5 lbf ft that spins the airframe at thousands of deg/s (the same happens
    // when an engine stalled at zero throttle is opened up). Let the engine settle at the launch
    // throttle for 1 s, then put the vehicle back at the launch state (engines keep running).
    for (int i = 0; i < (int)std::lround(1.0 / dt); i++) fdm_->Run();
    fdm_->GetPropagate()->SetInitialState(ic.get());
    fdm_->GetPropagate()->InitializeDerivatives();
}

void JsbsimFdm::step(const FdmInputs &in, FdmState &out) {
    // Wind: the simulator's own model (steady + turbulence + gusts), so both backends fly the same air.
    fdm_->SetPropertyValue("atmosphere/wind-north-fps", in.wind_ned.x / kFt);
    fdm_->SetPropertyValue("atmosphere/wind-east-fps", in.wind_ned.y / kFt);
    fdm_->SetPropertyValue("atmosphere/wind-down-fps", in.wind_ned.z / kFt);
    if (external_thrust_) {
        // Surfaces in rad, internal convention (aileron + = roll right, elevator + = nose up).
        fdm_->SetPropertyValue("fcs/ow-aileron-rad", in.ail);
        fdm_->SetPropertyValue("fcs/ow-elevator-rad", in.ele);
        fdm_->SetPropertyValue("fcs/ow-rudder-rad", in.rud);
        fdm_->SetPropertyValue("external_reactions/thrust/magnitude", in.thrust_n / kLbf);
        fdm_->SetPropertyValue("external_reactions/prop-torque/magnitude-lbsft", in.roll_torque_nm / (kLbf * kFt));
    } else {
        // Standard JSBSim/FlightGear command convention: elevator + = stick forward (nose down).
        fdm_->SetPropertyValue("fcs/aileron-cmd-norm", in.ail / in.ail_max);
        fdm_->SetPropertyValue("fcs/elevator-cmd-norm", -in.ele / in.ele_max);
        fdm_->SetPropertyValue("fcs/rudder-cmd-norm", in.rud / in.rud_max);
        fdm_->SetPropertyValue("fcs/throttle-cmd-norm", in.throttle);
    }
    fdm_->Run();
    read(out);
}

void JsbsimFdm::read(FdmState &o) {
    auto P = [this](const char *n) { return fdm_->GetPropertyValue(n); };
    double lat = P("position/lat-geod-deg"), lon = P("position/long-gc-deg");
    o.pos = Vec3(pos0_.x + (lat - lat0_) * kDeg * kEarthR,
                 pos0_.y + (lon - lon0_) * kDeg * kEarthR * std::cos(lat0_ * kDeg),
                 -P("position/h-agl-ft") * kFt);
    o.vel = Vec3(P("velocities/v-north-fps"), P("velocities/v-east-fps"), P("velocities/v-down-fps")) * kFt;
    o.q = Quat::fromEuler(P("attitude/phi-rad"), P("attitude/theta-rad"), P("attitude/psi-rad"));
    o.omega = Vec3(P("velocities/p-rad_sec"), P("velocities/q-rad_sec"), P("velocities/r-rad_sec"));
    double m = P("inertia/mass-slugs");
    // Total body force without gravity / mass = what an ideal accelerometer measures.
    o.specific_force = Vec3(P("forces/fbx-total-lbs"), P("forces/fby-total-lbs"), P("forces/fbz-total-lbs")) * (kFt / m);
    o.airspeed = P("velocities/vt-fps") * kFt;
    o.alpha = P("aero/alpha-rad");
    o.beta = P("aero/beta-rad");
    o.qbar = P("aero/qbar-psf") * kLbf / (kFt * kFt);
    o.thrust_n = external_thrust_ ? P("external_reactions/thrust/magnitude") * kLbf
                                  : P("propulsion/engine/thrust-lbs") * kLbf;
    bool wow = P("gear/wow") > 0.5;
    int n = (int)P("gear/num-units");
    for (int i = 0; i < n && !wow; i++) {
        std::string c = "contact/unit[" + std::to_string(i) + "]/WOW";
        if (fdm_->GetPropertyManager()->HasNode(c)) wow = fdm_->GetPropertyValue(c) > 0.5;
    }
    o.on_ground = wow;
}

#else  // built without JSBSim

namespace JSBSim { class FGFDMExec {}; }  // complete type for unique_ptr's deleter

bool jsbsim_available() { return false; }
JsbsimFdm::JsbsimFdm() = default;
JsbsimFdm::~JsbsimFdm() = default;
bool JsbsimFdm::load(const std::string &, const std::string &, double, std::string &err) {
    err = "this simulator was built without JSBSim: run sim/tools/get_jsbsim.sh, then make JSBSIM=1";
    return false;
}
void JsbsimFdm::launch(const Vec3 &, const Quat &, double, double, double) {}
void JsbsimFdm::step(const FdmInputs &, FdmState &) {}
void JsbsimFdm::read(FdmState &) {}

#endif
