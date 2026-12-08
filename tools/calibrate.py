#!/usr/bin/env python3
"""OpenWing sensor calibration over MAVLink (USB, companion computer, or telemetry radio).

    pip install pymavlink
    python3 tools/calibrate.py --port /dev/ttyUSB0 --baud 115200 gyro
    python3 tools/calibrate.py --port /dev/ttyUSB0 accel           # six sides, then level
    python3 tools/calibrate.py --port udp:0.0.0.0:14550 level
    python3 tools/calibrate.py --port /dev/ttyUSB0 batt 12.47     # multimeter reading, volts
    python3 tools/calibrate.py --port /dev/ttyUSB0 status

Every calibration is refused while armed. Results are stored as parameters and saved to
flash by the flight controller once it is idle (disarmed).
"""
import argparse
import sys
import time

from pymavlink import mavutil


def connect(port, baud):
    m = mavutil.mavlink_connection(port, baud=baud, source_system=254, source_component=190)
    # The FC stays in text mode until it hears a heartbeat, so announce ourselves first.
    deadline = time.time() + 10
    while time.time() < deadline:
        m.mav.heartbeat_send(mavutil.mavlink.MAV_TYPE_GCS, mavutil.mavlink.MAV_AUTOPILOT_INVALID, 0, 0, 0)
        hb = m.recv_match(type="HEARTBEAT", blocking=True, timeout=1)
        if hb and hb.get_srcSystem() != 254:
            m.target_system, m.target_component = hb.get_srcSystem(), hb.get_srcComponent()
            return m
    sys.exit("No heartbeat from the flight controller (check port/baud)")


def keepalive(m):
    m.mav.heartbeat_send(mavutil.mavlink.MAV_TYPE_GCS, mavutil.mavlink.MAV_AUTOPILOT_INVALID, 0, 0, 0)


def command(m, cmd, params, timeout=40):
    p = list(params) + [0] * (7 - len(params))
    m.mav.command_long_send(m.target_system, m.target_component, cmd, 0, *p)
    deadline = time.time() + timeout
    last_hb = 0
    while time.time() < deadline:
        if time.time() - last_hb > 1:
            keepalive(m)
            last_hb = time.time()
        msg = m.recv_match(type=["COMMAND_ACK", "STATUSTEXT"], blocking=True, timeout=0.5)
        if not msg:
            continue
        if msg.get_type() == "STATUSTEXT":
            print("  FC:", msg.text)
        elif msg.command == cmd:
            ok = msg.result == mavutil.mavlink.MAV_RESULT_ACCEPTED
            name = mavutil.mavlink.enums["MAV_RESULT"][msg.result].name
            print("Result:", name)
            return ok
    print("Result: no answer")
    return False


def get_param(m, name):
    m.mav.param_request_read_send(m.target_system, m.target_component, name.encode(), -1)
    msg = m.recv_match(type="PARAM_VALUE", blocking=True, timeout=3)
    return msg.param_value if msg else None


def main():
    ap = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    ap.add_argument("--port", required=True, help="serial device or pymavlink URL (udp:..., tcp:...)")
    ap.add_argument("--baud", type=int, default=115200, help="115200 bench USB, 921600 flight build")
    ap.add_argument("what", choices=["gyro", "accel", "level", "batt", "status"])
    ap.add_argument("volts", nargs="?", type=float, help="measured pack voltage for 'batt'")
    a = ap.parse_args()

    m = connect(a.port, a.baud)
    print(f"Connected to system {m.target_system}")
    C = mavutil.mavlink.MAV_CMD_PREFLIGHT_CALIBRATION

    if a.what == "gyro":
        input("Put the aircraft down and do not touch it. Enter to start...")
        ok = command(m, C, [1, 0, 0, 0, 0, 0, 0])
    elif a.what == "accel":
        print("Six-position accelerometer calibration. Put the aircraft on each side in any order:")
        print("level, inverted, left wing down, right wing down, nose up, nose down.")
        print("Hold each still for ~3 s; the FC reports every side it captured (max 3 minutes).")
        input("Enter to start...")
        ok = command(m, C, [0, 0, 0, 0, 1, 0, 0], timeout=200)
        for ax in "XYZ":
            print(f"INS_ACCOFFS_{ax} = {get_param(m, 'INS_ACCOFFS_' + ax)}   INS_ACCSCAL_{ax} = {get_param(m, 'INS_ACCSCAL_' + ax)}")
        if ok:
            print("Now put the aircraft level, wait ~10 s, and run: calibrate.py ... level")
    elif a.what == "level":
        input("Hold the aircraft in its level-flight attitude (wing level, cruise pitch). Enter to start...")
        ok = command(m, C, [0, 0, 0, 0, 2, 0, 0])
        print("AHRS_TRIM_ROLL =", get_param(m, "AHRS_TRIM_ROLL"), " AHRS_TRIM_PTCH =", get_param(m, "AHRS_TRIM_PTCH"))
    elif a.what == "batt":
        if not a.volts:
            sys.exit("usage: calibrate.py ... batt <measured volts>")
        sysst = m.recv_match(type="SYS_STATUS", blocking=True, timeout=3)
        old = get_param(m, "BATT_V_MULT")
        if not sysst or sysst.voltage_battery in (0, 65535) or old is None:
            sys.exit("No battery reading from the FC (BATT_MONITOR set? pack connected?)")
        reported = sysst.voltage_battery / 1000.0
        new = old * a.volts / reported
        print(f"FC reads {reported:.2f} V, meter {a.volts:.2f} V: BATT_V_MULT {old:.3f} -> {new:.3f}")
        m.mav.param_set_send(m.target_system, m.target_component, b"BATT_V_MULT", new,
                             mavutil.mavlink.MAV_PARAM_TYPE_REAL32)
        pv = m.recv_match(type="PARAM_VALUE", blocking=True, timeout=3)
        ok = pv is not None and abs(pv.param_value - new) < 1e-3
        print("Result:", "ACCEPTED" if ok else "REJECTED")
    else:
        for n in ["INS_ACCOFFS_X", "INS_ACCOFFS_Y", "INS_ACCOFFS_Z", "INS_ACCSCAL_X", "INS_ACCSCAL_Y", "INS_ACCSCAL_Z",
                  "AHRS_TRIM_ROLL", "AHRS_TRIM_PTCH", "BATT_V_MULT", "BATT_MONITOR", "RC_FS_VERIFIED"]:
            print(f"{n:16s} {get_param(m, n)}")
        ok = True
    sys.exit(0 if ok else 1)


if __name__ == "__main__":
    main()
