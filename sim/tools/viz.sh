#!/usr/bin/env bash
# Watch a simulated flight in RViz2.
#
#   sim/tools/viz.sh scenarios/02_auto_mission.scn                 in-house model, real time
#   sim/tools/viz.sh -r 3 scenarios/03_rc_failsafe_rtl.scn         3x real time
#   sim/tools/viz.sh --jsbsim --set "aircraft rascal110" scenarios/01_fbwa_flight.scn
#   sim/tools/viz.sh -i                                            interactive (type CLI / !actions)
#   sim/tools/viz.sh --qgc -i                                      + MAVLink to QGroundControl (UDP 14550)
#   sim/tools/viz.sh --qgc --no-rviz -i                            QGroundControl only, no ROS
#
# Builds ros2_ws/openwing_viz if needed, starts the bridge + RViz2, then runs the simulator with
# --viz. RViz stays open after the flight; close it (or Ctrl-C) to quit. Extra arguments go to openwing_sim.
set -eo pipefail
SIM=$(cd "$(dirname "$0")/.." && pwd)
WS=$SIM/../ros2_ws
PORT=${OW_VIZ_PORT:-14660}
ROS_SETUP=${ROS_SETUP:-/opt/ros/humble/setup.bash}

bin=$SIM/build/openwing_sim
args=()
rt_given=0
rviz=1
for a in "$@"; do
    case $a in
        --jsbsim) bin=$SIM/build-jsbsim/openwing_sim; args+=(--set "fdm jsbsim") ;;
        --qgc) args+=(--mavlink "${OW_QGC:-127.0.0.1:14550}") ;;
        --no-rviz) rviz=0 ;;
        -r|--realtime|-i|--interactive) rt_given=1; args+=("$a") ;;
        *) args+=("$a") ;;
    esac
done
[ $rt_given -eq 1 ] || args=(-r 1 "${args[@]}")

if [ "$bin" = "$SIM/build-jsbsim/openwing_sim" ]; then make -s -C "$SIM" JSBSIM=1 build-jsbsim/openwing_sim
else make -s -C "$SIM" build/openwing_sim; fi

cd "$SIM"
if [ $rviz -eq 0 ]; then
    exec "$bin" --no-report "${args[@]}"
fi

set +u; source "$ROS_SETUP"; set -u
if [ ! -f "$WS/install/setup.bash" ] || [ -n "$(find "$WS/src" -newer "$WS/install/setup.bash" -type f | head -1)" ]; then
    (cd "$WS" && colcon build --packages-select openwing_viz >/dev/null)
fi
set +u; source "$WS/install/setup.bash"; set -u

ros2 launch openwing_viz sim_viz.launch.py port:="$PORT" &
launch_pid=$!
trap 'kill $launch_pid 2>/dev/null; wait $launch_pid 2>/dev/null' EXIT INT TERM
sleep 3
"$bin" --no-report --viz "$PORT" "${args[@]}" || true
echo "Flight finished. RViz stays open: close it or press Ctrl-C to quit."
wait $launch_pid
