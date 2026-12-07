#!/usr/bin/env bash
# Fire test: fly every scenario in order, live, with RViz2 and QGroundControl attached.
#
#   sim/tools/fire_test.sh                       all scenarios, 2x real time
#   sim/tools/fire_test.sh -r 1                  real time (about 33 min)
#   sim/tools/fire_test.sh --jsbsim              JSBSim trainer instead of the in-house model
#   sim/tools/fire_test.sh 02 03 09              only these scenarios (number prefixes)
#
# Starts the RViz bridge once (port OW_VIZ_PORT, default 14670) and QGroundControl if it is not
# running (OW_QGC_BIN, else ~/Applications/QGroundControl*.AppImage), then runs each scenario
# with --viz and --mavlink 127.0.0.1:14550. Prints a PASS/FAIL table at the end; RViz stays open.
set -eo pipefail
SIM=$(cd "$(dirname "$0")/.." && pwd)
WS=$SIM/../ros2_ws
PORT=${OW_VIZ_PORT:-14670}
ROS_SETUP=${ROS_SETUP:-/opt/ros/humble/setup.bash}
OUT=$SIM/out-fire

rt=2
bin=$SIM/build/openwing_sim
extra=()
picks=()
while [ $# -gt 0 ]; do
    case $1 in
        -r) rt=$2; shift ;;
        --jsbsim) bin=$SIM/build-jsbsim/openwing_sim; extra+=(--set "fdm jsbsim") ;;
        --set) extra+=(--set "$2"); shift ;;
        *) picks+=("$1") ;;
    esac
    shift
done

if [ "$bin" = "$SIM/build-jsbsim/openwing_sim" ]; then make -s -C "$SIM" JSBSIM=1 build-jsbsim/openwing_sim
else make -s -C "$SIM" build/openwing_sim; fi

scenarios=()
if [ ${#picks[@]} -eq 0 ]; then
    for f in "$SIM"/scenarios/*.scn; do scenarios+=("$f"); done
else
    for p in "${picks[@]}"; do for f in "$SIM"/scenarios/${p}*.scn; do scenarios+=("$f"); done; done
fi

# ---- QGroundControl -----------------------------------------------------------------------
if ! pgrep -f "[Q]GroundControl" >/dev/null; then
    qgc=${OW_QGC_BIN:-$(ls "$HOME"/Applications/QGroundControl*.AppImage 2>/dev/null | head -1)}
    if [ -n "$qgc" ] && [ -x "$qgc" ]; then
        echo "Starting QGroundControl: $qgc"
        "$qgc" >/dev/null 2>&1 &
        sleep 8
    else
        echo "QGroundControl not found (set OW_QGC_BIN): MAVLink is still sent to UDP 14550."
    fi
fi

# ---- RViz2 ---------------------------------------------------------------------------------
set +u; source "$ROS_SETUP"; set -u
if [ ! -f "$WS/install/setup.bash" ] || [ -n "$(find "$WS/src" -newer "$WS/install/setup.bash" -type f | head -1)" ]; then
    (cd "$WS" && colcon build --packages-select openwing_viz >/dev/null)
fi
set +u; source "$WS/install/setup.bash"; set -u
ros2 launch openwing_viz sim_viz.launch.py port:="$PORT" >/dev/null 2>&1 &
launch_pid=$!
trap 'kill $launch_pid 2>/dev/null; wait $launch_pid 2>/dev/null' EXIT INT TERM
sleep 4

# ---- Missions --------------------------------------------------------------------------------
cd "$SIM"
mkdir -p "$OUT"
results=()
i=0
for scn in "${scenarios[@]}"; do
    i=$((i + 1))
    name=$(basename "$scn" .scn)
    title=$(sed -n 's/^name //p' "$scn")
    echo
    echo "=================================================================================="
    echo " [$i/${#scenarios[@]}] $name: $title"
    echo "=================================================================================="
    sed -n 's/^description /  /p' "$scn" | fold -s -w 90
    verdict=$("$bin" --no-report -r "$rt" --viz "$PORT" --mavlink 127.0.0.1:14550 "${extra[@]}" \
                  -o "$OUT/$name" "$scn" | tee /dev/stderr | tail -1) || true
    results+=("$verdict")
    sleep 3
done

echo
echo "================================ FIRE TEST RESULT ================================"
fails=0
for r in "${results[@]}"; do
    echo "  $r"
    case $r in FAIL*|XPASS*) fails=$((fails + 1)) ;; esac
done
echo "  ${#results[@]} scenarios, $fails unexpected. Logs: $OUT/<scenario>/"
echo "RViz stays open: close it or press Ctrl-C to quit."
wait $launch_pid
