#!/usr/bin/env bash
# Fetch and build JSBSim (static library) and assemble the JSBSim root directory used by
# `make JSBSIM=1`. Everything goes to sim/third_party/ (not committed).
#
#   sim/tools/get_jsbsim.sh            # JSBSim v1.3.3 + aircraft
#   cd sim && make JSBSIM=1 && ./build-jsbsim/openwing_sim --set "fdm jsbsim" scenarios/01_fbwa_flight.scn
#
# Aircraft in the root:
#   openwing_trainer  JSBSim twin of the in-house trainer (generated from src/aircraft.h)
#   Rascal110         FlightGear's Rascal 110 RC model (GPL-2.0, from github.com/FGMEMBERS/Rascal),
#                     downloaded here, never committed to this repository.
set -euo pipefail
cd "$(dirname "$0")/.."
SIM=$(pwd)
TP=$SIM/third_party
JSBSIM_TAG=${JSBSIM_TAG:-v1.3.3}
mkdir -p "$TP"

if [ ! -d "$TP/jsbsim-src" ]; then
    git clone --depth 1 --branch "$JSBSIM_TAG" https://github.com/JSBSim-Team/jsbsim.git "$TP/jsbsim-src"
fi
if [ ! -f "$TP/jsbsim/lib/libJSBSim.a" ]; then
    cmake -S "$TP/jsbsim-src" -B "$TP/jsbsim-build" -DCMAKE_BUILD_TYPE=Release \
        -DBUILD_SHARED_LIBS=OFF -DBUILD_PYTHON_MODULE=OFF -DBUILD_DOCS=OFF -DBUILD_JULIA_PACKAGE=OFF \
        -DCMAKE_INSTALL_PREFIX="$TP/jsbsim" -DCMAKE_POSITION_INDEPENDENT_CODE=ON
    cmake --build "$TP/jsbsim-build" -j"$(nproc)"
    cmake --install "$TP/jsbsim-build"
fi

if [ ! -d "$TP/rascal-src" ]; then
    git clone --depth 1 https://github.com/FGMEMBERS/Rascal.git "$TP/rascal-src"
fi

ROOT=$TP/jsbsim-root
rm -rf "$ROOT"
mkdir -p "$ROOT/aircraft/openwing_trainer" "$ROOT/aircraft/rascal110" "$ROOT/engine" "$ROOT/systems"
python3 "$SIM/jsbsim/gen_trainer.py" > "$ROOT/aircraft/openwing_trainer/openwing_trainer.xml"
sed 's/name="Rascal110[^"]*"/name="rascal110"/' "$TP/rascal-src/Rascal110-JSBSim.xml" > "$ROOT/aircraft/rascal110/rascal110.xml"
cp "$TP/rascal-src/Engines/"*.xml "$ROOT/engine/"
echo "JSBSim root ready: $ROOT"
ls "$ROOT/aircraft"
