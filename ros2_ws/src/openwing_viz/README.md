# openwing_viz: watch the SITL in RViz2

```
sim/tools/viz.sh scenarios/02_auto_mission.scn            # one command: build, bridge, RViz, sim
```

Manual:

```
source /opt/ros/humble/setup.bash
cd ros2_ws && colcon build --packages-select openwing_viz && source install/setup.bash
ros2 launch openwing_viz sim_viz.launch.py                # bridge + RViz2 (port:=14660)
sim/build/openwing_sim --viz 14660 -r scenarios/02_auto_mission.scn   # in another shell
```

Rebuild after editing the package (`colcon build`); on this setuptools `--symlink-install` copies.

## What you see

| Item | Meaning |
|---|---|
| Light grey aircraft (`ow/truth`) | true pose from the flight model (in-house or JSBSim) |
| Orange translucent aircraft (`ow/estimate`) | firmware estimate: AHRS attitude at GPS position + baro altitude (true position when no GPS fix) |
| White path / orange line | true trajectory / firmware GPS fixes |
| Blue spheres + line, yellow = active | AUTO mission waypoints |
| Green disc | home |
| Magenta circle | LOITER / RTL circle |
| Cyan arrow | wind (2 m per m/s) |
| HUD text | mode, armed, altitude vs estimate, airspeed, throttle, estimate - truth attitude error |

Views: "Follow aircraft" (default) and "Overview (map)" in the Views panel. The aircraft is drawn
4x size (`aircraft_scale:=1.0` for true size).

## Interface

The simulator sends one JSON datagram per log row (25 Hz sim time) to UDP `--viz [HOST:]PORT`:
truth `n e alt roll pitch yaw`, estimate `est_roll est_pitch est_yaw est_alt gps`, `mode armed crashed`,
`home waypoints wp_index circle`, `airspeed groundspeed vs throttle wind_n wind_e bat_v`, and `run`
(start time of that simulator process; the bridge follows the newest run). Simulator frame is NED +
height, aerospace Euler degrees; the bridge converts to REP 103 (map ENU, body FLU). Any other viewer
(FlightGear, Foxglove, a plot script) can consume the same stream.
