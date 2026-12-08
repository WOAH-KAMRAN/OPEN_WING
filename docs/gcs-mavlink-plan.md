# GCS plan: move the React GCS to MAVLink

> **Status (2026-12-09): implemented**, items 1–10. Item 11 was done differently: Node tests against a scripted FC
> and against the real firmware in the simulator, instead of tlog replay and Playwright. Two choices differ from the
> plan below: the MAVLink code is generated from the firmware's own C headers (`gcs/tools/gen_mavlink.py`) instead
> of an npm library, and Land (MAV_CMD_NAV_LAND) means "return home and land there", as the firmware implements it.
> See `gcs/README.md`.

The firmware now speaks MAVLink v2 only. The GCS in `gcs/` still parses the old 64-byte packet,
sends a binary command format the firmware never understood, and expects a WebSocket the firmware
does not serve. This is the plan to fix it. QGroundControl already works as a stopgap.

## Goals

1. Live telemetry: attitude, mode, armed state, GPS/map, altitude, battery, failsafe states.
2. Working controls: arm/disarm, mode change, RTL, land, parameter editing, mission upload.
3. Calibration wizard (gyro, level, battery), the same commands `tools/calibrate.py` uses.
4. One code path for every transport: USB serial, UDP (companion computer / mavlink-router),
   the simulator.

## Transport

Browsers cannot open UDP, and Web Serial only works in Chromium. Plan:

- **Serial** (bench): Web Serial API, raw MAVLink bytes.
- **Everything else**: a small bridge (`gcs/bridge/`, Node or Python, ~100 lines) that relays
  MAVLink between UDP 14550 / a serial port and a WebSocket. The sim's bridge (`sim/src/ws_bridge.cpp`)
  forwards the FC's port bytes instead of decoding the old packet.
- The GCS only ever sees a byte stream of MAVLink frames.

## MAVLink in the browser

Use a generated TypeScript/JS MAVLink library for the common dialect (e.g. `node-mavlink` /
`mavlink-mappings`, or generate with `mavgen --lang=TypeScript`). Pin the version.

## Work items

| # | Item | Notes |
|---|---|---|
| 1 | Transport layer + MAVLink parser, send our HEARTBEAT at 1 Hz | the FC stays in text mode until it hears one |
| 2 | Replace `protocol_parser.js` / `state_manager.js` with a MAVLink state store | HEARTBEAT (mode = ArduPlane numbers, armed flag), ATTITUDE, GLOBAL_POSITION_INT, GPS_RAW_INT, VFR_HUD, SYS_STATUS, BATTERY_STATUS, HOME_POSITION, RC_CHANNELS, MISSION_CURRENT |
| 3 | Map: aircraft from GLOBAL_POSITION_INT, home from HOME_POSITION | |
| 4 | Status bar: battery V / % / state, RC failsafe, GPS fix + sats, IMU health (SYS_STATUS health bits) | |
| 5 | Messages panel: STATUSTEXT with severity colours | arm refusals and failsafes appear here |
| 6 | Controls: arm/disarm (COMMAND_LONG 400), mode (DO_SET_MODE 176 with custom mode), RTL (20), land (21); show COMMAND_ACK result | remove `encodeSetPid` and the old binary commands |
| 7 | Parameter editor: PARAM_REQUEST_LIST, edit with PARAM_SET, show range from a bundled table | PID page becomes a filtered view |
| 8 | Mission planner: click waypoints, upload with the mission protocol (relative altitude, NAV_WAYPOINT), download, clear | max 10 waypoints |
| 9 | Calibration wizard: MAV_CMD_PREFLIGHT_CALIBRATION (gyro p1=1, level p5=2), battery via BATT_V_MULT | |
| 10 | Console tab: SERIAL_CONTROL shell (device 10) | same CLI as USB |
| 11 | Tests: replay recorded MAVLink logs (tlog) into the store; Playwright smoke test against the sim | |

Order: 1 -> 2 -> 5 -> 3/4 -> 6 -> 7 -> 8 -> 9/10 -> 11. Items 1-6 make the GCS useful again.
