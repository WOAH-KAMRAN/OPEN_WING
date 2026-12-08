# OpenWing GCS

A browser ground station for OpenWing that speaks **MAVLink v2** (common dialect, ArduPlane mode
numbers), the same protocol the firmware sends to QGroundControl. QGC still works and covers more;
this app is a lighter tool built around this firmware: its parameter table, its calibrations
and its command line.

## Run

```bash
cd gcs
npm install
npm run dev            # http://localhost:3000
npm run build          # static build in dist/
```

Connections:

| Choose | For | Start first |
|---|---|---|
| **Simulator (WebSocket)** | SITL | `sim/build/openwing_sim -r -i --ws 8080` (any scenario works too) |
| **USB serial** | aircraft on USB (Chrome / Edge, Web Serial) | nothing. 115200 for `esp32_bench` / `xiao_s3`, 921600 for `esp32_flight` |
| **UDP bridge (WebSocket)** | companion computer, telemetry radio via mavproxy, `openwing_sim --mavlink` | `node bridge/bridge.mjs` (UDP 14550 ↔ ws://localhost:8765) |

The GCS sends its own HEARTBEAT at 1 Hz. The firmware switches its telemetry port from the text
CLI to MAVLink when it hears one. Text that arrives before that (boot log, CLI) appears under Messages.

## Pages

- **Flight**: attitude, position, speeds, battery, RC inputs, servo outputs. Arm, disarm, force
  disarm (asks first), Return home, Land at home (asks first), and a button for every mode the FC lists in AVAILABLE_MODES.
  Each button shows the FC's COMMAND_ACK result. The transmitter's mode switch still has the last word.
- **Map & Mission**: aircraft track, home, and the loaded mission. Click to add waypoints, drag
  to move them, and set the altitude per waypoint (above home). Upload, download, clear. *Go*
  sends MISSION_SET_CURRENT.
- **Parameters**: every parameter, grouped as in `firmware/src/params/params.h`, with default,
  range, notes and reboot/armed-lock flags. Out-of-range values are blocked in the page, and the FC
  checks them again. The FC saves each write to flash.
- **Calibration**: gyro, six-position accelerometer and level, with the FC's progress messages.
- **Messages & Console**: STATUSTEXT log, plus the FC command line over MAVLink
  (SERIAL_CONTROL, shell device). It is the same CLI as on USB: `HELP`, `STATUS`, `PARAM GET …`.

A status bar on every page shows mode, armed state, GPS, battery, RC, IMU and baro health
(SYS_STATUS), and the latest message.

## Layout

```
gcs/
├── gcs/                    the app (Vite root)
│   ├── mavlink/
│   │   ├── messages.js     GENERATED: message layouts + CRC_EXTRA from firmware/lib/mavlink
│   │   ├── param_meta.js   GENERATED: parameter ranges/notes from firmware/src/params/params.h
│   │   ├── codec.js        MAVLink v2 parser/encoder (v1 receive), X.25 CRC, payload truncation
│   │   └── vehicle.js      vehicle state + command/param/mission/shell protocols (no UI)
│   ├── communication/      byte transports: Web Serial, WebSocket
│   ├── app/                pages (dashboard, map, params, calibration, console, statusbar)
│   └── widgets/            horizon, compass, aircraft, gauge
├── bridge/bridge.mjs       UDP <-> WebSocket bridge, no dependencies
├── tools/gen_mavlink.py    regenerates mavlink/messages.js and param_meta.js
└── tests/
```

After changing `params.h` or updating the vendored MAVLink headers, run `npm run gen`.

## Tests

```bash
npm test               # codec (byte vectors from pymavlink) + vehicle store against a scripted FC
make -C ../sim         # then:
npm run test:sim       # the real firmware in the simulator, over its WebSocket and over the UDP bridge:
                       # heartbeat, modes, params, mission up/down, arm/disarm, calibration, shell
```
