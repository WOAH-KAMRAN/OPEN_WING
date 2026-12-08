#!/usr/bin/env node
// End-to-end: the GCS Vehicle code against the real firmware in the simulator, over the
// simulator's WebSocket bridge (exactly what the browser does in 'Simulator' mode).
//   node gcs/tests/sim_e2e.mjs             (builds nothing: run `make -C sim` first)
//   node gcs/tests/sim_e2e.mjs --bridge    sim -> UDP -> gcs/bridge/bridge.mjs -> WebSocket
import { spawn } from 'child_process';
import path from 'path';
import { fileURLToPath } from 'url';
import { wsConnect } from '../bridge/wsmini.mjs';
import { Vehicle, MAV } from '../gcs/mavlink/vehicle.js';

const here = path.dirname(fileURLToPath(import.meta.url));
const SIM = path.resolve(here, '../../sim/build/openwing_sim');
const PORT = 18000 + Math.floor(Math.random() * 1000);
const sleep = (ms) => new Promise(r => setTimeout(r, ms));
let failures = 0, checks = 0;
const check = (ok, what, extra = '') => { checks++; if (!ok) failures++; console.log(`${ok ? '  ok  ' : '  FAIL'} ${what}${extra ? '  ' + extra : ''}`); };
async function until(cond, ms, step = 50) { const t = Date.now(); while (Date.now() - t < ms) { if (cond()) return true; await sleep(step); } return cond(); }

const viaBridge = process.argv.includes('--bridge');
const UDP = PORT + 1000;
const simArgs = viaBridge ? ['--mavlink', `127.0.0.1:${UDP}`] : ['--ws', String(PORT)];
const bridge = viaBridge
  ? spawn(process.execPath, [path.resolve(here, '../bridge/bridge.mjs'), '--udp', String(UDP), '--ws', String(PORT)], { stdio: 'ignore' })
  : null;
if (bridge) await sleep(300);
const sim = spawn(SIM, ['-q', '-r', '1', ...simArgs, '-o', path.join(here, 'out'), path.join(here, 'gcs_bench.scn')], { stdio: 'ignore' });
console.log(viaBridge ? `sim -> UDP ${UDP} -> bridge -> ws ${PORT}` : `sim ws ${PORT}`);
let ws = null;
for (let i = 0; i < 40 && !ws; i++) { await sleep(100); ws = await wsConnect(`ws://127.0.0.1:${PORT}`).catch(() => null); }
if (!ws) { console.log('could not connect'); sim.kill(); bridge?.kill(); process.exit(2); }

const v = new Vehicle((b) => ws.send(b));
ws.onData = (d) => v.receive(new Uint8Array(d));
let consoleText = '';
v.onConsole((t) => { consoleText += t; });
v.start();

try {
  check(await until(() => v.state.link.connected, 8000), 'heartbeat from the FC');
  check(v.state.link.autopilot === 3 || v.state.link.autopilot === 0, 'autopilot id', String(v.state.link.autopilot));
  check(await until(() => v.state.modes.length === 6 && v.state.modes.some(m => m.name === 'RTL' && m.custom === 11), 3000), 'AVAILABLE_MODES -> mode names');
  check(await until(() => v.state.attitude.roll !== 0 || v.state.attitude.pitch !== 0, 3000), 'ATTITUDE streaming');
  check(await until(() => v.state.battery.voltage > 10, 3000), 'battery voltage', v.state.battery.voltage.toFixed(2) + ' V');

  const pr = await v.fetchParams();
  const n = Object.keys(v.state.params).length;
  check(pr.ok && n === v.state.paramCount && n > 40, 'parameter list complete', `${n}/${v.state.paramCount}`);
  check(await v.setParam('RTL_ALT', 80) === 80, 'PARAM_SET RTL_ALT 80');
  check(await v.setParam('RTL_ALT', 9999) === 80, 'out-of-range PARAM_SET refused (value stays 80)');

  const wps = [{ lat: 47.3990, lon: 8.5450, alt: 60 }, { lat: 47.3990, lon: 8.5490, alt: 70 }, { lat: 47.3970, lon: 8.5490, alt: 60 }];
  const up = await v.uploadMission(wps);
  check(up.ok, 'mission upload', up.result);
  const down = await v.downloadMission();
  check(down.ok && down.items.length === 3 && down.items.every((w, i) => Math.abs(w.lat - wps[i].lat) < 1e-6 && Math.abs(w.lon - wps[i].lon) < 1e-6 && w.alt === wps[i].alt),
    'mission download matches', JSON.stringify(down.items?.[1]));

  let r = await v.setMode(2);
  check(r.ok && await until(() => v.state.mode.name === 'STABILIZE', 2000), 'set mode STABILIZE', r.result);
  r = await v.setMode(7);
  check(!r.ok && r.result === 'UNSUPPORTED', 'unsupported mode number rejected', r.result);

  check(await until(() => v.state.gps.fixType >= 3 && v.state.home.valid, 15000), 'GPS fix and home position');
  check(await until(() => v.state.messages.some(m => /RC failsafe verified/.test(m.text)), 8000), 'STATUSTEXT messages arrive');
  r = await v.arm(true);
  check(r.ok && await until(() => v.state.mode.armed, 2000), 'arm', r.result + ' ' + (v.state.messages.filter(m => /refused/i.test(m.text)).pop()?.text || ''));
  r = await v.arm(false);
  check(r.ok && await until(() => !v.state.mode.armed, 2000), 'disarm', r.result);

  r = await v.calibrate('gyro');
  check(r.ok, 'gyro calibration', r.result);

  v.shell('PARAM GET RTL_ALT');
  check(await until(() => consoleText.includes('RTL_ALT = 80'), 3000), 'shell (SERIAL_CONTROL) answers', JSON.stringify(consoleText.slice(-60)));

  const c = await v.clearMission();
  check(c.ok && v.state.mission.items.length === 0, 'mission clear', c.result);
  check(v.state.link.crcErrors === 0, 'no CRC errors', `${v.state.link.frames} frames`);
} finally {
  v.stop();
  ws.close();
  sim.kill();
  bridge?.kill();
}
console.log(`\n${checks} checks, ${failures} failures`);
process.exit(failures ? 1 : 0);
