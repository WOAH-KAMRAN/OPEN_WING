// MAVLink codec checks. Vectors in fixtures/pymavlink_vectors.json were packed by pymavlink 2.4
// (common dialect, MAVLink 2), so this checks byte compatibility without needing Python.
import fs from 'fs';
import { MavlinkParser, MavlinkEncoder } from '../gcs/mavlink/codec.js';

let fail = 0, n = 0;
const check = (ok, what) => { n++; if (!ok) { fail++; console.log('FAIL', what); } };
const vec = JSON.parse(fs.readFileSync(new URL('./fixtures/pymavlink_vectors.json', import.meta.url)));
const close = (a, b) => (typeof b === 'number' ? Math.abs(Number(a) - b) < 1e-5 : a === b);

for (const v of vec) {
  const { messages } = new MavlinkParser().feed(Uint8Array.from(Buffer.from(v.hex, 'hex')));
  check(messages.length === 1 && messages[0].name === v.name, `decode ${v.name}`);
  for (const [k, want] of Object.entries(v.fields)) check(close(messages[0]?.[k], want), `${v.name}.${k}`);
}

// Round trip, including v2 trailing-zero truncation
const enc = new MavlinkEncoder(255, 190);
const f = enc.encode('COMMAND_LONG', { target_system: 1, target_component: 1, command: 400, param1: 1 });
check(f[1] < 33, 'COMMAND_LONG payload truncated');
const rt = new MavlinkParser().feed(f).messages[0];
check(rt && rt.command === 400 && rt.param1 === 1 && rt.param7 === 0 && rt.sysid === 255, 'COMMAND_LONG round trip');
const pv = enc.encode('PARAM_SET', { param_id: 'NAVL1_PERIOD', param_value: 17.5, param_type: 9 });
const pr = new MavlinkParser().feed(pv).messages[0];
check(pr.param_id === 'NAVL1_PERIOD' && pr.param_value === 17.5, 'PARAM_SET round trip');
check(enc.encode('HEARTBEAT', {})[4] === 2, 'sequence increments');

// Stream: text between frames, byte-by-byte delivery, a corrupted frame skipped
const good = Buffer.from(vec[0].hex, 'hex');
const bad = Buffer.from(good); bad[12] ^= 0xff;
const stream = Buffer.concat([Buffer.from('ow> '), bad, good, Buffer.from('ok\n'), good]);
const p = new MavlinkParser();
let msgs = 0, text = '';
for (const b of stream) { const r = p.feed(Uint8Array.of(b)); msgs += r.messages.length; text += r.text; }
check(msgs === 2, `two good frames from stream (got ${msgs})`);
check(p.stats.crcErrors === 1, 'one CRC error counted');
check(text.startsWith('ow> ') && text.endsWith('ok\n'), 'text passed through');

console.log(`codec: ${n} checks, ${fail} failures`);
process.exit(fail ? 1 : 0);
