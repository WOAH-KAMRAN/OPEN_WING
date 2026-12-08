// Vehicle store against a scripted fake FC: acks, timeouts, parameter retry, mission protocol.
import { Vehicle } from '../gcs/mavlink/vehicle.js';
import { MavlinkParser, MavlinkEncoder } from '../gcs/mavlink/codec.js';

let fail = 0, n = 0;
const check = (ok, what) => { n++; if (!ok) { fail++; console.log('FAIL', what); } };

let clock = 1000;
class FakeFC {
  constructor() {
    this.enc = new MavlinkEncoder(1, 1);
    this.parser = new MavlinkParser();
    this.params = [['RTL_ALT', 50], ['WP_RADIUS', 30], ['ARM_CHECKS', 1]];
    this.dropParam = 1;   // first PARAM_REQUEST_LIST loses index 1
    this.mission = [];
    this.rx = [];
    this.v = null;
  }
  out(name, f) { this.v.receive(this.enc.encode(name, f)); }
  hb(armed = false) { this.out('HEARTBEAT', { type: 1, autopilot: 3, base_mode: armed ? 0x81 : 1, custom_mode: 5, system_status: 3, mavlink_version: 3 }); }
  in(bytes) {
    for (const m of this.parser.feed(bytes).messages) { this.rx.push(m); queueMicrotask(() => this.handle(m)); }
  }
  handle(m) {
    switch (m.name) {
      case 'COMMAND_LONG':
        if (m.command === 400) this.out('COMMAND_ACK', { command: 400, result: m.param1 === 1 ? 1 : 0 });
        if (m.command === 176) this.out('COMMAND_ACK', { command: 176, result: 0 });
        break;   // 20 (RTL) never answered -> timeout
      case 'PARAM_REQUEST_LIST':
        this.params.forEach(([id, v], i) => { if (i !== this.dropParam) this.out('PARAM_VALUE', { param_id: id, param_value: v, param_type: 9, param_count: 3, param_index: i }); });
        this.dropParam = -1;
        break;
      case 'PARAM_REQUEST_READ': {
        const [id, v] = this.params[m.param_index];
        this.out('PARAM_VALUE', { param_id: id, param_value: v, param_type: 9, param_count: 3, param_index: m.param_index });
        break;
      }
      case 'PARAM_SET': {
        const i = this.params.findIndex(p => p[0] === m.param_id);
        if (m.param_value <= 300) this.params[i][1] = m.param_value;
        this.out('PARAM_VALUE', { param_id: m.param_id, param_value: this.params[i][1], param_type: 9, param_count: 3, param_index: i });
        break;
      }
      case 'MISSION_COUNT': this.upCount = m.count; this.up = []; this.out('MISSION_REQUEST_INT', { target_system: 255, target_component: 190, seq: 0 }); break;
      case 'MISSION_ITEM_INT':
        this.up.push(m);
        if (this.up.length < this.upCount) this.out('MISSION_REQUEST_INT', { target_system: 255, target_component: 190, seq: this.up.length });
        else { this.mission = this.up; this.out('MISSION_ACK', { target_system: 255, target_component: 190, type: 0 }); }
        break;
      case 'MISSION_REQUEST_LIST': this.out('MISSION_COUNT', { target_system: 255, target_component: 190, count: this.mission.length }); break;
      case 'MISSION_REQUEST_INT': { const it = this.mission[m.seq]; this.out('MISSION_ITEM_INT', { ...it, target_system: 255, target_component: 190 }); break; }
      default: break;
    }
  }
}

const fc = new FakeFC();
const v = new Vehicle((b) => fc.in(b), { now: () => clock });
fc.v = v;
const tick = async (ms) => { for (let t = 0; t < ms; t += 250) { clock += 250; v.tick(); await new Promise(r => setImmediate(r)); } };

v.tick();
check(fc.rx.some(m => m.name === 'HEARTBEAT' && m.type === 6), 'GCS heartbeat sent');
fc.hb();
check(v.state.link.connected && v.state.mode.name === 'FBWA', 'connected, mode name from default table');

let r = await v.arm(false);
check(r.ok && r.result === 'ACCEPTED', 'disarm acked');
r = await v.arm(true);
check(!r.ok && r.result === 'TEMPORARILY_REJECTED', 'arm rejection reported');
const rtl = v.rtl();
await tick(3000);
r = await rtl;
check(!r.ok && r.result === 'TIMEOUT', 'unanswered command times out');

const pf = v.fetchParams();
await tick(2000);
await new Promise(r => setImmediate(r));
await tick(2000);
r = await pf;
check(r.ok && Object.keys(v.state.params).length === 3, 'missing parameter re-requested');
check(fc.rx.some(m => m.name === 'PARAM_REQUEST_READ' && m.param_index === 1), 'PARAM_REQUEST_READ for index 1');
check(await v.setParam('RTL_ALT', 80) === 80, 'param set');
check(await v.setParam('RTL_ALT', 900) === 80, 'refused param returns FC value');

const wps = [{ lat: 47.1, lon: 8.1, alt: 60 }, { lat: 47.2, lon: 8.2, alt: 70 }];
r = await v.uploadMission(wps);
check(r.ok && fc.mission.length === 2 && fc.mission[1].x === 472000000 && fc.mission[1].frame === 6 && fc.mission[1].command === 16, 'mission upload');
v.state.mission.items = [];
r = await v.downloadMission();
check(r.ok && r.items.length === 2 && r.items[1].alt === 70 && v.state.mission.items.length === 2, 'mission download');
check(fc.rx.filter(m => m.name === 'MISSION_ACK').length === 1, 'download acknowledged');

fc.out('STATUSTEXT', { severity: 4, text: 'Failsafe: RC lost' });
check(v.state.messages.some(m => m.text === 'Failsafe: RC lost' && m.severity === 4), 'STATUSTEXT stored');

let shellOut = '';
v.onConsole((t) => { shellOut += t; });
fc.out('SERIAL_CONTROL', { device: 10, flags: 1, count: 4, data: [111, 119, 62, 32] });
check(shellOut === 'ow> ', 'shell reply delivered');
v.shell('HELP');
const sc = fc.rx.filter(m => m.name === 'SERIAL_CONTROL').pop();
check(sc && sc.device === 10 && sc.count === 5 && String.fromCharCode(...sc.data.slice(0, 5)) === 'HELP\n', 'shell line sent');

await tick(3500);
check(!v.state.link.connected, 'link lost after 3 s without heartbeat');

console.log(`vehicle: ${n} checks, ${fail} failures`);
process.exit(fail ? 1 : 0);
