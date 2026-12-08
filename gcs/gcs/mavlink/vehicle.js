// Vehicle: everything the GCS knows about the flight controller, fed by MAVLink.
//
// One instance per connection. The transport hands raw bytes to receive(); the vehicle sends
// through the `send` callback. Telemetry lands in `state`; subscribers are notified (throttled
// by the UI). Commands return promises resolved by COMMAND_ACK; parameters and missions use the
// standard MAVLink micro-protocols with retries. Runs in the browser and in Node (tests).
import { MavlinkParser, MavlinkEncoder } from './codec.js';

export const MAV = {
  // MAV_CMD
  CMD_ARM_DISARM: 400, CMD_DO_SET_MODE: 176, CMD_RTL: 20, CMD_LAND: 21, CMD_PREFLIGHT_CALIBRATION: 241,
  CMD_PREFLIGHT_STORAGE: 245, CMD_REBOOT: 246, CMD_REQUEST_MESSAGE: 512,
  // MAV_RESULT
  RESULT: ['ACCEPTED', 'TEMPORARILY_REJECTED', 'DENIED', 'UNSUPPORTED', 'FAILED', 'IN_PROGRESS', 'CANCELLED'],
  // MAV_MISSION_RESULT
  MISSION_RESULT: ['ACCEPTED', 'ERROR', 'UNSUPPORTED_FRAME', 'UNSUPPORTED', 'NO_SPACE', 'INVALID', 'INVALID_PARAM1',
    'INVALID_PARAM2', 'INVALID_PARAM3', 'INVALID_PARAM4', 'INVALID_PARAM5_X', 'INVALID_PARAM6_Y', 'INVALID_PARAM7',
    'INVALID_SEQUENCE', 'DENIED', 'OPERATION_CANCELLED'],
  MODE_FLAG_ARMED: 0x80, MODE_FLAG_CUSTOM: 0x01,
  FRAME_GLOBAL_RELATIVE_ALT_INT: 6, NAV_WAYPOINT: 16,
  SERIAL_DEV_SHELL: 10, SERIAL_FLAG_REPLY: 1, SERIAL_FLAG_RESPOND: 2, SERIAL_FLAG_EXCLUSIVE: 4,
  PARAM_TYPE_REAL32: 9,
  // SYS_STATUS sensor bits
  SENSOR_GYRO: 0x01, SENSOR_ACCEL: 0x02, SENSOR_MAG: 0x04, SENSOR_BARO: 0x08, SENSOR_GPS: 0x20,
  SENSOR_RC: 0x10000, SENSOR_AHRS: 0x200000, SENSOR_BATTERY: 0x2000000,
  MAV_STATE: ['UNINIT', 'BOOT', 'CALIBRATING', 'STANDBY', 'ACTIVE', 'CRITICAL', 'EMERGENCY', 'POWEROFF', 'TERMINATION'],
  SEVERITY: ['EMERGENCY', 'ALERT', 'CRITICAL', 'ERROR', 'WARNING', 'NOTICE', 'INFO', 'DEBUG'],
};

// ArduPlane mode numbers the firmware uses (until AVAILABLE_MODES arrives)
export const DEFAULT_MODES = [
  { custom: 0, name: 'MANUAL' }, { custom: 2, name: 'STABILIZE' }, { custom: 5, name: 'FBWA' },
  { custom: 10, name: 'AUTO' }, { custom: 11, name: 'RTL' }, { custom: 12, name: 'LOITER' },
];

const HEARTBEAT_TIMEOUT_MS = 3000;
const CMD_TIMEOUT_MS = 2500;
const PARAM_TIMEOUT_MS = 1500;
const MISSION_TIMEOUT_MS = 2500;
const MAX_MESSAGES = 200;

function initialState() {
  return {
    link: { connected: false, lastHeartbeat: 0, sysid: 0, compid: 0, autopilot: 0, frames: 0, crcErrors: 0 },
    mode: { custom: -1, name: '—', armed: false, systemStatus: 0 },
    attitude: { roll: 0, pitch: 0, yaw: 0, rollspeed: 0, pitchspeed: 0, yawspeed: 0 },
    gps: { fixType: 0, lat: 0, lon: 0, altMsl: 0, sats: 0, hdop: 0, groundspeed: 0, course: 0 },
    position: { valid: false, lat: 0, lon: 0, altMsl: 0, relAlt: 0, vx: 0, vy: 0, vz: 0, heading: 0 },
    vfr: { airspeed: 0, groundspeed: 0, heading: 0, throttle: 0, alt: 0, climb: 0 },
    home: { valid: false, lat: 0, lon: 0, altMsl: 0 },
    battery: { voltage: 0, current: -1, remaining: -1, consumedMah: -1 },
    sensors: { present: 0, enabled: 0, health: 0 },
    rc: { channels: [], rssi: 0 },
    servo: [],
    mission: { current: 0, total: 0, reached: -1, items: [] },
    params: {},          // name -> { value, index }
    paramCount: 0,
    messages: [],        // { time, severity, text }
    modes: DEFAULT_MODES,
    version: '',
  };
}

export class Vehicle {
  constructor(send, { sysid = 255, compid = 190, now = () => Date.now() } = {}) {
    this.sendBytes = send;
    this.now = now;
    this.parser = new MavlinkParser();
    this.enc = new MavlinkEncoder(sysid, compid);
    this.state = initialState();
    this.listeners = new Set();
    this.pendingCmds = [];          // { command, resolve, deadline }
    this.paramFetch = null;         // { missing:Set, deadline, resolve, retries }
    this.paramWaiters = [];         // { name, resolve, deadline }
    this.missionOp = null;
    this.consoleListeners = new Set();
    this.textBuf = '';
    this.timer = null;
  }

  // ---- lifecycle ---------------------------------------------------------------------------
  start() {
    this.stop();
    this.heartbeat();
    this.timer = setInterval(() => this.tick(), 250);
  }

  stop() {
    if (this.timer) clearInterval(this.timer);
    this.timer = null;
  }

  subscribe(fn) { this.listeners.add(fn); return () => this.listeners.delete(fn); }
  onConsole(fn) { this.consoleListeners.add(fn); return () => this.consoleListeners.delete(fn); }
  notify(what) { for (const fn of this.listeners) fn(this.state, what); }

  send(name, fields) {
    const frame = this.enc.encode(name, fields);
    this.sendBytes(frame);
  }

  target() { return { target_system: this.state.link.sysid || 1, target_component: this.state.link.compid || 1 }; }

  heartbeat() {
    // MAV_TYPE_GCS = 6, MAV_AUTOPILOT_INVALID = 8. The FC answers in MAVLink once it hears this.
    this.send('HEARTBEAT', { type: 6, autopilot: 8, base_mode: 0, custom_mode: 0, system_status: 4, mavlink_version: 3 });
  }

  tick() {
    const t = this.now();
    if (!this._lastHb || t - this._lastHb >= 1000) { this._lastHb = t; this.heartbeat(); }
    const link = this.state.link;
    if (link.connected && t - link.lastHeartbeat > HEARTBEAT_TIMEOUT_MS) {
      link.connected = false;
      this.notify('link');
    }
    // Command timeouts
    for (const c of this.pendingCmds.filter(c => t > c.deadline)) c.resolve({ ok: false, result: 'TIMEOUT' });
    this.pendingCmds = this.pendingCmds.filter(c => t <= c.deadline);
    // Param waiters
    for (const w of this.paramWaiters.filter(w => t > w.deadline)) w.resolve(null);
    this.paramWaiters = this.paramWaiters.filter(w => t <= w.deadline);
    // Param list: re-request missing indices
    const pf = this.paramFetch;
    if (pf && t > pf.deadline) {
      if (pf.retries++ >= 5 || pf.missing.size === 0) {
        this.paramFetch = null;
        pf.resolve({ ok: pf.missing.size === 0, missing: [...pf.missing] });
      } else {
        for (const i of [...pf.missing].slice(0, 10)) this.send('PARAM_REQUEST_READ', { ...this.target(), param_id: '', param_index: i });
        pf.deadline = t + PARAM_TIMEOUT_MS;
      }
    }
    // Mission timeouts
    const mo = this.missionOp;
    if (mo && t > mo.deadline) {
      if (mo.retries++ >= 4) { this.missionOp = null; mo.resolve({ ok: false, result: 'TIMEOUT' }); }
      else { mo.retry(); mo.deadline = t + MISSION_TIMEOUT_MS; }
    }
  }

  // ---- receive -----------------------------------------------------------------------------
  receive(bytes) {
    const { messages, text } = this.parser.feed(bytes);
    const st = this.parser.stats;
    this.state.link.frames = st.frames;
    this.state.link.crcErrors = st.crcErrors;
    if (text) this.handleText(text);
    for (const m of messages) this.handle(m);
  }

  handleText(text) {
    // Text-mode CLI output (before the FC hears our heartbeat): show complete lines.
    this.textBuf += text;
    let nl;
    while ((nl = this.textBuf.indexOf('\n')) >= 0) {
      const line = this.textBuf.slice(0, nl).replace(/\r$/, '');
      this.textBuf = this.textBuf.slice(nl + 1);
      if (line.trim()) this.addMessage(6, line);
    }
    if (this.textBuf.length > 512) this.textBuf = '';
  }

  addMessage(severity, text) {
    const msgs = this.state.messages;
    msgs.push({ time: this.now(), severity, text });
    if (msgs.length > MAX_MESSAGES) msgs.splice(0, msgs.length - MAX_MESSAGES);
    this.notify('messages');
  }

  handle(m) {
    const s = this.state;
    if (m.name !== 'HEARTBEAT' && s.link.sysid && m.sysid !== s.link.sysid) return;
    switch (m.name) {
      case 'HEARTBEAT': {
        if (m.type === 6) return;   // another GCS
        const wasConnected = s.link.connected;
        Object.assign(s.link, { connected: true, lastHeartbeat: this.now(), sysid: m.sysid, compid: m.compid, autopilot: m.autopilot });
        s.mode.custom = m.custom_mode;
        s.mode.name = this.modeName(m.custom_mode);
        s.mode.armed = (m.base_mode & MAV.MODE_FLAG_ARMED) !== 0;
        s.mode.systemStatus = m.system_status;
        if (!wasConnected) this.onConnected();
        this.notify('heartbeat');
        break;
      }
      case 'ATTITUDE':
        Object.assign(s.attitude, { roll: m.roll, pitch: m.pitch, yaw: m.yaw, rollspeed: m.rollspeed, pitchspeed: m.pitchspeed, yawspeed: m.yawspeed });
        this.notify('attitude');
        break;
      case 'GLOBAL_POSITION_INT':
        Object.assign(s.position, {
          valid: m.lat !== 0 || m.lon !== 0, lat: m.lat / 1e7, lon: m.lon / 1e7, altMsl: m.alt / 1000, relAlt: m.relative_alt / 1000,
          vx: m.vx / 100, vy: m.vy / 100, vz: m.vz / 100, heading: m.hdg === 65535 ? s.position.heading : m.hdg / 100,
        });
        this.notify('position');
        break;
      case 'GPS_RAW_INT':
        Object.assign(s.gps, {
          fixType: m.fix_type, lat: m.lat / 1e7, lon: m.lon / 1e7, altMsl: m.alt / 1000, sats: m.satellites_visible === 255 ? 0 : m.satellites_visible,
          hdop: m.eph === 65535 ? 0 : m.eph / 100, groundspeed: m.vel === 65535 ? 0 : m.vel / 100, course: m.cog === 65535 ? 0 : m.cog / 100,
        });
        this.notify('gps');
        break;
      case 'VFR_HUD':
        Object.assign(s.vfr, { airspeed: m.airspeed, groundspeed: m.groundspeed, heading: m.heading, throttle: m.throttle, alt: m.alt, climb: m.climb });
        this.notify('vfr');
        break;
      case 'SYS_STATUS':
        Object.assign(s.sensors, { present: m.onboard_control_sensors_present, enabled: m.onboard_control_sensors_enabled, health: m.onboard_control_sensors_health });
        s.battery.voltage = m.voltage_battery === 65535 ? 0 : m.voltage_battery / 1000;
        s.battery.current = m.current_battery < 0 ? -1 : m.current_battery / 100;
        s.battery.remaining = m.battery_remaining;
        this.notify('sys');
        break;
      case 'BATTERY_STATUS':
        s.battery.consumedMah = m.current_consumed;
        if (m.battery_remaining >= 0) s.battery.remaining = m.battery_remaining;
        this.notify('battery');
        break;
      case 'HOME_POSITION':
        Object.assign(s.home, { valid: true, lat: m.latitude / 1e7, lon: m.longitude / 1e7, altMsl: m.altitude / 1000 });
        this.notify('home');
        break;
      case 'RC_CHANNELS': {
        const ch = [];
        for (let i = 1; i <= Math.min(m.chancount || 8, 18); i++) ch.push(m[`chan${i}_raw`]);
        s.rc = { channels: ch, rssi: m.rssi };
        this.notify('rc');
        break;
      }
      case 'SERVO_OUTPUT_RAW':
        s.servo = [m.servo1_raw, m.servo2_raw, m.servo3_raw, m.servo4_raw];
        this.notify('servo');
        break;
      case 'MISSION_CURRENT':
        s.mission.current = m.seq;
        if (m.total !== undefined && m.total !== 65535) s.mission.total = m.total;
        this.notify('mission');
        break;
      case 'MISSION_ITEM_REACHED':
        s.mission.reached = m.seq;
        this.notify('mission');
        break;
      case 'STATUSTEXT':
        this.addMessage(m.severity, m.text);
        break;
      case 'COMMAND_ACK': {
        const i = this.pendingCmds.findIndex(c => c.command === m.command);
        if (i >= 0) {
          const [c] = this.pendingCmds.splice(i, 1);
          c.resolve({ ok: m.result === 0, result: MAV.RESULT[m.result] || String(m.result) });
        }
        break;
      }
      case 'PARAM_VALUE':
        this.onParamValue(m);
        break;
      case 'AVAILABLE_MODES': {
        if (!this._modes || this._modes.length !== m.number_modes) this._modes = new Array(m.number_modes).fill(null);
        this._modes[m.mode_index - 1] = { custom: m.custom_mode, name: m.mode_name, standard: m.standard_mode };
        if (this._modes.every(Boolean)) {
          s.modes = this._modes.slice();
          s.mode.name = this.modeName(s.mode.custom);
          this.notify('modes');
        }
        break;
      }
      case 'CURRENT_MODE':
        break;   // HEARTBEAT carries the same custom mode
      case 'AUTOPILOT_VERSION': {
        const v = m.flight_sw_version;
        s.version = `${(v >>> 24) & 0xff}.${(v >>> 16) & 0xff}.${(v >>> 8) & 0xff}`;
        this.notify('version');
        break;
      }
      case 'SERIAL_CONTROL':
        if (m.device === MAV.SERIAL_DEV_SHELL && (m.flags & MAV.SERIAL_FLAG_REPLY)) {
          const txt = String.fromCharCode(...m.data.slice(0, m.count));
          for (const fn of this.consoleListeners) fn(txt);
        }
        break;
      default:
        if (m.name.startsWith('MISSION_')) this.onMission(m);
        break;
    }
  }

  onConnected() {
    this.addMessage(6, `Connected to system ${this.state.link.sysid}`);
    this.command(MAV.CMD_REQUEST_MESSAGE, [148]);        // AUTOPILOT_VERSION
    this.command(MAV.CMD_REQUEST_MESSAGE, [435, 0]);     // AVAILABLE_MODES (all)
    this.command(MAV.CMD_REQUEST_MESSAGE, [242]);        // HOME_POSITION
  }

  modeName(custom) {
    const m = this.state.modes.find(x => x.custom === custom);
    return m ? m.name : `MODE ${custom}`;
  }

  // ---- commands ----------------------------------------------------------------------------
  command(command, params = [], timeoutMs = CMD_TIMEOUT_MS) {
    const p = [...params, 0, 0, 0, 0, 0, 0, 0].slice(0, 7);
    this.send('COMMAND_LONG', {
      ...this.target(), command, confirmation: 0,
      param1: p[0], param2: p[1], param3: p[2], param4: p[3], param5: p[4], param6: p[5], param7: p[6],
    });
    return new Promise(resolve => {
      // One outstanding ack per command id: a new request replaces the old one.
      this.pendingCmds = this.pendingCmds.filter(c => {
        if (c.command === command) c.resolve({ ok: false, result: 'SUPERSEDED' });
        return c.command !== command;
      });
      this.pendingCmds.push({ command, resolve, deadline: this.now() + timeoutMs });
    });
  }

  arm(on, force = false) { return this.command(MAV.CMD_ARM_DISARM, [on ? 1 : 0, !on && force ? 21196 : 0]); }
  setMode(custom) { return this.command(MAV.CMD_DO_SET_MODE, [MAV.MODE_FLAG_CUSTOM, custom]); }
  rtl() { return this.command(MAV.CMD_RTL); }
  land() { return this.command(MAV.CMD_LAND); }
  calibrate(kind) {
    // param1 gyro, param5 accel (1 six-position, 2 level)
    const p = { gyro: [1, 0, 0, 0, 0], level: [0, 0, 0, 0, 2], accel: [0, 0, 0, 0, 1] }[kind];
    return this.command(MAV.CMD_PREFLIGHT_CALIBRATION, p, kind === 'accel' ? 200000 : 35000);
  }
  saveParams() { return this.command(MAV.CMD_PREFLIGHT_STORAGE, [1]); }
  reboot() { return this.command(MAV.CMD_REBOOT, [1]); }

  // ---- parameters --------------------------------------------------------------------------
  onParamValue(m) {
    const s = this.state;
    s.params[m.param_id] = { value: m.param_value, index: m.param_index };
    s.paramCount = m.param_count;
    const pf = this.paramFetch;
    if (pf) {
      if (pf.missing.size === 0 && pf.total === 0) {
        pf.total = m.param_count;
        for (let i = 0; i < m.param_count; i++) pf.missing.add(i);
      }
      pf.missing.delete(m.param_index);
      pf.deadline = this.now() + PARAM_TIMEOUT_MS;
      if (pf.total > 0 && pf.missing.size === 0) {
        this.paramFetch = null;
        pf.resolve({ ok: true, missing: [] });
      }
    }
    for (const w of this.paramWaiters.filter(w => w.name === m.param_id)) w.resolve(m.param_value);
    this.paramWaiters = this.paramWaiters.filter(w => w.name !== m.param_id);
    this.notify('params');
  }

  fetchParams() {
    this.send('PARAM_REQUEST_LIST', this.target());
    return new Promise(resolve => {
      this.paramFetch = { missing: new Set(), total: 0, retries: 0, deadline: this.now() + PARAM_TIMEOUT_MS * 2, resolve };
    });
  }

  // Resolves with the value the FC reports back (unchanged if it refused), or null on timeout.
  setParam(name, value) {
    this.send('PARAM_SET', { ...this.target(), param_id: name, param_value: value, param_type: MAV.PARAM_TYPE_REAL32 });
    return new Promise(resolve => this.paramWaiters.push({ name, resolve, deadline: this.now() + PARAM_TIMEOUT_MS }));
  }

  // ---- mission -----------------------------------------------------------------------------
  // items: [{ lat, lon, alt }] (alt metres above home)
  uploadMission(items) {
    if (this.missionOp) return Promise.resolve({ ok: false, result: 'BUSY' });
    const t = this.target();
    return new Promise(resolve => {
      const op = {
        kind: 'upload', items, resolve, retries: 0, deadline: this.now() + MISSION_TIMEOUT_MS,
        retry: () => this.send('MISSION_COUNT', { ...t, count: items.length, mission_type: 0 }),
      };
      this.missionOp = op;
      op.retry();
    });
  }

  downloadMission() {
    if (this.missionOp) return Promise.resolve({ ok: false, result: 'BUSY' });
    const t = this.target();
    return new Promise(resolve => {
      const op = {
        kind: 'download', items: [], count: -1, next: 0, resolve, retries: 0, deadline: this.now() + MISSION_TIMEOUT_MS,
        retry: () => {
          if (op.count < 0) this.send('MISSION_REQUEST_LIST', { ...t, mission_type: 0 });
          else this.send('MISSION_REQUEST_INT', { ...t, seq: op.next, mission_type: 0 });
        },
      };
      this.missionOp = op;
      op.retry();
    });
  }

  clearMission() {
    if (this.missionOp) return Promise.resolve({ ok: false, result: 'BUSY' });
    const t = this.target();
    return new Promise(resolve => {
      const op = { kind: 'clear', resolve, retries: 0, deadline: this.now() + MISSION_TIMEOUT_MS, retry: () => this.send('MISSION_CLEAR_ALL', { ...t, mission_type: 0 }) };
      this.missionOp = op;
      op.retry();
    });
  }

  setCurrentWaypoint(seq) { this.send('MISSION_SET_CURRENT', { ...this.target(), seq }); }

  finishMission(result) {
    const op = this.missionOp;
    this.missionOp = null;
    if (op) op.resolve(result);
  }

  onMission(m) {
    const op = this.missionOp;
    if (!op) return;
    const t = this.target();
    op.deadline = this.now() + MISSION_TIMEOUT_MS;
    op.retries = 0;
    if (op.kind === 'upload') {
      if ((m.name === 'MISSION_REQUEST_INT' || m.name === 'MISSION_REQUEST') && m.seq < op.items.length) {
        const it = op.items[m.seq];
        op.retry = () => this.sendItem(t, m.seq, it);
        op.retry();
      } else if (m.name === 'MISSION_ACK') {
        const ok = m.type === 0;
        if (ok) { this.state.mission.items = op.items.slice(); this.state.mission.total = op.items.length; this.notify('mission'); }
        this.finishMission({ ok, result: MAV.MISSION_RESULT[m.type] || String(m.type) });
      }
    } else if (op.kind === 'download') {
      if (m.name === 'MISSION_COUNT') {
        op.count = m.count;
        if (op.count === 0) {
          this.send('MISSION_ACK', { ...t, type: 0, mission_type: 0 });
          this.state.mission.items = [];
          this.notify('mission');
          this.finishMission({ ok: true, items: [] });
          return;
        }
        op.next = 0;
        op.retry();
      } else if (m.name === 'MISSION_ITEM_INT' && m.seq === op.next) {
        op.items.push({ lat: m.x / 1e7, lon: m.y / 1e7, alt: m.z });
        op.next++;
        if (op.next < op.count) { op.retry(); return; }
        this.send('MISSION_ACK', { ...t, type: 0, mission_type: 0 });
        this.state.mission.items = op.items.slice();
        this.state.mission.total = op.items.length;
        this.notify('mission');
        this.finishMission({ ok: true, items: op.items });
      } else if (m.name === 'MISSION_ACK' && m.type !== 0) {
        this.finishMission({ ok: false, result: MAV.MISSION_RESULT[m.type] || String(m.type) });
      }
    } else if (op.kind === 'clear' && m.name === 'MISSION_ACK') {
      const ok = m.type === 0;
      if (ok) { this.state.mission.items = []; this.state.mission.total = 0; this.notify('mission'); }
      this.finishMission({ ok, result: MAV.MISSION_RESULT[m.type] || String(m.type) });
    }
  }

  sendItem(t, seq, it) {
    this.send('MISSION_ITEM_INT', {
      ...t, seq, frame: MAV.FRAME_GLOBAL_RELATIVE_ALT_INT, command: MAV.NAV_WAYPOINT, current: 0, autocontinue: 1,
      x: Math.round(it.lat * 1e7), y: Math.round(it.lon * 1e7), z: it.alt, mission_type: 0,
    });
  }

  // ---- shell (SERIAL_CONTROL) --------------------------------------------------------------
  shell(line) {
    const bytes = Array.from(line + '\n').map(c => c.charCodeAt(0) & 0xff);
    for (let off = 0; off < bytes.length; off += 70) {
      const chunk = bytes.slice(off, off + 70);
      this.send('SERIAL_CONTROL', {
        device: MAV.SERIAL_DEV_SHELL, flags: MAV.SERIAL_FLAG_RESPOND | MAV.SERIAL_FLAG_EXCLUSIVE, timeout: 0, baudrate: 0,
        count: chunk.length, data: chunk, ...this.target(),
      });
    }
  }

  // ---- derived -----------------------------------------------------------------------------
  sensorHealthy(bit) {
    const s = this.state.sensors;
    if (!(s.present & bit)) return null;   // not present
    return (s.health & bit) !== 0;
  }
}
