// MAVLink v2 (and v1 receive) framing for the browser and Node: parse a byte stream into
// messages, encode messages into frames. Message layouts come from messages.js, generated from
// the firmware's own MAVLink headers.
import { MESSAGES, MSG_ID } from './messages.js';

const SIZES = { char: 1, uint8: 1, int8: 1, uint16: 2, int16: 2, uint32: 4, int32: 4, float: 4, uint64: 8, int64: 8, double: 8 };

export function crcAccumulate(byte, crc) {
  let tmp = byte ^ (crc & 0xff);
  tmp = (tmp ^ (tmp << 4)) & 0xff;
  return ((crc >> 8) ^ (tmp << 8) ^ (tmp << 3) ^ (tmp >> 4)) & 0xffff;
}

function crcBytes(bytes, start, end, crc = 0xffff) {
  for (let i = start; i < end; i++) crc = crcAccumulate(bytes[i], crc);
  return crc;
}

function readField(view, type, off) {
  switch (type) {
    case 'char': case 'uint8': return view.getUint8(off);
    case 'int8': return view.getInt8(off);
    case 'uint16': return view.getUint16(off, true);
    case 'int16': return view.getInt16(off, true);
    case 'uint32': return view.getUint32(off, true);
    case 'int32': return view.getInt32(off, true);
    case 'float': return view.getFloat32(off, true);
    case 'double': return view.getFloat64(off, true);
    case 'uint64': return view.getBigUint64(off, true);
    case 'int64': return view.getBigInt64(off, true);
    default: return 0;
  }
}

function writeField(view, type, off, v) {
  switch (type) {
    case 'char': case 'uint8': view.setUint8(off, Number(v) & 0xff); break;
    case 'int8': view.setInt8(off, Number(v)); break;
    case 'uint16': view.setUint16(off, Number(v) & 0xffff, true); break;
    case 'int16': view.setInt16(off, Number(v), true); break;
    case 'uint32': view.setUint32(off, Number(v) >>> 0, true); break;
    case 'int32': view.setInt32(off, Number(v) | 0, true); break;
    case 'float': view.setFloat32(off, Number(v), true); break;
    case 'double': view.setFloat64(off, Number(v), true); break;
    case 'uint64': view.setBigUint64(off, BigInt(v), true); break;
    case 'int64': view.setBigInt64(off, BigInt(v), true); break;
    default: break;
  }
}

// Decode a full-length payload (Uint8Array of def.len bytes) into a plain object.
export function decodePayload(def, payload) {
  const view = new DataView(payload.buffer, payload.byteOffset, payload.byteLength);
  const out = {};
  for (const [name, type, n, off] of def.fields) {
    if (n === 0) { out[name] = readField(view, type, off); continue; }
    if (type === 'char') {
      let s = '';
      for (let i = 0; i < n; i++) {
        const c = view.getUint8(off + i);
        if (c === 0) break;
        s += String.fromCharCode(c);
      }
      out[name] = s;
    } else {
      const arr = [];
      for (let i = 0; i < n; i++) arr.push(readField(view, type, off + i * SIZES[type]));
      out[name] = arr;
    }
  }
  return out;
}

export class MavlinkParser {
  constructor() {
    this.buf = new Uint8Array(0);
    this.stats = { frames: 0, crcErrors: 0, unknown: 0, bytes: 0 };
  }

  // Returns { messages: [...], text: '...' } where text is any non-MAVLink bytes (CLI output).
  feed(chunk) {
    const merged = new Uint8Array(this.buf.length + chunk.length);
    merged.set(this.buf);
    merged.set(chunk, this.buf.length);
    this.stats.bytes += chunk.length;
    const messages = [];
    let text = '';
    let i = 0;
    while (i < merged.length) {
      const stx = merged[i];
      if (stx !== 0xfd && stx !== 0xfe) {
        text += String.fromCharCode(merged[i]);
        i++;
        continue;
      }
      const v2 = stx === 0xfd;
      const hdr = v2 ? 10 : 6;
      if (merged.length - i < hdr) break;
      const len = merged[i + 1];
      const sig = v2 && (merged[i + 2] & 0x01) ? 13 : 0;
      const total = hdr + len + 2 + sig;
      if (merged.length - i < total) break;
      const msgid = v2 ? merged[i + 7] | (merged[i + 8] << 8) | (merged[i + 9] << 16) : merged[i + 5];
      const def = MESSAGES[msgid];
      if (!def) { this.stats.unknown++; i += total; continue; }   // valid-looking frame we don't decode
      let crc = crcBytes(merged, i + 1, i + hdr + len);
      crc = crcAccumulate(def.crcExtra, crc);
      const got = merged[i + hdr + len] | (merged[i + hdr + len + 1] << 8);
      if (crc !== got) { this.stats.crcErrors++; i++; continue; }   // resync one byte later
      const payload = new Uint8Array(Math.max(def.len, len));
      payload.set(merged.subarray(i + hdr, i + hdr + len));          // v2 trailing-zero truncation
      const fields = decodePayload(def, payload);
      messages.push({ id: msgid, name: def.name, sysid: merged[i + (v2 ? 5 : 3)], compid: merged[i + (v2 ? 6 : 4)], ...fields });
      this.stats.frames++;
      i += total;
    }
    this.buf = merged.slice(i);
    return { messages, text };
  }
}

export class MavlinkEncoder {
  constructor(sysid = 255, compid = 190) {
    this.sysid = sysid;
    this.compid = compid;
    this.seq = 0;
  }

  // encode('COMMAND_LONG', { target_system: 1, command: 400, param1: 1 }) -> Uint8Array frame
  encode(name, fields = {}) {
    const id = MSG_ID[name];
    if (id === undefined) throw new Error(`MAVLink message ${name} not in messages.js`);
    const def = MESSAGES[id];
    const payload = new Uint8Array(def.len);
    const view = new DataView(payload.buffer);
    for (const [fname, type, n, off] of def.fields) {
      const v = fields[fname];
      if (v === undefined || v === null) continue;
      if (n === 0) { writeField(view, type, off, v); continue; }
      if (type === 'char') {
        const s = String(v);
        for (let k = 0; k < Math.min(n, s.length); k++) view.setUint8(off + k, s.charCodeAt(k) & 0xff);
      } else {
        const arr = v instanceof Uint8Array ? Array.from(v) : v;
        for (let k = 0; k < Math.min(n, arr.length); k++) writeField(view, type, off + k * SIZES[type], arr[k]);
      }
    }
    let len = def.len;
    while (len > 1 && payload[len - 1] === 0) len--;   // v2 payload truncation
    const frame = new Uint8Array(10 + len + 2);
    frame[0] = 0xfd;
    frame[1] = len;
    frame[2] = 0;
    frame[3] = 0;
    frame[4] = this.seq;
    this.seq = (this.seq + 1) & 0xff;
    frame[5] = this.sysid;
    frame[6] = this.compid;
    frame[7] = id & 0xff;
    frame[8] = (id >> 8) & 0xff;
    frame[9] = (id >> 16) & 0xff;
    frame.set(payload.subarray(0, len), 10);
    let crc = crcBytes(frame, 1, 10 + len);
    crc = crcAccumulate(def.crcExtra, crc);
    frame[10 + len] = crc & 0xff;
    frame[11 + len] = crc >> 8;
    return frame;
  }
}

export { MESSAGES, MSG_ID };
