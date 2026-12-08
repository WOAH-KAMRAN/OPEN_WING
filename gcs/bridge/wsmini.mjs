// Minimal WebSocket (RFC 6455) server and client for Node, binary frames only, no dependencies.
// Used by the UDP <-> WebSocket bridge and by the end-to-end test against the simulator.
import net from 'net';
import http from 'http';
import crypto from 'crypto';

const GUID = '258EAFA5-E914-47DA-95CA-C5AB0DC85B11';

function frame(payload, mask) {
  const n = payload.length;
  const head = [0x82];
  const m = mask ? 0x80 : 0;
  if (n < 126) head.push(m | n);
  else if (n < 65536) head.push(m | 126, n >> 8, n & 0xff);
  else { head.push(m | 127, 0, 0, 0, 0, (n >>> 24) & 0xff, (n >>> 16) & 0xff, (n >>> 8) & 0xff, n & 0xff); }
  if (!mask) return Buffer.concat([Buffer.from(head), payload]);
  const key = crypto.randomBytes(4);
  const body = Buffer.alloc(n);
  for (let i = 0; i < n; i++) body[i] = payload[i] ^ key[i & 3];
  return Buffer.concat([Buffer.from(head), key, body]);
}

// Parses frames from `state.buf`; calls onData(payload) for data frames. Returns false on close.
function parse(state, onData) {
  for (;;) {
    const b = state.buf;
    if (b.length < 2) return true;
    let len = b[1] & 0x7f, off = 2;
    if (len === 126) { if (b.length < 4) return true; len = b.readUInt16BE(2); off = 4; }
    else if (len === 127) { if (b.length < 10) return true; len = Number(b.readBigUInt64BE(2)); off = 10; }
    const masked = (b[1] & 0x80) !== 0;
    const need = off + (masked ? 4 : 0) + len;
    if (b.length < need) return true;
    let payload = b.subarray(off + (masked ? 4 : 0), need);
    if (masked) {
      const key = b.subarray(off, off + 4);
      payload = Buffer.from(payload.map((x, i) => x ^ key[i & 3]));
    }
    state.buf = b.subarray(need);
    const op = b[0] & 0x0f;
    if (op === 0x8) return false;
    if (op === 0x0 || op === 0x1 || op === 0x2) onData(payload);
  }
}

// Server: onClient({ send(buf), close() }, onData setter) -> returns { close() }
export function wsServer({ port, host = '127.0.0.1' }, onConnect) {
  const server = http.createServer((req, res) => { res.writeHead(426); res.end('WebSocket only\n'); });
  server.on('upgrade', (req, socket) => {
    const key = req.headers['sec-websocket-key'];
    if (!key) { socket.destroy(); return; }
    const accept = crypto.createHash('sha1').update(key + GUID).digest('base64');
    socket.write('HTTP/1.1 101 Switching Protocols\r\nUpgrade: websocket\r\nConnection: Upgrade\r\n' +
                 `Sec-WebSocket-Accept: ${accept}\r\n\r\n`);
    socket.setNoDelay(true);
    const client = {
      send: (data) => { if (!socket.destroyed) socket.write(frame(Buffer.from(data), false)); },
      close: () => socket.destroy(),
      onData: () => {},
      onClose: () => {},
    };
    const state = { buf: Buffer.alloc(0) };
    socket.on('data', (d) => {
      state.buf = Buffer.concat([state.buf, d]);
      if (!parse(state, (p) => client.onData(p))) socket.destroy();
    });
    socket.on('close', () => client.onClose());
    socket.on('error', () => socket.destroy());
    onConnect(client);
  });
  server.listen(port, host);
  return server;
}

// Client: resolves with { send(buf), close(), onData } once the handshake is done.
export function wsConnect(url) {
  const u = new URL(url);
  return new Promise((resolve, reject) => {
    const socket = net.connect(Number(u.port || 80), u.hostname);
    const key = crypto.randomBytes(16).toString('base64');
    let open = false;
    let pending = Buffer.alloc(0);
    const state = { buf: Buffer.alloc(0) };
    const client = {
      send: (data) => socket.write(frame(Buffer.from(data), true)),
      close: () => socket.destroy(),
      onData: () => {},
    };
    socket.on('connect', () => {
      socket.write(`GET ${u.pathname || '/'} HTTP/1.1\r\nHost: ${u.host}\r\nUpgrade: websocket\r\nConnection: Upgrade\r\n` +
                   `Sec-WebSocket-Key: ${key}\r\nSec-WebSocket-Version: 13\r\n\r\n`);
    });
    socket.on('data', (d) => {
      if (!open) {
        pending = Buffer.concat([pending, d]);
        const end = pending.indexOf('\r\n\r\n');
        if (end < 0) return;
        if (!pending.subarray(0, end).toString().startsWith('HTTP/1.1 101')) { reject(new Error('handshake failed')); socket.destroy(); return; }
        open = true;
        state.buf = pending.subarray(end + 4);
        resolve(client);
        parse(state, (p) => client.onData(p));
        return;
      }
      state.buf = Buffer.concat([state.buf, d]);
      if (!parse(state, (p) => client.onData(p))) socket.destroy();
    });
    socket.on('error', (e) => { if (!open) reject(e); });
  });
}
