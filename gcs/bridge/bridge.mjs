#!/usr/bin/env node
// UDP <-> WebSocket bridge for the web GCS (browsers cannot open UDP sockets).
//
//   node gcs/bridge/bridge.mjs                       listen UDP 14550, serve ws://localhost:8765
//   node gcs/bridge/bridge.mjs --udp 14551 --ws 8765
//   node gcs/bridge/bridge.mjs --udp-out 192.168.1.20:14550   send to a fixed address (e.g. mavlink-router)
//
// The flight controller side is anything that speaks MAVLink over UDP: the companion computer
// (mavlink-router / MAVROS gcs_url), a telemetry radio through mavproxy, or the simulator
// (`openwing_sim --mavlink 14550`). Replies go to the address the last datagram came from.
// Bytes are passed through untouched: the GCS does all the MAVLink work.
import dgram from 'dgram';
import { wsServer } from './wsmini.mjs';

const args = process.argv.slice(2);
const opt = (name, def) => { const i = args.indexOf(name); return i >= 0 ? args[i + 1] : def; };
const udpPort = Number(opt('--udp', 14550));
const wsPort = Number(opt('--ws', 8765));
const wsHost = opt('--host', '127.0.0.1');
const udpOut = opt('--udp-out', '');

const udp = dgram.createSocket('udp4');
let peer = null;
if (udpOut) {
  const [h, p] = udpOut.split(':');
  peer = { address: h, port: Number(p) };
}
const clients = new Set();
let rx = 0, tx = 0;

udp.on('message', (msg, rinfo) => {
  if (!udpOut) peer = { address: rinfo.address, port: rinfo.port };
  rx += msg.length;
  for (const c of clients) c.send(msg);
});
udp.on('error', (e) => { console.error('UDP:', e.message); process.exit(1); });
udp.bind(udpPort, () => console.log(`UDP: listening on ${udpPort}${udpOut ? `, sending to ${udpOut}` : ' (replies to the last sender)'}`));

wsServer({ port: wsPort, host: wsHost }, (client) => {
  clients.add(client);
  console.log(`GCS connected (${clients.size})`);
  client.onData = (data) => {
    if (!peer) return;   // nothing heard yet: no address to send to
    tx += data.length;
    udp.send(data, peer.port, peer.address);
  };
  client.onClose = () => { clients.delete(client); console.log(`GCS disconnected (${clients.size})`); };
});
console.log(`WebSocket: ws://${wsHost}:${wsPort}  (GCS: connection 'WebSocket', this URL)`);
setInterval(() => {
  if (process.stdout.isTTY) process.stdout.write(`\rUDP in ${(rx / 1024).toFixed(0)} kB, out ${(tx / 1024).toFixed(1)} kB, GCS ${clients.size}   `);
}, 2000);
