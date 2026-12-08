import React, { useState, useEffect, useRef, useReducer } from 'react';
import { createRoot } from 'react-dom/client';
import SerialConnection from './communication/serial';
import WebSocketConnection from './communication/websocket';
import { Vehicle } from './mavlink/vehicle';
import Dashboard from './app/dashboard/index';
import MapView from './app/map/index';
import ParamsView from './app/params/index';
import CalibrationView from './app/calibration/index';
import ConsoleView from './app/console/index';
import StatusBar from './app/statusbar';
import './styles.css';

const TABS = [
  ['dashboard', 'Flight'], ['map', 'Map & Mission'], ['params', 'Parameters'],
  ['calibration', 'Calibration'], ['console', 'Messages & Console'],
];

const App = () => {
  const [activeTab, setActiveTab] = useState('dashboard');
  const [connectionType, setConnectionType] = useState('sim');
  const [connected, setConnected] = useState(false);
  const [baud, setBaud] = useState(115200);
  const [simUrl, setSimUrl] = useState('ws://localhost:8080');
  const [bridgeUrl, setBridgeUrl] = useState('ws://localhost:8765');
  const [systemTime, setSystemTime] = useState('');
  const [, render] = useReducer(x => x + 1, 0);

  const transportRef = useRef(null);
  const vehicleRef = useRef(null);
  const dirtyRef = useRef(false);

  // Telemetry arrives at up to ~50 messages/s: redraw at most 10 times a second.
  useEffect(() => {
    const t = setInterval(() => { if (dirtyRef.current) { dirtyRef.current = false; render(); } }, 100);
    const clock = setInterval(() => setSystemTime(new Date().toLocaleTimeString('en-US', { hour12: false })), 1000);
    return () => { clearInterval(t); clearInterval(clock); disconnect(); };
  }, []);

  const makeVehicle = (write) => {
    const v = new Vehicle(write);
    v.subscribe(() => { dirtyRef.current = true; });
    v.start();
    vehicleRef.current = v;
    return v;
  };

  const onError = (e) => {
    console.error('Connection error:', e);
    disconnect();
  };

  const connect = async () => {
    let transport;
    let v;
    const onData = (bytes) => v && v.receive(bytes);
    if (connectionType === 'serial') {
      transport = new SerialConnection(onData, onError);
      v = makeVehicle((b) => transport.write(b));
      if (!(await transport.connect(baud))) { v.stop(); vehicleRef.current = null; return; }
    } else {
      transport = new WebSocketConnection(onData, onError);
      v = makeVehicle((b) => transport.write(b));
      transport.connect(connectionType === 'sim' ? simUrl : bridgeUrl);
    }
    transportRef.current = transport;
    setConnected(true);
    render();
  };

  function disconnect() {
    vehicleRef.current?.stop();
    transportRef.current?.disconnect();
    transportRef.current = null;
    setConnected(false);
  }

  const vehicle = vehicleRef.current;
  const state = vehicle?.state;
  const linkUp = !!state?.link.connected;
  const dotClass = linkUp ? 'dot dot-green' : connected ? 'dot dot-yellow' : 'dot dot-red';
  const statusText = linkUp ? `FC ${state.link.sysid}` : connected ? 'Waiting for heartbeat' : 'Disconnected';

  return (
    <div className="app-container">
      <div className="tactical-grid" />

      <header className="header">
        <div className="header-left">
          <div className="header-logo">OW</div>
          <div>
            <h1>OpenWing GCS</h1>
            <div className="header-subtitle">MAVLink ground station</div>
          </div>
        </div>

        <div className="header-controls">
          <span className="header-time">{systemTime}</span>

          <select value={connectionType} onChange={(e) => setConnectionType(e.target.value)} className="select" disabled={connected}>
            <option value="sim">Simulator (WebSocket)</option>
            <option value="bridge">UDP bridge (WebSocket)</option>
            <option value="serial">USB serial</option>
          </select>

          {connectionType === 'sim' && (
            <input type="text" value={simUrl} onChange={(e) => setSimUrl(e.target.value)} disabled={connected}
                   className="inp inp-sm" style={{ width: '180px' }} title="openwing_sim --ws 8080 -r" />
          )}
          {connectionType === 'bridge' && (
            <input type="text" value={bridgeUrl} onChange={(e) => setBridgeUrl(e.target.value)} disabled={connected}
                   className="inp inp-sm" style={{ width: '180px' }} title="node gcs/bridge/bridge.mjs" />
          )}
          {connectionType === 'serial' && (
            <select value={baud} onChange={(e) => setBaud(Number(e.target.value))} className="select" disabled={connected}
                    title="115200: esp32_bench / xiao_s3, 921600: esp32_flight">
              <option value={115200}>115200</option>
              <option value={921600}>921600</option>
            </select>
          )}

          <button onClick={connect} disabled={connected} className="btn btn-success">Connect</button>
          <button onClick={disconnect} disabled={!connected} className="btn btn-danger">Disconnect</button>

          <div className={`connection-indicator ${linkUp ? 'connected' : 'disconnected'}`}>
            <span className={dotClass} />
            <span>{statusText}</span>
          </div>
        </div>
      </header>

      {state && <StatusBar vehicle={vehicle} state={state} />}

      <nav className="nav">
        {TABS.map(([id, label]) => (
          <button key={id} onClick={() => setActiveTab(id)} className={`nav-tab${activeTab === id ? ' active' : ''}`}>
            {label}
          </button>
        ))}
      </nav>

      <main key={activeTab} className="page-enter">
        {!vehicle && (
          <div className="frame" style={{ padding: 24 }}>
            <div className="frame-title">Not connected</div>
            <p className="text-muted" style={{ lineHeight: 1.7 }}>
              Simulator: <span className="mono">sim/build/openwing_sim --ws 8080 -r -i</span>, then Connect.<br />
              Aircraft over USB: choose <b>USB serial</b> (Chrome / Edge), 115200 for the bench build.<br />
              Companion computer / telemetry radio on UDP 14550: run <span className="mono">node gcs/bridge/bridge.mjs</span> and choose <b>UDP bridge</b>.
            </p>
          </div>
        )}
        {vehicle && activeTab === 'dashboard' && <Dashboard vehicle={vehicle} state={state} />}
        {vehicle && activeTab === 'map' && <MapView vehicle={vehicle} state={state} />}
        {vehicle && activeTab === 'params' && <ParamsView vehicle={vehicle} state={state} />}
        {vehicle && activeTab === 'calibration' && <CalibrationView vehicle={vehicle} state={state} />}
        {vehicle && activeTab === 'console' && <ConsoleView vehicle={vehicle} state={state} />}
      </main>

      <div className="footer">
        OpenWing GCS · MAVLink v2{state?.version ? ` · firmware ${state.version}` : ''}
        {state ? ` · ${state.link.frames} frames${state.link.crcErrors ? `, ${state.link.crcErrors} CRC errors` : ''}` : ''}
      </div>
    </div>
  );
};


const container = document.getElementById('root');
const root = createRoot(container);
root.render(<App />);
