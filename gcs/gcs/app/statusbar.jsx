import React from 'react';
import { MAV } from '../mavlink/vehicle';

const FIX = ['No GPS', 'No fix', '2D', '3D', 'DGPS', 'RTK float', 'RTK fixed'];

export const severityClass = (sev) => (sev <= 3 ? 'text-red' : sev === 4 ? 'text-orange' : sev === 5 ? 'text-cyan' : '');

// One line with everything a pilot checks before and during a flight.
const StatusBar = ({ vehicle, state }) => {
  const { mode, gps, battery, link, position } = state;
  const rc = vehicle.sensorHealthy(MAV.SENSOR_RC);
  const imu = vehicle.sensorHealthy(MAV.SENSOR_GYRO);
  const baro = vehicle.sensorHealthy(MAV.SENSOR_BARO);
  const batOk = vehicle.sensorHealthy(MAV.SENSOR_BATTERY);
  const critical = MAV.MAV_STATE[mode.systemStatus] === 'CRITICAL' || MAV.MAV_STATE[mode.systemStatus] === 'EMERGENCY';
  const item = (label, value, cls) => (
    <div className="status-item">
      <span className="data-label">{label}</span>
      <span className={`data-value ${cls || ''}`}>{value}</span>
    </div>
  );
  const last = state.messages[state.messages.length - 1];
  return (
    <div className={`status-bar${critical ? ' status-critical' : ''}`}>
      {item('Mode', link.connected ? mode.name : '—', 'text-cyan')}
      {item('State', link.connected ? (mode.armed ? 'ARMED' : 'DISARMED') : '—', mode.armed ? 'text-red' : 'text-green')}
      {item('GPS', `${FIX[gps.fixType] || gps.fixType} · ${gps.sats} sats`, gps.fixType >= 3 ? 'text-green' : 'text-orange')}
      {item('Battery', battery.voltage ? `${battery.voltage.toFixed(2)} V${battery.remaining >= 0 ? ` · ${battery.remaining}%` : ''}` : '—',
            batOk === false ? 'text-red' : 'text-green')}
      {item('RC', rc === null ? '—' : rc ? 'OK' : 'LOST', rc === false ? 'text-red' : 'text-green')}
      {item('IMU', imu === null ? '—' : imu ? 'OK' : 'FAIL', imu === false ? 'text-red' : 'text-green')}
      {item('Baro', baro === null ? '—' : baro ? 'OK' : 'FAIL', baro === false ? 'text-red' : 'text-green')}
      {item('Alt', `${position.relAlt.toFixed(1)} m`)}
      {item('Home', state.home.valid ? 'set' : 'not set', state.home.valid ? 'text-green' : 'text-orange')}
      {last && <div className={`status-msg mono ${severityClass(last.severity)}`} title={last.text}>{last.text}</div>}
    </div>
  );
};

export default StatusBar;
