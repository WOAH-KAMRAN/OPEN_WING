import React, { useState } from 'react';
import Horizon from '../../widgets/horizon';
import Compass from '../../widgets/compass';
import Aircraft from '../../widgets/aircraft';
import Gauge from '../../widgets/gauge';

const deg = (r) => (r || 0) * 180 / Math.PI;

const Row = ({ label, value, cls = '' }) => (
  <div className="data-row">
    <span className="data-label">{label}</span>
    <span className={`data-value ${cls}`}>{value}</span>
  </div>
);

// Wraps a vehicle command: shows "sending…" then the FC's COMMAND_ACK result.
export function useAck() {
  const [ack, setAck] = useState(null);
  const run = async (label, promise) => {
    setAck({ label, text: 'sending…', cls: 'text-muted' });
    const r = await promise;
    setAck({ label, text: r.result, cls: r.ok ? 'text-green' : 'text-red' });
  };
  const view = ack && <div className={`ack mono ${ack.cls}`}>{ack.label}: {ack.text}</div>;
  return [run, view];
}

const Dashboard = ({ vehicle, state }) => {
  const { attitude, vfr, gps, position, battery, mode, rc, servo, link } = state;
  const [run, ackView] = useAck();
  const heading = position.valid ? position.heading : vfr.heading;

  const arm = () => run('Arm', vehicle.arm(true));
  const disarm = () => run('Disarm', vehicle.arm(false));
  const forceDisarm = () => {
    if (window.confirm('Force disarm stops the motor even in flight. Continue?')) run('Force disarm', vehicle.arm(false, true));
  };

  return (
    <div>
      <div className="section-title">Flight</div>
      <div className="dashboard-layout">
        <div className="dashboard-left">
          <div className="frame">
            <div className="frame-title">Controls</div>
            <div className="btn-row">
              {mode.armed
                ? <button className="btn btn-danger" onClick={disarm} disabled={!link.connected}>Disarm</button>
                : <button className="btn btn-success" onClick={arm} disabled={!link.connected}>Arm</button>}
              <button className="btn btn-ghost" onClick={forceDisarm} disabled={!link.connected || !mode.armed}>Force disarm</button>
              <button className="btn btn-primary" onClick={() => run('RTL', vehicle.rtl())} disabled={!link.connected}>Return home</button>
              <button className="btn btn-ghost" onClick={() => { if (window.confirm('Fly home and land there?')) run('Land', vehicle.land()); }}
                      disabled={!link.connected || !mode.armed} title="RTL, then land at home">Land at home</button>
            </div>
            <div className="btn-row">
              {state.modes.map((m) => (
                <button key={m.custom} className={`btn btn-ghost btn-mode${mode.custom === m.custom ? ' active' : ''}`}
                        onClick={() => run(`Mode ${m.name}`, vehicle.setMode(m.custom))} disabled={!link.connected}>
                  {m.name}
                </button>
              ))}
            </div>
            {ackView}
            <p className="text-muted" style={{ fontSize: 11, marginTop: 6 }}>
              The transmitter's mode switch wins: moving it overrides a mode set here.
            </p>
          </div>

          <div className="frame">
            <div className="frame-title">Attitude</div>
            <div className="aircraft-card">
              <Aircraft roll={attitude.roll} pitch={attitude.pitch} heading={heading} />
            </div>
          </div>

          <div className="dashboard-instruments">
            <div className="frame" style={{ textAlign: 'center', padding: 16 }}>
              <div className="frame-title">Horizon</div>
              <Horizon roll={attitude.roll} pitch={attitude.pitch} />
            </div>
            <div className="frame" style={{ textAlign: 'center', padding: 16 }}>
              <div className="frame-title">Heading</div>
              <Compass heading={heading} />
            </div>
          </div>
        </div>

        <div className="dashboard-right">
          <div className="grid-2">
            <div className="frame">
              <div className="frame-title">Attitude</div>
              <Row label="Roll" value={`${deg(attitude.roll).toFixed(1)}°`} cls="text-orange" />
              <Row label="Pitch" value={`${deg(attitude.pitch).toFixed(1)}°`} cls="text-cyan" />
              <Row label="Heading" value={`${heading.toFixed(0)}°`} cls="text-green" />
              <Row label="Climb" value={`${vfr.climb.toFixed(1)} m/s`} />
            </div>
            <div className="frame">
              <div className="frame-title">Position</div>
              <Row label="Lat" value={position.lat.toFixed(7)} cls="mono" />
              <Row label="Lon" value={position.lon.toFixed(7)} cls="mono" />
              <Row label="Alt (home)" value={`${position.relAlt.toFixed(1)} m`} />
              <Row label="Alt (MSL)" value={`${position.altMsl.toFixed(1)} m`} />
              <Row label="GPS" value={`fix ${gps.fixType} · ${gps.sats} sats · HDOP ${gps.hdop.toFixed(1)}`} />
            </div>
          </div>

          <div className="grid-2">
            <div className="frame">
              <div className="frame-title">Speed</div>
              <div style={{ display: 'flex', justifyContent: 'center' }}>
                <Gauge value={vfr.airspeed} min={0} max={30} label="Airspeed" units="m/s" size={100} />
              </div>
              <Row label="Ground speed" value={`${vfr.groundspeed.toFixed(1)} m/s`} />
              <Row label="Throttle" value={`${vfr.throttle}%`} />
            </div>
            <div className="frame">
              <div className="frame-title">Battery</div>
              <div style={{ display: 'flex', justifyContent: 'center' }}>
                <Gauge value={battery.voltage} min={9} max={16.8} label="Voltage" units="V" size={100} />
              </div>
              <Row label="Current" value={battery.current >= 0 ? `${battery.current.toFixed(1)} A` : '—'} />
              <Row label="Used" value={battery.consumedMah >= 0 ? `${battery.consumedMah} mAh` : '—'} />
              <Row label="Remaining" value={battery.remaining >= 0 ? `${battery.remaining}%` : '—'} />
              {battery.remaining >= 0 && (
                <div className="progress-bar">
                  <div className={`progress-fill ${battery.remaining > 50 ? 'green' : battery.remaining > 20 ? 'orange' : 'red'}`}
                       style={{ width: `${battery.remaining}%` }} />
                </div>
              )}
            </div>
          </div>

          <div className="grid-2">
            <div className="frame">
              <div className="frame-title">RC input</div>
              {rc.channels.length === 0 && <div className="text-muted">no RC_CHANNELS</div>}
              {rc.channels.slice(0, 8).map((us, i) => (
                <Row key={i} label={`CH${i + 1}`} value={us || '—'} cls="mono" />
              ))}
            </div>
            <div className="frame">
              <div className="frame-title">Servo outputs</div>
              {['Aileron', 'Elevator', 'Throttle', 'Rudder'].map((n, i) => (
                <Row key={n} label={n} value={servo[i] || '—'} cls="mono" />
              ))}
              <Row label="Mission" value={state.mission.total ? `WP ${state.mission.current} / ${state.mission.total}` : 'none'} />
            </div>
          </div>
        </div>
      </div>
    </div>
  );
};

export default Dashboard;
