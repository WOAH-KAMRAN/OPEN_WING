import React from 'react';
import { useAck } from '../dashboard/index';
import { severityClass } from '../statusbar';

// Calibration runs on the FC; progress and results arrive as STATUSTEXT, shown here.
const CalibrationView = ({ vehicle, state }) => {
  const [run, ackView] = useAck();
  const blocked = !state.link.connected || state.mode.armed;
  const calMsgs = state.messages.filter(m => /cal|level|gyro|accel/i.test(m.text)).slice(-12);
  return (
    <div>
      <div className="section-title">Calibration</div>
      {state.mode.armed && <div className="frame text-red">Disarm first: calibration is refused while armed.</div>}
      <div className="grid-3">
        <div className="frame">
          <div className="frame-title">Gyro</div>
          <p className="steps">Keep the aircraft completely still (a few seconds). Also runs at every boot.</p>
          <button className="btn btn-primary" disabled={blocked} onClick={() => run('Gyro', vehicle.calibrate('gyro'))}>Calibrate gyro</button>
        </div>
        <div className="frame">
          <div className="frame-title">Accelerometer (6 sides)</div>
          <ol className="steps">
            <li>Start, then put the aircraft on each of its six sides, any order.</li>
            <li>Hold each side still for about 3 s; the FC reports each one it captures.</li>
            <li>After all six: put it level, wait ~10 s, then do Level.</li>
          </ol>
          <button className="btn btn-primary" disabled={blocked} onClick={() => run('Accel', vehicle.calibrate('accel'))}>Start accel calibration</button>
        </div>
        <div className="frame">
          <div className="frame-title">Level</div>
          <p className="steps">Place the aircraft in its level flying attitude and keep it still. Sets the roll/pitch trim of the attitude estimate.</p>
          <button className="btn btn-primary" disabled={blocked} onClick={() => run('Level', vehicle.calibrate('level'))}>Calibrate level</button>
        </div>
      </div>
      <div className="frame">
        <div className="frame-title">Result</div>
        {ackView || <div className="text-muted">No calibration started.</div>}
        <div className="msg-log mono" style={{ marginTop: 8 }}>
          {calMsgs.map((m, i) => <div key={i} className={severityClass(m.severity)}>{m.text}</div>)}
        </div>
      </div>
    </div>
  );
};

export default CalibrationView;
