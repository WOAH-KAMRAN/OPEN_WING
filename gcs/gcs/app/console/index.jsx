import React, { useEffect, useRef, useState } from 'react';
import { MAV } from '../../mavlink/vehicle';
import { severityClass } from '../statusbar';

// Messages (STATUSTEXT) and the FC's command line over MAVLink (SERIAL_CONTROL, shell device).
const ConsoleView = ({ vehicle, state }) => {
  const [out, setOut] = useState('Type HELP for the command list.\n');
  const [line, setLine] = useState('');
  const [history, setHistory] = useState([]);
  const [hIdx, setHIdx] = useState(-1);
  const termRef = useRef(null);

  useEffect(() => vehicle.onConsole((t) => setOut(o => (o + t.replace(/\r/g, '')).slice(-20000))), [vehicle]);
  useEffect(() => { if (termRef.current) termRef.current.scrollTop = termRef.current.scrollHeight; }, [out]);

  const submit = (e) => {
    e.preventDefault();
    vehicle.shell(line);
    if (line.trim()) setHistory(h => [line, ...h].slice(0, 50));
    setHIdx(-1);
    setLine('');
  };
  const onKey = (e) => {
    if (e.key === 'ArrowUp' && history.length) { const i = Math.min(hIdx + 1, history.length - 1); setHIdx(i); setLine(history[i]); e.preventDefault(); }
    if (e.key === 'ArrowDown') { const i = hIdx - 1; setHIdx(Math.max(i, -1)); setLine(i >= 0 ? history[i] : ''); e.preventDefault(); }
  };

  return (
    <div className="grid-2">
      <div className="frame">
        <div className="frame-title">Messages</div>
        <div className="msg-log mono">
          {state.messages.slice().reverse().map((m, i) => (
            <div key={i} className={severityClass(m.severity)}>
              <span className="text-muted">{new Date(m.time).toLocaleTimeString('en-US', { hour12: false })} </span>
              {m.severity <= 4 && <b>{MAV.SEVERITY[m.severity]} </b>}{m.text}
            </div>
          ))}
        </div>
      </div>
      <div className="frame">
        <div className="frame-title">Console</div>
        <div ref={termRef} className="terminal mono">{out}</div>
        <form onSubmit={submit} style={{ display: 'flex', gap: 8, marginTop: 8 }}>
          <input className="inp mono" style={{ flex: 1 }} value={line} onChange={(e) => setLine(e.target.value)} onKeyDown={onKey}
                 placeholder="e.g. STATUS, PARAM GET RTL_ALT, GPS" disabled={!state.link.connected} autoFocus />
          <button className="btn btn-primary" disabled={!state.link.connected}>Send</button>
        </form>
      </div>
    </div>
  );
};

export default ConsoleView;
