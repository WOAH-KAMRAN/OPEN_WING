import React, { useState, useMemo } from 'react';
import { PARAM_META } from '../../mavlink/param_meta';
import { useAck } from '../dashboard/index';

const fmt = (v) => (Number.isInteger(v) ? String(v) : Number(v.toPrecision(6)).toString());

// Parameter editor: every parameter the FC reports, grouped as in params.h, with the range and
// notes from params.h. Edits are sent one by one; the FC's PARAM_VALUE reply is the truth.
const ParamsView = ({ vehicle, state }) => {
  const [filter, setFilter] = useState('');
  const [edits, setEdits] = useState({});
  const [loading, setLoading] = useState(false);
  const [run, ackView] = useAck();
  const names = Object.keys(state.params);
  const armed = state.mode.armed;

  const groups = useMemo(() => {
    const f = filter.trim().toUpperCase();
    const out = new Map();
    for (const name of names) {
      const meta = PARAM_META[name] || { group: 'Other', note: '' };
      if (f && !name.includes(f) && !meta.note.toUpperCase().includes(f)) continue;
      if (!out.has(meta.group)) out.set(meta.group, []);
      out.get(meta.group).push(name);
    }
    for (const list of out.values()) list.sort((a, b) => state.params[a].index - state.params[b].index);
    return [...out.entries()];
  }, [names.length, filter]);

  const load = async () => {
    setLoading(true);
    await run('Refresh', vehicle.fetchParams().then(r => ({ ok: r.ok, result: r.ok ? `${Object.keys(state.params).length} parameters` : `missing ${r.missing.length}` })));
    setLoading(false);
  };

  const invalid = (name, text) => {
    const v = Number(text);
    const m = PARAM_META[name];
    if (text === '' || !Number.isFinite(v)) return 'not a number';
    if (m && (v < m.min || v > m.max)) return `range ${m.min}..${m.max}`;
    if (m && m.lockArmed && armed) return 'locked while armed';
    return null;
  };

  const pending = Object.keys(edits).filter(n => !invalid(n, edits[n]) && Number(edits[n]) !== state.params[n]?.value);
  const writeAll = async () => {
    let ok = 0;
    const failed = [];
    for (const n of pending) {
      const got = await vehicle.setParam(n, Number(edits[n]));
      if (got !== null && Math.abs(got - Number(edits[n])) < 1e-6) ok++;
      else failed.push(n);
    }
    setEdits(e => Object.fromEntries(Object.entries(e).filter(([n]) => failed.includes(n))));
    return { ok: failed.length === 0, result: `${ok} written${failed.length ? `, refused: ${failed.join(' ')}` : ''}` };
  };
  const needsReboot = pending.some(n => PARAM_META[n]?.reboot);

  return (
    <div>
      <div className="section-title">Parameters</div>
      <div className="frame">
        <div className="btn-row" style={{ alignItems: 'center' }}>
          <button className="btn btn-primary" onClick={load} disabled={loading || !state.link.connected}>
            {names.length ? 'Refresh' : 'Load parameters'}
          </button>
          <input className="inp" placeholder="Filter (name or note)" value={filter} onChange={(e) => setFilter(e.target.value)} style={{ width: 220 }} />
          <button className="btn btn-success" disabled={!pending.length} onClick={() => run('Write', writeAll())}>
            Write {pending.length || ''} change{pending.length === 1 ? '' : 's'}
          </button>
          <button className="btn btn-ghost" disabled={!Object.keys(edits).length} onClick={() => setEdits({})}>Discard</button>
          <button className="btn btn-ghost" disabled={!state.link.connected || armed} onClick={() => run('Reboot', vehicle.reboot())}
                  title="Needed for parameters marked 'reboot'">Reboot FC</button>
          <span className="text-muted" style={{ fontSize: 12 }}>{names.length}/{state.paramCount || '?'} · saved to flash by the FC on write</span>
        </div>
        {needsReboot && <div className="ack text-orange">Some of these take effect after a reboot.</div>}
        {ackView}
      </div>

      {groups.map(([group, list]) => (
        <div className="frame" key={group}>
          <div className="frame-title">{group}</div>
          <table className="table">
            <thead><tr><th>Name</th><th>Value</th><th>Default</th><th>Range</th><th>Notes</th></tr></thead>
            <tbody>
              {list.map((name) => {
                const p = state.params[name];
                const m = PARAM_META[name];
                const edited = edits[name] !== undefined;
                const err = edited ? invalid(name, edits[name]) : null;
                const nondefault = m && Math.abs(p.value - m.def) > 1e-6;
                return (
                  <tr key={name} className={`${edited ? 'changed' : ''} ${nondefault ? 'nondefault' : ''}`}>
                    <td className="mono">{name}</td>
                    <td>
                      <input className="inp" value={edited ? edits[name] : fmt(p.value)}
                             onChange={(e) => setEdits(x => ({ ...x, [name]: e.target.value }))}
                             style={err ? { borderColor: 'var(--red)' } : undefined} title={err || ''} />
                      {err && <span className="text-red" style={{ fontSize: 11, marginLeft: 6 }}>{err}</span>}
                    </td>
                    <td className="mono text-muted">{m ? fmt(m.def) : ''}</td>
                    <td className="mono text-muted">{m ? `${fmt(m.min)} … ${fmt(m.max)}` : ''}</td>
                    <td className="text-muted" style={{ fontSize: 11 }}>
                      {m?.note}{m?.reboot ? ' (reboot)' : ''}{m?.lockArmed ? ' (locked when armed)' : ''}
                    </td>
                  </tr>
                );
              })}
            </tbody>
          </table>
        </div>
      ))}
    </div>
  );
};

export default ParamsView;
