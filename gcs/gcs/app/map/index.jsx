import React, { useEffect, useRef, useState } from 'react';
import L from 'leaflet';
import { useAck } from '../dashboard/index';

const dot = (color, size = 12) => L.divIcon({
  html: `<div style="background:${color};width:${size}px;height:${size}px;border-radius:50%;border:2px solid #fff;box-shadow:0 0 10px ${color}"></div>`,
  iconSize: [size, size], iconAnchor: [size / 2, size / 2], className: '',
});
const wpIcon = (n, current) => L.divIcon({
  html: `<div style="background:${current ? '#f0883e' : '#0c1220'};color:#fff;border:2px solid #f0883e;border-radius:50%;width:22px;height:22px;line-height:18px;text-align:center;font:600 11px Inter,sans-serif">${n}</div>`,
  iconSize: [22, 22], iconAnchor: [11, 11], className: '',
});

const MapView = ({ vehicle, state }) => {
  const { position, home, mission, mode } = state;
  const mapEl = useRef(null);
  const map = useRef(null);
  const layers = useRef({});
  const trail = useRef([]);
  const centred = useRef(false);
  const [plan, setPlan] = useState(() => mission.items.map(w => ({ ...w })));
  const [editing, setEditing] = useState(false);
  const [alt, setAlt] = useState(60);
  const [run, ackView] = useAck();
  const editRef = useRef({ editing, alt });
  editRef.current = { editing, alt };

  useEffect(() => {
    const m = L.map(mapEl.current, { zoomControl: false, attributionControl: false })
      .setView(position.valid ? [position.lat, position.lon] : [0, 0], position.valid ? 16 : 2);
    L.tileLayer('https://{s}.basemaps.cartocdn.com/dark_all/{z}/{x}/{y}{r}.png').addTo(m);
    L.control.zoom({ position: 'bottomright' }).addTo(m);
    layers.current = {
      trail: L.polyline([], { color: '#00d4ff', weight: 2, opacity: 0.7 }).addTo(m),
      route: L.polyline([], { color: '#f0883e', weight: 2, dashArray: '6 6' }).addTo(m),
      wps: L.layerGroup().addTo(m),
      plane: L.marker([0, 0], { icon: dot('#00d4ff', 14) }),
      home: L.marker([0, 0], { icon: dot('#3fb950', 12), title: 'Home' }),
    };
    m.on('click', (e) => {
      const { editing: ed, alt: a } = editRef.current;
      if (ed) setPlan(p => [...p, { lat: e.latlng.lat, lon: e.latlng.lng, alt: a }]);
    });
    map.current = m;
    return () => { m.remove(); map.current = null; };
  }, []);

  // Aircraft and home
  useEffect(() => {
    const L_ = layers.current;
    if (!map.current || !position.valid) return;
    L_.plane.setLatLng([position.lat, position.lon]).addTo(map.current);
    const t = trail.current;
    const last = t[t.length - 1];
    if (!last || last[0] !== position.lat || last[1] !== position.lon) {
      t.push([position.lat, position.lon]);
      if (t.length > 2000) t.shift();
      L_.trail.setLatLngs(t);
    }
    if (!centred.current) { map.current.setView([position.lat, position.lon], 16); centred.current = true; }
  }, [position.lat, position.lon, position.valid]);

  useEffect(() => {
    if (map.current && home.valid) layers.current.home.setLatLng([home.lat, home.lon]).addTo(map.current);
  }, [home.lat, home.lon, home.valid]);

  // Planned / loaded waypoints
  useEffect(() => {
    const L_ = layers.current;
    if (!map.current) return;
    L_.wps.clearLayers();
    plan.forEach((w, i) => {
      const mk = L.marker([w.lat, w.lon], { icon: wpIcon(i + 1, mission.total && mission.current === i), draggable: editing });
      mk.on('dragend', (e) => {
        const ll = e.target.getLatLng();
        setPlan(p => p.map((x, j) => (j === i ? { ...x, lat: ll.lat, lon: ll.lng } : x)));
      });
      mk.bindTooltip(`WP ${i + 1} · ${w.alt} m`);
      L_.wps.addLayer(mk);
    });
    const route = plan.map(w => [w.lat, w.lon]);
    if (home.valid && route.length) route.unshift([home.lat, home.lon]);
    L_.route.setLatLngs(route);
  }, [plan, editing, mission.current, mission.total, home.valid]);

  const upload = () => run('Upload', vehicle.uploadMission(plan).then(r => { if (r.ok) setEditing(false); return r; }));
  const download = () => run('Download', vehicle.downloadMission().then(r => {
    if (r.ok) setPlan(r.items.map(w => ({ ...w })));
    return { ...r, result: r.ok ? `${r.items.length} waypoints` : r.result };
  }));
  const clear = () => run('Clear', vehicle.clearMission().then(r => { if (r.ok) setPlan([]); return r; }));

  return (
    <div>
      <div className="section-title">Map &amp; Mission</div>
      <div className="dashboard-layout">
        <div className="frame" style={{ padding: 0, overflow: 'hidden', position: 'relative' }}>
          <div ref={mapEl} style={{ height: 560, width: '100%', cursor: editing ? 'crosshair' : '' }} />
          <div className="overlay">
            <div className="data-row"><span className="data-label">Mode</span><span className="data-value text-cyan">{mode.name}</span></div>
            <div className="data-row"><span className="data-label">Alt</span><span className="data-value">{position.relAlt.toFixed(1)} m</span></div>
            <div className="data-row"><span className="data-label">Speed</span><span className="data-value">{state.vfr.groundspeed.toFixed(1)} m/s</span></div>
            <div className="data-row"><span className="data-label">WP</span><span className="data-value">{mission.total ? `${mission.current + 1}/${mission.total}` : '—'}</span></div>
          </div>
        </div>

        <div className="frame">
          <div className="frame-title">Mission</div>
          <div className="btn-row">
            <button className={`btn ${editing ? 'btn-primary' : 'btn-ghost'}`} onClick={() => setEditing(!editing)}>
              {editing ? 'Done editing' : 'Edit (click map to add)'}
            </button>
            <label className="data-label" style={{ display: 'flex', gap: 6, alignItems: 'center' }}>
              Alt <input className="inp inp-sm" type="number" value={alt} min={20} max={400} style={{ width: 70 }}
                          onChange={(e) => setAlt(Number(e.target.value))} /> m
            </label>
          </div>
          <div className="btn-row">
            <button className="btn btn-success" onClick={upload} disabled={!plan.length || !state.link.connected}>Upload</button>
            <button className="btn btn-ghost" onClick={download} disabled={!state.link.connected}>Download</button>
            <button className="btn btn-danger" onClick={clear} disabled={!state.link.connected}>Clear on FC</button>
            <button className="btn btn-ghost" onClick={() => setPlan([])} disabled={!plan.length}>Clear plan</button>
          </div>
          {ackView}
          <div className="wp-list">
            {plan.length === 0 && <p className="text-muted" style={{ fontSize: 12 }}>No waypoints. Altitudes are above home; after the last waypoint the aircraft returns home.</p>}
            <table className="table">
              <tbody>
                {plan.map((w, i) => (
                  <tr key={i}>
                    <td className="mono">{i + 1}</td>
                    <td className="mono">{w.lat.toFixed(6)}, {w.lon.toFixed(6)}</td>
                    <td>
                      <input className="inp" type="number" value={w.alt} style={{ width: 64 }}
                             onChange={(e) => setPlan(p => p.map((x, j) => (j === i ? { ...x, alt: Number(e.target.value) } : x)))} />
                    </td>
                    <td>
                      <button className="btn btn-ghost" onClick={() => vehicle.setCurrentWaypoint(i)} title="Fly to this waypoint next" disabled={!mission.total}>Go</button>
                      <button className="btn btn-ghost" onClick={() => setPlan(p => p.filter((_, j) => j !== i))}>✕</button>
                    </td>
                  </tr>
                ))}
              </tbody>
            </table>
          </div>
        </div>
      </div>
    </div>
  );
};

export default MapView;
