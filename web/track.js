// Track helpers shared by the 3D view, plots and minimap. Mirrors real2sim/tracks.py + analysis.py.

/** Linear interpolation of (x, y, yaw) at time t, or null outside the track lifetime. */
export function poseAt(tr, t) {
  const ts = tr.t;
  const n = ts.length;
  if (!n || t < ts[0] - 1e-6 || t > ts[n - 1] + 1e-6) return null;
  if (t <= ts[0]) return [tr.x[0], tr.y[0], tr.yaw[0]];
  if (t >= ts[n - 1]) return [tr.x[n - 1], tr.y[n - 1], tr.yaw[n - 1]];
  let lo = 0, hi = n - 1;
  while (hi - lo > 1) {
    const mid = (lo + hi) >> 1;
    if (ts[mid] <= t) lo = mid; else hi = mid;
  }
  const f = (t - ts[lo]) / (ts[hi] - ts[lo] || 1);
  return [
    tr.x[lo] + (tr.x[hi] - tr.x[lo]) * f,
    tr.y[lo] + (tr.y[hi] - tr.y[lo]) * f,
    tr.yaw[lo] + (tr.yaw[hi] - tr.yaw[lo]) * f,
  ];
}

/** Speed (m/s) and acceleration (m/s^2) series from positions. */
export function kinematics(tr) {
  const n = tr.t.length;
  const v = new Array(n).fill(0), a = new Array(n).fill(0);
  for (let i = 0; i < n; i++) {
    const i0 = Math.max(0, i - 1), i1 = Math.min(n - 1, i + 1);
    const dt = tr.t[i1] - tr.t[i0] || 1;
    v[i] = Math.hypot(tr.x[i1] - tr.x[i0], tr.y[i1] - tr.y[i0]) / dt;
  }
  for (let i = 0; i < n; i++) {
    const i0 = Math.max(0, i - 1), i1 = Math.min(n - 1, i + 1);
    a[i] = (v[i1] - v[i0]) / (tr.t[i1] - tr.t[i0] || 1);
  }
  return { t: tr.t, v, a };
}

/** Ego-relative TTC and bumper gap to one agent, same definition as analysis.ttc_series. */
export function interactionSeries(ego, agent, tEnd, dt = 0.1) {
  const t = [], ttc = [], gap = [];
  if (!agent) return { t, ttc, gap };
  const halfW = (ego.size[1] + agent.size[1]) / 2 + 0.3;
  const halfL = (ego.size[0] + agent.size[0]) / 2;
  let prevLon = null;
  for (let tt = 0; tt <= tEnd + 1e-9; tt += dt) {
    const pe = poseAt(ego, tt), pa = poseAt(agent, tt);
    if (!pe || !pa) { prevLon = null; t.push(tt); ttc.push(null); gap.push(null); continue; }
    const dx = pa[0] - pe[0], dy = pa[1] - pe[1];
    const c = Math.cos(pe[2]), s = Math.sin(pe[2]);
    const lon = dx * c + dy * s, lat = -dx * s + dy * c;
    const inPath = lon > 0 && Math.abs(lat) < halfW;
    const g = lon - halfL;
    const closing = prevLon === null ? 0 : -(lon - prevLon) / dt;
    prevLon = lon;
    t.push(tt);
    gap.push(inPath ? g : null);
    ttc.push(inPath && closing > 0.1 ? Math.max(g, 0) / closing : null);
  }
  return { t, ttc, gap };
}

export const fmt = (v, d = 1, unit = "") => (v === null || v === undefined || !isFinite(v) ? "—" : `${(+v).toFixed(d)}${unit}`);
