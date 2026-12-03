// Real2Sim Scenario Studio - main controller.
import { poseAt, kinematics, interactionSeries, fmt } from "./track.js";

const $ = (id) => document.getElementById(id);

const TYPE_VI = {
  cut_in: { title: "Xe tạt đầu", icon: "cut", desc: "xe làn bên chuyển vào làn xe chủ phía trước" },
  lead_brake: { title: "Xe phía trước phanh", icon: "brake", desc: "xe cùng làn phía trước giảm tốc" },
  lead_follow: { title: "Bám xe phía trước", icon: "brake", desc: "xe cùng làn phía trước, chưa phanh" },
  crossing: { title: "Người / xe đạp băng qua", icon: "ped", desc: "đối tượng đi ngang qua làn xe chủ" },
  other: { title: "Khác", icon: "cut", desc: "" }, none: { title: "Không có", icon: "cut", desc: "" },
  static: { title: "Đứng yên", icon: "brake", desc: "đối tượng không di chuyển" },
};
const ICONS = {
  cut: '<svg width="22" height="22" viewBox="0 0 24 24" fill="none" stroke="currentColor" stroke-width="2" stroke-linecap="round"><path d="M6 21V13c0-3 2-5 5-6l5-2"/><path d="M13 3l3 2-2 3"/><path d="M18 21v-6"/></svg>',
  brake: '<svg width="22" height="22" viewBox="0 0 24 24" fill="none" stroke="currentColor" stroke-width="2"><circle cx="12" cy="12" r="8"/><path d="M12 8v5"/><circle cx="12" cy="16" r=".6" fill="currentColor"/></svg>',
  ped: '<svg width="22" height="22" viewBox="0 0 24 24" fill="none" stroke="currentColor" stroke-width="2" stroke-linecap="round"><circle cx="13" cy="4.5" r="1.6"/><path d="M10 21l2-6 3 2v4M12 15l-1-5 4 1 2 3M11 10l-3 2"/></svg>',
};
const PARAM_VI = {
  gap_offset_m: ["Tạt gần hơn", "m"], post_merge_decel_mps2: ["Phanh sau khi tạt", "m/s²"],
  brake_scale: ["Phanh mạnh hơn", "×"], onset_shift_s: ["Lệch thời điểm phanh", "s"],
  brake_decel_mps2: ["Gia tốc phanh chèn", "m/s²"], onset_frac: ["Thời điểm phanh", "×T"],
  start_shift_s: ["Lệch lúc băng qua", "s"], walk_speed_scale: ["Tốc độ đi bộ", "×"],
  time_shift_s: ["Lệch thời điểm", "s"], speed_scale: ["Tốc độ", "×"],
};
const IDENTITY = { cut_in: [0, 0], lead_brake: [1, 0], crossing: [0, 1], timing: [0, 1] };
const VERDICT = {
  PASS: "ĐẠT", AEB: "AEB CAN THIỆP", FAIL: "VA CHẠM",
  SAFE: "AN TOÀN", NEAR: "SUÝT VA CHẠM", CRASH: "VA CHẠM",
};
const SUT_CFG = { fcw: 2.6, aeb: 1.4 };

const state = {
  index: [], bundle: null, vi: -1, mode: "sut", t: 0, playing: false, rate: 1,
  layers: { ghost: true, keyframes: true, labels: true, camera: true }, sc: null, series: null,
};
let view = null;

// ------------------------------------------------------------------ data
async function loadJSON(url) {
  const r = await fetch(url, { cache: "no-store" });
  if (!r.ok) throw new Error(`${url}: ${r.status}`);
  return r.json();
}

async function init() {
  state.index = await loadJSON("data/index.json");
  const sel = $("sceneSelect");
  sel.innerHTML = state.index.map((s) =>
    `<option value="${s.name}">${s.source.startsWith("nuscenes") ? "nuScenes · " : "Tổng hợp · "}${s.name}</option>`).join("");
  sel.onchange = () => loadScene(sel.value);
  try {
    const { View3D } = await import("./view3d.js");
    view = new View3D($("view3d"));
  } catch (e) {
    console.warn("3D unavailable, using 2D fallback", e);
    $("viewFallback").hidden = false;
    $("bevFallback").hidden = false;
  }
  wireUI();
  renderPipelineTab();
  const first = new URLSearchParams(location.search).get("scene") || state.index[0]?.name;
  if (first) { sel.value = first; await loadScene(first); }
  requestAnimationFrame(loop);
}

async function loadScene(name) {
  state.bundle = await loadJSON(`data/${name}.json`);
  state.vi = -1;
  state.t = 0;
  const b = state.bundle;
  const real = b.source.startsWith("nuscenes");
  $("sourceBadge").textContent = real ? "Dữ liệu thật · nuScenes" : "Cảnh tổng hợp (dev)";
  $("sourceBadge").className = "badge " + (real ? "real" : "synth");
  $("tlEnd").textContent = b.duration_s.toFixed(1);
  $("sourceBadge").title = [b.location, b.description].filter(Boolean).join(" · ");
  state.camIdx = -1;
  updateCamVisibility();
  renderInteraction();
  renderHeatmap();
  selectVariant(-1);
}

// ------------------------------------------------------------------ derived scenario
function buildScenario() {
  const b = state.bundle;
  const v = state.vi >= 0 ? b.variants[state.vi] : null;
  const critId = b.interaction?.id;
  const agents = b.agents.map((a) => (v && a.id === critId ? v.agent_track : a));
  const egoRec = b.ego;
  const egoSut = v ? v.sut_ego : b.base.sut_ego;
  const sutLog = v ? v.sut_log : b.base.sut_log;
  const crit = agents.find((a) => a.id === critId) || null;
  return {
    road: b.road, agents, critId, crit, egoRec, egoSut, sutLog,
    ego: state.mode === "sut" ? egoSut : egoRec,
    ghost: v ? b.agents.find((a) => a.id === critId) : null,
    keyframes: b.keyframes, res: v || b.base, v,
  };
}

function buildSeries(sc) {
  const T = state.bundle.duration_s;
  const kr = kinematics(sc.egoRec);
  const rec = interactionSeries(sc.egoRec, sc.crit, T);
  const sut = interactionSeries(sc.egoSut, sc.crit, T);
  return {
    speed: [
      { t: kr.t, v: kr.v.map((x) => x * 3.6), color: "#8a93a1", w: 1.6, key: "open" },
      { t: sc.egoSut.t, v: sc.sutLog.speed.map((x) => x * 3.6), color: "#1f5eff", w: 2, key: "sut" },
    ],
    accel: [
      { t: kr.t, v: kr.a, color: "#8a93a1", w: 1.6, key: "open" },
      { t: sc.egoSut.t, v: sc.sutLog.accel, color: "#1f5eff", w: 2, key: "sut" },
    ],
    ttc: [
      { t: rec.t, v: rec.ttc, color: "#8a93a1", w: 1.6, key: "open" },
      { t: sut.t, v: sut.ttc, color: "#1f5eff", w: 2, key: "sut" },
    ],
    gap: [
      { t: rec.t, v: rec.gap, color: "#8a93a1", w: 1.6, key: "open" },
      { t: sut.t, v: sut.gap, color: "#1f5eff", w: 2, key: "sut" },
    ],
    recInt: rec, sutInt: sut,
  };
}

function refreshScenario() {
  state.sc = buildScenario();
  state.series = buildSeries(state.sc);
  view?.build(state.sc);
  view?.setCameraMode(currentViewMode());
  view?.setLayers(state.layers);
  renderResult();
  renderKpis();
  renderMarks();
  updateHeatSelection();
}

// ------------------------------------------------------------------ UI wiring
function currentViewMode() {
  return document.querySelector("#viewSeg .active")?.dataset.view || "chase";
}

function wireUI() {
  document.querySelectorAll(".tab").forEach((b) => b.onclick = () => {
    document.querySelectorAll(".tab").forEach((x) => x.classList.toggle("active", x === b));
    $("studio").hidden = b.dataset.tab !== "studio";
    $("pipeline").hidden = b.dataset.tab !== "pipeline";
    if (b.dataset.tab === "studio") view?.resize();
  });
  segment("viewSeg", (btn) => view?.setCameraMode(btn.dataset.view));
  segment("modeSeg", (btn) => {
    state.mode = btn.dataset.mode;
    refreshScenario();
    renderHeatmap();
  });
  for (const [id, key] of [["lyGhost", "ghost"], ["lyKey", "keyframes"], ["lyLabels", "labels"], ["lyCam", "camera"]]) {
    $(id).onchange = (e) => { state.layers[key] = e.target.checked; view?.setLayers(state.layers); updateCamVisibility(); };
  }
  $("playBtn").onclick = togglePlay;
  $("tlSlider").oninput = (e) => { state.t = (e.target.value / 1000) * state.bundle.duration_s; state.playing = false; syncPlay(); view?.snap(); };
  $("rateSel").onchange = (e) => state.rate = +e.target.value;
  $("backBase").onclick = () => selectVariant(-1);
  window.addEventListener("keydown", (e) => {
    if (e.target.tagName === "SELECT" || e.target.tagName === "INPUT" && e.target.type !== "range") return;
    if (e.code === "Space") { e.preventDefault(); togglePlay(); }
    if (e.code === "ArrowRight") { state.t = Math.min(state.bundle.duration_s, state.t + 0.5); view?.snap(); }
    if (e.code === "ArrowLeft") { state.t = Math.max(0, state.t - 0.5); view?.snap(); }
    if (e.code === "Escape") selectVariant(-1);
  });
  window.addEventListener("resize", () => { renderMarks(); });
}

function segment(id, onPick) {
  const root = $(id);
  root.querySelectorAll("button").forEach((btn) => btn.onclick = () => {
    root.querySelectorAll("button").forEach((x) => x.classList.toggle("active", x === btn));
    onPick(btn);
  });
}

function togglePlay() {
  if (state.t >= state.bundle.duration_s - 0.05) state.t = 0;
  state.playing = !state.playing;
  syncPlay();
}
function syncPlay() { $("playBtn").textContent = state.playing ? "❚❚" : "▶"; }

function selectVariant(i) {
  state.vi = i;
  state.t = 0;
  state.playing = i >= 0;
  syncPlay();
  refreshScenario();
}

// ------------------------------------------------------------------ main loop
let last = performance.now();
function loop(now) {
  const dt = Math.min(0.1, (now - last) / 1000);
  last = now;
  const b = state.bundle;
  if (b && state.sc) {
    if (state.playing) {
      state.t += dt * state.rate;
      if (state.t >= b.duration_s) { state.t = b.duration_s; state.playing = false; syncPlay(); }
    }
    frame();
  }
  requestAnimationFrame(loop);
}

function valueAt(series, t) {
  const i = Math.min(series.t.length - 1, Math.max(0, Math.round(t / 0.1)));
  return series.v[i] ?? series.ttc?.[i];
}

function frame() {
  const { sc, series, t } = { ...state, sc: state.sc, series: state.series, t: state.t };
  const sut = state.mode === "sut";
  const i = Math.min(sc.egoSut.t.length - 1, Math.max(0, Math.round((t - sc.egoSut.t[0]) / 0.1)));
  const speed = sut ? sc.sutLog.speed[i] * 3.6 : series.speed[0].v[Math.min(series.speed[0].v.length - 1, Math.round(t / 0.1))];
  const intr = sut ? series.sutInt : series.recInt;
  const k = Math.min(intr.t.length - 1, Math.round(t / 0.1));
  const ttc = intr.ttc[k], gap = intr.gap[k];
  const aeb = sut && sc.sutLog.aeb[i];
  const fcw = sut ? sc.sutLog.fcw[i] : ttc !== null && ttc < SUT_CFG.fcw;
  $("hudSpeed").textContent = (speed || 0).toFixed(0);
  $("hudTtc").textContent = fmt(ttc, 1, " s");
  $("hudGap").textContent = fmt(gap, 1, " m");
  $("chipFcw").classList.toggle("on", !!fcw);
  $("chipAeb").classList.toggle("on", !!aeb);
  $("tlNow").textContent = t.toFixed(1);
  if (document.activeElement !== $("tlSlider")) $("tlSlider").value = Math.round((t / state.bundle.duration_s) * 1000);
  const type = TYPE_VI[state.bundle.interaction?.type]?.title || "";
  const critLabel = `${type} · ${ttc !== null && ttc !== undefined ? "TTC " + ttc.toFixed(1) + " s" : gap !== null && gap !== undefined ? gap.toFixed(1) + " m" : sc.critId}`;
  if (view) view.update(t, { mode: state.mode, speedKmh: speed || 0, ttc, aeb, critLabel });
  else drawBev($("bevFallback"), t, true);
  drawPlots(t);
  drawBev($("minimap"), t, false);
  updateCamera(t);
}

function updateCamVisibility() {
  const cams = state.bundle?.camera;
  $("camPip").hidden = !(cams && cams.length && state.layers.camera);
  $("lyCam").parentElement.hidden = !(cams && cams.length);
}

function updateCamera(t) {
  const cams = state.bundle.camera;
  if (!cams || !cams.length || !state.layers.camera) return;
  let i = 0;
  while (i + 1 < cams.length && cams[i + 1].t <= t + 1e-6) i++;
  if (i !== state.camIdx) {
    state.camIdx = i;
    $("camImg").src = cams[i].src;
    $("camT").textContent = cams[i].t.toFixed(1) + " s";
  }
}

// ------------------------------------------------------------------ plots
function setupCanvas(cv) {
  const r = cv.getBoundingClientRect();
  const dpr = window.devicePixelRatio || 1;
  if (cv.width !== Math.round(r.width * dpr) || cv.height !== Math.round(r.height * dpr)) {
    cv.width = Math.round(r.width * dpr);
    cv.height = Math.round(r.height * dpr);
  }
  const ctx = cv.getContext("2d");
  ctx.setTransform(dpr, 0, 0, dpr, 0, 0);
  return { ctx, w: r.width, h: r.height };
}

function drawPlot(cv, lines, t, opts = {}) {
  const { ctx, w, h } = setupCanvas(cv);
  if (w < 10 || h < 10) return;
  ctx.clearRect(0, 0, w, h);
  const T = state.bundle.duration_s;
  const padL = 30, padR = 6, padT = 6, padB = 16;
  let lo = opts.min ?? Infinity, hi = opts.max ?? -Infinity;
  if (opts.min === undefined || opts.max === undefined) {
    for (const l of lines) for (const v of l.v) if (v !== null && isFinite(v)) {
      if (opts.min === undefined) lo = Math.min(lo, v);
      if (opts.max === undefined) hi = Math.max(hi, v);
    }
  }
  if (!isFinite(lo)) lo = 0;
  if (!isFinite(hi)) hi = 1;
  if (hi - lo < 1e-6) hi = lo + 1;
  const pad = (hi - lo) * 0.08;
  if (opts.min === undefined) lo -= pad;
  if (opts.max === undefined) hi += pad;
  const X = (tt) => padL + (tt / T) * (w - padL - padR);
  const Y = (v) => padT + (1 - (Math.min(hi, Math.max(lo, v)) - lo) / (hi - lo)) * (h - padT - padB);

  ctx.font = "10px 'JetBrains Mono', monospace";
  ctx.fillStyle = "#8a93a1";
  ctx.strokeStyle = "#eef0f3";
  ctx.lineWidth = 1;
  for (let k = 0; k <= 3; k++) {
    const v = lo + ((hi - lo) * k) / 3;
    const y = Y(v);
    ctx.beginPath(); ctx.moveTo(padL, y); ctx.lineTo(w - padR, y); ctx.stroke();
    ctx.fillText(Math.abs(v) >= 10 ? v.toFixed(0) : v.toFixed(1), 2, y + 3);
  }
  const step = T > 20 ? 5 : 2;
  for (let s = 0; s <= T; s += step) ctx.fillText(`${s}s`, X(s) - 6, h - 3);
  for (const th of opts.thresholds || []) {
    ctx.strokeStyle = th.color; ctx.setLineDash([4, 3]);
    ctx.beginPath(); ctx.moveTo(padL, Y(th.v)); ctx.lineTo(w - padR, Y(th.v)); ctx.stroke();
    ctx.setLineDash([]); ctx.fillStyle = th.color;
    ctx.fillText(th.label, w - padR - ctx.measureText(th.label).width, Y(th.v) - 3);
  }
  if (opts.bands) for (const bnd of opts.bands) {
    ctx.fillStyle = bnd.color;
    ctx.fillRect(X(bnd.t0), padT, Math.max(1, X(bnd.t1) - X(bnd.t0)), h - padT - padB);
  }
  for (const l of lines) {
    const active = l.key === state.mode;
    ctx.strokeStyle = l.color;
    ctx.globalAlpha = active ? 1 : 0.55;
    ctx.lineWidth = active ? l.w + 0.4 : l.w - 0.4;
    ctx.beginPath();
    let pen = false;
    for (let i = 0; i < l.t.length; i++) {
      const v = l.v[i];
      if (v === null || !isFinite(v)) { pen = false; continue; }
      const x = X(l.t[i]), y = Y(v);
      if (!pen) { ctx.moveTo(x, y); pen = true; } else ctx.lineTo(x, y);
    }
    ctx.stroke();
  }
  ctx.globalAlpha = 1;
  ctx.strokeStyle = "#12161c"; ctx.lineWidth = 1;
  ctx.beginPath(); ctx.moveTo(X(t), padT); ctx.lineTo(X(t), h - padB); ctx.stroke();
}

function aebBands() {
  const sc = state.sc;
  if (state.mode !== "sut") return [];
  const bands = [];
  let start = null;
  sc.sutLog.aeb.forEach((a, i) => {
    const tt = sc.egoSut.t[i];
    if (a && start === null) start = tt;
    if (!a && start !== null) { bands.push({ t0: start, t1: tt, color: "rgba(214,48,49,.10)" }); start = null; }
  });
  if (start !== null) bands.push({ t0: start, t1: sc.egoSut.t.at(-1), color: "rgba(214,48,49,.10)" });
  return bands;
}

function drawPlots(t) {
  const s = state.series;
  const bands = aebBands();
  drawPlot($("plotSpeed"), s.speed, t, { min: 0, bands });
  drawPlot($("plotAccel"), s.accel, t, { min: -9, max: 3, bands, thresholds: [{ v: -3.5, color: "#d98a00", label: "giới hạn ACC" }] });
  drawPlot($("plotTtc"), s.ttc, t, { min: 0, max: 8, bands, thresholds: [
    { v: SUT_CFG.fcw, color: "#d98a00", label: "FCW" }, { v: SUT_CFG.aeb, color: "#d63031", label: "AEB" }] });
  drawPlot($("plotGap"), s.gap, t, { min: 0, bands });
}

// ------------------------------------------------------------------ BEV (minimap + 2D fallback)
function drawBev(cv, t, follow) {
  const { ctx, w, h } = setupCanvas(cv);
  if (w < 10) return;
  const sc = state.sc, r = sc.road;
  ctx.clearRect(0, 0, w, h);
  const ep = poseAt(sc.ego, t) || [sc.ego.x.at(-1), sc.ego.y.at(-1), 0];
  let cx, cy, span;
  if (follow) { cx = ep[0] + 25 * Math.cos(ep[2]); cy = ep[1] + 25 * Math.sin(ep[2]); span = 100; }
  else {
    const xs = sc.egoRec.x, ys = sc.egoRec.y;
    const bx0 = Math.min(...xs) - 15, bx1 = Math.max(...xs) + 15, by0 = Math.min(...ys) - 15, by1 = Math.max(...ys) + 15;
    cx = (bx0 + bx1) / 2; cy = (by0 + by1) / 2; span = Math.max(bx1 - bx0, (by1 - by0) * w / h);
  }
  const k = w / span;  // one scale for both axes: curves are not distorted
  const sx = k, sy = k;
  const X = (x) => w / 2 + (x - cx) * k;
  const Y = (y) => h / 2 - (y - cy) * k;
  ctx.strokeStyle = "#dcdfe4"; ctx.lineCap = "round"; ctx.lineJoin = "round";
  ctx.lineWidth = Math.max(4, 5 * r.lane_width * k);
  ctx.beginPath();
  sc.egoRec.x.forEach((x, i) => (i ? ctx.lineTo(X(x), Y(sc.egoRec.y[i])) : ctx.moveTo(X(x), Y(sc.egoRec.y[i]))));
  ctx.stroke(); ctx.lineCap = "butt";
  const path = (tr, color, width, dash) => {
    ctx.strokeStyle = color; ctx.lineWidth = width; ctx.setLineDash(dash || []);
    ctx.beginPath();
    tr.x.forEach((x, i) => (i ? ctx.lineTo(X(x), Y(tr.y[i])) : ctx.moveTo(X(x), Y(tr.y[i]))));
    ctx.stroke(); ctx.setLineDash([]);
  };
  for (const a of sc.agents) path(a, a.id === sc.critId ? "#f2700f" : "#b8bec8", a.id === sc.critId ? 2 : 1);
  if (sc.ghost && state.layers.ghost) path(sc.ghost, "rgba(242,112,15,.5)", 1.5, [4, 3]);
  path(sc.egoRec, "#8a93a1", 1.5, [5, 4]);
  if (state.mode === "sut") path(sc.egoSut, "#1f5eff", 2);
  const box = (tr, color) => {
    const p = poseAt(tr, t);
    if (!p) return;
    ctx.save();
    ctx.translate(X(p[0]), Y(p[1]));
    ctx.rotate(-p[2]);
    ctx.fillStyle = color;
    const L = Math.max(3, tr.size[0] * k), W = Math.max(2, tr.size[1] * k);
    ctx.fillRect(-L / 2, -W / 2, L, W);
    ctx.restore();
  };
  for (const a of sc.agents) box(a, a.id === sc.critId ? "#f2700f" : a.category === "pedestrian" ? "#5b6472" : "#9aa3b0");
  box(sc.ego, "#12161c");
  if (!follow) $("mmInfo").textContent = `${(r.x[1] - r.x[0]).toFixed(0)} m · ${r.lanes_left + r.lanes_right} làn`;
}

// ------------------------------------------------------------------ timeline marks
function renderMarks() {
  if (!state.sc) return;
  const cv = $("tlMarks");
  const { ctx, w, h } = setupCanvas(cv);
  ctx.clearRect(0, 0, w, h);
  const T = state.bundle.duration_s;
  ctx.fillStyle = "#e9ebef";
  ctx.fillRect(0, h / 2 - 2, w, 4);
  const mark = (tt, color, label) => {
    if (tt === null || tt === undefined) return;
    const x = (tt / T) * w;
    ctx.fillStyle = color;
    ctx.fillRect(x - 1.5, 3, 3, h - 6);
    ctx.font = "600 10px 'Be Vietnam Pro'";
    ctx.fillText(label, Math.min(w - 60, x + 4), 11);
  };
  const it = state.bundle.interaction;
  mark(it?.t_event, "#f2700f", { cut_in: "tạt đầu", lead_brake: "bắt đầu phanh", crossing: "bắt đầu qua đường" }[it?.type] || "sự kiện");
  const res = state.sc.res;
  if (state.mode === "sut") {
    mark(res.sut.first_aeb_t, "#d63031", "AEB");
    mark(res.sut.first_collision_t, "#12161c", "va chạm");
  } else mark(res.open_loop.first_collision_t, "#12161c", "va chạm");
}

// ------------------------------------------------------------------ panels
function verdictOf(v) {
  if (!v.valid) return "invalid";
  if (state.mode === "sut") return v.sut.result;
  if (v.open_loop.collision) return "CRASH";
  return v.open_loop.min_ttc !== null && v.open_loop.min_ttc < 1.5 ? "NEAR" : "SAFE";
}

function paramText(name, value) {
  const [label, unit] = PARAM_VI[name] || [name, ""];
  const val = unit === "m" || unit === "s" ? (value > 0 ? "+" : "") + value : value;
  return `${label} ${val}${unit}`;
}

function renderResult() {
  const b = state.bundle, sc = state.sc, v = sc.v, res = sc.res;
  $("rcWhich").textContent = v ? `Biến thể ${v.name.split("_v").pop()}` : "Cảnh gốc (đã dựng lại)";
  $("rcTitle").textContent = v
    ? `${paramText(b.family.p1.name, v.p1)} · ${paramText(b.family.p2.name, v.p2)}`
    : b.name;
  const verdict = v ? verdictOf(v) : state.mode === "sut" ? res.sut.result
    : res.open_loop.collision ? "CRASH" : res.open_loop.min_ttc !== null && res.open_loop.min_ttc < 1.5 ? "NEAR" : "SAFE";
  const vEl = $("rcVerdict");
  vEl.textContent = verdict === "invalid" ? "KHÔNG HỢP LỆ" : VERDICT[verdict];
  vEl.className = "verdict " + ({ SAFE: "PASS", NEAR: "AEB", CRASH: "FAIL" }[verdict] || verdict);
  const ttc = state.mode === "sut" ? res.sut.min_ttc : res.open_loop.min_ttc;
  $("rcTtc").textContent = fmt(ttc, 2, " s");
  $("rcDecel").textContent = state.mode === "sut" ? fmt(res.sut.max_decel, 1, " m/s²") : "—";
  $("rcAeb").textContent = state.mode === "sut" ? (res.sut.aeb ? `tại ${fmt(res.sut.first_aeb_t, 1, " s")}` : "không") : "—";
  if (state.mode === "sut" && res.sut.struck_while_stopped) $("rcAeb").textContent += " · bị va khi đứng yên";
  $("rcOpen").textContent = res.open_loop.collision ? `va chạm ${fmt(res.open_loop.first_collision_t, 1, " s")}` : "không va chạm";
  const clear = state.mode === "sut" ? res.sut.min_clearance : res.open_loop.min_clearance;
  $("rcClear").textContent = clear === 0 ? "chạm" : fmt(clear, 2, " m");
  const es = v?.esmini;
  if (es) {
    const ours = state.mode === "sut" ? res.sut.collision : res.open_loop.collision;
    const theirs = state.mode === "sut" ? es.sut_collision : es.open_loop_collision;
    $("rcEsmini").textContent = ours === theirs ? "✓ khớp" : (theirs ? "≠ esmini: chạm" : "≠ esmini: không");
    $("rcEsmini").style.color = ours === theirs ? "var(--pass)" : "var(--aeb)";
  } else {
    $("rcEsmini").textContent = b.replay ? (v ? "—" : `✓ ${fmt(b.replay.keyframe_mean_m * 100, 1, " cm")}`) : "chưa chạy";
    $("rcEsmini").style.color = "";
  }
  const dir = `../scenarios/${b.name}`;
  $("dlXosc").href = v ? (v.xosc ? `${dir}/${v.xosc}` : "#") : `${dir}/scene.xosc`;
  $("dlXosc").classList.toggle("disabled", !!v && !v.xosc);
  $("dlXoscSut").href = v?.xosc_sut ? `${dir}/${v.xosc_sut}` : "#";
  $("dlXoscSut").classList.toggle("disabled", !v?.xosc_sut);
  $("dlXodr").href = `${dir}/road.xodr`;
  $("dlReport").href = `${dir}/report.json`;
  $("backBase").hidden = !v;
  const banner = $("variantBanner");
  if (v) {
    banner.innerHTML = `Đang xem <b>biến thể</b>: ${$("rcTitle").textContent}. Bóng mờ màu cam = quỹ đạo gốc của <b>${sc.critId}</b>.` +
      (v.valid ? "" : `<br><span style="color:#d63031">Không hợp lệ: ${v.issues.join("; ")}</span>`);
    banner.classList.add("show");
  } else banner.classList.remove("show");
  $("hudWho").textContent = state.mode === "sut" ? `Xe chủ do SUT lái: ${b.sut}` : "Xe chủ phát lại đúng như tài xế đã lái";
}

function renderInteraction() {
  const b = state.bundle, it = b.interaction;
  const meta = TYPE_VI[it?.type] || TYPE_VI.none;
  $("interaction").innerHTML = it ? `
    <div class="int-icon">${ICONS[meta.icon]}</div>
    <div><div class="int-title">${meta.title} · <span style="font-family:var(--mono)">${it.id}</span></div>
    <div class="int-sub">${meta.desc}${it.t_event !== null ? ` · lúc ${it.t_event.toFixed(1)} s` : ""}${it.risk_s !== null ? ` · rủi ro ${it.risk_s} s` : ""}</div></div>` : "<div class='muted'>Không tìm thấy tương tác đáng kể.</div>";
  $("rankTable").innerHTML = `<tr><th>Đối tượng</th><th>Loại</th><th style="text-align:right">TTC</th><th style="text-align:right">THW</th></tr>` +
    b.ranking.slice(0, 5).map((r) => `<tr class="${r.id === it?.id ? "crit" : ""}"><td style="font-family:var(--mono)">${r.id}</td>
      <td>${(TYPE_VI[r.type]?.title || r.type)}</td><td class="num">${fmt(r.min_ttc, 1)}</td><td class="num">${fmt(r.min_thw, 2)}</td></tr>`).join("");
}

function renderHeatmap() {
  const b = state.bundle, fam = b.family;
  const heat = $("heat"), hx = $("heatX"), hy = $("heatY");
  if (!fam) { heat.innerHTML = "<div class='muted'>Không có họ biến thể cho tình huống này.</div>"; hx.innerHTML = hy.textContent = ""; return; }
  const n1 = fam.p1.values.length, n2 = fam.p2.values.length;
  heat.style.gridTemplateColumns = `repeat(${n1}, 1fr)`;
  hx.style.gridTemplateColumns = `repeat(${n1}, 1fr)`;
  const [l1, u1] = PARAM_VI[fam.p1.name] || [fam.p1.name, ""];
  const [l2, u2] = PARAM_VI[fam.p2.name] || [fam.p2.name, ""];
  $("famLabel").textContent = `${n1}×${n2} = ${b.variants.length} biến thể`;
  hy.textContent = `${l2} (${u2}) ↑`;
  hx.innerHTML = fam.p1.values.map((v) => `<span>${v}</span>`).join("") + `<span class="heat-x-title">${l1} (${u1}) →</span>`;
  const idt = IDENTITY[fam.type];
  let html = "";
  for (let j = n2 - 1; j >= 0; j--) for (let i = 0; i < n1; i++) {
    const idx = i * n2 + j, v = b.variants[idx];
    const cls = verdictOf(v);
    const ttc = state.mode === "sut" ? v.sut.min_ttc : v.open_loop.min_ttc;
    const txt = cls === "invalid" ? "✕" : cls === "FAIL" || cls === "CRASH" ? "!" : ttc !== null ? ttc.toFixed(1) : "∞";
    const isBase = idt && v.p1 === idt[0] && v.p2 === idt[1];
    const struck = state.mode === "sut" && v.valid && v.sut.struck_while_stopped;
    html += `<div class="cell ${cls}${isBase ? " base" : ""}${struck ? " struck" : ""}" data-i="${idx}">${txt}</div>`;
  }
  heat.innerHTML = html;
  heat.querySelectorAll(".cell").forEach((c) => {
    c.onclick = () => selectVariant(+c.dataset.i);
    c.onmousemove = (e) => showTip(e, +c.dataset.i);
    c.onmouseleave = () => $("tooltip").hidden = true;
  });
  const legend = state.mode === "sut"
    ? [["#bfe6cf", "ĐẠT (ACC tự xử lý)"], ["#f8d9a0", "AEB phải can thiệp"], ["#f19b9b", "Va chạm"]]
    : [["#bfe6cf", "An toàn"], ["#f8d9a0", "Suýt (TTC < 1.5 s)"], ["#f19b9b", "Va chạm"]];
  $("heatLegend").innerHTML = legend.map(([c, l]) => `<span><i style="background:${c}"></i>${l}</span>`).join("") +
    `<span><i style="background:repeating-linear-gradient(45deg,#e3e6eb 0 3px,#f8f9fb 3px 6px)"></i>Không hợp lệ</span>` +
    `<span><i style="background:#12161c;border-radius:50%;width:7px;height:7px"></i>Cảnh gốc</span>` +
    (state.mode === "sut" ? `<span><i style="border:2px dashed #6b7380;background:none"></i>Bị va khi đứng yên</span>` : "");
  updateHeatSelection();
}

function updateHeatSelection() {
  document.querySelectorAll("#heat .cell").forEach((c) => c.classList.toggle("sel", +c.dataset.i === state.vi));
}

function showTip(e, idx) {
  const b = state.bundle, v = b.variants[idx], tip = $("tooltip");
  tip.innerHTML = `<b>${paramText(b.family.p1.name, v.p1)}<br>${paramText(b.family.p2.name, v.p2)}</b><br>` +
    (v.valid ? `<span class="dim">SUT:</span> ${VERDICT[v.sut.result]} · TTC min ${fmt(v.sut.min_ttc, 2, " s")}<br>` +
      (v.sut.struck_while_stopped ? `<span class="dim">Ghi chú:</span> đối tượng (phát lại log, không phản ứng) va vào xe chủ đang đứng yên — không tính lỗi SUT<br>` : "") +
      `<span class="dim">Vòng hở:</span> ${v.open_loop.collision ? "va chạm" : "không va chạm"} · TTC ${fmt(v.open_loop.min_ttc, 2, " s")}`
      : `<span class="dim">Bị loại:</span> ${v.issues.join("; ")}`);
  tip.hidden = false;
  tip.style.left = Math.min(window.innerWidth - 270, e.clientX + 14) + "px";
  tip.style.top = e.clientY + 14 + "px";
}

function renderKpis() {
  const s = state.bundle.summary;
  const items = state.mode === "sut"
    ? [[`${s.variants_valid}/${s.variants_total}`, "hợp lệ"], [s.sut_pass, "ĐẠT"], [s.sut_aeb, "AEB"], [s.sut_fail, "VA CHẠM"]]
    : [[`${s.variants_valid}/${s.variants_total}`, "hợp lệ"], [s.open_loop_collisions, "va chạm (vòng hở)"], [s.sut_fail, "va chạm (SUT)"], [s.variants_valid - s.open_loop_collisions, "không va chạm"]];
  $("kpis").innerHTML = items.map(([v, l]) => `<div class="kpi"><b>${v}</b><span>${l}</span></div>`).join("");
  const b = state.bundle;
  let text = "";
  if (s.open_loop_collisions > s.sut_fail) {
    text = `Phát lại vòng hở báo <b>${s.open_loop_collisions}</b> va chạm vì tài xế ghi lại không phản ứng với biến thể; khi SUT lái, còn <b>${s.sut_fail}</b> va chạm và <b>${s.sut_aeb}</b> ca phải nhờ AEB.`;
  } else {
    text = `SUT xử lý <b>${s.sut_pass}</b> biến thể bằng ACC, <b>${s.sut_aeb}</b> ca cần AEB, <b>${s.sut_fail}</b> ca va chạm.`;
  }
  if (s.sut_struck_while_stopped) text += ` <b>${s.sut_struck_while_stopped}</b> ca đối tượng phát lại va vào xe chủ khi xe đã dừng (không tính lỗi SUT — giới hạn của phát lại log).`;
  const fails = b.variants.filter((v) => v.valid && v.sut.result === "FAIL");
  if (fails.length && b.family) {
    const f = fails[0];
    text += ` Ranh giới thất bại bắt đầu tại <b>${paramText(b.family.p1.name, f.p1)}, ${paramText(b.family.p2.name, f.p2)}</b> — nên đưa vào bộ kiểm thử hồi quy.`;
  }
  $("insight").innerHTML = text;
  const rp = b.replay;
  $("fidelity").innerHTML = rp
    ? `<div><b>${fmt(rp.keyframe_mean_m * 100, 1, " cm")}</b><span>sai số esmini so với nhãn gốc 2 Hz (p95 ${fmt(rp.keyframe_p95_m * 100, 1, " cm")})</span></div>` +
      `<div><b>${s.esmini_agreement ?? "—"}</b><span>kết luận va chạm khớp với esmini</span></div>`
    : `<div style="grid-column:1/-1"><span>Chưa phát lại bằng esmini — chạy <code>convert.py --replay</code>.</span></div>`;
}

// ------------------------------------------------------------------ pipeline tab
function renderPipelineTab() {
  const idx = state.index;
  const tot = idx.reduce((a, s) => ({
    scenes: a.scenes + 1, variants: a.variants + s.summary.variants_total, valid: a.valid + s.summary.variants_valid,
    fail: a.fail + s.summary.sut_fail, aeb: a.aeb + s.summary.sut_aeb, open: a.open + s.summary.open_loop_collisions,
  }), { scenes: 0, variants: 0, valid: 0, fail: 0, aeb: 0, open: 0 });
  $("heroKpis").innerHTML = [
    [tot.scenes, "cảnh đã chuyển đổi"], [tot.variants, "biến thể sinh tự động"],
    [`${Math.round((tot.valid / Math.max(1, tot.variants)) * 100)}%`, "biến thể hợp lệ vật lý"],
    [tot.fail + tot.aeb, "ca SUT cần AEB hoặc thất bại"],
  ].map(([v, l]) => `<div><b>${v}</b><span>${l}</span></div>`).join("");
  $("cmpTable").innerHTML = `<tr><th>Cảnh</th><th>Tình huống</th><th style="text-align:right">Va chạm vòng hở</th><th style="text-align:right">SUT: AEB</th><th style="text-align:right">SUT: va chạm</th><th style="text-align:right">Sai số dựng lại</th><th style="text-align:right">Khớp esmini</th></tr>` +
    idx.map((s) => `<tr><td style="font-family:var(--mono)">${s.name}</td><td>${TYPE_VI[s.interaction]?.title || "—"}</td>
      <td class="num">${s.summary.open_loop_collisions}/${s.summary.variants_valid}</td><td class="num">${s.summary.sut_aeb}</td><td class="num">${s.summary.sut_fail}</td>
      <td class="num">${s.summary.keyframe_err_m !== undefined ? (s.summary.keyframe_err_m * 100).toFixed(1) + " cm" : "—"}</td><td class="num">${s.summary.esmini_agreement ?? "—"}</td></tr>`).join("");
}

init().catch((e) => {
  console.error(e);
  document.body.insertAdjacentHTML("afterbegin", `<div style="padding:12px;background:#fbe6e6;color:#d63031">Lỗi tải dữ liệu: ${e.message}. Hãy chạy <code>python scripts/convert.py --synthetic</code> rồi mở qua http server.</div>`);
});
