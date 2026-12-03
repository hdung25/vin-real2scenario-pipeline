// 3D scene for Real2Sim Scenario Studio (Three.js).
// World frame of the data: x forward along the stage road, y to the left, metres.
// Three.js frame: x = x, y = up, z = -y.
import * as THREE from "three";
import { OrbitControls } from "three/addons/controls/OrbitControls.js";
import { CSS2DRenderer, CSS2DObject } from "three/addons/renderers/CSS2DRenderer.js";
import { RoundedBoxGeometry } from "three/addons/geometries/RoundedBoxGeometry.js";
import { poseAt } from "./track.js";

const C = {
  bg: 0xf2f3f5, ground: 0xeceef1, road: 0xd6d9df, lane: 0xffffff, edge: 0xf7f8fa,
  ego: 0xffffff, egoRing: 0x0fa3a3, sut: 0x1f5eff, rec: 0x9aa3b0,
  agent: 0xb8bec8, critical: 0xf2700f, ped: 0x5b6472, glass: 0x2b3440, tyre: 0x30353d,
};

const v3 = (x, y, h = 0) => new THREE.Vector3(x, h, -y);

function carMesh(size, color, { glassOpacity = 0.85, opacity = 1 } = {}) {
  const [L, W, H] = size;
  const g = new THREE.Group();
  const transparent = opacity < 1;
  const body = new THREE.Mesh(
    new RoundedBoxGeometry(L, H * 0.5, W, 3, Math.min(0.25, W * 0.15)),
    new THREE.MeshStandardMaterial({ color, roughness: 0.45, metalness: 0.1, transparent, opacity }));
  body.position.y = H * 0.25 + 0.18;
  body.castShadow = true;
  g.add(body);
  const cabin = new THREE.Mesh(
    new RoundedBoxGeometry(L * 0.52, H * 0.38, W * 0.86, 3, 0.18),
    new THREE.MeshStandardMaterial({ color: C.glass, roughness: 0.2, metalness: 0.3,
      transparent: true, opacity: glassOpacity * opacity }));
  cabin.position.set(-L * 0.06, H * 0.5 + 0.18 + H * 0.17, 0);
  cabin.castShadow = true;
  g.add(cabin);
  const tyreGeo = new THREE.CylinderGeometry(0.33, 0.33, 0.24, 18);
  const tyreMat = new THREE.MeshStandardMaterial({ color: C.tyre, roughness: 0.9, transparent, opacity });
  for (const sx of [L * 0.32, -L * 0.32]) for (const sz of [W / 2 - 0.1, -W / 2 + 0.1]) {
    const t = new THREE.Mesh(tyreGeo, tyreMat);
    t.rotation.x = Math.PI / 2;
    t.position.set(sx, 0.33, sz);
    g.add(t);
  }
  return g;
}

function truckMesh(size, color, opts = {}) {
  const [L, W, H] = size;
  const opacity = opts.opacity ?? 1, transparent = opacity < 1;
  const g = new THREE.Group();
  const box = new THREE.Mesh(new RoundedBoxGeometry(L * 0.72, H * 0.8, W, 2, 0.12),
    new THREE.MeshStandardMaterial({ color, roughness: 0.6, transparent, opacity }));
  box.position.set(-L * 0.14, H * 0.4 + 0.3, 0);
  box.castShadow = true;
  const cab = new THREE.Mesh(new RoundedBoxGeometry(L * 0.24, H * 0.62, W * 0.96, 2, 0.15),
    new THREE.MeshStandardMaterial({ color: 0xe8eaee, roughness: 0.5, transparent, opacity }));
  cab.position.set(L * 0.36, H * 0.31 + 0.3, 0);
  cab.castShadow = true;
  g.add(box, cab);
  return g;
}

function pedMesh(color, opacity = 1) {
  const g = new THREE.Group();
  const mat = new THREE.MeshStandardMaterial({ color, roughness: 0.7, transparent: opacity < 1, opacity });
  const body = new THREE.Mesh(new THREE.CapsuleGeometry(0.22, 0.95, 4, 10), mat);
  body.position.y = 0.72;
  body.castShadow = true;
  const head = new THREE.Mesh(new THREE.SphereGeometry(0.15, 14, 10), mat);
  head.position.y = 1.55;
  g.add(body, head);
  return g;
}

function bikeMesh(size, color, opacity = 1) {
  const [L, W, H] = size;
  const g = new THREE.Group();
  const mat = new THREE.MeshStandardMaterial({ color, roughness: 0.6, transparent: opacity < 1, opacity });
  const frame = new THREE.Mesh(new RoundedBoxGeometry(L, 0.5, Math.max(W * 0.5, 0.35), 2, 0.1), mat);
  frame.position.y = 0.55;
  const rider = new THREE.Mesh(new THREE.CapsuleGeometry(0.2, 0.6, 4, 8), mat);
  rider.position.set(-L * 0.1, 1.25, 0);
  frame.castShadow = rider.castShadow = true;
  g.add(frame, rider);
  return g;
}

function meshFor(track, color, opts = {}) {
  const c = track.category;
  if (c === "pedestrian") return pedMesh(color, opts.opacity);
  if (c === "motorcycle" || c === "bicycle") return bikeMesh(track.size, color, opts.opacity);
  if (c === "truck" || c === "bus") return truckMesh(track.size, color, opts);
  return carMesh(track.size, color, opts);
}

function ribbon(points, width, color, opacity = 1, y = 0.03) {
  // flat triangle-strip ribbon on the road along (x, y) points
  const pos = [];
  for (let i = 0; i < points.length; i++) {
    const [x, yy] = points[i];
    const [nx, ny] = points[Math.min(i + 1, points.length - 1)];
    const [px, py] = points[Math.max(i - 1, 0)];
    let dx = nx - px, dy = ny - py;
    const n = Math.hypot(dx, dy) || 1;
    dx /= n; dy /= n;
    const ox = -dy * width / 2, oy = dx * width / 2;
    pos.push(x + ox, y, -(yy + oy), x - ox, y, -(yy - oy));
  }
  const idx = [];
  for (let i = 0; i < points.length - 1; i++) {
    const a = i * 2;
    idx.push(a, a + 1, a + 2, a + 1, a + 3, a + 2);
  }
  const geo = new THREE.BufferGeometry();
  geo.setAttribute("position", new THREE.Float32BufferAttribute(pos, 3));
  geo.setIndex(idx);
  const mesh = new THREE.Mesh(geo, new THREE.MeshBasicMaterial({
    color, transparent: opacity < 1, opacity, depthWrite: false, side: THREE.DoubleSide }));
  mesh.renderOrder = 2;
  return mesh;
}

function polyline(points, color, { dashed = false, y = 0.05, opacity = 1 } = {}) {
  const geo = new THREE.BufferGeometry().setFromPoints(points.map(([x, yy]) => v3(x, yy, y)));
  const mat = dashed
    ? new THREE.LineDashedMaterial({ color, dashSize: 1.2, gapSize: 0.9, transparent: true, opacity })
    : new THREE.LineBasicMaterial({ color, transparent: opacity < 1, opacity });
  const line = new THREE.Line(geo, mat);
  if (dashed) line.computeLineDistances();
  return line;
}

const trackPts = (tr) => tr.x.map((x, i) => [x, tr.y[i]]);

/** Ego path resampled every `step` m and extended before/after, as [[x, y, nx, ny], ...]
 *  where (nx, ny) is the left normal. Used to lay the road along the route actually driven. */
export function pathFrame(tr, step = 1.0, back = 40, front = 80) {
  const pts = [[tr.x[0], tr.y[0]]];
  for (let i = 1; i < tr.x.length; i++) {
    const [px, py] = pts[pts.length - 1];
    if (Math.hypot(tr.x[i] - px, tr.y[i] - py) >= step) pts.push([tr.x[i], tr.y[i]]);
  }
  if (pts.length < 2) {
    const h = tr.yaw[0];
    pts.push([tr.x[0] + Math.cos(h), tr.y[0] + Math.sin(h)]);
  }
  const dir = (a, b) => { const dx = b[0] - a[0], dy = b[1] - a[1], n = Math.hypot(dx, dy) || 1; return [dx / n, dy / n]; };
  const d0 = dir(pts[0], pts[1]), d1 = dir(pts[pts.length - 2], pts[pts.length - 1]);
  const pre = [], post = [];
  for (let s = back; s > 0; s -= step) pre.push([pts[0][0] - d0[0] * s, pts[0][1] - d0[1] * s]);
  const last = pts[pts.length - 1];
  for (let s = step; s <= front; s += step) post.push([last[0] + d1[0] * s, last[1] + d1[1] * s]);
  const all = [...pre, ...pts, ...post];
  // light smoothing of the polyline so annotation jitter does not wiggle the lane lines
  const sm = all.map((p, i) => {
    let sx = 0, sy = 0, n = 0;
    for (let k = Math.max(0, i - 3); k <= Math.min(all.length - 1, i + 3); k++) { sx += all[k][0]; sy += all[k][1]; n++; }
    return [sx / n, sy / n];
  });
  return sm.map((p, i) => {
    const a = sm[Math.max(0, i - 1)], b = sm[Math.min(sm.length - 1, i + 1)];
    const [dx, dy] = dir(a, b);
    return [p[0], p[1], -dy, dx];
  });
}

export class View3D {
  constructor(el) {
    this.el = el;
    this.renderer = new THREE.WebGLRenderer({ antialias: true });
    this.renderer.setPixelRatio(Math.min(window.devicePixelRatio, 2));
    this.renderer.shadowMap.enabled = true;
    this.renderer.shadowMap.type = THREE.PCFSoftShadowMap;
    el.appendChild(this.renderer.domElement);
    this.labels = new CSS2DRenderer();
    Object.assign(this.labels.domElement.style, { position: "absolute", inset: "0", pointerEvents: "none" });
    el.appendChild(this.labels.domElement);

    this.scene = new THREE.Scene();
    this.scene.background = new THREE.Color(C.bg);
    this.scene.fog = new THREE.Fog(C.bg, 90, 260);
    this.camera = new THREE.PerspectiveCamera(42, 1, 0.1, 2000);
    this.controls = new OrbitControls(this.camera, this.renderer.domElement);
    this.controls.enableDamping = true;
    this.controls.maxPolarAngle = Math.PI * 0.48;
    this.controls.enabled = false;

    this.scene.add(new THREE.HemisphereLight(0xffffff, 0xd8dbe0, 1.6));
    const sun = new THREE.DirectionalLight(0xffffff, 1.4);
    sun.position.set(30, 60, 20);
    sun.castShadow = true;
    sun.shadow.mapSize.set(2048, 2048);
    Object.assign(sun.shadow.camera, { left: -60, right: 60, top: 60, bottom: -60, near: 1, far: 200 });
    this.sun = sun;
    this.scene.add(sun, sun.target);

    this.world = new THREE.Group();
    this.scene.add(this.world);
    this.mode = "chase";
    this.camPos = new THREE.Vector3();
    this.camLook = new THREE.Vector3();
    this.firstFrame = true;
    new ResizeObserver(() => this.resize()).observe(el);
    this.resize();
  }

  resize() {
    const w = this.el.clientWidth, h = this.el.clientHeight;
    if (!w || !h) return;
    this.renderer.setSize(w, h);
    this.labels.setSize(w, h);
    this.camera.aspect = w / h;
    this.camera.updateProjectionMatrix();
  }

  snap() { this.firstFrame = true; }

  setCameraMode(mode) {
    this.mode = mode;
    this.controls.enabled = mode === "free";
    this.firstFrame = true;
  }

  _clear() {
    for (const o of [...this.world.children]) {
      this.world.remove(o);
      o.traverse?.((c) => {
        c.geometry?.dispose?.();
        if (c.material) [].concat(c.material).forEach((m) => m.dispose());
        if (c.isCSS2DObject) c.element.remove();
      });
    }
  }

  /** Build static geometry for a scene + (optional) variant. */
  build(sc) {
    this._clear();
    this.sc = sc;
    const r = sc.road;
    const L = r.x[1];
    const ground = new THREE.Mesh(new THREE.PlaneGeometry(2000, 2000),
      new THREE.MeshStandardMaterial({ color: C.ground, roughness: 1 }));
    ground.rotation.x = -Math.PI / 2;
    ground.position.set(L / 2, -0.02, 0);
    ground.receiveShadow = true;
    this.world.add(ground);
    // road laid along the route the ego actually drove (lane lines offset from the ego lane centre)
    const w = r.lane_width;
    const pf = pathFrame(sc.egoRec);
    const off = (d) => pf.map(([x, y, nx, ny]) => [x + nx * d, y + ny * d]);
    const nL = 2, nR = 2;
    const road = ribbon(off(((nL - nR) / 2) * w), (nL + nR + 1) * w, C.road, 1, 0.0);
    road.material = new THREE.MeshStandardMaterial({ color: C.road, roughness: 0.95, side: THREE.DoubleSide });
    const nCount = road.geometry.attributes.position.count;
    road.geometry.setAttribute("normal", new THREE.Float32BufferAttribute(
      Array.from({ length: nCount }, () => [0, 1, 0]).flat(), 3));
    road.receiveShadow = true;
    road.renderOrder = 0;
    this.world.add(road);
    for (let k = -nR; k <= nL + 1; k++) {
      const line = off((k - 0.5) * w);
      if (k === -nR || k === nL + 1) this.world.add(ribbon(line, 0.18, C.lane, 1, 0.012));
      else for (let i = 0; i + 3 < line.length; i += 9) this.world.add(ribbon(line.slice(i, i + 4), 0.14, C.lane, 0.95, 0.012));
    }
    // chevrons in the ego lane, like the reference HMI
    for (let i = 10; i < pf.length - 1; i += 18) {
      const [x, y, nx, ny] = pf[i];
      const fx = ny, fy = -nx;  // forward direction = left normal rotated by -90 deg
      this.world.add(ribbon([[x - fx * 0.6 + nx * 0.6, y - fy * 0.6 + ny * 0.6], [x, y],
        [x - fx * 0.6 - nx * 0.6, y - fy * 0.6 - ny * 0.6]], 0.16, 0xc7ccd4, 1, 0.014));
    }

    // paths
    this.recPath = polyline(trackPts(sc.egoRec), C.rec, { dashed: true, opacity: 0.9 });
    this.world.add(this.recPath);
    this.sutPts = trackPts(sc.egoSut);
    this.sutRibbon = ribbon(this.sutPts, 1.2, C.sut, 0.55);
    this.world.add(this.sutRibbon);
    if (sc.crit) {
      this.critPath = polyline(trackPts(sc.crit), C.critical, { opacity: 0.95, y: 0.06 });
      this.world.add(this.critPath);
    }
    this.ghostGroup = new THREE.Group();
    if (sc.ghost) {
      this.ghostGroup.add(polyline(trackPts(sc.ghost), C.critical, { dashed: true, opacity: 0.6 }));
      this.ghostMesh = meshFor(sc.ghost, C.critical, { opacity: 0.22, glassOpacity: 0.2 });
      this.ghostGroup.add(this.ghostMesh);
    } else this.ghostMesh = null;
    this.world.add(this.ghostGroup);

    // keyframe annotations (2 Hz, the "real" labels)
    this.keyGroup = new THREE.Group();
    const dotGeo = new THREE.SphereGeometry(0.11, 10, 8);
    const kf = sc.keyframes;
    if (kf) {
      const add = (tr, color) => tr.x.forEach((x, i) => {
        const m = new THREE.Mesh(dotGeo, new THREE.MeshBasicMaterial({ color }));
        m.position.copy(v3(x, tr.y[i], 0.12));
        this.keyGroup.add(m);
      });
      add(kf.ego, 0xb4bbc6);
      const kcrit = kf.agents.find((a) => a.id === sc.critId);
      if (kcrit) add(kcrit, C.critical);
    }
    this.world.add(this.keyGroup);

    // actors
    this.actors = [];
    for (const a of sc.agents) {
      const isCrit = a.id === sc.critId;
      const mesh = meshFor(a, isCrit ? C.critical : a.category === "pedestrian" ? C.ped : C.agent);
      this.world.add(mesh);
      let label = null;
      if (isCrit) {
        const el = document.createElement("div");
        el.className = "label3d crit";
        label = new CSS2DObject(el);
        label.position.set(0, (a.size[2] || 1.6) + 0.9, 0);
        mesh.add(label);
      }
      this.actors.push({ track: a, mesh, label });
    }
    this.egoMesh = carMesh(sc.ego.size, C.ego);
    const ring = new THREE.Mesh(new THREE.RingGeometry(2.35, 2.6, 48),
      new THREE.MeshBasicMaterial({ color: C.egoRing, transparent: true, opacity: 0.85, side: THREE.DoubleSide }));
    ring.rotation.x = -Math.PI / 2;
    ring.position.y = 0.02;
    this.egoMesh.add(ring);
    const el = document.createElement("div");
    el.className = "label3d ego";
    this.egoLabel = new CSS2DObject(el);
    this.egoLabel.position.set(0, 2.6, 0);
    this.egoMesh.add(this.egoLabel);
    this.world.add(this.egoMesh);
    this.firstFrame = true;
  }

  setLayers({ ghost, keyframes, labels }) {
    if (this.ghostGroup) this.ghostGroup.visible = ghost;
    if (this.keyGroup) this.keyGroup.visible = keyframes;
    this.labels.domElement.style.display = labels ? "" : "none";
  }

  /** Per-frame update. info: {mode, speedKmh, ttc, aeb, critLabel} */
  update(t, info) {
    const sc = this.sc;
    if (!sc) return;
    const ep = poseAt(sc.ego, t) || poseAt(sc.ego, sc.ego.t[sc.ego.t.length - 1]);
    this.egoMesh.position.copy(v3(ep[0], ep[1]));
    this.egoMesh.rotation.y = ep[2];
    this.egoLabel.element.textContent = info.aeb ? "AEB · PHANH KHẨN CẤP" : `${info.mode === "sut" ? "SUT" : "Tài xế"} · ${info.speedKmh.toFixed(0)} km/h`;
    this.egoLabel.element.className = "label3d " + (info.aeb ? "aeb" : "ego");

    for (const a of this.actors) {
      const p = poseAt(a.track, t);
      a.mesh.visible = !!p;
      if (!p) continue;
      a.mesh.position.copy(v3(p[0], p[1]));
      a.mesh.rotation.y = p[2];
      if (a.label) a.label.element.textContent = info.critLabel;
    }
    if (this.ghostMesh) {
      const p = poseAt(sc.ghost, t);
      this.ghostMesh.visible = !!p;
      if (p) { this.ghostMesh.position.copy(v3(p[0], p[1])); this.ghostMesh.rotation.y = p[2]; }
    }
    // future part of the SUT path only
    const idx = Math.max(0, sc.egoSut.t.findIndex((tt) => tt >= t));
    this.sutRibbon.geometry.setDrawRange(idx * 6, Math.max(0, (this.sutPts.length - 1 - idx) * 6));
    this.sutRibbon.visible = info.mode === "sut";

    // camera
    const c = Math.cos(ep[2]), s = Math.sin(ep[2]);
    let pos, look;
    if (this.mode === "chase") {
      pos = v3(ep[0] - 15 * c, ep[1] - 15 * s, 7.5);
      look = v3(ep[0] + 14 * c, ep[1] + 14 * s, 0.5);
    } else if (this.mode === "top") {
      pos = v3(ep[0] + 14 * c - 0.01, ep[1] + 14 * s, 70);
      look = v3(ep[0] + 14 * c, ep[1] + 14 * s, 0);
    }
    if (pos) {
      const k = this.firstFrame ? 1 : 0.15;
      this.camPos.lerp(pos, k);
      this.camLook.lerp(look, k);
      if (this.firstFrame) { this.camPos.copy(pos); this.camLook.copy(look); }
      this.camera.position.copy(this.camPos);
      this.camera.lookAt(this.camLook);
      this.controls.target.copy(this.camLook);
    } else if (this.firstFrame) {
      this.camera.position.copy(v3(ep[0] - 25, ep[1] - 25, 30));
      this.controls.target.copy(v3(ep[0] + 10, ep[1], 0));
    }
    this.firstFrame = false;
    if (this.mode === "free") this.controls.update();
    this.sun.position.copy(v3(ep[0] + 30, ep[1] + 20, 60));
    this.sun.target.position.copy(v3(ep[0], ep[1], 0));
    this.renderer.render(this.scene, this.camera);
    this.labels.render(this.scene, this.camera);
  }
}
