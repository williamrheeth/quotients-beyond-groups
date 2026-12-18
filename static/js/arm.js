/* Interactive quotient geometry of a 3-link planar arm.
   Setup from the paper's planar experiment (App. C.3): link lengths (0.45, 0.35, 0.20),
   rest vector (0.4, -0.8, 0.6), cost C(x) = (1/n) Σ [1 - cos(x_j - x_rest,j)],
   obstacle disk at (0.24, 0.10) with radius 0.075, fiber weights 1_A e^{-βC} / |ℓ1 ℓ2 sin x2|.
   Here q is the exact forward kinematics so the fibers are exact. */
(function () {
  "use strict";
  const $ = (s, r = document) => r.querySelector(s);
  const $$ = (s, r = document) => Array.from(r.querySelectorAll(s));
  const wsC = $("#ws-canvas"), jsC = $("#js-canvas");
  if (!wsC || !jsC) return;

  const L = [0.45, 0.35, 0.2];
  const REACH = L[0] + L[1] + L[2];
  const REST = [0.4, -0.8, 0.6];
  const PI = Math.PI, TAU = 2 * Math.PI;
  const R_CHART = 1.6;
  const COLORS = ["#2f7fd8", "#ef8a2d", "#22a37a", "#e06aa8", "#e3b417", "#7b5cd6"];
  const K = 6;

  /* ------------------------------------------------------------------ math */
  const wrap = (a) => a - TAU * Math.round(a / TAU);
  const dot = (a, b) => a[0] * b[0] + a[1] * b[1] + a[2] * b[2];
  const norm3 = (a) => Math.hypot(a[0], a[1], a[2]);
  const scale = (a, s) => [a[0] * s, a[1] * s, a[2] * s];
  const add = (a, b) => [a[0] + b[0], a[1] + b[1], a[2] + b[2]];
  const sub = (a, b) => [a[0] - b[0], a[1] - b[1], a[2] - b[2]];
  const cross = (a, b) => [a[1] * b[2] - a[2] * b[1], a[2] * b[0] - a[0] * b[2], a[0] * b[1] - a[1] * b[0]];
  const unit = (a) => { const n = norm3(a) || 1; return scale(a, 1 / n); };

  function fk(th) {
    let a = 0, x = 0, y = 0;
    const pts = [[0, 0]];
    for (let i = 0; i < 3; i++) { a += th[i]; x += L[i] * Math.cos(a); y += L[i] * Math.sin(a); pts.push([x, y]); }
    return { pts, x, y, phi: a };
  }
  function jacPos(th) {
    const a1 = th[0], a2 = a1 + th[1], a3 = a2 + th[2];
    const s1 = Math.sin(a1), s2 = Math.sin(a2), s3 = Math.sin(a3);
    const c1 = Math.cos(a1), c2 = Math.cos(a2), c3 = Math.cos(a3);
    return [
      [-L[0] * s1 - L[1] * s2 - L[2] * s3, -L[1] * s2 - L[2] * s3, -L[2] * s3],
      [L[0] * c1 + L[1] * c2 + L[2] * c3, L[1] * c2 + L[2] * c3, L[2] * c3],
    ];
  }
  const jacQ = (th) => (S.ctx === "pos" ? jacPos(th) : [...jacPos(th), [1, 1, 1]]);
  function residual(th, z) {
    const f = fk(th);
    const r = [f.x - z.x, f.y - z.y];
    if (S.ctx === "pose") r.push(wrap(f.phi - S.phi));
    return r;
  }
  function solveN(A, b) {
    const n = b.length, M = A.map((row, i) => [...row, b[i]]);
    for (let c = 0; c < n; c++) {
      let p = c;
      for (let r = c + 1; r < n; r++) if (Math.abs(M[r][c]) > Math.abs(M[p][c])) p = r;
      [M[c], M[p]] = [M[p], M[c]];
      const d = M[c][c] || 1e-12;
      for (let r = 0; r < n; r++) if (r !== c) {
        const f = M[r][c] / d;
        for (let k = c; k <= n; k++) M[r][k] -= f * M[c][k];
      }
    }
    return M.map((row, i) => row[n] / (row[i] || 1e-12));
  }
  // horizontal lift  L_x v̄ = J^T (J J^T + λI)^{-1} v̄   (identity metric, light damping)
  function lift(th, v) {
    const J = jacQ(th), m = J.length;
    const M = Array.from({ length: m }, (_, i) => Array.from({ length: m }, (_, j) => dot(J[i], J[j]) + (i === j ? 1e-6 : 0)));
    const y = solveN(M, v);
    return [0, 1, 2].map((k) => J.reduce((s, row, i) => s + row[k] * y[i], 0));
  }
  function project(th, z, iters = 8) {
    let t = th.slice();
    for (let i = 0; i < iters; i++) {
      const r = residual(t, z);
      if (Math.hypot(...r) < 1e-13) break;
      t = sub(t, lift(t, r));
    }
    return t;
  }
  const nullVec = (th) => { const J = jacPos(th); return unit(cross(J[0], J[1])); };
  const cost = (th) => th.reduce((s, x, j) => s + (1 - Math.cos(x - REST[j])), 0) / 3;

  function segDist(p, a, b) {
    const abx = b[0] - a[0], aby = b[1] - a[1];
    const t = Math.max(0, Math.min(1, ((p[0] - a[0]) * abx + (p[1] - a[1]) * aby) / (abx * abx + aby * aby || 1)));
    return Math.hypot(p[0] - a[0] - t * abx, p[1] - a[1] - t * aby);
  }
  function collides(th) {
    if (!S.obstacle) return false;
    const pts = fk(th).pts, o = [S.obst.x, S.obst.y];
    for (let i = 0; i < 3; i++) if (segDist(o, pts[i], pts[i + 1]) < S.obst.r) return true;
    return false;
  }
  // analytic IK for a given distal absolute angle γ and elbow sign
  function ikGamma(z, g, sign) {
    const wx = z.x - L[2] * Math.cos(g), wy = z.y - L[2] * Math.sin(g);
    const c2 = (wx * wx + wy * wy - L[0] * L[0] - L[1] * L[1]) / (2 * L[0] * L[1]);
    if (c2 < -1 || c2 > 1) return null;
    const t2 = sign * Math.acos(c2);
    const t1 = Math.atan2(wy, wx) - Math.atan2(L[1] * Math.sin(t2), L[0] + L[1] * Math.cos(t2));
    return [wrap(t1), wrap(t2), wrap(g - t1 - t2)];
  }
  // sample the position fiber over γ ∈ [-π, π) and both elbow branches
  function fiberPos(z, N) {
    const branches = [];
    for (const sign of [1, -1]) {
      const pts = [];
      for (let k = 0; k <= N; k++) {
        const g = -PI + (TAU * k) / N;
        const th = ikGamma(z, g, sign);
        pts.push(th ? { th, g } : null);
      }
      branches.push(pts);
    }
    return branches;
  }
  function components(br) {
    const v = br[0].slice(0, -1).map(Boolean);
    if (v.every(Boolean)) return 2;
    if (!v.some(Boolean)) return 0;
    let c = 0;
    for (let i = 0; i < v.length; i++) if (v[i] && !v[(i + v.length - 1) % v.length]) c++;
    return c;
  }
  const weight = (th) => (collides(th) ? 0 : Math.exp(-S.beta * cost(th)) / Math.max(Math.abs(L[0] * L[1] * Math.sin(th[1])), 0.02));

  function mulberry(seed) {
    return function () { seed |= 0; seed = (seed + 0x6d2b79f5) | 0; let t = Math.imul(seed ^ (seed >>> 15), 1 | seed); t = (t + Math.imul(t ^ (t >>> 7), 61 | t)) ^ t; return ((t ^ (t >>> 14)) >>> 0) / 4294967296; };
  }

  /* ----------------------------------------------------------------- state */
  const S = {
    ctx: "pos",
    z: { x: 0.42, y: 0.2 },
    phi: 0,
    beta: 8,
    obstacle: true,
    obst: { x: 0.24, y: 0.1, r: 0.075 },
    active: null,
    reps: [],
    uni: [],
    anchor: null, n: null, e1: null, e2: null, zStar: null, xi: 0, h: [0, 0], chartFail: false,
    showLin: true,
    path: null, pathT: 0, pathC: null, drift: 0,
    eeTrail: [], repTrails: [], jsTrails: [],
    yaw: -0.75, pitch: 0.42, autoRot: true,
    fiber: null, neigh: [],
  };
  let rng = mulberry(7);
  const newUniforms = () => (S.uni = Array.from({ length: K }, (_, k) => (k + 0.15 + 0.7 * rng()) / K));
  newUniforms();

  /* ---------------------------------------------------------- fiber cache */
  function refreshFiber() {
    S.fiber = fiberPos(S.z, 720);
    const rad = unit2([S.z.x, S.z.y]);
    S.neigh = [];
    for (const k of [-3, -2, -1, 1, 2, 3]) {
      const zz = { x: S.z.x + k * 0.03 * rad[0], y: S.z.y + k * 0.03 * rad[1] };
      if (Math.hypot(zz.x, zz.y) < REACH * 0.99) S.neigh.push(fiberPos(zz, 240));
    }
  }
  function unit2(v) { const n = Math.hypot(v[0], v[1]) || 1; return [v[0] / n, v[1] / n]; }

  function samplePos() {
    const items = [];
    S.fiber.forEach((br) => br.forEach((p) => { if (p) { const w = weight(p.th); if (w > 0) items.push({ th: p.th, w }); } }));
    if (!items.length) return [];
    const tot = items.reduce((s, it) => s + it.w, 0);
    const out = [];
    S.uni.forEach((u) => {
      let acc = 0, target = u * tot;
      for (const it of items) { acc += it.w; if (acc >= target) { out.push(it.th.slice()); break; } }
    });
    return out;
  }
  function poseSolutions() {
    return [1, -1].map((s) => ikGamma(S.z, S.phi, s)).filter(Boolean);
  }
  function resample() {
    if (S.ctx === "pos") S.reps = samplePos();
    else S.reps = poseSolutions();
    S.repTrails = S.reps.map(() => []);
    S.jsTrails = S.reps.map(() => []);
  }

  /* ------------------------------------------------------------- decoder */
  function setAnchor(th) {
    S.anchor = th.slice();
    const f = fk(th); S.zStar = { x: f.x, y: f.y };
    const J = jacPos(th);
    S.n = unit(cross(J[0], J[1]));
    S.e1 = unit(J[0]);
    S.e2 = unit(sub(J[1], scale(S.e1, dot(J[1], S.e1))));
    S.xi = 0; S.h = [0, 0]; S.chartFail = false;
    decU.value = 0; decUVal.textContent = "0.00";
    toast("");
  }
  const rho = (u) => (R_CHART * u) / Math.sqrt(1 + u * u);
  const rhoInv = (xi) => xi / Math.sqrt(Math.max(R_CHART * R_CHART - xi * xi, 1e-9));
  const chartPoint = (xi, h) => add(add(S.anchor, scale(S.n, xi)), add(scale(S.e1, h[0]), scale(S.e2, h[1])));
  function decodeTo(xiT) {
    const steps = Math.max(1, Math.ceil(Math.abs(xiT - S.xi) / 0.01));
    const x0 = S.xi;
    for (let s = 1; s <= steps; s++) {
      const xi = x0 + ((xiT - x0) * s) / steps;
      let h = S.h.slice(), ok = false;
      for (let it = 0; it < 20; it++) {
        const x = chartPoint(xi, h), f = fk(x);
        const r = [f.x - S.zStar.x, f.y - S.zStar.y];
        if (Math.hypot(r[0], r[1]) < 1e-12) { ok = true; break; }
        const J = jacPos(x);
        const a = dot(J[0], S.e1), b = dot(J[0], S.e2), c = dot(J[1], S.e1), d = dot(J[1], S.e2);
        const det = a * d - b * c;
        if (Math.abs(det) < 2e-3) break;
        const dh0 = (d * r[0] - b * r[1]) / det, dh1 = (-c * r[0] + a * r[1]) / det;
        if (Math.hypot(dh0, dh1) > 0.5) break;
        h = [h[0] - dh0, h[1] - dh1];
      }
      if (!ok) { S.chartFail = true; break; }
      S.xi = xi; S.h = h; S.chartFail = false;
    }
    S.active = chartPoint(S.xi, S.h);
    if (S.chartFail) {
      const u = rhoInv(S.xi);
      decU.value = u.toFixed(2); decUVal.textContent = u.toFixed(2);
      toast("Edge of this local chart: the horizontal Jacobian becomes singular. Re-anchor to continue along the fiber.");
    } else toast("");
  }

  /* ------------------------------------------------------- target motion */
  function clampTarget(z) {
    const r = Math.hypot(z.x, z.y);
    const rmax = REACH * 0.985, rmin = 0.03;
    if (r > rmax) return { x: (z.x * rmax) / r, y: (z.y * rmax) / r };
    if (r < rmin) return { x: (z.x * rmin) / (r || 1), y: (z.y * rmin) / (r || 1) };
    return z;
  }
  // move all representatives with the shared quotient velocity (projectable dynamics)
  function moveTarget(zNew, dt = 0) {
    zNew = clampTarget(zNew);
    if (S.ctx === "pose") {
      const keep = S.z; S.z = zNew;
      const sols = poseSolutions();
      if (sols.length < 2) { S.z = keep; return false; }
      const sgn = Math.sign(S.active[1]) || 1;
      S.active = sols[sgn > 0 ? 0 : 1].slice();
      S.reps = sols;
      refreshFiber();
      return true;
    }
    const d = { x: zNew.x - S.z.x, y: zNew.y - S.z.y };
    const steps = Math.max(1, Math.ceil(Math.hypot(d.x, d.y) / 0.004));
    for (let s = 1; s <= steps; s++) {
      const zs = { x: S.z.x + (d.x * s) / steps, y: S.z.y + (d.y * s) / steps };
      const vbar = [d.x / steps, d.y / steps];
      const stepArm = (th, sigma) => {
        let t = add(th, lift(th, vbar));                       // inter-fiber: L_x v̄
        if (sigma && S.drift > 0) t = add(t, scale(nullVec(t), sigma * S.drift * 1.4 * dt / steps)); // intra-fiber: P^V_x w
        return project(t, zs, 4);
      };
      S.active = stepArm(S.active, 0);
      S.reps = S.reps.map((th, i) => stepArm(th, i % 2 ? -1 : 1));
    }
    S.z = zNew;
    refreshFiber();
    return true;
  }

  /* --------------------------------------------------------------- paths */
  function pathPoint(kind, s, c) {
    const rad = unit2([c.x, c.y]), tan = [-rad[1], rad[0]];
    const a = TAU * s;
    let u = 0, v = 0;
    if (kind === "line") { u = 0.13 * Math.sin(a); v = 0; }
    if (kind === "circle") { u = 0.085 * Math.sin(a); v = 0.085 * (1 - Math.cos(a)); }
    if (kind === "eight") { u = 0.12 * Math.sin(a); v = 0.06 * Math.sin(2 * a); }
    if (S.ctx === "pose") { u *= 0.5; v *= 0.5; }
    return { x: c.x + u * tan[0] - v * rad[0], y: c.y + u * tan[1] - v * rad[1] };
  }
  function startPath(kind) {
    if (S.path) stopPath();
    if (S.ctx === "pos") setAnchor(S.active);
    S.path = kind; S.pathT = 0; S.pathC = { ...S.z };
    S.eeTrail = []; S.repTrails = S.reps.map(() => []); S.jsTrails = S.reps.map(() => []);
    $$("#paths button").forEach((b) => b.classList.toggle("on", b.dataset.p === kind));
    $("#stop-path").disabled = false;
  }
  function stopPath() {
    S.path = null;
    $$("#paths button").forEach((b) => b.classList.remove("on"));
    $("#stop-path").disabled = true;
    if (S.ctx === "pos") setAnchor(S.active);
  }

  /* ------------------------------------------------------------ drawing */
  let dprW = 1;
  function fit(cv) {
    const w0 = +cv.dataset.w0 || cv.width, h0 = +cv.dataset.h0 || cv.height;
    cv.dataset.w0 = w0; cv.dataset.h0 = h0;
    const cssW = cv.clientWidth || w0, cssH = (cssW * h0) / w0;
    const dpr = Math.min(window.devicePixelRatio || 1, 2);
    cv.style.height = cssH + "px";
    cv.width = Math.round(cssW * dpr); cv.height = Math.round(cssH * dpr);
    return { w: cssW, h: cssH, dpr };
  }
  let WS = fit(wsC), JS = fit(jsC);
  window.addEventListener("resize", () => { WS = fit(wsC); JS = fit(jsC); draw(); });

  const wsScale = () => Math.min(WS.w, WS.h) / 2.02;
  const toScr = (p) => [WS.w * 0.5 + p[0] * wsScale(), WS.h * 0.52 - p[1] * wsScale()];
  const toWorld = (sx, sy) => ({ x: (sx - WS.w * 0.5) / wsScale(), y: -(sy - WS.h * 0.52) / wsScale() });

  function drawStar(c, x, y, r, fill) {
    c.beginPath();
    for (let i = 0; i < 10; i++) {
      const a = -PI / 2 + (i * PI) / 5, rr = i % 2 ? r * 0.45 : r;
      c.lineTo(x + rr * Math.cos(a), y + rr * Math.sin(a));
    }
    c.closePath(); c.fillStyle = fill; c.fill();
    c.lineWidth = 1.6; c.strokeStyle = "#16181d"; c.stroke();
  }
  function drawArm(c, th, o) {
    const pts = fk(th).pts.map(toScr);
    c.save();
    c.globalAlpha = o.alpha ?? 1;
    c.lineCap = "round"; c.lineJoin = "round";
    if (o.dash) c.setLineDash(o.dash);
    c.strokeStyle = o.color; c.lineWidth = o.width;
    c.beginPath(); pts.forEach((p, i) => (i ? c.lineTo(p[0], p[1]) : c.moveTo(p[0], p[1]))); c.stroke();
    c.setLineDash([]);
    pts.slice(1).forEach((p, i) => {
      c.beginPath(); c.arc(p[0], p[1], o.joint ?? 4, 0, TAU);
      c.fillStyle = i === 2 ? o.color : "#fff"; c.fill();
      c.lineWidth = 1.6; c.strokeStyle = o.color; c.stroke();
    });
    if (o.bad) {
      c.globalAlpha = 0.9; c.strokeStyle = "#d13b34"; c.lineWidth = 1.5; c.setLineDash([3, 3]);
      c.beginPath(); pts.forEach((p, i) => (i ? c.lineTo(p[0], p[1]) : c.moveTo(p[0], p[1]))); c.stroke();
    }
    c.restore();
  }

  function drawWorkspace() {
    const c = wsC.getContext("2d");
    c.setTransform(WS.dpr, 0, 0, WS.dpr, 0, 0);
    c.clearRect(0, 0, WS.w, WS.h);
    const sc = wsScale(), o = toScr([0, 0]);
    // grid
    c.strokeStyle = "rgba(22,24,29,0.045)"; c.lineWidth = 1;
    for (let g = -1.4; g <= 1.4; g += 0.1) {
      const [x] = toScr([g, 0]), [, y] = toScr([0, g]);
      c.beginPath(); c.moveTo(x, 0); c.lineTo(x, WS.h); c.stroke();
      c.beginPath(); c.moveTo(0, y); c.lineTo(WS.w, y); c.stroke();
    }
    // target annulus [0.35, 0.55] and reach
    c.beginPath(); c.arc(o[0], o[1], 0.55 * sc, 0, TAU); c.arc(o[0], o[1], 0.35 * sc, 0, TAU, true);
    c.fillStyle = "rgba(200,150,26,0.07)"; c.fill();
    c.setLineDash([4, 5]); c.strokeStyle = "rgba(22,24,29,0.18)";
    c.beginPath(); c.arc(o[0], o[1], REACH * sc, 0, TAU); c.stroke(); c.setLineDash([]);
    c.fillStyle = "rgba(100,107,120,0.8)"; c.font = "500 11px 'Noto Sans', sans-serif";
    c.fillText("reach", o[0] + REACH * sc * 0.72 + 6, o[1] - REACH * sc * 0.70);
    // obstacle
    if (S.obstacle) {
      const p = toScr([S.obst.x, S.obst.y]);
      c.beginPath(); c.arc(p[0], p[1], S.obst.r * sc, 0, TAU);
      c.fillStyle = "rgba(209,59,52,0.16)"; c.fill();
      c.strokeStyle = "rgba(209,59,52,0.85)"; c.lineWidth = 1.5; c.stroke();
      c.save(); c.clip();
      c.strokeStyle = "rgba(209,59,52,0.35)"; c.lineWidth = 1;
      for (let k = -40; k < 40; k += 6) { c.beginPath(); c.moveTo(p[0] + k - 40, p[1] + 40); c.lineTo(p[0] + k + 40, p[1] - 40); c.stroke(); }
      c.restore();
    }
    // trails
    S.repTrails.forEach((tr, i) => {
      if (tr.length < 2) return;
      c.strokeStyle = COLORS[i % COLORS.length]; c.globalAlpha = 0.35; c.lineWidth = 1.5;
      c.beginPath(); tr.forEach((p, k) => { const q = toScr(p); k ? c.lineTo(q[0], q[1]) : c.moveTo(q[0], q[1]); }); c.stroke();
      c.globalAlpha = 1;
    });
    if (S.path) {
      c.setLineDash([3, 5]); c.strokeStyle = "rgba(200,150,26,0.6)"; c.lineWidth = 1.5; c.beginPath();
      for (let k = 0; k <= 120; k++) { const q = toScr(Object.values(pathPoint(S.path, k / 120, S.pathC))); k ? c.lineTo(q[0], q[1]) : c.moveTo(q[0], q[1]); }
      c.stroke(); c.setLineDash([]);
    }
    if (S.eeTrail.length > 1) {
      c.strokeStyle = "#c8961a"; c.lineWidth = 3; c.lineCap = "round";
      c.beginPath(); S.eeTrail.forEach((p, k) => { const q = toScr(p); k ? c.lineTo(q[0], q[1]) : c.moveTo(q[0], q[1]); }); c.stroke();
    }
    // representatives
    S.reps.forEach((th, i) => drawArm(c, th, { color: COLORS[i % COLORS.length], width: 3.2, alpha: 0.62, joint: 3.4, bad: collides(th) }));
    // uncorrected tangent step
    if (S.ctx === "pos" && S.showLin && S.anchor && Math.abs(S.xi) > 1e-3) {
      const lin = add(S.anchor, scale(S.n, S.xi));
      drawArm(c, lin, { color: "#9a958a", width: 3, alpha: 0.9, dash: [6, 5], joint: 3 });
      const e = toScr([fk(lin).x, fk(lin).y]), t = toScr([S.z.x, S.z.y]);
      c.strokeStyle = "#d13b34"; c.lineWidth = 2; c.beginPath(); c.moveTo(e[0], e[1]); c.lineTo(t[0], t[1]); c.stroke();
      c.strokeStyle = "#9a958a"; c.lineWidth = 2;
      c.beginPath(); c.moveTo(e[0] - 5, e[1] - 5); c.lineTo(e[0] + 5, e[1] + 5); c.moveTo(e[0] + 5, e[1] - 5); c.lineTo(e[0] - 5, e[1] + 5); c.stroke();
      c.font = "600 11.5px 'Noto Sans', sans-serif";
      const lx = e[0] < t[0] ? e[0] - 10 : e[0] + 10;
      c.textAlign = e[0] < t[0] ? "right" : "left";
      c.lineWidth = 4; c.strokeStyle = "rgba(255,255,255,0.92)"; c.lineJoin = "round";
      c.strokeText("off-fiber drift", lx, e[1] + 4);
      c.fillStyle = "#d13b34"; c.fillText("off-fiber drift", lx, e[1] + 4);
      c.textAlign = "left";
    }
    // active arm
    drawArm(c, S.active, { color: "#16181d", width: 5, joint: 4.6, bad: collides(S.active) });
    // base
    c.fillStyle = "#16181d"; c.fillRect(o[0] - 8, o[1] - 8, 16, 16);
    // target
    const t = toScr([S.z.x, S.z.y]);
    if (S.ctx === "pose") {
      const hx = t[0] + 0.11 * sc * Math.cos(S.phi), hy = t[1] - 0.11 * sc * Math.sin(S.phi);
      c.strokeStyle = "#16181d"; c.lineWidth = 2; c.beginPath(); c.moveTo(t[0], t[1]); c.lineTo(hx, hy); c.stroke();
      c.beginPath(); c.arc(hx, hy, 7, 0, TAU); c.fillStyle = "#fbf1d9"; c.fill(); c.stroke();
    }
    drawStar(c, t[0], t[1], 13, "#f2c12e");
  }

  // ---- joint space (θ/π ∈ [-1,1]^3), orthographic with yaw/pitch
  function P3(v) {
    const cy = Math.cos(S.yaw), sy = Math.sin(S.yaw), cp = Math.cos(S.pitch), sp = Math.sin(S.pitch);
    const x = v[0] * cy - v[1] * sy, y = v[0] * sy + v[1] * cy, z = v[2];
    const y2 = y * cp - z * sp, z2 = y * sp + z * cp;
    const s = Math.min(JS.w, JS.h) * 0.31;
    return [JS.w * 0.5 + s * x, JS.h * 0.55 - s * z2, y2];
  }
  const T3 = (th) => P3([th[0] / PI, th[1] / PI, th[2] / PI]);
  function polyBranches(c, br, styleFn) {
    for (const pts of br) {
      let prev = null;
      for (let k = 0; k < pts.length; k++) {
        const p = pts[k];
        if (!p) { prev = null; continue; }
        if (prev && Math.max(...[0, 1, 2].map((i) => Math.abs(p.th[i] - prev.th[i]))) < 1.0) {
          const a = T3(prev.th), b = T3(p.th);
          styleFn(c, p, prev);
          c.beginPath(); c.moveTo(a[0], a[1]); c.lineTo(b[0], b[1]); c.stroke();
        }
        prev = p;
      }
    }
  }
  function arrow3(c, from, vec, color, len) {
    const a = T3(from), b = T3(add(from, scale(vec, len)));
    c.strokeStyle = color; c.fillStyle = color; c.lineWidth = 2.4;
    c.beginPath(); c.moveTo(a[0], a[1]); c.lineTo(b[0], b[1]); c.stroke();
    const ang = Math.atan2(b[1] - a[1], b[0] - a[0]);
    c.beginPath(); c.moveTo(b[0], b[1]);
    c.lineTo(b[0] - 9 * Math.cos(ang - 0.4), b[1] - 9 * Math.sin(ang - 0.4));
    c.lineTo(b[0] - 9 * Math.cos(ang + 0.4), b[1] - 9 * Math.sin(ang + 0.4));
    c.closePath(); c.fill();
  }
  function dot3(c, th, r, fill, stroke) {
    const p = T3(th.map(wrap));
    c.beginPath(); c.arc(p[0], p[1], r, 0, TAU);
    c.fillStyle = fill; c.fill();
    if (stroke) { c.lineWidth = 2; c.strokeStyle = stroke; c.stroke(); }
  }

  function drawJoint() {
    const c = jsC.getContext("2d");
    c.setTransform(JS.dpr, 0, 0, JS.dpr, 0, 0);
    c.clearRect(0, 0, JS.w, JS.h);
    // cube
    const V = [-1, 1];
    const corners = [];
    V.forEach((x) => V.forEach((y) => V.forEach((z) => corners.push([x, y, z]))));
    c.strokeStyle = "rgba(22,24,29,0.13)"; c.lineWidth = 1;
    for (let i = 0; i < 8; i++) for (let j = i + 1; j < 8; j++) {
      const d = corners[i].reduce((s, v, k) => s + (v !== corners[j][k] ? 1 : 0), 0);
      if (d === 1) { const a = P3(corners[i]), b = P3(corners[j]); c.beginPath(); c.moveTo(a[0], a[1]); c.lineTo(b[0], b[1]); c.stroke(); }
    }
    c.fillStyle = "rgba(100,107,120,0.9)"; c.font = "500 13px 'Google Sans', 'Noto Sans', sans-serif";
    [[[1.18, -1, -1], "θ₁"], [[-1, 1.18, -1], "θ₂"], [[-1, -1, 1.18], "θ₃"]].forEach(([p, t]) => { const q = P3(p); c.fillText(t, q[0] - 6, q[1] + 4); });
    // neighbouring fibers (foliation)
    c.lineWidth = 1;
    S.neigh.forEach((br) => polyBranches(c, br, (cc) => (cc.strokeStyle = "rgba(100,107,120,0.22)")));
    // current fiber
    if (S.ctx === "pos") {
      let wmax = 1e-12;
      S.fiber.forEach((br) => br.forEach((p) => { if (p) { p.w = weight(p.th); wmax = Math.max(wmax, p.w); } }));
      polyBranches(c, S.fiber, (cc, p) => {
        const r = p.w / wmax;
        if (p.w === 0) { cc.strokeStyle = "rgba(209,59,52,0.45)"; cc.lineWidth = 1.5; cc.setLineDash([2, 3]); }
        else { cc.setLineDash([]); cc.strokeStyle = `rgba(${Math.round(70 - 50 * r)},${Math.round(100 - 50 * r)},${Math.round(170 + 30 * r)},${0.55 + 0.45 * r})`; cc.lineWidth = 2.2 + 3.6 * r; }
      });
      c.setLineDash([]);
    } else {
      c.setLineDash([4, 4]);
      polyBranches(c, S.fiber, (cc) => { cc.strokeStyle = "rgba(37,99,201,0.35)"; cc.lineWidth = 1.4; });
      c.setLineDash([]);
    }
    // trails across fibers
    S.jsTrails.forEach((tr, i) => {
      c.strokeStyle = COLORS[i % COLORS.length]; c.lineWidth = 1.6; c.globalAlpha = 0.7;
      for (let k = 1; k < tr.length; k++) {
        if (Math.max(...[0, 1, 2].map((j) => Math.abs(tr[k][j] - tr[k - 1][j]))) > 1) continue;
        const a = T3(tr[k - 1]), b = T3(tr[k]);
        c.beginPath(); c.moveTo(a[0], a[1]); c.lineTo(b[0], b[1]); c.stroke();
      }
      c.globalAlpha = 1;
    });
    // decoder chart
    if (S.ctx === "pos" && S.anchor) {
      const an = S.anchor.map(wrap);
      const off = sub(an, S.anchor);
      const a0 = add(add(S.anchor, off), scale(S.n, -R_CHART)), a1 = add(add(S.anchor, off), scale(S.n, R_CHART));
      const p0 = T3(a0), p1 = T3(a1);
      c.setLineDash([5, 5]); c.strokeStyle = "rgba(37,99,201,0.55)"; c.lineWidth = 1.4;
      c.beginPath(); c.moveTo(p0[0], p0[1]); c.lineTo(p1[0], p1[1]); c.stroke(); c.setLineDash([]);
      const anP = T3(an);
      c.beginPath(); c.arc(anP[0], anP[1], 5, 0, TAU); c.strokeStyle = "#2563c9"; c.lineWidth = 2; c.stroke();
      if (Math.abs(S.xi) > 1e-3) {
        const lin = add(an, scale(S.n, S.xi)), cur = add(lin, add(scale(S.e1, S.h[0]), scale(S.e2, S.h[1])));
        const pl = T3(lin), pc = T3(cur);
        c.strokeStyle = "#2563c9"; c.lineWidth = 2.4; c.beginPath(); c.moveTo(anP[0], anP[1]); c.lineTo(pl[0], pl[1]); c.stroke();
        c.strokeStyle = "#d13b34"; c.lineWidth = 2.4; c.beginPath(); c.moveTo(pl[0], pl[1]); c.lineTo(pc[0], pc[1]); c.stroke();
        if (S.showLin) { c.beginPath(); c.arc(pl[0], pl[1], 4.5, 0, TAU); c.strokeStyle = "#9a958a"; c.lineWidth = 2; c.stroke(); }
      }
    }
    // representatives + active
    S.reps.forEach((th, i) => dot3(c, th, 5, COLORS[i % COLORS.length], "#fff"));
    if (S.ctx === "pos" && !S.path) {
      const a = S.active.map(wrap);
      const J = jacPos(S.active);
      arrow3(c, a, S.n, "#2563c9", 0.55);
      arrow3(c, a, unit(J[0]), "#d13b34", 0.32);
      arrow3(c, a, unit(sub(J[1], scale(unit(J[0]), dot(J[1], unit(J[0]))))), "#d13b34", 0.32);
    }
    dot3(c, S.active, 6.5, "#16181d", "#fff");
    // labels
    c.font = "600 11.5px 'Noto Sans', sans-serif";
    if (S.ctx === "pos") {
      c.fillStyle = "#2563c9"; c.fillText("→ vertical: ker Dq (stays on fiber)", 14, 44);
      c.fillStyle = "#d13b34"; c.fillText("→ horizontal: changes the target", 14, 60);
    } else {
      c.fillStyle = "#2563c9"; c.fillText("pose fiber = 2 points on the dashed position fiber", 14, 44);
    }
  }

  /* ------------------------------------------------------------ readouts */
  const fmt = (e) => (e < 1e-9 ? "< 1e-9" : e.toExponential(1));
  function readouts() {
    const f = fk(S.active);
    $("#ro-dec").textContent = fmt(Math.hypot(f.x - S.z.x, f.y - S.z.y));
    if (S.ctx === "pos" && S.anchor) {
      const lf = fk(add(S.anchor, scale(S.n, S.xi)));
      const e = Math.hypot(lf.x - S.z.x, lf.y - S.z.y);
      $("#ro-lin").textContent = Math.abs(S.xi) < 1e-3 ? "0" : e.toFixed(3);
    } else $("#ro-lin").textContent = "n/a";
    $("#ro-dim").textContent = S.ctx === "pos" ? "k − r = 3 − 2 = 1" : "k − r = 3 − 3 = 0";
    $("#ro-comp").textContent = S.ctx === "pos" ? String(components(S.fiber)) : `${poseSolutions().length} points`;
    let spread = 0;
    [S.active, ...S.reps].forEach((th) => { const r = residual(th, S.z); spread = Math.max(spread, Math.hypot(...r)); });
    $("#ro-spread").textContent = fmt(spread);
    if (S.ctx === "pose") {
      const sols = poseSolutions();
      const ws = sols.map(weight), tot = ws.reduce((a, b) => a + b, 0) || 1;
      $("#probbar").innerHTML = ws.map((w, i) => `<span style="width:${(100 * w) / tot}%;background:${COLORS[i]}"></span>`).join("");
      $("#prob-lbl").innerHTML = ws.map((w, i) => `<span style="color:${COLORS[i]}">${i ? "elbow down" : "elbow up"} <b>${(w / tot).toFixed(2)}</b></span>`).join("");
    }
  }

  function draw() { drawWorkspace(); drawJoint(); readouts(); }

  /* ------------------------------------------------------------ controls */
  const decU = $("#dec-u"), decUVal = $("#dec-u-val");
  const toast = (m) => ($("#dec-toast").textContent = m);
  decU.addEventListener("input", () => {
    if (S.ctx !== "pos") return;
    if (S.path) stopPath();
    const u = parseFloat(decU.value);
    decUVal.textContent = u.toFixed(2);
    decodeTo(rho(u));
    draw();
  });
  $("#dec-lin").addEventListener("change", (e) => { S.showLin = e.target.checked; draw(); });
  $("#dec-anchor").addEventListener("click", () => { setAnchor(S.active); draw(); });
  const betaEl = $("#beta");
  betaEl.addEventListener("input", () => {
    S.beta = parseFloat(betaEl.value); $("#beta-val").textContent = S.beta.toFixed(1);
    if (!S.path) resample();
    draw();
  });
  $("#resample").addEventListener("click", () => { newUniforms(); resample(); draw(); });
  $("#obst").addEventListener("change", (e) => { S.obstacle = e.target.checked; if (!S.path) resample(); draw(); });
  $$("#paths button").forEach((b) => b.addEventListener("click", () => startPath(b.dataset.p)));
  $("#stop-path").addEventListener("click", stopPath);
  $("#drift").addEventListener("input", (e) => { S.drift = parseFloat(e.target.value); $("#drift-val").textContent = S.drift.toFixed(2); });

  function setCtx(ctx) {
    if (S.path) stopPath();
    S.ctx = ctx;
    $$("#arm-ctx button").forEach((b) => b.classList.toggle("on", b.dataset.c === ctx));
    const within = $("#ctrl-within");
    within.style.opacity = ctx === "pos" ? 1 : 0.5;
    decU.disabled = ctx !== "pos"; $("#dec-anchor").disabled = ctx !== "pos";
    $("#comp-probs").hidden = ctx !== "pose";
    $("#drift").disabled = ctx !== "pos";
    if (ctx === "pose") {
      S.phi = wrap(fk(S.active).phi);
      S.reps = poseSolutions();
      if (S.reps.length === 2) S.active = S.reps[S.active[1] >= 0 ? 0 : 1].slice();
      toast("Zero-dimensional fibers: the class is a finite set of configurations, so there is nothing continuous to generate. Probabilities only choose among them.");
      $("#ws-hint").innerHTML = "Drag the <b>★</b> to move the target and the small handle to rotate the required orientation.";
    } else {
      resample();
      setAnchor(S.active);
      $("#ws-hint").innerHTML = "Drag the <b>★</b> to move the target. Every arm follows it in the same way. Drag the red disk to move the obstacle.";
    }
    S.repTrails = S.reps.map(() => []); S.jsTrails = S.reps.map(() => []); S.eeTrail = [];
    draw();
  }
  $$("#arm-ctx button").forEach((b) => b.addEventListener("click", () => setCtx(b.dataset.c)));

  /* ------------------------------------------------------------ pointers */
  let drag = null;
  function hit(ev) {
    const r = wsC.getBoundingClientRect();
    const sx = ev.clientX - r.left, sy = ev.clientY - r.top;
    const t = toScr([S.z.x, S.z.y]);
    if (S.ctx === "pose") {
      const sc = wsScale(), hx = t[0] + 0.11 * sc * Math.cos(S.phi), hy = t[1] - 0.11 * sc * Math.sin(S.phi);
      if (Math.hypot(sx - hx, sy - hy) < 12) return { kind: "phi", sx, sy };
    }
    if (Math.hypot(sx - t[0], sy - t[1]) < 20) return { kind: "target", sx, sy };
    if (S.obstacle) {
      const o = toScr([S.obst.x, S.obst.y]);
      if (Math.hypot(sx - o[0], sy - o[1]) < S.obst.r * wsScale() + 6) return { kind: "obst", sx, sy };
    }
    return { kind: null, sx, sy };
  }
  wsC.addEventListener("pointerdown", (ev) => {
    const h = hit(ev);
    if (!h.kind) return;
    if (S.path) stopPath();
    drag = h.kind; wsC.setPointerCapture(ev.pointerId); wsC.style.cursor = "grabbing";
    if (S.ctx === "pos" && drag === "target") setAnchor(S.active);
    S.eeTrail = []; S.repTrails = S.reps.map(() => []); S.jsTrails = S.reps.map(() => []);
    ev.preventDefault();
  });
  wsC.addEventListener("pointermove", (ev) => {
    const h = hit(ev);
    if (!drag) { wsC.style.cursor = h.kind ? "grab" : "default"; return; }
    const w = toWorld(h.sx, h.sy);
    if (drag === "target") {
      moveTarget(w, 0.016);
      recordTrails();
    } else if (drag === "obst") {
      S.obst.x = w.x; S.obst.y = w.y;
    } else if (drag === "phi") {
      const keep = S.phi;
      S.phi = Math.atan2(w.y - S.z.y, w.x - S.z.x);
      if (!moveTarget({ ...S.z })) S.phi = keep;
    }
    draw();
  });
  const endDrag = () => {
    if (!drag) return;
    if (drag === "obst" && S.ctx === "pos") resample();
    if (S.ctx === "pos") setAnchor(S.active);
    drag = null; wsC.style.cursor = "default"; draw();
  };
  wsC.addEventListener("pointerup", endDrag);
  wsC.addEventListener("pointercancel", endDrag);

  let rot = null;
  jsC.addEventListener("pointerdown", (ev) => { rot = { x: ev.clientX, y: ev.clientY, yaw: S.yaw, pitch: S.pitch }; S.autoRot = false; jsC.setPointerCapture(ev.pointerId); jsC.style.cursor = "grabbing"; });
  jsC.addEventListener("pointermove", (ev) => {
    if (!rot) { jsC.style.cursor = "grab"; return; }
    S.yaw = rot.yaw + (ev.clientX - rot.x) * 0.01;
    S.pitch = Math.max(-1.4, Math.min(1.4, rot.pitch + (ev.clientY - rot.y) * 0.01));
    draw();
  });
  const endRot = () => { rot = null; jsC.style.cursor = "grab"; };
  jsC.addEventListener("pointerup", endRot);
  jsC.addEventListener("pointercancel", endRot);

  function recordTrails() {
    const f = fk(S.active);
    S.eeTrail.push([f.x, f.y]); if (S.eeTrail.length > 600) S.eeTrail.shift();
    S.reps.forEach((th, i) => {
      if (!S.repTrails[i]) S.repTrails[i] = [];
      if (!S.jsTrails[i]) S.jsTrails[i] = [];
      S.repTrails[i].push(fk(th).pts[2]); if (S.repTrails[i].length > 300) S.repTrails[i].shift();
      S.jsTrails[i].push(th.map(wrap)); if (S.jsTrails[i].length > 300) S.jsTrails[i].shift();
    });
  }

  /* ------------------------------------------------------------ main loop */
  let visible = false, last = 0;
  function loop(ts) {
    const dt = last ? Math.min((ts - last) / 1000, 0.05) : 0.016;
    last = ts;
    let dirty = false;
    if (S.path) {
      S.pathT = (S.pathT + dt / 6) % 1;
      if (!moveTarget(pathPoint(S.path, S.pathT, S.pathC), dt)) stopPath();
      recordTrails();
      dirty = true;
    }
    if (S.autoRot && !drag) { S.yaw += dt * 0.12; dirty = true; }
    if (dirty) draw();
    if (visible) requestAnimationFrame(loop);
    else last = 0;
  }
  new IntersectionObserver((es) => {
    const was = visible; visible = es[0].isIntersecting;
    if (visible && !was) requestAnimationFrame(loop);
  }, { threshold: 0.05 }).observe(wsC);

  /* ------------------------------------------------------------ init */
  refreshFiber();
  (function initActive() {
    let best = null, bw = -1;
    S.fiber.forEach((br) => br.forEach((p) => { if (p) { const w = weight(p.th); if (w > bw) { bw = w; best = p.th; } } }));
    S.active = best.slice();
  })();
  resample();
  setAnchor(S.active);
  draw();
  window.QG = window.QG || {};
  window.QG.arm = { state: S, toScreen: toScr };
})();
