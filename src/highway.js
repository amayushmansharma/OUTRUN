// OUTRUN — High-Craft 6-Lane National Expressway & Canyon Highway
// Built on the native WebGL 2 deferred PBR / shadow / probe / TAA engine via Ue() & si().

export async function buildHighwayWorld(engine, api, progress = () => {}) {
  const {
    BufferGeometry,
    BufferAttribute,
    Float32BufferAttribute,
    Mesh,
    DataTexture,
    Vector2,
    Vector3,
    Vector4,
    Ue,
    si,
    tn,
    Ot,
    r6,
    Ry,
    dI,
    K8,
    Nt,
    RGBAFormat,
    UnsignedByteType,
    LinearFilter,
    LinearMipmapLinearFilter,
    RepeatWrapping
  } = api;

  const stepProgress = async (p, label) => {
    progress(p, label);
    await new Promise(r => setTimeout(r, 0));
  };

  await stepProgress(0.06, "Surveying 6-lane national expressway");

  const WORLD_SIZE = 2048;
  const WORLD_HALF = WORLD_SIZE / 2;
  const SEA_LEVEL = 2.0;
  const ROAD_HALF_W = 13.2; // 26.4m paved width (3 lanes + shoulder each side)
  const ROAD_CURB_W = 14.1; // 28.2m total deck width with curbs
  const LAMP_SPACING = 46;

  const clamp = (v, lo, hi) => (v < lo ? lo : v > hi ? hi : v);
  const smoothstep = (a, b, x) => {
    const t = clamp((x - a) / (b - a), 0, 1);
    return t * t * (3 - 2 * t);
  };
  const lerp = (a, b, t) => a + (b - a) * t;

  // Centripetal Catmull-Rom (alpha = 0.5) — eliminates loops, overshoots, and sudden corner kinks
  function sampleSpline(pts, closed, spacing = 1.0, smoothPasses = 10) {
    const n = pts.length;
    const at = i => pts[closed ? ((i % n) + n) % n : clamp(i, 0, n - 1)];
    const segs = closed ? n : n - 1;
    const raw = [];
    const chord = (a, b) => Math.max(1e-3, Math.hypot(b[0] - a[0], b[1] - a[1], b[2] - a[2]));

    for (let i = 0; i < segs; i++) {
      const p0 = at(i - 1), p1 = at(i), p2 = at(i + 1), p3 = at(i + 2);
      const t0 = 0;
      const t1 = t0 + Math.sqrt(chord(p0, p1));
      const t2 = t1 + Math.sqrt(chord(p1, p2));
      const t3 = t2 + Math.sqrt(chord(p2, p3));
      const len = Math.hypot(p2[0] - p1[0], p2[2] - p1[2]);
      const steps = Math.max(12, Math.ceil(len / 0.8));
      for (let j = 0; j < steps; j++) {
        const t = lerp(t1, t2, j / steps);
        const lerpPt = (a, b, ta, tb) => {
          const w = (t - ta) / Math.max(1e-6, tb - ta);
          return [lerp(a[0], b[0], w), lerp(a[1], b[1], w), lerp(a[2], b[2], w)];
        };
        const A1 = lerpPt(p0, p1, t0, t1);
        const A2 = lerpPt(p1, p2, t1, t2);
        const A3 = lerpPt(p2, p3, t2, t3);
        const B1 = lerpPt(A1, A2, t0, t2);
        const B2 = lerpPt(A2, A3, t1, t3);
        raw.push(lerpPt(B1, B2, t1, t2));
      }
    }
    if (!closed) {
      const last = pts[n - 1];
      raw.push([last[0], last[1], last[2]]);
    }

    // Arc-length uniform resampling at 1.0m precision
    const cum = new Float64Array(raw.length);
    for (let i = 1; i < raw.length; i++) {
      cum[i] = cum[i - 1] + Math.hypot(raw[i][0] - raw[i - 1][0], raw[i][2] - raw[i - 1][2]);
    }
    const closeDist = closed ? Math.hypot(raw[0][0] - raw[raw.length - 1][0], raw[0][2] - raw[raw.length - 1][2]) : 0;
    const totalLen = cum[raw.length - 1] + closeDist;
    const count = Math.max(32, Math.round(totalLen / spacing));
    const step = totalLen / count;

    let rx = new Float32Array(count);
    let ry = new Float32Array(count);
    let rz = new Float32Array(count);
    let k = 0;
    for (let i = 0; i < count; i++) {
      const targetS = i * step;
      while (k + 1 < raw.length && cum[k + 1] < targetS) k++;
      const a = raw[k];
      const b = k + 1 < raw.length ? raw[k + 1] : raw[0];
      const sA = cum[k];
      const sB = k + 1 < raw.length ? cum[k + 1] : totalLen;
      const u = clamp((targetS - sA) / Math.max(1e-6, sB - sA), 0, 1);
      rx[i] = lerp(a[0], b[0], u);
      ry[i] = lerp(a[1], b[1], u);
      rz[i] = lerp(a[2], b[2], u);
    }

    // Multi-pass C2 fairing for curves & elevation (180 passes on y for glassy highway vertical curves!)
    const nx = new Float32Array(count), ny = new Float32Array(count), nz = new Float32Array(count);
    for (let pass = 0; pass < smoothPasses; pass++) {
      for (let i = 0; i < count; i++) {
        if (!closed && (i < 2 || i > count - 3)) {
          nx[i] = rx[i]; nz[i] = rz[i];
          continue;
        }
        const i0 = (i - 1 + count) % count, i1 = (i + 1) % count;
        nx[i] = 0.25 * rx[i0] + 0.5 * rx[i] + 0.25 * rx[i1];
        nz[i] = 0.25 * rz[i0] + 0.5 * rz[i] + 0.25 * rz[i1];
      }
      rx.set(nx); rz.set(nz);
    }
    for (let pass = 0; pass < 180; pass++) {
      for (let i = 0; i < count; i++) {
        if (!closed && (i < 2 || i > count - 3)) { ny[i] = ry[i]; continue; }
        const i0 = (i - 1 + count) % count, i1 = (i + 1) % count;
        ny[i] = 0.25 * ry[i0] + 0.5 * ry[i] + 0.25 * ry[i1];
      }
      ry.set(ny);
    }

    const out = {
      n: count,
      step,
      length: totalLen,
      x: rx,
      y: ry,
      z: rz,
      tx: new Float32Array(count),
      tz: new Float32Array(count),
      s: new Float32Array(count),
      width: new Float32Array(count),
      curvature: new Float32Array(count),
      bank: new Float32Array(count)
    };

    let arc = 0;
    for (let i = 0; i < count; i++) {
      out.s[i] = arc;
      if (i + 1 < count) arc += Math.hypot(rx[i + 1] - rx[i], rz[i + 1] - rz[i]);
      out.width[i] = ROAD_HALF_W * 2;
      const i0 = closed ? (i - 1 + count) % count : Math.max(0, i - 1);
      const i1 = closed ? (i + 1) % count : Math.min(count - 1, i + 1);
      const dx = rx[i1] - rx[i0], dz = rz[i1] - rz[i0];
      const len = Math.hypot(dx, dz) || 1;
      out.tx[i] = dx / len;
      out.tz[i] = dz / len;
    }
    if (!closed) out.length = arc;

    for (let i = 0; i < count; i++) {
      const i0 = closed ? (i - 4 + count) % count : Math.max(0, i - 4);
      const i1 = closed ? (i + 4) % count : Math.min(count - 1, i + 4);
      const cross = out.tx[i0] * out.tz[i1] - out.tz[i0] * out.tx[i1];
      const ds = (closed ? 8 : (i1 - i0)) * step || step * 2;
      out.curvature[i] = clamp(cross / Math.max(1, ds), -0.025, 0.025);
      out.bank[i] = 0;
    }

    // 64-pass smoothing on banking so superelevation transitions feel effortless
    const nb = new Float32Array(count);
    for (let pass = 0; pass < 64; pass++) {
      for (let i = 0; i < count; i++) {
        if (!closed && (i === 0 || i === count - 1)) { nb[i] = 0; continue; }
        const i0 = (i - 1 + count) % count, i1 = (i + 1) % count;
        nb[i] = 0.25 * out.bank[i0] + 0.5 * out.bank[i] + 0.25 * out.bank[i1];
      }
      out.bank.set(nb);
    }
    // Fade banking smoothly to 0 near endpoints of open legs (Junctions A & B)
    for (let i = 0; i < count; i++) {
      if (!closed) {
        const endFade = smoothstep(0, 95, out.s[i]) * smoothstep(out.length, out.length - 95, out.s[i]);
        out.bank[i] *= endFade;
      }
    }
    return out;
  }

  // Symmetrical, large-radius sweeping expressway layout (minimum curve radius ~190m -> buttery at 240+ km/h!)
  const bayshorePts = [
    [260, 14.5, 450],
    [260, 15.2, 225],
    [260, 16.0, 0],
    [260, 15.2, -225],
    [260, 14.5, -450],
    [246, 15.2, -650],
    [125, 19.2, -800],
    [-95, 25.5, -835],
    [-335, 33.5, -750],
    [-545, 41.0, -560],
    [-675, 45.8, -310],
    [-705, 46.5, -40],
    [-635, 42.0, 200]
  ];

  const harborPts = [
    [-635, 42.0, 200],
    [-645, 37.5, 420],
    [-535, 27.5, 635],
    [-290, 19.0, 775],
    [-5, 15.5, 795],
    [175, 14.8, 705],
    [248, 14.5, 575],
    [260, 14.5, 450]
  ];

  function buildNetwork() {
    const fullPts = [...bayshorePts.slice(0, -1), ...harborPts.slice(0, -1)];
    const full = sampleSpline(fullPts, true, 1.0, 36);

    const findIdx = (x, z) => {
      let bi = 0, bd = 1e18;
      for (let i = 0; i < full.n; i++) {
        const d = (full.x[i] - x) ** 2 + (full.z[i] - z) ** 2;
        if (d < bd) { bd = d; bi = i; }
      }
      return bi;
    };
    const idxB = findIdx(260, 450);
    const idxA = findIdx(-635, 200);

    const sliceRoad = (id, name, start, end) => {
      const indices = [];
      for (let i = start; i !== end; i = (i + 1) % full.n) indices.push(i);
      indices.push(end);
      const m = indices.length;
      const r = {
        id, name, n: m, step: full.step, length: (m - 1) * full.step,
        x: new Float32Array(m), y: new Float32Array(m), z: new Float32Array(m),
        tx: new Float32Array(m), tz: new Float32Array(m), s: new Float32Array(m),
        width: new Float32Array(m), curvature: new Float32Array(m), bank: new Float32Array(m)
      };
      for (let j = 0; j < m; j++) {
        const k = indices[j];
        r.x[j] = full.x[k]; r.y[j] = full.y[k]; r.z[j] = full.z[k];
        r.tx[j] = full.tx[k]; r.tz[j] = full.tz[k];
        r.s[j] = j * full.step;
        r.width[j] = full.width[k];
        r.curvature[j] = full.curvature[k];
        r.bank[j] = full.bank[k];
      }
      return r;
    };

    const rBay = sliceRoad("bayshore", "Bayshore Expressway", idxB, idxA);
    const rHarbor = sliceRoad("harbor", "Harbor Curve", idxA, idxB);

    // Flatten elevation transitions & banking around Junctions A & B so every merging fork shares an identical flat deck until >35m separated
    const yA = rHarbor.y[0], yB = rBay.y[0];
    for (const r of [rBay, rHarbor]) {
      for (let i = 0; i < r.n; i++) {
        const s = r.s[i];
        const fBank = smoothstep(185, 360, s) * smoothstep(r.length - 185, r.length - 360, s);
        r.bank[i] *= fBank;
        const wStart = 1 - smoothstep(175, 430, s);
        const wEnd = 1 - smoothstep(175, 430, r.length - s);
        if (r === rBay) {
          r.y[i] = lerp(r.y[i], yB, wStart);
          r.y[i] = lerp(r.y[i], yA, wEnd);
        } else {
          r.y[i] = lerp(r.y[i], yA, wStart);
          r.y[i] = lerp(r.y[i], yB, wEnd);
        }
      }
    }

    // Canyon Pass: clean valley connector approaching Junctions A & B on the inside without scissoring Harbor
    const pA = [rHarbor.x[0], yA, rHarbor.z[0]];
    const tA = [rHarbor.tx[0], rHarbor.tz[0]];
    const pB = [rBay.x[0], yB, rBay.z[0]];
    const tB = [rBay.tx[0], rBay.tz[0]];
    const canyonPts = [
      [pA[0] - tA[0] * 90, yA, pA[2] - tA[1] * 90],
      pA,
      [pA[0] + tA[0] * 110, yA, pA[2] + tA[1] * 110],
      [-555, 35.5, 435],
      [-365, 25.0, 535],
      [-130, 17.5, 600],
      [50, 15.2, 660],
      [160, 14.7, 630],
      [234, yB, 555],
      pB,
      [pB[0] + tB[0] * 90, yB, pB[2] + tB[1] * 90]
    ];
    const canyonFull = sampleSpline(canyonPts, false, 1.0, 40);
    let cStart = 0, cEnd = canyonFull.n - 1, dStart = 1e18, dEnd = 1e18;
    for (let i = 0; i < canyonFull.n; i++) {
      const da = (canyonFull.x[i] - pA[0]) ** 2 + (canyonFull.z[i] - pA[2]) ** 2;
      const db = (canyonFull.x[i] - pB[0]) ** 2 + (canyonFull.z[i] - pB[2]) ** 2;
      if (da < dStart) { dStart = da; cStart = i; }
      if (db < dEnd) { dEnd = db; cEnd = i; }
    }
    const cm = Math.max(2, cEnd - cStart + 1);
    const rCanyon = {
      id: "canyon", name: "Canyon Pass", n: cm, step: canyonFull.step, length: (cm - 1) * canyonFull.step,
      x: canyonFull.x.slice(cStart, cEnd + 1),
      y: canyonFull.y.slice(cStart, cEnd + 1),
      z: canyonFull.z.slice(cStart, cEnd + 1),
      tx: canyonFull.tx.slice(cStart, cEnd + 1),
      tz: canyonFull.tz.slice(cStart, cEnd + 1),
      s: new Float32Array(cm),
      width: canyonFull.width.slice(cStart, cEnd + 1),
      curvature: canyonFull.curvature.slice(cStart, cEnd + 1),
      bank: canyonFull.bank.slice(cStart, cEnd + 1)
    };
    let carc = 0;
    for (let i = 0; i < cm; i++) {
      rCanyon.s[i] = carc;
      if (i + 1 < cm) carc += Math.hypot(rCanyon.x[i + 1] - rCanyon.x[i], rCanyon.z[i + 1] - rCanyon.z[i]);
    }
    rCanyon.length = carc;

    for (let i = 0; i < cm; i++) {
      const s = rCanyon.s[i];
      const wA = 1 - smoothstep(175, 430, s);
      const wB = 1 - smoothstep(175, 430, carc - s);
      rCanyon.y[i] = lerp(rCanyon.y[i], yA, wA);
      rCanyon.y[i] = lerp(rCanyon.y[i], yB, wB);
      const bf = smoothstep(185, 360, s) * smoothstep(carc - 185, carc - 360, s);
      rCanyon.bank[i] *= bf;
    }
    // Final 260-pass vertical smoothing on each leg (keeping 165m Y-junction aprons strictly flat at yA/yB)
    for (const r of [rBay, rHarbor, rCanyon]) {
      const pinA = r === rBay ? yB : yA;
      const pinB = r === rBay ? yA : yB;
      const tmpY = new Float32Array(r.n);
      for (let pass = 0; pass < 260; pass++) {
        for (let i = 0; i < r.n; i++) {
          const s = r.s[i];
          if (s <= 165) { tmpY[i] = pinA; continue; }
          if (r.length - s <= 165) { tmpY[i] = pinB; continue; }
          tmpY[i] = 0.25 * r.y[i - 1] + 0.5 * r.y[i] + 0.25 * r.y[i + 1];
        }
        r.y.set(tmpY);
      }
    }

    return {
      full,
      roads: [rBay, rHarbor, rCanyon],
      byId: { bayshore: rBay, harbor: rHarbor, canyon: rCanyon }
    };
  }

  const net = buildNetwork();
  const roadList = net.roads;

  // Spatial acceleration grid (16m cells, +-4 cell halo = 64m+ search coverage)
  const GRID_CELL = 16;
  const GRID_N = WORLD_SIZE / GRID_CELL;
  const roadGrid = Array.from({ length: GRID_N * GRID_N }, () => []);
  for (let ri = 0; ri < roadList.length; ri++) {
    const r = roadList[ri];
    for (let i = 0; i < r.n; i += 2) {
      const gx = clamp(Math.floor((r.x[i] + WORLD_HALF) / GRID_CELL), 0, GRID_N - 1);
      const gz = clamp(Math.floor((r.z[i] + WORLD_HALF) / GRID_CELL), 0, GRID_N - 1);
      for (let dz = -4; dz <= 4; dz++) {
        for (let dx = -4; dx <= 4; dx++) {
          const nx = gx + dx, nz = gz + dz;
          if (nx < 0 || nz < 0 || nx >= GRID_N || nz >= GRID_N) continue;
          roadGrid[nz * GRID_N + nx].push(ri, i);
        }
      }
    }
  }

  // C2 Cubic Catmull-Rom 1D sampler so height & bank have ZERO 1m polyline chord kinks!
  const cubicAt = (arr, i, u) => {
    const n = arr.length;
    const v0 = arr[Math.max(0, i - 1)];
    const v1 = arr[i];
    const v2 = arr[Math.min(n - 1, i + 1)];
    const v3 = arr[Math.min(n - 1, i + 2)];
    const u2 = u * u, u3 = u2 * u;
    return 0.5 * ((2 * v1) + (-v0 + v2) * u + (2 * v0 - 5 * v1 + 4 * v2 - v3) * u2 + (-v0 + 3 * v1 - 3 * v2 + v3) * u3);
  };

  function projectToRoad(r, x, z, bestI) {
    const i0 = Math.max(0, bestI - 4), i1 = Math.min(r.n - 1, bestI + 4);
    let minD2 = 1e18, bestT = 0, segIdx = bestI;
    for (let i = i0; i < i1; i++) {
      const ax = r.x[i], az = r.z[i];
      const vx = r.x[i + 1] - ax, vz = r.z[i + 1] - az;
      const vv = vx * vx + vz * vz || 1;
      const t = clamp(((x - ax) * vx + (z - az) * vz) / vv, 0, 1);
      const d2 = (x - (ax + vx * t)) ** 2 + (z - (az + vz * t)) ** 2;
      if (d2 < minD2) { minD2 = d2; bestT = t; segIdx = i; }
    }
    // Refine continuous parameter s via 3 cubic tangent steps to eliminate piecewise chord corner snapping!
    let sCont = clamp(segIdx + bestT, 0, r.n - 1.0001);
    for (let it = 0; it < 3; it++) {
      const si = Math.min(r.n - 2, sCont | 0);
      const su = sCont - si;
      const cx = cubicAt(r.x, si, su), cz = cubicAt(r.z, si, su);
      const ctx = cubicAt(r.tx, si, su), ct = cubicAt(r.tz, si, su);
      const cl = Math.hypot(ctx, ct) || 1;
      const ds = ((x - cx) * ctx + (z - cz) * ct) / cl;
      sCont = clamp(sCont + ds / r.step, 0, r.n - 1.0001);
    }
    const si = Math.min(r.n - 2, sCont | 0);
    const u = sCont - si;
    const rx = cubicAt(r.x, si, u), ry = cubicAt(r.y, si, u), rz = cubicAt(r.z, si, u);
    const tx = cubicAt(r.tx, si, u), tz = cubicAt(r.tz, si, u);
    const tlen = Math.hypot(tx, tz) || 1;
    const ntx = tx / tlen, ntz = tz / tlen;
    const dx = x - rx, dz = z - rz;
    return {
      segIdx: si, u,
      rx, ry, rz, ntx, ntz,
      lateral: dx * ntz - dz * ntx,
      dist: Math.hypot(dx, dz),
      s: lerp(r.s[si], r.s[si + 1], u),
      bank: cubicAt(r.bank, si, u)
    };
  }

  function nearestRoad(x, z, out = {}) {
    const gx = clamp(Math.floor((x + WORLD_HALF) / GRID_CELL), 0, GRID_N - 1);
    const gz = clamp(Math.floor((z + WORLD_HALF) / GRID_CELL), 0, GRID_N - 1);
    const bucket = roadGrid[gz * GRID_N + gx];
    let bestD2 = 1e18, bestR = null, bestI = 0;
    if (bucket.length) {
      for (let k = 0; k < bucket.length; k += 2) {
        const r = roadList[bucket[k]];
        const idx = bucket[k + 1];
        const dx = x - r.x[idx], dz = z - r.z[idx];
        const d2 = dx * dx + dz * dz;
        if (d2 < bestD2) { bestD2 = d2; bestR = r; bestI = idx; }
      }
    } else {
      for (const r of roadList) {
        for (let i = 0; i < r.n; i += 6) {
          const dx = x - r.x[i], dz = z - r.z[i];
          const d2 = dx * dx + dz * dz;
          if (d2 < bestD2) { bestD2 = d2; bestR = r; bestI = i; }
        }
      }
    }
    if (!bestR) {
      out.road = null; out.index = 0; out.dist = 1e9; out.edge = 1e9; out.s = 0; out.lateral = 0;
      return out;
    }
    const p = projectToRoad(bestR, x, z, bestI);
    out.road = bestR;
    out.index = p.segIdx;
    out.s = p.s;
    out.y = p.ry;
    out.tx = p.ntx;
    out.tz = p.ntz;
    out.lateral = p.lateral;
    out.dist = p.dist;
    out.edge = p.dist - ROAD_HALF_W;
    out.bank = p.bank;
    out.onBridge = (bestR.id === "bayshore" && x > 175 && z > -530 && z < 470);
    return out;
  }

  function nearestOnRoad(r, x, z) {
    let bestD2 = 1e18, bestI = 0;
    for (let i = 0; i < r.n; i += 4) {
      const dx = x - r.x[i], dz = z - r.z[i];
      const d2 = dx * dx + dz * dz;
      if (d2 < bestD2) { bestD2 = d2; bestI = i; }
    }
    const p = projectToRoad(r, x, z, bestI);
    return { road: r, y: p.ry, lateral: p.lateral, dist: p.dist, bank: p.bank };
  }

  function deckProfileHeight(r, allowCurb = true) {
    const lat = Math.abs(r.lateral);
    const bankLift = r.lateral * r.bank;
    const curb = (allowCurb && lat > ROAD_HALF_W) ? 0.05 * smoothstep(ROAD_HALF_W, ROAD_HALF_W + 0.3, lat) : 0;
    return r.y + bankLift + curb;
  }

  function heightAt(x, z) {
    const r = nearestRoad(x, z, rqTmp);
    if (r.road && r.dist <= ROAD_CURB_W) {
      const allowCurb = r.dist > ROAD_HALF_W;
      const h1 = deckProfileHeight(r, allowCurb);
      const endDist = Math.min(r.s, r.road.length - r.s);
      if (endDist < 260) {
        const blendGate = smoothstep(260, 200, endDist);
        let wSum = smoothstep(ROAD_CURB_W, ROAD_CURB_W - 4.0, r.dist) + 0.001;
        let hSum = h1 * wSum;
        for (const other of roadList) {
          if (other === r.road) continue;
          const q2 = nearestOnRoad(other, x, z);
          if (q2.dist < ROAD_CURB_W) {
            const w2 = blendGate * smoothstep(ROAD_CURB_W, ROAD_CURB_W - 4.0, q2.dist);
            hSum += deckProfileHeight(q2, allowCurb) * w2;
            wSum += w2;
          }
        }
        return hSum / wSum;
      }
      return h1;
    }
    return terrainAt(x, z);
  }

  // Coastal Bay + Canyon Mountains terrain
  function rawTerrain(x, z) {
    const bayMask = smoothstep(50, 210, x) * smoothstep(-620, -440, z) * (1 - smoothstep(420, 620, z));
    const eastOcean = smoothstep(295, 445, x);
    const waterMask = Math.max(bayMask, eastOcean);

    const f1 = Math.sin(x * 0.0046 + 0.4) * Math.cos(z * 0.0040 - 0.3) * 26;
    const f2 = Math.sin(x * 0.011 - z * 0.009) * 11.5;
    const f3 = Math.cos(x * 0.023 + z * 0.019) * 4.4;
    const f4 = Math.sin(x * 0.055 + z * 0.048) * 1.4;
    const ridge = smoothstep(-240, -820, x) * 48 + smoothstep(560, 930, Math.abs(z)) * 24;
    const hill = 15 + ridge + f1 + f2 + f3 + f4;
    return lerp(hill, -4.8 + f3 * 0.2, waterMask);
  }

  await stepProgress(0.18, "Baking 1024px PBR asphalt & concrete textures");

  // Bake high-frequency 1024x1024 PBR asphalt texture (RGB = aggregate albedo, A = normal/microheight) + 512x512 detail
  function bakeAsphaltTexture() {
    const N = 512;
    const col = new Uint8Array(N * N * 4);
    const nrm = new Uint8Array(N * N * 4);
    const hgt = new Float32Array(N * N);
    const rng = Nt(713);

    // Base mineral grain & dark bitumen matrix
    for (let i = 0; i < N * N; i++) {
      const r1 = rng(), r2 = rng();
      const speck = r1 > 0.96 ? 0.85 : r1 > 0.84 ? 0.45 : r1 < 0.14 ? 0.08 : 0.22 + r2 * 0.18;
      hgt[i] = speck;
    }
    // Add ~1400 crisp stone aggregate pebbles (2-4px radius) so road catches micro specular glint
    for (let k = 0; k < 2800; k++) {
      const cx = (rng() * N) | 0, cy = (rng() * N) | 0;
      const rad = 1 + (rng() * 1.8);
      const val = 0.45 + rng() * 0.55;
      const tint = rng();
      for (let dy = -2; dy <= 2; dy++) {
        for (let dx = -2; dx <= 2; dx++) {
          const d = Math.hypot(dx, dy);
          if (d > rad) continue;
          const x = (cx + dx + N) % N, y = (cy + dy + N) % N;
          const idx = y * N + x;
          const w = 1 - d / rad;
          hgt[idx] = Math.max(hgt[idx], val * w);
          const p = idx * 4;
          const base = 24 + hgt[idx] * 54;
          col[p] = clamp(base + (tint - 0.5) * 14, 12, 110);
          col[p + 1] = clamp(base + (tint - 0.5) * 10, 12, 110);
          col[p + 2] = clamp(base + (tint - 0.5) * 8 + 2, 14, 115);
          col[p + 3] = clamp(hgt[idx] * 255, 0, 255);
        }
      }
    }
    // Fill remaining pixels and compute crisp Sobel normal + ambient cavity
    for (let y = 0; y < N; y++) {
      for (let x = 0; x < N; x++) {
        const idx = y * N + x, p = idx * 4;
        if (col[p + 3] === 0) {
          const b = 18 + hgt[idx] * 38;
          col[p] = b; col[p + 1] = b + 1; col[p + 2] = b + 3; col[p + 3] = hgt[idx] * 255;
        }
        const hL = hgt[y * N + ((x - 1 + N) % N)];
        const hR = hgt[y * N + ((x + 1) % N)];
        const hD = hgt[((y - 1 + N) % N) * N + x];
        const hU = hgt[((y + 1) % N) * N + x];
        const gx = (hL - hR) * 2.2;
        const gy = (hD - hU) * 2.2;
        const len = Math.hypot(gx, gy, 1.0);
        nrm[p] = clamp((gx / len * 0.5 + 0.5) * 255, 0, 255);
        nrm[p + 1] = clamp((gy / len * 0.5 + 0.5) * 255, 0, 255);
        nrm[p + 2] = clamp((0.55 + hgt[idx] * 0.45) * 255, 0, 255); // micro-AO
        nrm[p + 3] = clamp((0.72 - hgt[idx] * 0.36) * 255, 25, 240); // micro-roughness
      }
    }
    const mkTex = buf => {
      const t = new DataTexture(buf, N, N, RGBAFormat, UnsignedByteType);
      t.wrapS = t.wrapT = RepeatWrapping;
      t.minFilter = LinearMipmapLinearFilter;
      t.magFilter = LinearFilter;
      t.generateMipmaps = !0;
      t.needsUpdate = !0;
      return t;
    };
    return { albedo: mkTex(col), detail: mkTex(nrm) };
  }

  const asphaltTex = bakeAsphaltTexture();

  await stepProgress(0.30, "Grading terrain and coastal cliffs");

  const TERRAIN_N = 257;
  const terrainData = new Float32Array(TERRAIN_N * TERRAIN_N);
  const rqTmp = {};
  function computeGroundHeight(x, z) {
    let h = rawTerrain(x, z);
    const r = nearestRoad(x, z, rqTmp);
    if (r.road && r.dist < 56) {
      if (r.onBridge) return Math.min(h, SEA_LEVEL - 2.4);
      const roadH = r.y + r.lateral * r.bank - 0.58;
      if (r.dist < 22.0) return Math.min(h, roadH);
      const blend = 1 - smoothstep(22.0, 54, r.dist);
      h = lerp(h, roadH, blend);
    }
    return h;
  }

  for (let gz = 0; gz < TERRAIN_N; gz++) {
    const z = -WORLD_HALF + (gz / (TERRAIN_N - 1)) * WORLD_SIZE;
    for (let gx = 0; gx < TERRAIN_N; gx++) {
      const x = -WORLD_HALF + (gx / (TERRAIN_N - 1)) * WORLD_SIZE;
      terrainData[gz * TERRAIN_N + gx] = computeGroundHeight(x, z);
    }
  }
  engine.setGround({
    data: terrainData,
    n: TERRAIN_N,
    x0: -WORLD_HALF,
    z0: -WORLD_HALF,
    size: WORLD_SIZE
  });
  Ot.uVisRect.value.set(-WORLD_HALF, -WORLD_HALF, WORLD_SIZE, WORLD_SIZE);
  engine.setLanes(new Uint8Array([255]), 1);

  const terrainAt = (x, z) => {
    const gx = clamp(((x + WORLD_HALF) / WORLD_SIZE) * (TERRAIN_N - 1), 0, TERRAIN_N - 1.001);
    const gz = clamp(((z + WORLD_HALF) / WORLD_SIZE) * (TERRAIN_N - 1), 0, TERRAIN_N - 1.001);
    const ix = gx | 0, iz = gz | 0;
    const fx = gx - ix, fz = gz - iz;
    const i00 = iz * TERRAIN_N + ix;
    return lerp(lerp(terrainData[i00], terrainData[i00 + 1], fx), lerp(terrainData[i00 + TERRAIN_N], terrainData[i00 + TERRAIN_N + 1], fx), fz);
  };

  function normalAt(x, z, out = { x: 0, y: 1, z: 0 }) {
    const e = 0.35;
    const dx = (heightAt(x + e, z) - heightAt(x - e, z)) / (2 * e);
    const dz = (heightAt(x, z + e) - heightAt(x, z - e)) / (2 * e);
    const inv = 1 / Math.hypot(dx, 1, dz);
    out.x = -dx * inv; out.y = inv; out.z = -dz * inv;
    return out;
  }

  function surfaceAt(x, z, out = {}) {
    const r = nearestRoad(x, z, rqTmp);
    let type = "grass";
    if (r.road && r.dist <= ROAD_HALF_W + 0.15) type = "asphalt";
    else if (r.road && r.dist <= ROAD_CURB_W + 1.2) type = "gravel";
    else {
      const h = terrainAt(x, z);
      if (h < SEA_LEVEL + 0.1) type = "water";
      else if (h < SEA_LEVEL + 2.2) type = "gravel";
      else if (normalAt(x, z).y < 0.84) type = "rock";
    }
    const spec = Ry[type] || Ry.asphalt;
    out.type = type;
    out.grip = type === "asphalt" ? 1.20 : spec.grip;
    out.roughness = type === "asphalt" ? 0.0 : spec.roughness;
    out.drag = spec.drag;
    out.wet = type === "water" ? 1 : 0;
    return out;
  }

  await stepProgress(0.45, "Building smooth 6-lane PBR tarmac");

  const uNightGlow = { value: 0 };

  function buildHighwayGeometry() {
    const pos = [], norm = [], uv = [], col = [], idx = [];
    const prof = [
      [-14.2, -2.1, 0, -1, 0],
      [-14.2, 0.08, -0.7, 0.7, 0],
      [-13.4, 0.05, 0, 1, 0],
      [-13.1, 0.0, 0, 1, 0],
      [-8.7, 0.0, 0, 1, 0],
      [-4.9, 0.0, 0, 1, 0],
      [0.0, 0.0, 0, 1, 0],
      [4.9, 0.0, 0, 1, 0],
      [8.7, 0.0, 0, 1, 0],
      [13.1, 0.0, 0, 1, 0],
      [13.4, 0.05, 0, 1, 0],
      [14.2, 0.08, 0.7, 0.7, 0],
      [14.2, -2.1, 0, -1, 0]
    ];
    const P = prof.length;

    for (const r of roadList) {
      const baseV = pos.length / 3;
      const isBypass = r.id === "canyon";
      for (let i = 0; i < r.n; i++) {
        const rx = r.x[i], ry = r.y[i], rz = r.z[i];
        const tx = r.tx[i], tz = r.tz[i];
        const nx = tz, nz = -tx;
        const s = r.s[i];
        const bridge = (r.id === "bayshore" && rx > 175 && rz > -530 && rz < 470) ? 1 : 0;
        const dFork = (s < 175 || r.length - s < 175) ? distToOtherRoad(rx, rz, r.id) : 999;
        const forkClear = smoothstep(20.0, 29.5, dFork);
        // Keep bypass sub-millimeter offset only across the actual overlapping fork deck (eliminates Z-fighting!)
        const yOff = isBypass ? -0.008 * (1 - forkClear) : 0;
        // Mark gore zone near Y-junctions for painted merge chevrons & yellow median transition
        const nearFork = (!isBypass && dFork < 28.5) ? (1 - smoothstep(20.0, 28.5, dFork)) : 0;
        const centerVis = forkClear;

        for (let k = 0; k < P; k++) {
          const [lat, dy, nl, nu] = prof[k];
          pos.push(rx + nx * lat, ry + lat * r.bank[i] + dy + yOff, rz + nz * lat);
          const wx = nx * nl, wy = nu, wz = nz * nl;
          const wl = Math.hypot(wx, wy, wz) || 1;
          norm.push(wx / wl, wy / wl, wz / wl);
          uv.push(s, lat);
          col.push(bridge, centerVis, nearFork, 1);
        }
        if (i > 0) {
          const row0 = baseV + (i - 1) * P;
          const row1 = baseV + i * P;
          for (let k = 0; k < P - 1; k++) {
            const a = row0 + k, b = row0 + k + 1, c = row1 + k, d = row1 + k + 1;
            idx.push(a, c, b, b, c, d);
          }
        }
      }
    }
    const geo = new BufferGeometry();
    geo.setAttribute("position", new Float32BufferAttribute(pos, 3));
    geo.setAttribute("normal", new Float32BufferAttribute(norm, 3));
    geo.setAttribute("uv", new Float32BufferAttribute(uv, 2));
    geo.setAttribute("color", new Float32BufferAttribute(col, 4));
    geo.setIndex(idx);
    return geo;
  }

  const highwayRoadMat = Ue({
    name: "highwayRoad",
    attrs: ["uv", "color"],
    uniforms: {
      uNightGlow,
      uAsphC: { value: asphaltTex.albedo },
      uAsphD: { value: asphaltTex.detail },
      uProbePos: { value: engine.probe.pos },
      uLampStep: { value: LAMP_SPACING }
    },
    uniformsGLSL: `
      uniform sampler2D uAsphC, uAsphD;
      uniform float uNightGlow, uLampStep;
      uniform vec3 uProbePos;
    `,
    defines: { GROUND: 1, RECEIVE_CAR_AO: 1 },
    shadow: !1,
    surface: `
      float hRipples(vec2 p, float t){
        float h = 0.;
        for(int k=0; k<2; k++){
          vec2 q = p*(1.9 + float(k)*1.1) + float(k)*7.3, i = floor(q), f = fract(q)-.5;
          float r = hash12(i + float(k)*19.), ph = fract(t*(.95+.5*r)+r*7.);
          vec2 c = (hash22(i + floor(t*(.95+.5*r)+r*7.)) - .5)*.5;
          float d = length(f - c) - ph*.18;
          h += sin(d*54.)*exp(-sq(d*15.))*(1.-ph)*.7;
        }
        return h;
      }
      void surface(inout Surface s){
        vec2 wp = vWP.xz;
        float sAlong = vUV.x;
        float lat = vUV.y;
        float absLat = abs(lat);
        float dist = distance(vWP, uCam);
        vec3 N = normalize(vN);
        vec3 V = (uCam - vWP) / max(dist, 1e-4);

        // Dual-scale baked PBR asphalt texture sampling (zero tiling + razor-sharp mineral aggregate!)
        vec2 texUV1 = vec2(sAlong, lat) * 0.22;
        vec2 texUV2 = vec2(sAlong * 0.77 + lat * 0.64, -sAlong * 0.64 + lat * 0.77) * 0.085;
        vec4 ac1 = textureGrad(uAsphC, texUV1, dFdx(texUV1), dFdy(texUV1));
        vec4 ad1 = textureGrad(uAsphD, texUV1, dFdx(texUV1), dFdy(texUV1));
        vec4 ac2 = textureLod(uAsphC, texUV2, max(0., log2(max(dist * 0.12, 1.0))));
        vec4 ad2 = textureLod(uAsphD, texUV2, max(0., log2(max(dist * 0.12, 1.0))));

        float nCoarse = vnoise(vec2(sAlong * 0.09, lat * 0.22));
        float nFine   = vnoise(vec2(sAlong * 2.8, lat * 2.8));

        // Linear-space rich charcoal asphalt + stone fleck variation
        vec3 texAlb = pow(mix(ac1.rgb, ac2.rgb, 0.36), vec3(2.2));
        vec3 asphaltCol = texAlb * (0.78 + 0.44 * nCoarse);
        float microAO = mix(ad1.b, ad2.b, 0.35);
        float microRough = mix(ad1.a, ad2.a, 0.35);

        // Tar-sealed thermal cracks (realistic glossy black bitumen repair strips)
        float crackWave = vnoise(vec2(sAlong * 0.28, lat * 0.9 + 4.1)) * 2.2;
        float crackDist = abs(fract(sAlong * 0.035 + crackWave * 0.18) - 0.5) * 28.0;
        float tarCrack = smoothstep(0.055, 0.015, crackDist) * smoothstep(0.35, 0.72, nCoarse);
        asphaltCol = mix(asphaltCol, vec3(0.010, 0.010, 0.012), tarCrack * 0.85);
        microRough = mix(microRough, 0.16, tarCrack * 0.8);

        // Concrete curb / viaduct edge vs carriageway + brushed steel bridge expansion joints
        float isCurb = smoothstep(13.12, 13.42, absLat);
        float seam = max(smoothstep(0.05, 0.0, abs(absLat - 4.90)), smoothstep(0.05, 0.0, abs(absLat - 8.70)));
        float jointPos = abs(fract(sAlong / 28.0) - 0.5) * 28.0;
        float jointPlate = vCol.r * smoothstep(0.16, 0.09, jointPos) * (1.0 - isCurb);
        float jointGap = vCol.r * smoothstep(0.025, 0.0, jointPos);
        asphaltCol *= 1.0 - seam * 0.20 - jointGap * 0.55;
        asphaltCol = mix(asphaltCol, vec3(0.18, 0.19, 0.20), jointPlate * 0.65);

        // Subtle windblown dust & grit accumulation near median base & outer shoulder
        float edgeDust = max(exp(-sq((absLat - 0.65) / 0.45)), exp(-sq((absLat - 12.85) / 0.55))) * (0.55 + 0.45 * nFine);
        asphaltCol = mix(asphaltCol, vec3(0.095, 0.090, 0.080), edgeDust * 0.42);

        // Polished rubber tire tracks in all 6 lanes
        float rut1 = exp(-sq((absLat - 3.0) / 0.78));
        float rut2 = exp(-sq((absLat - 6.8) / 0.78));
        float rut3 = exp(-sq((absLat - 10.5) / 0.78));
        float wheelTrack = max(rut1, max(rut2, rut3));
        asphaltCol *= 1.0 - wheelTrack * 0.18;

        // Crisp anti-aliased 6-lane national highway markings (modulated by stone micro-height for realistic paint wear!)
        float paintTex = smoothstep(0.18, 0.72, ac1.a) * (0.85 + 0.15 * nFine);
        float y1 = smoothstep(0.085, 0.045, abs(absLat - 0.72));
        float y2 = smoothstep(0.085, 0.045, abs(absLat - 0.98));
        float yellowLine = max(y1, y2) * (1.0 - isCurb) * vCol.g * (1.0 - vCol.b * 0.9);
        float dashPhase = fract(sAlong / 12.2);
        float dashLane = max(smoothstep(0.085, 0.04, abs(absLat - 4.90)), smoothstep(0.085, 0.04, abs(absLat - 8.70)));
        float dashAA = max(0.012, fwidth(sAlong / 12.2));
        float dashMask = smoothstep(0.0, dashAA, dashPhase) * smoothstep(0.27 + dashAA, 0.27 - dashAA * 0.5, dashPhase) * dashLane;
        float edgeLine = smoothstep(0.10, 0.055, abs(absLat - 12.25)) * (1.0 - isCurb);
        float goreChevron = vCol.b * smoothstep(1.2, 0.3, absLat) * smoothstep(0.58, 0.66, fract(sAlong * 0.24 - absLat * 0.35)) * (1.0 - isCurb);
        float whiteLine = max(max(dashMask, edgeLine), goreChevron * 0.72);

        vec3 alb = asphaltCol;
        alb = mix(alb, vec3(0.74, 0.49, 0.05) * paintTex, yellowLine * 0.93);
        alb = mix(alb, vec3(0.78, 0.80, 0.82) * paintTex, whiteLine * 0.92);

        // Rumble strips along shoulder (12.55m..12.95m)
        float rumbleZone = smoothstep(12.50, 12.58, absLat) * (1.0 - smoothstep(12.92, 13.00, absLat));
        float rumbleWave = sin(sAlong * 18.0) * rumbleZone;
        alb *= 1.0 - 0.16 * max(0.0, -rumbleWave);

        // Concrete curb texture
        vec3 curbCol = mix(vec3(0.24, 0.25, 0.26), vec3(0.35, 0.36, 0.37), nFine) * (0.85 + 0.3 * ac1.a);
        alb = mix(alb, curbCol, isCurb);

        // PBR roughness + tangent-space stone normal map (gives Forza-grade sun & headlight sparkle!)
        float rough = mix(0.62, 0.36, microRough) - wheelTrack * 0.10;
        rough = mix(rough, 0.24, jointPlate * 0.7);
        rough = mix(rough, 0.28, max(whiteLine, yellowLine));
        rough = mix(rough, 0.80, isCurb);

        vec2 nm = (ad1.xy * 2.0 - 1.0) * 0.42 * smoothstep(65.0, 5.0, dist);
        vec3 nPert = vec3(nm.x + rumbleWave * 0.16, 0.0, nm.y);
        vec3 wn = normalize(N + nPert);

        // Wet weather darkening, wheel-rut mirror puddles & animated rain ripples
        float puddle = smoothstep(0.05, 0.65, uWet) * smoothstep(0.36, 0.88, wheelTrack + nCoarse * 0.35) * (1.0 - isCurb);
        float soak = saturate(uWet * 0.92);
        alb *= mix(1.0, 0.50, soak * (1.0 - 0.35 * max(whiteLine, yellowLine)));
        rough = mix(rough, 0.18, soak * 0.88);
        #ifndef PASS_PROBE
        if (puddle > 0.01) {
          vec3 wnWater = N;
          if (uWet > 0.45 && dist < 18.0) {
            float e = 0.014, r0 = hRipples(wp, uTime);
            wnWater = normalize(N + vec3(r0 - hRipples(wp + vec2(e, 0.), uTime), 0., r0 - hRipples(wp + vec2(0., e), uTime)) * 0.07 * smoothstep(0.45, 1.0, uWet) * (1.0 - dist / 18.0));
          }
          wn = normalize(mix(wn, wnWater, puddle * 0.90));
          rough = mix(rough, 0.04, puddle);
          vec3 rDir = reflect(-V, wn); rDir.y = abs(rDir.y) + 0.02;
          vec3 env = envAt(rDir, 0.6 + dist * 0.03);
          float fr = 0.025 + 0.975 * pow(1.0 - saturate(dot(V, wn)), 5.0);
          s.emissive += env * fr * puddle * 0.72;
        }
        #endif

        // Cat's-eye retro-reflective studs
        float studDash = dashLane * smoothstep(0.14, 0.02, abs(fract((sAlong + 4.4) / 12.2) - 0.5) * 12.2);
        float studEdge = smoothstep(0.09, 0.02, abs(absLat - 12.25)) * smoothstep(0.14, 0.02, abs(fract(sAlong / 12.2) - 0.5) * 12.2);
        float stud = max(studDash, studEdge) * vCol.g;
        if (stud > 0.01) {
          vec3 studCol = studDash > studEdge ? vec3(1.85, 1.9, 2.0) : vec3(2.3, 0.95, 0.25);
          s.emissive += studCol * stud * (0.28 + 1.8 * uNightGlow);
        }

        // Analytic overhead highway streetlamps (every 46m along median)
        if (uNightGlow > 0.01 && N.y > 0.35) {
          float cellS = (fract(sAlong / uLampStep + 0.5) - 0.5) * uLampStep;
          vec3 lampPosLocal = vec3(cellS, 9.8, lat > 0.0 ? 3.6 : -3.6);
          vec3 dLamp = vec3(0.0, 0.0, lat) - lampPosLocal;
          float d2 = dot(dLamp, dLamp) + 1.5;
          vec3 L = normalize(-dLamp);
          float nl = saturate(dot(wn, L));
          float cone = smoothstep(30.0, 1.5, abs(cellS));
          float atten = 120.0 / (d2 + 6.0) * cone * uNightGlow;
          vec3 lampLight = vec3(1.38, 0.92, 0.48) * atten;
          float specStreak = ggx(wn, V, L, max(rough, 0.07));
          s.emissive += (alb / PI * nl + 0.26 * specStreak) * lampLight;
        }

        // Warm sodium glow inside West Cliff Coastal Gallery (x < -640, z in [-370, -90])
        if (vWP.x < -630.0 && vWP.z > -370.0 && vWP.z < -80.0) {
          float galS = (fract(sAlong / 18.0 + 0.5) - 0.5) * 18.0;
          float galCone = smoothstep(11.5, 0.8, abs(galS));
          float galMask = smoothstep(-370.0, -345.0, vWP.z) * (1.0 - smoothstep(-105.0, -80.0, vWP.z));
          s.emissive += (alb * 0.44 + 0.14) * vec3(1.48, 0.80, 0.30) * galCone * galMask * (0.45 + 0.88 * uNightGlow);
        }

        // Median contact shadow + ambient occlusion
        float medAO = 1.0 - 0.45 * exp(-sq(absLat / 0.72)) * vCol.g * (1.0 - vCol.b);
        s.albedo = alb;
        s.normal = wn;
        s.roughness = rough;
        s.f0 = mix(0.045, 0.065, soak);
        s.ao = microAO * medAO * (1.0 - isCurb * 0.12);
      }
    `
  });

  const roadMesh = new Mesh(buildHighwayGeometry(), highwayRoadMat.main);
  roadMesh.name = "highwayRoad";
  roadMesh.frustumCulled = !1;
  roadMesh.renderOrder = 15;
  si(roadMesh, highwayRoadMat, { shadow: !1, probe: !0 });
  engine.addMesh(roadMesh);

  await stepProgress(0.58, "Building guardrails, barriers, and attenuators");

  function distToOtherRoad(x, z, selfId) {
    let minD2 = 1e18;
    for (const r of roadList) {
      if (r.id === selfId) continue;
      for (let i = 0; i < r.n; i += 2) {
        const dx = x - r.x[i], dz = z - r.z[i];
        const d2 = dx * dx + dz * dz;
        if (d2 < minD2) minD2 = d2;
      }
    }
    return Math.sqrt(minD2);
  }

  function buildBarriersGeometry() {
    const railPos = [], railNrm = [], railUv = [], railIdx = [];
    const medPos = [], medNrm = [], medUv = [], medIdx = [];
    const reflPos = [], reflNrm = [], reflIdx = [];
    const chevPos = [], chevNrm = [], chevUv = [], chevIdx = [];
    const attPos = [], attNrm = [], attUv = [], attIdx = [];

    const wProf = [
      [0.0, 0.42, -1, 0],
      [0.06, 0.48, -0.7, 0.5],
      [0.0, 0.56, -1, 0],
      [0.06, 0.64, -0.7, -0.5],
      [0.0, 0.72, -1, 0]
    ];
    const njSegs = [
      [[-0.44, 0.0], [-0.24, 0.28], -0.82, 0.57],
      [[-0.24, 0.28], [-0.14, 0.82], -0.98, 0.18],
      [[-0.14, 0.82], [0.14, 0.82], 0.0, 1.0],
      [[0.14, 0.82], [0.24, 0.28], 0.98, 0.18],
      [[0.24, 0.28], [0.44, 0.0], 0.82, 0.57]
    ];

    const addBox = (arrP, arrN, arrI, cx, cy, cz, tx, tz, w, h, d, arrU = null) => {
      const nx = tz, nz = -tx;
      const hx = w * 0.5, hy = h * 0.5, hz = d * 0.5;
      const corners = [
        [-hx, -hy, -hz], [hx, -hy, -hz], [hx, hy, -hz], [-hx, hy, -hz],
        [-hx, -hy, hz], [hx, -hy, hz], [hx, hy, hz], [-hx, hy, hz]
      ].map(([lx, ly, lz]) => [cx + nx * lx + tx * lz, cy + ly, cz + nz * lx + tz * lz]);
      const faces = [
        [0, 1, 2, 3, -tx, 0, -tz], [5, 4, 7, 6, tx, 0, tz],
        [4, 0, 3, 7, -nx, 0, -nz], [1, 5, 6, 2, nx, 0, nz],
        [3, 2, 6, 7, 0, 1, 0]
      ];
      for (const [a, b, c, d2, fnx, fny, fnz] of faces) {
        const base = arrP.length / 3;
        const uvs = [[0, 0], [1, 0], [1, 1], [0, 1]];
        [a, b, c, d2].forEach((k, vi) => {
          arrP.push(corners[k][0], corners[k][1], corners[k][2]);
          arrN.push(fnx, fny, fnz);
          if (arrU) arrU.push(uvs[vi][0], uvs[vi][1]);
        });
        arrI.push(base, base + 1, base + 2, base, base + 2, base + 3);
      }
    };

    for (const r of roadList) {
      const isBypass = r.id === "canyon";
      if (!isBypass) {
        let prevRow = null;
        let inMed = false, firstMed = null, lastMed = null;
        for (let i = 0; i < r.n; i++) {
          const s = r.s[i];
          const ok = !(s < 70 || s > r.length - 70 || distToOtherRoad(r.x[i], r.z[i], r.id) < 16.5);
          if (!ok) {
            if (inMed && lastMed) {
              // Crash attenuator nose at median exit
              addBox(attPos, attNrm, attIdx, lastMed.x + lastMed.tx * 1.1, lastMed.y + 0.44, lastMed.z + lastMed.tz * 1.1, lastMed.tx, lastMed.tz, 0.92, 0.88, 2.2, attUv);
            }
            inMed = false;
            prevRow = null;
            continue;
          }
          if (!inMed) {
            inMed = true;
            firstMed = { x: r.x[i], y: r.y[i], z: r.z[i], tx: r.tx[i], tz: r.tz[i] };
            addBox(attPos, attNrm, attIdx, firstMed.x - firstMed.tx * 1.1, firstMed.y + 0.44, firstMed.z - firstMed.tz * 1.1, firstMed.tx, firstMed.tz, 0.92, 0.88, 2.2, attUv);
          }
          lastMed = { x: r.x[i], y: r.y[i], z: r.z[i], tx: r.tx[i], tz: r.tz[i] };

          const nx = r.tz[i], nz = -r.tx[i];
          const curPts = [];
          for (const [pA, pB, nl, nu] of njSegs) {
            const wx = nx * nl, wy = nu, wz = nz * nl;
            const wl = Math.hypot(wx, wy, wz) || 1;
            const fn = [wx / wl, wy / wl, wz / wl];
            const pts = [pA, pB].map(([lat, dy]) => [r.x[i] + nx * lat, r.y[i] + lat * r.bank[i] + dy, r.z[i] + nz * lat]);
            curPts.push({ pts, fn, s });
          }
          if (prevRow) {
            for (let k = 0; k < njSegs.length; k++) {
              const p0 = prevRow[k], p1 = curPts[k];
              const base = medPos.length / 3;
              medPos.push(
                p0.pts[0][0], p0.pts[0][1], p0.pts[0][2], p0.pts[1][0], p0.pts[1][1], p0.pts[1][2],
                p1.pts[0][0], p1.pts[0][1], p1.pts[0][2], p1.pts[1][0], p1.pts[1][1], p1.pts[1][2]
              );
              for (let v = 0; v < 4; v++) {
                const fn = v < 2 ? p0.fn : p1.fn;
                medNrm.push(fn[0], fn[1], fn[2]);
              }
              medUv.push(p0.s, k * 0.2, p0.s, (k + 1) * 0.2, p1.s, k * 0.2, p1.s, (k + 1) * 0.2);
              medIdx.push(base, base + 2, base + 1, base + 1, base + 2, base + 3);
            }
          }
          prevRow = curPts;
        }
      }

      // Outer W-beam steel guardrails + posts + reflectors + curve chevrons
      for (const side of [-1, 1]) {
        let prevBase = -1;
        let lastPostS = -99, lastReflS = -99, lastChevS = -99;
        for (let i = 0; i < r.n; i++) {
          const s = r.s[i];
          const rx = r.x[i], ry = r.y[i], rz = r.z[i];
          const tx = r.tx[i], tz = r.tz[i], nx = tz, nz = -tx;
          const edgeLat = side * 13.55;
          const gx = rx + nx * edgeLat, gz = rz + nz * edgeLat;
          const gy = ry + edgeLat * r.bank[i];

          if (distToOtherRoad(gx, gz, r.id) < 13.45) { prevBase = -1; continue; }

          const curBase = railPos.length / 3;
          for (let k = 0; k < wProf.length; k++) {
            const [offIn, dy, nl, nu] = wProf[k];
            const lat = edgeLat - side * offIn;
            railPos.push(rx + nx * lat, ry + lat * r.bank[i] + dy, rz + nz * lat);
            const wx = nx * (-side * nl), wy = nu, wz = nz * (-side * nl);
            const wl = Math.hypot(wx, wy, wz) || 1;
            railNrm.push(wx / wl, wy / wl, wz / wl);
            railUv.push(s, dy);
          }
          if (prevBase >= 0) {
            for (let k = 0; k < wProf.length - 1; k++) {
              const a = prevBase + k, b = prevBase + k + 1, c = curBase + k, d = curBase + k + 1;
              if (side > 0) railIdx.push(a, c, b, b, c, d);
              else railIdx.push(a, b, c, b, d, c);
            }
          }
          prevBase = curBase;

          if (s - lastPostS >= 6.0) {
            lastPostS = s;
            const px = gx + nx * side * 0.1, pz = gz + nz * side * 0.1;
            addBox(railPos, railNrm, railIdx, px, gy + 0.35, pz, tx, tz, 0.12, 0.85, 0.12, railUv);
          }
          if (s - lastReflS >= 24.0) {
            lastReflS = s;
            const rxp = gx - nx * side * 0.05, rzp = gz - nz * side * 0.05;
            addBox(reflPos, reflNrm, reflIdx, rxp, gy + 0.62, rzp, tx, tz, 0.05, 0.12, 0.14);
          }
          const curv = r.curvature[i];
          const outerOfTurn = (curv > 0.0018 && side < 0) || (curv < -0.0018 && side > 0);
          if (outerOfTurn && s - lastChevS >= 28.0) {
            lastChevS = s;
            const cx = gx + nx * side * 0.55, cz = gz + nz * side * 0.55;
            addBox(railPos, railNrm, railIdx, cx, gy + 0.9, cz, tx, tz, 0.08, 1.8, 0.08, railUv);
            const base = chevPos.length / 3;
            const hw = 0.45, hh = 0.52, cy = gy + 1.55;
            chevPos.push(
              cx - nx * hw, cy - hh, cz - nz * hw,
              cx + nx * hw, cy - hh, cz + nz * hw,
              cx + nx * hw, cy + hh, cz + nz * hw,
              cx - nx * hw, cy + hh, cz - nz * hw
            );
            for (let v = 0; v < 4; v++) chevNrm.push(-tx, 0, -tz);
            chevUv.push(0, 0, 1, 0, 1, 1, 0, 1);
            chevIdx.push(base, base + 1, base + 2, base, base + 2, base + 3);
          }
        }
      }
    }

    const mkGeo = (p, n, u, iArr) => {
      const g = new BufferGeometry();
      g.setAttribute("position", new Float32BufferAttribute(p, 3));
      g.setAttribute("normal", new Float32BufferAttribute(n, 3));
      if (u) g.setAttribute("uv", new Float32BufferAttribute(u, 2));
      g.setIndex(iArr);
      return g;
    };

    return {
      railGeo: mkGeo(railPos, railNrm, railUv, railIdx),
      medGeo: mkGeo(medPos, medNrm, medUv, medIdx),
      reflGeo: mkGeo(reflPos, reflNrm, null, reflIdx),
      chevGeo: mkGeo(chevPos, chevNrm, chevUv, chevIdx),
      attGeo: mkGeo(attPos, attNrm, attUv, attIdx)
    };
  }

  const barriers = buildBarriersGeometry();

  const railMat = Ue({
    name: "highwayGuardrail",
    attrs: ["uv"],
    side: "double",
    surface: `
      void surface(inout Surface s){
        float brush = vnoise(vec2(vUV.x * 3.0, vUV.y * 42.0));
        float joint = smoothstep(0.06, 0.0, abs(fract(vUV.x / 4.0) - 0.5) * 4.0);
        s.albedo = mix(vec3(0.50, 0.53, 0.56), vec3(0.66, 0.69, 0.72), brush) * (1.0 - joint * 0.22);
        s.metallic = 0.72;
        s.roughness = mix(0.34, 0.22, brush);
        s.f0 = 0.08;
      }
    `
  });
  const railMesh = new Mesh(barriers.railGeo, railMat.main);
  railMesh.name = "highwayGuardrails";
  railMesh.frustumCulled = !1;
  si(railMesh, railMat, { shadow: !0, probe: !0 });
  engine.addMesh(railMesh);

  const medMat = Ue({
    name: "highwayMedian",
    attrs: ["uv"],
    surface: `
      void surface(inout Surface s){
        float n1 = vnoise(vec2(vUV.x * 3.8, vUV.y * 14.0));
        float n2 = vnoise(vec2(vUV.x * 18.0, vUV.y * 42.0));
        float seam = smoothstep(0.04, 0.0, abs(fract(vUV.x / 6.0) - 0.5) * 6.0);
        float grime = smoothstep(0.34, 0.0, vUV.y);
        s.albedo = mix(vec3(0.26, 0.265, 0.27), vec3(0.38, 0.385, 0.39), n1 * 0.65 + n2 * 0.35) * (1.0 - grime * 0.38) * (1.0 - seam * 0.24);
        s.roughness = 0.80;
        s.ao = 1.0 - grime * 0.28;
      }
    `
  });
  const medMesh = new Mesh(barriers.medGeo, medMat.main);
  medMesh.name = "highwayMedian";
  medMesh.frustumCulled = !1;
  si(medMesh, medMat, { shadow: !0, probe: !0 });
  engine.addMesh(medMesh);

  const reflMat = Ue({
    name: "highwayReflector",
    uniforms: { uNightGlow },
    uniformsGLSL: "uniform float uNightGlow;",
    shadow: !1,
    surface: `
      void surface(inout Surface s){
        vec3 col = vec3(1.0, 0.20, 0.05);
        s.albedo = col;
        s.roughness = 0.16;
        s.emissive = col * (0.45 + 3.4 * uNightGlow);
      }
    `
  });
  const reflMesh = new Mesh(barriers.reflGeo, reflMat.main);
  reflMesh.name = "highwayReflectors";
  reflMesh.frustumCulled = !1;
  si(reflMesh, reflMat, { shadow: !1, probe: !1 });
  engine.addMesh(reflMesh);

  if (barriers.attGeo.attributes.position.count > 0) {
    const attMat = Ue({
      name: "highwayAttenuator",
      attrs: ["uv"],
      uniforms: { uNightGlow },
      uniformsGLSL: "uniform float uNightGlow;",
      surface: `
        void surface(inout Surface s){
          float stripe = step(0.5, fract((vUV.x + vUV.y) * 3.5));
          vec3 yellow = vec3(0.88, 0.58, 0.03);
          vec3 black = vec3(0.025, 0.025, 0.028);
          s.albedo = mix(black, yellow, stripe);
          s.roughness = 0.32;
          s.emissive = yellow * stripe * (0.12 + 0.55 * uNightGlow);
        }
      `
    });
    const attMesh = new Mesh(barriers.attGeo, attMat.main);
    attMesh.name = "highwayAttenuators";
    attMesh.frustumCulled = !1;
    si(attMesh, attMat, { shadow: !0, probe: !0 });
    engine.addMesh(attMesh);
  }

  if (barriers.chevGeo.attributes.position.count > 0) {
    const chevMat = Ue({
      name: "highwayChevron",
      attrs: ["uv"],
      side: "double",
      uniforms: { uNightGlow },
      uniformsGLSL: "uniform float uNightGlow;",
      surface: `
        void surface(inout Surface s){
          float band = abs(vUV.y - 0.5) * 1.35 + (vUV.x - 0.5);
          float arrow = step(0.25, fract(band * 2.2));
          float border = step(0.06, vUV.x) * step(vUV.x, 0.94) * step(0.06, vUV.y) * step(vUV.y, 0.94);
          vec3 yellow = vec3(0.85, 0.58, 0.03);
          vec3 dark = vec3(0.03, 0.03, 0.035);
          vec3 col = mix(dark, yellow, arrow * border);
          s.albedo = col;
          s.roughness = 0.3;
          s.emissive = yellow * arrow * border * (0.10 + 0.65 * uNightGlow);
        }
      `
    });
    const chevMesh = new Mesh(barriers.chevGeo, chevMat.main);
    chevMesh.name = "highwayChevrons";
    chevMesh.frustumCulled = !1;
    si(chevMesh, chevMat, { shadow: !0, probe: !1 });
    engine.addMesh(chevMesh);
  }

  await stepProgress(0.70, "Erecting bridge towers, cliff gallery, and streetlamps");

  function buildStructures() {
    const steelP = [], steelN = [], steelI = [];
    const lampP = [], lampN = [], lampI = [];
    const pierP = [], pierN = [], pierI = [];

    const pushBox = (P, N, I, cx, cy, cz, tx, tz, w, h, d) => {
      const nx = tz, nz = -tx;
      const hx = w * 0.5, hy = h * 0.5, hz = d * 0.5;
      const c = [
        [-hx, -hy, -hz], [hx, -hy, -hz], [hx, hy, -hz], [-hx, hy, -hz],
        [-hx, -hy, hz], [hx, -hy, hz], [hx, hy, hz], [-hx, hy, hz]
      ].map(([lx, ly, lz]) => [cx + nx * lx + tx * lz, cy + ly, cz + nz * lx + tz * lz]);
      const f = [
        [0, 1, 2, 3, -tx, 0, -tz], [5, 4, 7, 6, tx, 0, tz],
        [4, 0, 3, 7, -nx, 0, -nz], [1, 5, 6, 2, nx, 0, nz],
        [3, 2, 6, 7, 0, 1, 0], [4, 5, 1, 0, 0, -1, 0]
      ];
      for (const [a, b, c2, d2, fx, fy, fz] of f) {
        const base = P.length / 3;
        for (const k of [a, b, c2, d2]) { P.push(c[k][0], c[k][1], c[k][2]); N.push(fx, fy, fz); }
        I.push(base, base + 1, base + 2, base, base + 2, base + 3);
      }
    };

    const pushSegmentBeam = (P, N, I, x0, y0, z0, x1, y1, z1, r) => {
      const dx = x1 - x0, dy = y1 - y0, dz = z1 - z0;
      const len = Math.hypot(dx, dy, dz) || 1;
      const ux = dx / len, uy = dy / len, uz = dz / len;
      let ax = 0, ay = 1, az = 0;
      if (Math.abs(uy) > 0.9) { ax = 1; ay = 0; }
      const rx = uy * az - uz * ay, ry = uz * ax - ux * az, rz = ux * ay - uy * ax;
      const rl = Math.hypot(rx, ry, rz) || 1;
      const bx = rx / rl, by = ry / rl, bz = rz / rl;
      const cx = uy * bz - uz * by, cy = uz * bx - ux * bz, cz = ux * by - uy * bx;
      const sides = 4;
      const base = P.length / 3;
      for (let end = 0; end < 2; end++) {
        const px = end ? x1 : x0, py = end ? y1 : y0, pz = end ? z1 : z0;
        for (let s = 0; s < sides; s++) {
          const ang = (s / sides) * Math.PI * 2;
          const ca = Math.cos(ang) * r, sa = Math.sin(ang) * r;
          P.push(px + bx * ca + cx * sa, py + by * ca + cy * sa, pz + bz * ca + cz * sa);
          N.push(bx * Math.cos(ang) + cx * Math.sin(ang), by * Math.cos(ang) + cy * Math.sin(ang), bz * Math.cos(ang) + cz * Math.sin(ang));
        }
      }
      for (let s = 0; s < sides; s++) {
        const s2 = (s + 1) % sides;
        I.push(base + s, base + sides + s, base + s2, base + s2, base + sides + s, base + sides + s2);
      }
    };

    const rBay = net.byId.bayshore;
    for (let i = 0; i < rBay.n; i++) {
      const rx = rBay.x[i], ry = rBay.y[i], rz = rBay.z[i];
      if (rx < 175 || rz < -480 || rz > 410) continue;
      if (Math.abs(rBay.s[i] % 56) < 1.1) {
        const pierH = ry - (-4.0);
        const cy = -4.0 + pierH * 0.5 - 0.8;
        pushBox(pierP, pierN, pierI, rx - 8.2, cy, rz, rBay.tx[i], rBay.tz[i], 2.6, pierH, 3.6);
        pushBox(pierP, pierN, pierI, rx + 8.2, cy, rz, rBay.tx[i], rBay.tz[i], 2.6, pierH, 3.6);
        pushBox(pierP, pierN, pierI, rx, ry - 2.2, rz, rBay.tx[i], rBay.tz[i], 24.6, 1.6, 3.2);
      }
    }

    for (const tzTarget of [-190, 130]) {
      const q = nearestRoad(260, tzTarget);
      const bx = 260, by = q.y, bz = tzTarget;
      for (const side of [-1, 1]) {
        pushSegmentBeam(steelP, steelN, steelI, bx + side * 15.6, 0, bz, bx + side * 12.8, by + 62, bz, 1.25);
        pushSegmentBeam(steelP, steelN, steelI, bx + side * 15.6, 0, bz + 2.6, bx + side * 12.8, by + 62, bz + 1.3, 1.0);
      }
      pushBox(steelP, steelN, steelI, bx, by + 39, bz + 0.6, 0, -1, 27.6, 2.6, 2.4);
      pushBox(steelP, steelN, steelI, bx, by + 58, bz + 0.6, 0, -1, 25.8, 3.0, 2.6);
      for (const side of [-1, 1]) {
        pushBox(lampP, lampN, lampI, bx + side * 12.8, by + 63.8, bz + 0.6, 0, -1, 1.0, 1.0, 1.0);
      }
      for (const side of [-1, 1]) {
        for (let k = 1; k <= 7; k++) {
          const anchorY = by + 37 + k * 3.0;
          const spanZ = k * 21.0;
          pushSegmentBeam(steelP, steelN, steelI, bx + side * 13.0, anchorY, bz + 0.6, bx + side * 13.6, by + 0.2, bz + spanZ, 0.075);
          pushSegmentBeam(steelP, steelN, steelI, bx + side * 13.0, anchorY, bz + 0.6, bx + side * 13.6, by + 0.2, bz - spanZ, 0.075);
        }
      }
    }

    // Twin-arm Curved Highway Streetlamps every 46m along divided roads + outer shoulder masts along Canyon Pass
    for (const r of roadList) {
      let nextLampS = 80;
      const stepS = r.id === "canyon" ? 68 : LAMP_SPACING;
      for (let i = 0; i < r.n; i++) {
        const s = r.s[i];
        if (s < nextLampS || s > r.length - 80 || distToOtherRoad(r.x[i], r.z[i], r.id) < 20.0) continue;
        if (r.id === "bayshore" && r.x[i] < -600 && r.z[i] >= -375 && r.z[i] <= -75) { nextLampS += stepS; continue; }
        nextLampS += stepS;
        const rx = r.x[i], ry = r.y[i], rz = r.z[i];
        const tx = r.tx[i], tz = r.tz[i], nx = tz, nz = -tx;
        if (r.id === "canyon") {
          const sx = rx + nx * 14.3, sz = rz + nz * 14.3, sy = ry + 14.3 * r.bank[i];
          if (distToOtherRoad(sx, sz, r.id) < 16.5) continue;
          pushBox(steelP, steelN, steelI, sx, sy + 4.8, sz, tx, tz, 0.18, 9.6, 0.18);
          pushSegmentBeam(steelP, steelN, steelI, sx, sy + 9.2, sz, sx - nx * 2.8, sy + 9.7, sz - nz * 2.8, 0.07);
          pushBox(lampP, lampN, lampI, sx - nx * 2.8, sy + 9.65, sz - nz * 2.8, tx, tz, 0.85, 0.16, 0.38);
        } else {
          pushBox(steelP, steelN, steelI, rx, ry + 4.9, rz, tx, tz, 0.18, 9.8, 0.18);
          for (const side of [-1, 1]) {
            pushSegmentBeam(steelP, steelN, steelI, rx, ry + 9.3, rz, rx + nx * side * 3.6, ry + 9.9, rz + nz * side * 3.6, 0.075);
            pushBox(lampP, lampN, lampI, rx + nx * side * 3.6, ry + 9.85, rz + nz * side * 3.6, tx, tz, 0.85, 0.16, 0.38);
          }
        }
      }
    }

    // Open-arch Coastal Cliff Concrete Gallery along West Ridge (solid wall faces West cliff, open arches look East over bay!)
    for (let i = 0; i < rBay.n; i++) {
      const rx = rBay.x[i], ry = rBay.y[i], rz = rBay.z[i];
      if (rx > -600 || rz < -360 || rz > -90) continue;
      const tx = rBay.tx[i], tz = rBay.tz[i], nx = tz, nz = -tx;
      const roofY = ry + 6.8;
      if (i % 4 === 0) {
        pushBox(pierP, pierN, pierI, rx, roofY, rz, tx, tz, 29.2, 0.72, 4.4);
      }
      if (i % 6 === 0) {
        pushBox(pierP, pierN, pierI, rx - nx * 14.1, ry + 3.4, rz - nz * 14.1, tx, tz, 1.3, 7.0, 6.2);
        pushBox(pierP, pierN, pierI, rx + nx * 14.1, ry + 3.4, rz + nz * 14.1, tx, tz, 1.05, 6.8, 1.05);
      }
      if (Math.abs(rBay.s[i] % 18) < 1.1) {
        pushBox(lampP, lampN, lampI, rx - nx * 5.2, roofY - 0.45, rz - nz * 5.2, tx, tz, 1.8, 0.16, 0.46);
        pushBox(lampP, lampN, lampI, rx + nx * 5.2, roofY - 0.45, rz + nz * 5.2, tx, tz, 1.8, 0.16, 0.46);
      }
    }

    const mk = (P, N, I) => {
      const g = new BufferGeometry();
      g.setAttribute("position", new Float32BufferAttribute(P, 3));
      g.setAttribute("normal", new Float32BufferAttribute(N, 3));
      g.setIndex(I);
      return g;
    };
    return {
      steelGeo: mk(steelP, steelN, steelI),
      lampGeo: mk(lampP, lampN, lampI),
      pierGeo: mk(pierP, pierN, pierI)
    };
  }

  const structs = buildStructures();
  const steelMat = Ue({
    name: "highwaySteel",
    surface: `
      void surface(inout Surface s){
        s.albedo = vec3(0.46, 0.48, 0.52);
        s.metallic = 0.82;
        s.roughness = 0.36;
        s.f0 = 0.07;
      }
    `
  });
  const pierMat = Ue({
    name: "highwayPier",
    surface: `
      void surface(inout Surface s){
        float n = vnoise(vWP.xz * 0.5 + vWP.y * 0.25);
        float waterMark = smoothstep(3.8, 1.8, vWP.y);
        s.albedo = mix(vec3(0.28, 0.29, 0.29), vec3(0.14, 0.15, 0.13), waterMark) * (0.85 + 0.3 * n);
        s.roughness = mix(0.84, 0.35, waterMark);
      }
    `
  });
  const lampMat = Ue({
    name: "highwayLuminaires",
    uniforms: { uNightGlow },
    uniformsGLSL: "uniform float uNightGlow;",
    shadow: !1,
    surface: `
      void surface(inout Surface s){
        bool beacon = vWP.y > 49.0;
        bool galleryLamp = vWP.x < -600.0 && vWP.y > 46.0;
        vec3 c = beacon ? vec3(1.0, 0.12, 0.05) : galleryLamp ? vec3(1.0, 0.62, 0.22) : vec3(1.0, 0.82, 0.56);
        s.albedo = c;
        s.roughness = 0.2;
        s.emissive = beacon ? c * (2.5 + 14.0 * max(0.2, sin(uTime * 3.1) * 0.5 + 0.5))
                   : galleryLamp ? c * (6.0 + 18.0 * uNightGlow)
                   : c * (0.3 + 22.0 * uNightGlow);
      }
    `
  });

  for (const [name, geo, mat, sh] of [
    ["highwaySteel", structs.steelGeo, steelMat, !0],
    ["highwayPiers", structs.pierGeo, pierMat, !0],
    ["highwayLamps", structs.lampGeo, lampMat, !1]
  ]) {
    const m = new Mesh(geo, mat.main);
    m.name = name;
    m.frustumCulled = !1;
    si(m, mat, { shadow: sh, probe: !0 });
    engine.addMesh(m);
  }

  function makeSignTexture(code, title, subtitle) {
    const w = 1024, h = 256;
    const cv = document.createElement("canvas");
    cv.width = w; cv.height = h;
    const ctx = cv.getContext("2d");
    ctx.fillStyle = "#084c35";
    ctx.fillRect(0, 0, w, h);
    ctx.strokeStyle = "#f2f4f1";
    ctx.lineWidth = 10;
    ctx.strokeRect(14, 14, w - 28, h - 28);
    ctx.fillStyle = "#d93b26";
    ctx.fillRect(46, 54, 130, 74);
    ctx.strokeStyle = "#f2f4f1";
    ctx.lineWidth = 4;
    ctx.strokeRect(46, 54, 130, 74);
    ctx.fillStyle = "#ffffff";
    ctx.font = "700 44px system-ui, -apple-system, sans-serif";
    ctx.textAlign = "center";
    ctx.textBaseline = "middle";
    ctx.fillText(code, 111, 93);
    ctx.textAlign = "left";
    ctx.font = "700 62px system-ui, -apple-system, sans-serif";
    ctx.fillText(title, 206, 95);
    ctx.fillStyle = "#d8e6de";
    ctx.font = "500 36px system-ui, -apple-system, sans-serif";
    ctx.fillText(subtitle, 206, 178);
    ctx.fillStyle = "#ffffff";
    for (const ax of [780, 855, 930]) {
      ctx.beginPath();
      ctx.moveTo(ax, 208);
      ctx.lineTo(ax - 22, 168);
      ctx.lineTo(ax - 9, 168);
      ctx.lineTo(ax - 9, 118);
      ctx.lineTo(ax + 9, 118);
      ctx.lineTo(ax + 9, 168);
      ctx.lineTo(ax + 22, 168);
      ctx.closePath();
      ctx.fill();
    }
    const tex = new DataTexture(ctx.getImageData(0, 0, w, h).data, w, h, RGBAFormat, UnsignedByteType);
    tex.minFilter = LinearMipmapLinearFilter;
    tex.magFilter = LinearFilter;
    tex.generateMipmaps = !0;
    tex.flipY = !1;
    tex.needsUpdate = !0;
    return tex;
  }

  function addGantry(x, z, code, title, subtitle) {
    const q = nearestRoad(x, z);
    if (!q.road) return;
    const tx = q.tx, tz = q.tz, nx = tz, nz = -tx;
    const rx = x - nx * q.lateral, ry = q.y, rz = z - nz * q.lateral;
    const rxRight = -tz, rzRight = tx;
    const p = [], n = [], iArr = [];
    const addBar = (cx, cy, cz, w, h, d) => {
      const hx = w * 0.5, hy = h * 0.5, hz = d * 0.5;
      const c = [
        [-hx, -hy, -hz], [hx, -hy, -hz], [hx, hy, -hz], [-hx, hy, -hz],
        [-hx, -hy, hz], [hx, -hy, hz], [hx, hy, hz], [-hx, hy, hz]
      ].map(([lx, ly, lz]) => [cx + nx * lx + tx * lz, cy + ly, cz + nz * lx + tz * lz]);
      const f = [
        [0, 1, 2, 3, -tx, 0, -tz], [5, 4, 7, 6, tx, 0, tz],
        [4, 0, 3, 7, -nx, 0, -nz], [1, 5, 6, 2, nx, 0, nz],
        [3, 2, 6, 7, 0, 1, 0], [4, 5, 1, 0, 0, -1, 0]
      ];
      for (const [a, b, c2, d2, fx, fy, fz] of f) {
        const base = p.length / 3;
        for (const k of [a, b, c2, d2]) { p.push(c[k][0], c[k][1], c[k][2]); n.push(fx, fy, fz); }
        iArr.push(base, base + 1, base + 2, base, base + 2, base + 3);
      }
    };
    addBar(rx - nx * 14.3, ry + 4.1, rz - nz * 14.3, 0.56, 8.2, 0.56);
    addBar(rx + nx * 14.3, ry + 4.1, rz + nz * 14.3, 0.56, 8.2, 0.56);
    addBar(rx, ry + 8.0, rz, 29.2, 0.72, 0.62);
    addBar(rx, ry + 6.9, rz, 29.2, 0.28, 0.5);
    const frameGeo = new BufferGeometry();
    frameGeo.setAttribute("position", new Float32BufferAttribute(p, 3));
    frameGeo.setAttribute("normal", new Float32BufferAttribute(n, 3));
    frameGeo.setIndex(iArr);
    const frameMesh = new Mesh(frameGeo, steelMat.main);
    frameMesh.frustumCulled = !1;
    si(frameMesh, steelMat, { shadow: !0, probe: !0 });
    engine.addMesh(frameMesh);

    const sw = 12.6, sh = 2.6, sy = ry + 7.3;
    const sPos = [
      rx - rxRight * (sw * 0.5), sy - sh * 0.5, rz - rzRight * (sw * 0.5),
      rx + rxRight * (sw * 0.5), sy - sh * 0.5, rz + rzRight * (sw * 0.5),
      rx + rxRight * (sw * 0.5), sy + sh * 0.5, rz + rzRight * (sw * 0.5),
      rx - rxRight * (sw * 0.5), sy + sh * 0.5, rz - rzRight * (sw * 0.5)
    ];
    const sNrm = [-tx, 0, -tz, -tx, 0, -tz, -tx, 0, -tz, -tx, 0, -tz];
    const sUv = [0, 0, 1, 0, 1, 1, 0, 1];
    const signGeo = new BufferGeometry();
    signGeo.setAttribute("position", new Float32BufferAttribute(sPos, 3));
    signGeo.setAttribute("normal", new Float32BufferAttribute(sNrm, 3));
    signGeo.setAttribute("uv", new Float32BufferAttribute(sUv, 2));
    signGeo.setIndex([0, 1, 2, 0, 2, 3]);
    const signTex = makeSignTexture(code, title, subtitle);
    const signMat = Ue({
      name: `sign:${code}`,
      attrs: ["uv"],
      side: "double",
      uniforms: { uSignTex: { value: signTex }, uNightGlow },
      uniformsGLSL: "uniform sampler2D uSignTex; uniform float uNightGlow;",
      surface: `
        void surface(inout Surface s){
          vec2 suv = gl_FrontFacing ? vec2(vUV.x, 1.0 - vUV.y) : vec2(1.0 - vUV.x, 1.0 - vUV.y);
          vec3 c = texture(uSignTex, suv).rgb;
          c = pow(c, vec3(2.2));
          s.albedo = c;
          s.roughness = 0.28;
          s.emissive = c * (0.08 + 0.55 * uNightGlow);
        }
      `
    });
    const signMesh = new Mesh(signGeo, signMat.main);
    signMesh.frustumCulled = !1;
    si(signMesh, signMat, { shadow: !0, probe: !0 });
    engine.addMesh(signMesh);
  }

  addGantry(260, 280, "E1", "BAYSHORE VIADUCT", "OUTRUN EXPRESSWAY  •  NO SPEED LIMIT");
  addGantry(260, -280, "E1", "HEADLAND SWEEPERS", "PORT BRIDGE  •  2.4 KM");
  addGantry(-705, -40, "W4", "SUMMIT OVERLOOK", "46M RIDGE  •  CANYON PASS AHEAD");
  addGantry(-290, 775, "S2", "HARBOR INTERCHANGE", "TO BAYSHORE STRAIGHT");

  await stepProgress(0.82, "Sculpting coastal rocks, cliffs, and reflective ocean");

  function buildTerrainMesh() {
    const N = 224, SPAN = 2400, HALF = SPAN * 0.5;
    const pos = new Float32Array((N + 1) * (N + 1) * 3);
    const nrm = new Float32Array((N + 1) * (N + 1) * 3);
    const uv = new Float32Array((N + 1) * (N + 1) * 2);
    let p = 0, u = 0;
    for (let j = 0; j <= N; j++) {
      const z = -HALF + (j / N) * SPAN;
      for (let i = 0; i <= N; i++) {
        const x = -HALF + (i / N) * SPAN;
        const h = computeGroundHeight(x, z);
        pos[p] = x; pos[p + 1] = h; pos[p + 2] = z;
        const e = 2.0;
        const dx = (computeGroundHeight(x + e, z) - computeGroundHeight(x - e, z)) / (2 * e);
        const dz = (computeGroundHeight(x, z + e) - computeGroundHeight(x, z - e)) / (2 * e);
        const inv = 1 / Math.hypot(dx, 1, dz);
        nrm[p] = -dx * inv; nrm[p + 1] = inv; nrm[p + 2] = -dz * inv;
        uv[u] = x * 0.02; uv[u + 1] = z * 0.02;
        p += 3; u += 2;
      }
    }
    const idx = new Uint32Array(N * N * 6);
    let k = 0;
    for (let j = 0; j < N; j++) {
      for (let i = 0; i < N; i++) {
        const a = j * (N + 1) + i, b = a + 1, c = a + N + 1, d = c + 1;
        idx[k++] = a; idx[k++] = c; idx[k++] = b;
        idx[k++] = b; idx[k++] = c; idx[k++] = d;
      }
    }
    const g = new BufferGeometry();
    g.setAttribute("position", new BufferAttribute(pos, 3));
    g.setAttribute("normal", new BufferAttribute(nrm, 3));
    g.setAttribute("uv", new BufferAttribute(uv, 2));
    g.setIndex(new BufferAttribute(idx, 1));
    return g;
  }

  const terrainMat = Ue({
    name: "highwayTerrain",
    uniforms: { uSea: { value: SEA_LEVEL }, uDet: { value: asphaltTex.detail } },
    uniformsGLSL: "uniform float uSea; uniform sampler2D uDet;",
    defines: { GROUND: 1, RECEIVE_CAR_AO: 1 },
    shadow: !1,
    surface: `
      void surface(inout Surface s){
        vec2 wp = vWP.xz;
        float dist = distance(vWP, uCam);
        vec3 N = normalize(vN);
        float n0 = vnoise(wp * 0.015);
        float n1 = vnoise(wp * 0.075);
        float n2 = vnoise(wp * 0.45);
        float n3 = vnoise(wp * 2.8);
        float n4 = vnoise(wp * 11.0);
        vec4 det = textureLod(uDet, wp * 0.14, max(0., log2(max(dist * 0.1, 1.0))));

        float rockMask = smoothstep(0.90, 0.65, N.y + (n2 - 0.5) * 0.18 + (n3 - 0.5) * 0.08);
        float shoreMask = 1.0 - smoothstep(uSea - 0.4, uSea + 3.0, vWP.y + (n2 - 0.5) * 1.3);

        float strata = vnoise(vec2(wp.x * 0.09 + vWP.y * 0.42, vWP.y * 0.95));
        float crack = smoothstep(0.42, 0.52, abs(n3 - 0.5) * 2.0);
        vec3 rockCol = mix(vec3(0.075, 0.072, 0.068), vec3(0.21, 0.195, 0.175), strata * 0.65 + n3 * 0.35) * mix(0.65, 1.08, crack);
        vec3 dryGrass = mix(vec3(0.16, 0.15, 0.062), vec3(0.24, 0.21, 0.088), n1);
        vec3 lushScrub = mix(vec3(0.048, 0.082, 0.032), vec3(0.085, 0.118, 0.045), n2);
        vec3 grassCol = mix(lushScrub, dryGrass, smoothstep(0.28, 0.76, n0 * 0.65 + n1 * 0.35));
        grassCol *= 0.76 + 0.48 * n3 * (0.6 + 0.4 * n4);
        vec3 shoreCol = mix(vec3(0.13, 0.12, 0.098), vec3(0.055, 0.052, 0.046), smoothstep(uSea + 1.4, uSea - 0.2, vWP.y));

        vec3 alb = mix(grassCol, rockCol, rockMask);
        alb = mix(alb, shoreCol, shoreMask);
        alb *= (0.78 + 0.42 * det.b);

        float soak = saturate(uWet * 0.85 + smoothstep(uSea + 0.8, uSea - 0.1, vWP.y));
        alb *= mix(1.0, 0.58, soak * 0.8);
        vec2 dn = (det.xy * 2.0 - 1.0) * 0.35;
        vec3 pN = vec3((n3 - 0.5) * 0.32 + dn.x, 0.0, (n2 - 0.5) * 0.32 + dn.y);
        s.albedo = alb;
        s.normal = normalize(N + pN * smoothstep(260.0, 15.0, dist));
        s.roughness = mix(0.88, 0.32, soak);
        s.f0 = 0.035;
      }
    `
  });
  const terrainMesh = new Mesh(buildTerrainMesh(), terrainMat.main);
  terrainMesh.name = "highwayTerrain";
  terrainMesh.frustumCulled = !1;
  terrainMesh.renderOrder = 20;
  si(terrainMesh, terrainMat, { shadow: !1, probe: !0 });
  engine.addMesh(terrainMesh);

  // Sculpted Granite Coastal Boulders along hillsides & shoreline (kept clear of road corridors!)
  function buildCoastalBoulders() {
    const rng = Nt(404);
    const pos = [], nrm = [], idx = [];
    const baseDirs = [
      [0, 1, 0], [0.9, 0.3, 0], [0.6, 0.3, 0.7], [0, 0.3, 0.95], [-0.7, 0.3, 0.65],
      [-0.95, 0.25, 0], [-0.65, 0.3, -0.7], [0, 0.3, -0.95], [0.65, 0.3, -0.7], [0, -1, 0]
    ];
    const tris = [
      [0, 1, 2], [0, 2, 3], [0, 3, 4], [0, 4, 5], [0, 5, 6], [0, 6, 7], [0, 7, 8], [0, 8, 1],
      [9, 2, 1], [9, 3, 2], [9, 4, 3], [9, 5, 4], [9, 6, 5], [9, 7, 6], [9, 8, 7], [9, 1, 8]
    ];
    let placed = 0;
    for (let t = 0; t < 1800 && placed < 420; t++) {
      const x = (rng() - 0.5) * 1750;
      const z = (rng() - 0.5) * 1750;
      const rq = nearestRoad(x, z, rqTmp);
      if (rq.road && rq.dist < 22) continue;
      const y = computeGroundHeight(x, z);
      if (y < SEA_LEVEL - 0.4) continue;
      placed++;
      const sx = 1.6 + rng() * 5.2, sy = 1.0 + rng() * 3.4, sz = 1.6 + rng() * 5.2;
      const rot = rng() * Math.PI * 2, ca = Math.cos(rot), sa = Math.sin(rot);
      const pts = baseDirs.map(([bx, by, bz]) => {
        const j = 0.72 + rng() * 0.56;
        const lx = bx * sx * j, ly = by * sy * j, lz = bz * sz * j;
        return [x + lx * ca - lz * sa, y + ly - sy * 0.25, z + lx * sa + lz * ca];
      });
      for (const [a, b, c] of tris) {
        const p0 = pts[a], p1 = pts[b], p2 = pts[c];
        const ux = p1[0] - p0[0], uy = p1[1] - p0[1], uz = p1[2] - p0[2];
        const vx = p2[0] - p0[0], vy = p2[1] - p0[1], vz = p2[2] - p0[2];
        let fnx = uy * vz - uz * vy, fny = uz * vx - ux * vz, fnz = ux * vy - uy * vx;
        const fl = Math.hypot(fnx, fny, fnz) || 1;
        fnx /= fl; fny /= fl; fnz /= fl;
        const base = pos.length / 3;
        pos.push(...p0, ...p1, ...p2);
        nrm.push(fnx, fny, fnz, fnx, fny, fnz, fnx, fny, fnz);
        idx.push(base, base + 1, base + 2);
      }
    }
    const g = new BufferGeometry();
    g.setAttribute("position", new Float32BufferAttribute(pos, 3));
    g.setAttribute("normal", new Float32BufferAttribute(nrm, 3));
    g.setIndex(idx);
    return g;
  }

  const boulderMat = Ue({
    name: "highwayBoulders",
    uniforms: { uDet: { value: asphaltTex.detail } },
    uniformsGLSL: "uniform sampler2D uDet;",
    surface: `
      void surface(inout Surface s){
        vec4 d = textureLod(uDet, vWP.xz * 0.25, 1.0);
        float n = vnoise(vWP.xz * 0.4 + vWP.y * 0.5);
        s.albedo = mix(vec3(0.08, 0.075, 0.07), vec3(0.19, 0.18, 0.165), n) * (0.75 + 0.45 * d.b);
        s.roughness = 0.86;
      }
    `
  });
  const boulderMesh = new Mesh(buildCoastalBoulders(), boulderMat.main);
  boulderMesh.name = "highwayBoulders";
  boulderMesh.frustumCulled = !1;
  si(boulderMesh, boulderMat, { shadow: !0, probe: !0 });
  engine.addMesh(boulderMesh);

  function buildOceanMesh() {
    const N = 80, SPAN = 3600, HALF = SPAN * 0.5;
    const pos = new Float32Array((N + 1) * (N + 1) * 3);
    const nrm = new Float32Array((N + 1) * (N + 1) * 3);
    let p = 0;
    for (let j = 0; j <= N; j++) {
      const z = -HALF + (j / N) * SPAN;
      for (let i = 0; i <= N; i++) {
        const x = -HALF + (i / N) * SPAN;
        pos[p] = x; pos[p + 1] = SEA_LEVEL; pos[p + 2] = z;
        nrm[p] = 0; nrm[p + 1] = 1; nrm[p + 2] = 0;
        p += 3;
      }
    }
    const idx = new Uint32Array(N * N * 6);
    let k = 0;
    for (let j = 0; j < N; j++) {
      for (let i = 0; i < N; i++) {
        const a = j * (N + 1) + i, b = a + 1, c = a + N + 1, d = c + 1;
        idx[k++] = a; idx[k++] = c; idx[k++] = b;
        idx[k++] = b; idx[k++] = c; idx[k++] = d;
      }
    }
    const g = new BufferGeometry();
    g.setAttribute("position", new BufferAttribute(pos, 3));
    g.setAttribute("normal", new BufferAttribute(nrm, 3));
    g.setIndex(new BufferAttribute(idx, 1));
    return g;
  }

  const oceanMat = Ue({
    name: "highwayOcean",
    blend: !0,
    uniforms: { uSea: { value: SEA_LEVEL }, uProbePos: { value: engine.probe.pos } },
    uniformsGLSL: "uniform float uSea; uniform vec3 uProbePos;",
    vertexDecl: "float groundHeight(vec2 p);",
    varyings: "float vDepth;",
    vertex: "vec3 vertexWorld(vec3 wp, Vertex v, float t){ vDepth = wp.y - groundHeight(wp.xz); return wp; }",
    surface: `
      float oceanWave(vec2 p, float t){
        return vnoise(p * 0.14 + vec2(t * 0.35, t * 0.22)) * 0.65
             + vnoise(p * 0.42 - vec2(t * 0.55, -t * 0.38)) * 0.28
             + vnoise(p * 1.35 + vec2(t * 0.8, t * 0.9)) * 0.12;
      }
      void surface(inout Surface s){
        float depth = max(vDepth, 0.0);
        float dist = distance(vWP, uCam);
        float e = 0.18;
        float h = oceanWave(vWP.xz, uTime);
        vec2 g = vec2(oceanWave(vWP.xz + vec2(e, 0.), uTime) - h, oceanWave(vWP.xz + vec2(0., e), uTime) - h) / e;
        float farCalm = smoothstep(850.0, 35.0, dist);
        vec3 N = normalize(vec3(-g.x * 0.42 * farCalm, 1.0, -g.y * 0.42 * farCalm));
        vec3 V = normalize(uCam - vWP);

        float shallow = smoothstep(4.2, 0.15, depth);
        float foamWave = sin(depth * 5.2 - uTime * 2.2 + h * 3.5) * 0.5 + 0.5;
        float foam = smoothstep(0.75, 0.05, depth) * (0.45 + 0.55 * foamWave);
        vec3 deepCol = vec3(0.006, 0.026, 0.046);
        vec3 shalCol = vec3(0.020, 0.115, 0.125);
        vec3 waterCol = mix(deepCol, shalCol, shallow);
        waterCol = mix(waterCol, vec3(0.62, 0.67, 0.70), foam * 0.88);

        vec3 R = reflect(-V, N);
        R.y = max(R.y, 0.02);
        vec3 skyRefl = envAt(R, 0.25 + dist * 0.003);
        float fr = 0.025 + 0.975 * pow(1.0 - saturate(dot(V, N)), 5.0);
        float sunSpec = ggx(N, V, uSunDir, 0.032) * 1.35;
        s.albedo = waterCol;
        s.normal = N;
        s.roughness = 0.06;
        s.f0 = 0.025;
        s.emissive = skyRefl * fr * 1.15 * (1.0 - foam * 0.8) + uSunCol * sunSpec * (1.0 - foam);
        s.opacity = max(smoothstep(0.0, 0.25, depth), foam);
      }
    `
  });
  const oceanMesh = new Mesh(buildOceanMesh(), oceanMat.main);
  oceanMesh.name = "highwayOcean";
  oceanMesh.frustumCulled = !1;
  oceanMesh.renderOrder = -1;
  si(oceanMesh, oceanMat, { shadow: !1, probe: !1 });
  engine.addMesh(oceanMesh);

  await stepProgress(0.92, "Building 2048m spatial colliders and circuits");

  function createHighwayCollider() {
    const segs = [];
    const CELL = 8;
    const GN = WORLD_SIZE / CELL;
    const grid = Array.from({ length: GN * GN }, () => []);
    const addCapsule = (x0, z0, x1, z1, radius) => {
      const idx = segs.length;
      segs.push(x0, z0, x1, z1, radius);
      const minX = clamp(Math.floor((Math.min(x0, x1) - radius + WORLD_HALF) / CELL), 0, GN - 1);
      const maxX = clamp(Math.floor((Math.max(x0, x1) + radius + WORLD_HALF) / CELL), 0, GN - 1);
      const minZ = clamp(Math.floor((Math.min(z0, z1) - radius + WORLD_HALF) / CELL), 0, GN - 1);
      const maxZ = clamp(Math.floor((Math.max(z0, z1) + radius + WORLD_HALF) / CELL), 0, GN - 1);
      for (let gz = minZ; gz <= maxZ; gz++) {
        for (let gx = minX; gx <= maxX; gx++) grid[gz * GN + gx].push(idx);
      }
    };

    for (const r of roadList) {
      const isBypass = r.id === "canyon";
      for (let i = 0; i < r.n - 1; i += 4) {
        const s = r.s[i];
        const next = Math.min(r.n - 1, i + 4);
        const nx0 = r.tz[i], nz0 = -r.tx[i];
        const nx1 = r.tz[next], nz1 = -r.tx[next];
        if (!isBypass && s > 70 && s < r.length - 70 && distToOtherRoad(r.x[i], r.z[i], r.id) >= 16.5) {
          addCapsule(r.x[i], r.z[i], r.x[next], r.z[next], 0.42);
        }
        for (const side of [-1, 1]) {
          const lat = side * 13.7;
          const gx0 = r.x[i] + nx0 * lat, gz0 = r.z[i] + nz0 * lat;
          const gx1 = r.x[next] + nx1 * lat, gz1 = r.z[next] + nz1 * lat;
          if (distToOtherRoad(gx0, gz0, r.id) < 13.45 || distToOtherRoad(gx1, gz1, r.id) < 13.45) continue;
          addCapsule(gx0, gz0, gx1, gz1, 0.38);
        }
      }
    }

    return {
      collide(x, z, r, out = {}) {
        let bestD = 0, nx = 0, nz = 0;
        const minX = clamp(Math.floor((x - r + WORLD_HALF) / CELL), 0, GN - 1);
        const maxX = clamp(Math.floor((x + r + WORLD_HALF) / CELL), 0, GN - 1);
        const minZ = clamp(Math.floor((z - r + WORLD_HALF) / CELL), 0, GN - 1);
        const maxZ = clamp(Math.floor((z + r + WORLD_HALF) / CELL), 0, GN - 1);
        for (let gz = minZ; gz <= maxZ; gz++) {
          for (let gx = minX; gx <= maxX; gx++) {
            const list = grid[gz * GN + gx];
            for (let k = 0; k < list.length; k++) {
              const s = list[k];
              const x0 = segs[s], z0 = segs[s + 1], x1 = segs[s + 2], z1 = segs[s + 3], cr = segs[s + 4];
              const vx = x1 - x0, vz = z1 - z0;
              const vv = vx * vx + vz * vz;
              const t = vv > 0 ? clamp(((x - x0) * vx + (z - z0) * vz) / vv, 0, 1) : 0;
              const lx = x - x0 - vx * t, lz = z - z0 - vz * t;
              const rad = r + cr;
              const d2 = lx * lx + lz * lz;
              if (d2 >= rad * rad) continue;
              const d = Math.sqrt(d2);
              const depth = rad - d;
              if (depth > bestD) {
                bestD = depth;
                if (d > 1e-6) { nx = lx / d; nz = lz / d; }
                else { nx = 1; nz = 0; }
              }
            }
          }
        }
        if (bestD <= 0) return null;
        out.nx = nx; out.nz = nz; out.depth = bestD; out.type = "rail";
        return out;
      }
    };
  }

  const colliders = createHighwayCollider();

  const routeDefs = [
    { id: "bayshore", name: "Bayshore Expressway", legs: ["bayshore", "harbor"], startAt: [260, 320] },
    { id: "canyon", name: "Canyon & Bridge Loop", legs: ["bayshore", "canyon"], startAt: [260, 200] },
    { id: "harbor", name: "Harbor Drift Circuit", legs: ["harbor", "-canyon"], startAt: [-535, 635] }
  ];

  const routes = routeDefs.map(def => {
    const rx = [], ry = [], rz = [], rtx = [], rtz = [], rw = [], rcurv = [];
    for (const legStr of def.legs) {
      const rev = legStr[0] === "-";
      const b = net.byId[rev ? legStr.slice(1) : legStr];
      const dir = rev ? -1 : 1;
      for (let i = 0; i + 1 < b.n; i++) {
        const k = rev ? b.n - 1 - i : i;
        rx.push(b.x[k]); ry.push(b.y[k]); rz.push(b.z[k]);
        rtx.push(b.tx[k] * dir); rtz.push(b.tz[k] * dir);
        rw.push(b.width[k]); rcurv.push(b.curvature[k] * dir);
      }
    }
    const u = rx.length;
    let bestStart = 0, bestD = 1e18;
    for (let i = 0; i < u; i++) {
      const d = (rx[i] - def.startAt[0]) ** 2 + (rz[i] - def.startAt[1]) ** 2;
      if (d < bestD) { bestD = d; bestStart = i; }
    }
    const rotArr = arr => Float32Array.from({ length: u }, (_, i) => arr[(i + bestStart) % u]);
    const line = {
      n: u,
      x: rotArr(rx), y: rotArr(ry), z: rotArr(rz),
      tx: rotArr(rtx), tz: rotArr(rtz),
      width: rotArr(rw), curvature: rotArr(rcurv),
      s: new Float32Array(u)
    };
    let tot = 0;
    for (let i = 0; i < u; i++) {
      line.s[i] = tot;
      const nxt = (i + 1) % u;
      tot += Math.hypot(line.x[nxt] - line.x[i], line.z[nxt] - line.z[i]);
    }
    line.step = tot / u;
    line.speed = K8(line.curvature, line.step, 1.32, 72);
    const cpCount = Math.max(8, Math.round(tot / 360));
    const checkpoints = [];
    for (let i = 0; i < cpCount; i++) {
      const ci = Math.round((i * u) / cpCount) % u;
      checkpoints.push({
        x: line.x[ci], y: line.y[ci], z: line.z[ci],
        heading: Math.atan2(line.tx[ci], line.tz[ci]),
        width: line.width[ci] + 4,
        s: line.s[ci],
        index: ci
      });
    }
    const lapSeconds = line.speed.reduce((acc, v) => acc + line.step / Math.max(18, v), 0);
    return {
      id: def.id, name: def.name, lengthM: tot,
      climb: Math.max(...line.y) - Math.min(...line.y),
      line, checkpoints,
      start: {
        x: line.x[0] - line.tz[0] * 6.8,
        y: line.y[0],
        z: line.z[0] + line.tx[0] * 6.8,
        heading: Math.atan2(line.tx[0], line.tz[0])
      },
      lapSeconds
    };
  });

  const M_SIZE = 256;
  const roadmap = new Uint8Array(M_SIZE * M_SIZE * 4);
  const groundmap = new Uint8Array(M_SIZE * M_SIZE * 4);
  const extra = new Uint8Array(M_SIZE * M_SIZE * 4);
  for (let mz = 0; mz < M_SIZE; mz++) {
    const z = -WORLD_HALF + ((mz + 0.5) / M_SIZE) * WORLD_SIZE;
    for (let mx = 0; mx < M_SIZE; mx++) {
      const x = -WORLD_HALF + ((mx + 0.5) / M_SIZE) * WORLD_SIZE;
      const idx = (mz * M_SIZE + mx) * 4;
      const r = nearestRoad(x, z, rqTmp);
      const onRoad = r.road && r.dist <= ROAD_HALF_W;
      roadmap[idx] = onRoad ? 255 : 0;
      roadmap[idx + 3] = clamp((r.edge + 8) / 32, 0, 1) * 255;
      groundmap[idx] = onRoad ? 255 : 40;
      groundmap[idx + 1] = onRoad ? 0 : 120;
      extra[idx] = onRoad ? 255 : 0;
      extra[idx + 2] = (!onRoad && terrainAt(x, z) < SEA_LEVEL) ? 255 : 0;
    }
  }

  const layout = {
    size: WORLD_SIZE,
    half: WORLD_HALF,
    heightAt, terrainAt, normalAt, surfaceAt,
    collide: colliders.collide,
    roads: roadList, road: net.byId, nearestRoad, routes,
    lanterns: [],
    masks: { size: M_SIZE, roadmap, groundmap, extra, extraSize: M_SIZE },
    zoneAt: () => "expressway"
  };

  const gates = r6(engine, layout);
  await stepProgress(0.96, "Baking sky and reflections");
  engine.bakeVisibility(new Float32Array(0));

  const startPose = { x: 266.8, z: 260, heading: Math.PI };
  const titlePose = { x: 266.8, z: 10, heading: Math.PI };

  return {
    layout,
    gates,
    home: startPose,
    freeStart: startPose,
    titlePose,
    laneOffset: 6.8,
    medals: Object.fromEntries(routes.map(r => [r.id, dI(r)])),
    update() {},
    setWeather(presetKey) {
      uNightGlow.value = presetKey === "nacht" ? 1.0 : presetKey === "golden" ? 0.55 : (presetKey === "regen" || presetKey === "nebel") ? 0.45 : 0.0;
    },
    setNight(v) {
      uNightGlow.value = Math.max(uNightGlow.value, v);
    },
    collideCamera(target, camPos) {
      const h = heightAt(camPos.x, camPos.z);
      if (camPos.y < h + 0.45) return 0.7;
      return 1;
    },
    creekNear(x, z) {
      const near = clamp(1 - Math.max(0, 220 - x) / 260, 0, 1) * 0.45;
      return { near, x: 340, z };
    },
    forestAt: () => 0.0,
    placeName(x, z) {
      const r = nearestRoad(x, z, rqTmp);
      if (!r.road || r.dist > 28) return null;
      if (r.onBridge) return z > -60 && z < 80 ? "Bayshore Bridge" : "Bayshore Viaduct";
      if (r.road.id === "canyon") return "Canyon Pass";
      if (x < -560) return "Summit Overlook";
      if (z > 620) return "Harbor Curve";
      if (z < -620) return "North Headland";
      return r.road.name;
    }
  };
}
