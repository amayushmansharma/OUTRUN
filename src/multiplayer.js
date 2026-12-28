// OUTRUN — Online Multiplayer Client (Cloudflare Durable Object WebSocket + Hermite/Slerp Interpolation)

const INTERP_DELAY_MS = 90;
const MAX_EXTRAP_MS = 160;
const SEND_MOVE_MS = 66;     // ~15 Hz while moving
const SEND_IDLE_MS = 1500;   // heartbeat when parked
const PING_INTERVAL_MS = 4000;

function slerpQuat(a, b, t, out) {
  let ax = a[0], ay = a[1], az = a[2], aw = a[3];
  let bx = b[0], by = b[1], bz = b[2], bw = b[3];
  let dot = ax * bx + ay * by + az * bz + aw * bw;
  if (dot < 0) {
    dot = -dot;
    bx = -bx; by = -by; bz = -bz; bw = -bw;
  }
  let s0, s1;
  if (dot > 0.9995) {
    s0 = 1 - t;
    s1 = t;
  } else {
    const omega = Math.acos(Math.min(1, Math.max(-1, dot)));
    const sinO = Math.sin(omega);
    s0 = Math.sin((1 - t) * omega) / sinO;
    s1 = Math.sin(t * omega) / sinO;
  }
  const rx = s0 * ax + s1 * bx;
  const ry = s0 * ay + s1 * by;
  const rz = s0 * az + s1 * bz;
  const rw = s0 * aw + s1 * bw;
  const inv = 1 / (Math.hypot(rx, ry, rz, rw) || 1);
  out[0] = rx * inv;
  out[1] = ry * inv;
  out[2] = rz * inv;
  out[3] = rw * inv;
}

function hermite(p0, v0, p1, v1, t, dtSec) {
  const t2 = t * t;
  const t3 = t2 * t;
  const h00 = 2 * t3 - 3 * t2 + 1;
  const h10 = t3 - 2 * t2 + t;
  const h01 = -2 * t3 + 3 * t2;
  const h11 = t3 - t2;
  return h00 * p0 + h10 * dtSec * v0 + h01 * p1 + h11 * dtSec * v1;
}

export function randomRoomCode() {
  const chars = "ABCDEFGHJKLMNPQRSTUVWXYZ23456789";
  let out = "";
  for (let i = 0; i < 4; i++) out += chars[(Math.random() * chars.length) | 0];
  return out;
}

export function buildWsUrl(roomCode, { name, paint, rim, map } = {}) {
  const q = new URLSearchParams({
    name: String(name || "Driver").slice(0, 18),
    paint: String(paint || "indigo"),
    rim: String(rim || "silver"),
    map: map === "highway" ? "highway" : "forest"
  });
  const params = new URLSearchParams(location.search);
  const custom = params.get("ws");
  const isLocalDev = (location.hostname === "localhost" || location.hostname === "127.0.0.1") && location.port !== "8787";
  const base = custom
    ? custom.replace(/\/$/, "")
    : isLocalDev
      ? "wss://outrun.homeric.workers.dev"
      : `${location.protocol === "https:" ? "wss:" : "ws:"}//${location.host}`;
  return `${base}/ws/room/${encodeURIComponent(roomCode.toUpperCase())}?${q.toString()}`;
}

export function createMultiplayerManager({
  onStateChange = () => {},
  onSessionStart = () => {},
  onRaceUpdate = () => {},
  onMapMismatch = () => {},
  onToast = () => {}
} = {}) {
  let ws = null;
  let status = "offline"; // offline | connecting | connected | error
  let roomCode = "";
  let selfId = null;
  let lastError = "";
  let room = null;
  let wantedDisconnect = false;
  let reconnectTimer = 0;
  let pingTimer = 0;
  let reconnectAttempt = 0;
  let lastProfile = { name: "Driver", paint: "indigo", rim: "silver", map: "highway" };

  let rttMs = 0;
  let serverPerfDelta = 0; // serverNowMs ≈ performance.now() + serverPerfDelta
  const pingSamples = [];

  const peers = new Map(); // id -> { meta, snaps: [], renderState }
  let lastSendAt = -SEND_IDLE_MS;
  let lastMoving = false;

  function makeRenderState() {
    return {
      pos: [0, 0, 0],
      quat: [0, 0, 0, 1],
      speed: 0,
      driftAngle: 0,
      braking: false,
      reversing: false,
      nitroActive: false,
      progress: 0,
      spinAccum: 0,
      lastSampleAt: 0,
      wheels: [
        { compression: 0, steer: 0, spin: 0 },
        { compression: 0, steer: 0, spin: 0 },
        { compression: 0, steer: 0, spin: 0 },
        { compression: 0, steer: 0, spin: 0 }
      ]
    };
  }

  function ensurePeer(player) {
    let rec = peers.get(player.id);
    if (!rec) {
      rec = { meta: { ...player }, snaps: [], render: makeRenderState() };
      peers.set(player.id, rec);
    } else {
      Object.assign(rec.meta, player);
    }
    return rec;
  }

  function syncPeersFromRoom(r) {
    if (!r || !Array.isArray(r.players)) return;
    const alive = new Set();
    for (const p of r.players) {
      if (p.id === selfId) continue;
      alive.add(p.id);
      ensurePeer(p);
    }
    for (const id of [...peers.keys()]) {
      if (!alive.has(id)) peers.delete(id);
    }
  }

  function emitState() {
    onStateChange(getSnapshot());
  }

  function getSnapshot() {
    return {
      status,
      roomCode,
      selfId,
      isHost: !!(selfId && room && room.hostId === selfId),
      rttMs,
      lastError,
      room: room ? { ...room, players: room.players ? [...room.players] : [] } : null,
      peers
    };
  }

  function sendJson(obj) {
    if (ws && ws.readyState === 1) {
      ws.send(JSON.stringify(obj));
      return true;
    }
    return false;
  }

  function startPingLoop() {
    clearInterval(pingTimer);
    const sendPing = () => sendJson({ t: "ping", c: Math.round(performance.now()) });
    sendPing();
    pingTimer = setInterval(sendPing, PING_INTERVAL_MS);
  }

  function stopTimers() {
    clearTimeout(reconnectTimer);
    clearInterval(pingTimer);
    reconnectTimer = 0;
    pingTimer = 0;
  }

  function connect(code, profile = {}) {
    const cleanCode = String(code || "").toUpperCase().replace(/[^A-Z0-9_-]/g, "").slice(0, 12);
    if (cleanCode.length < 2) {
      lastError = "Enter a room code (2–12 characters)";
      status = "error";
      emitState();
      return false;
    }

    stopTimers();
    wantedDisconnect = false;
    if (ws) {
      try { ws.onclose = ws.onerror = ws.onmessage = ws.onopen = null; ws.close(); } catch {}
      ws = null;
    }

    peers.clear();
    pingSamples.length = 0;
    roomCode = cleanCode;
    lastProfile = { ...lastProfile, ...profile };
    status = "connecting";
    lastError = "";
    emitState();

    let sock;
    try {
      sock = new WebSocket(buildWsUrl(roomCode, lastProfile));
    } catch (err) {
      status = "error";
      lastError = err?.message || "Connection failed";
      emitState();
      return false;
    }
    ws = sock;

    sock.onopen = () => {
      if (ws !== sock) return;
      reconnectAttempt = 0;
      startPingLoop();
    };

    sock.onmessage = (ev) => {
      if (ws !== sock || typeof ev.data !== "string") return;
      let msg;
      try { msg = JSON.parse(ev.data); } catch { return; }
      if (!msg || typeof msg.t !== "string") return;

      if (msg.t === "pong") {
        const now = performance.now();
        const rtt = Math.max(1, now - Number(msg.c || now));
        const estServer = Number(msg.s) + rtt * 0.5;
        const delta = estServer - now;
        pingSamples.push({ rtt, delta });
        if (pingSamples.length > 7) pingSamples.shift();
        const sorted = [...pingSamples].sort((a, b) => a.rtt - b.rtt);
        const pick = sorted[Math.min(1, Math.floor(sorted.length / 2))];
        rttMs = Math.round(pick.rtt);
        serverPerfDelta = pick.delta;
        return;
      }

      if (msg.t === "welcome") {
        selfId = msg.selfId;
        room = msg.room;
        if (typeof msg.serverNowMs === "number") {
          serverPerfDelta = msg.serverNowMs - performance.now();
        }
        status = "connected";
        syncPeersFromRoom(room);
        emitState();
        if (room?.map && room.map !== lastProfile.map) {
          onMapMismatch(room.map, roomCode);
          return;
        }
        // Late-joiner automatically enters active Free Roam or an upcoming Race countdown
        if (room?.phase === "roam" || room?.phase === "countdown") {
          onSessionStart(room, room.phase === "roam");
        }
        return;
      }

      if (msg.t === "roomState") {
        const prevMap = room?.map;
        room = msg.room;
        syncPeersFromRoom(room);
        emitState();
        if (room?.map && room.map !== lastProfile.map && room.map !== prevMap) {
          onMapMismatch(room.map, roomCode);
        }
        return;
      }

      if (msg.t === "peerJoin") {
        if (msg.player && msg.player.id !== selfId) {
          ensurePeer(msg.player);
          if (room) {
            room.hostId = msg.hostId || room.hostId;
            if (!room.players.some(p => p.id === msg.player.id)) room.players.push(msg.player);
          }
          onToast(`${msg.player.name} joined`);
          emitState();
        }
        return;
      }

      if (msg.t === "peerLeave") {
        const leaving = peers.get(msg.id);
        if (leaving) onToast(`${leaving.meta.name} left`);
        peers.delete(msg.id);
        if (msg.room) {
          room = msg.room;
          syncPeersFromRoom(room);
        } else if (room) {
          room.hostId = msg.hostId || room.hostId;
          room.players = (room.players || []).filter(p => p.id !== msg.id);
        }
        emitState();
        return;
      }

      if (msg.t === "sessionStart") {
        room = msg.room;
        syncPeersFromRoom(room);
        emitState();
        if (room?.map && room.map !== lastProfile.map) {
          onMapMismatch(room.map, roomCode);
          return;
        }
        onSessionStart(room, false);
        return;
      }

      if (msg.t === "raceUpdate") {
        if (room) {
          room.phase = msg.phase || room.phase;
          room.results = msg.results || [];
        }
        onRaceUpdate(room);
        emitState();
        return;
      }

      if (msg.t === "p") {
        if (!msg.id || msg.id === selfId) return;
        let rec = peers.get(msg.id);
        if (!rec) {
          rec = ensurePeer({ id: msg.id, name: `Racer-${msg.id.slice(0, 3)}`, paint: "torii", rim: "silver" });
        }
        rec.meta.progress = msg.prog || 0;
        const tRx = performance.now();
        const snap = {
          tRx,
          pos: msg.pos,
          quat: msg.quat,
          vel: msg.vel,
          spd: msg.spd || 0,
          steer: msg.steer || 0,
          brk: !!msg.brk,
          rev: !!msg.rev,
          nitro: !!msg.nitro,
          drift: msg.drift || 0,
          w: msg.w || [0, 0, 0, 0, 0],
          prog: msg.prog || 0
        };
        rec.snaps.push(snap);
        if (rec.snaps.length > 14) rec.snaps.shift();
      }
    };

    sock.onclose = (ev) => {
      if (ws !== sock) return;
      clearInterval(pingTimer);
      pingTimer = 0;
      if (wantedDisconnect) {
        status = "offline";
        emitState();
        return;
      }
      if (ev.code === 1008 || ev.code === 4000) {
        status = "error";
        lastError = ev.reason || "Disconnected from room";
        emitState();
        return;
      }
      status = "connecting";
      const delay = Math.min(5000, 900 * Math.pow(1.6, reconnectAttempt++));
      emitState();
      reconnectTimer = setTimeout(() => {
        if (!wantedDisconnect && roomCode) connect(roomCode, lastProfile);
      }, delay);
    };

    sock.onerror = () => {
      if (ws !== sock) return;
      lastError = "Unable to reach multiplayer server";
    };

    return true;
  }

  function disconnect() {
    wantedDisconnect = true;
    stopTimers();
    if (ws) {
      try { ws.onclose = ws.onerror = ws.onmessage = ws.onopen = null; ws.close(1000, "left"); } catch {}
      ws = null;
    }
    peers.clear();
    room = null;
    selfId = null;
    roomCode = "";
    status = "offline";
    lastError = "";
    emitState();
  }

  function sendPose(v, progress = 0, force = false) {
    if (status !== "connected" || !ws || ws.readyState !== 1 || !v) return;
    const now = performance.now();
    const moving = Math.abs(v.speed || 0) > 0.25 || !!v.nitroActive || !!v.braking;
    const minInterval = (moving || lastMoving) ? SEND_MOVE_MS : SEND_IDLE_MS;
    if (!force && now - lastSendAt < minInterval) return;
    lastSendAt = now;
    lastMoving = moving;

    const r3 = n => +Number(n || 0).toFixed(3);
    const r4 = n => +Number(n || 0).toFixed(4);
    const wh = v.wheels || [];
    sendJson({
      t: "p",
      pos: [r3(v.pos[0]), r3(v.pos[1]), r3(v.pos[2])],
      quat: [r4(v.quat[0]), r4(v.quat[1]), r4(v.quat[2]), r4(v.quat[3])],
      vel: [r3(v.vel[0]), r3(v.vel[1]), r3(v.vel[2])],
      spd: +Number(v.speed || 0).toFixed(2),
      steer: +Number(wh[0]?.steer || 0).toFixed(3),
      brk: v.braking ? 1 : 0,
      rev: v.reversing ? 1 : 0,
      nitro: v.nitroActive ? 1 : 0,
      drift: +Number(v.driftAngle || 0).toFixed(3),
      w: [
        r3(wh[0]?.compression || 0),
        r3(wh[1]?.compression || 0),
        r3(wh[2]?.compression || 0),
        r3(wh[3]?.compression || 0),
        r3(wh[0]?.spin || 0)
      ],
      prog: +Number(progress || 0).toFixed(4)
    });
  }

  function samplePeers(nowMs, dt) {
    const targetT = nowMs - INTERP_DELAY_MS;
    for (const rec of peers.values()) {
      const snaps = rec.snaps;
      if (!snaps.length) continue;
      const rs = rec.render;

      while (snaps.length > 2 && snaps[1].tRx <= targetT) snaps.shift();

      if (snaps.length >= 2 && targetT >= snaps[0].tRx && targetT <= snaps[1].tRx) {
        const a = snaps[0], b = snaps[1];
        const spanMs = Math.max(1, b.tRx - a.tRx);
        const dtSec = spanMs * 0.001;
        const u = Math.min(1, Math.max(0, (targetT - a.tRx) / spanMs));
        rs.pos[0] = hermite(a.pos[0], a.vel[0], b.pos[0], b.vel[0], u, dtSec);
        rs.pos[1] = hermite(a.pos[1], a.vel[1], b.pos[1], b.vel[1], u, dtSec);
        rs.pos[2] = hermite(a.pos[2], a.vel[2], b.pos[2], b.vel[2], u, dtSec);
        slerpQuat(a.quat, b.quat, u, rs.quat);
        rs.speed = a.spd + (b.spd - a.spd) * u;
        rs.driftAngle = a.drift + (b.drift - a.drift) * u;
        rs.braking = u < 0.5 ? a.brk : b.brk;
        rs.reversing = u < 0.5 ? a.rev : b.rev;
        rs.nitroActive = u < 0.5 ? a.nitro : b.nitro;
        rs.progress = a.prog + (b.prog - a.prog) * u;
        const steer = a.steer + (b.steer - a.steer) * u;
        for (let k = 0; k < 4; k++) {
          rs.wheels[k].compression = a.w[k] + (b.w[k] - a.w[k]) * u;
          rs.wheels[k].steer = k < 2 ? steer : 0;
        }
      } else {
        const latest = snaps[snaps.length - 1];
        const extraSec = Math.min(MAX_EXTRAP_MS, Math.max(0, targetT - latest.tRx)) * 0.001;
        rs.pos[0] = latest.pos[0] + latest.vel[0] * extraSec;
        rs.pos[1] = latest.pos[1] + latest.vel[1] * extraSec;
        rs.pos[2] = latest.pos[2] + latest.vel[2] * extraSec;
        rs.quat[0] = latest.quat[0]; rs.quat[1] = latest.quat[1];
        rs.quat[2] = latest.quat[2]; rs.quat[3] = latest.quat[3];
        rs.speed = latest.spd;
        rs.driftAngle = latest.drift;
        rs.braking = latest.brk;
        rs.reversing = latest.rev;
        rs.nitroActive = latest.nitro;
        rs.progress = latest.prog;
        for (let k = 0; k < 4; k++) {
          rs.wheels[k].compression = latest.w[k];
          rs.wheels[k].steer = k < 2 ? latest.steer : 0;
        }
      }

      rs.spinAccum += (rs.speed / 0.34) * Math.min(0.1, Math.max(0.001, dt));
      for (let k = 0; k < 4; k++) rs.wheels[k].spin = rs.spinAccum;
      rs.lastSampleAt = nowMs;
    }
    return peers;
  }

  return {
    get state() { return getSnapshot(); },
    get active() { return status === "connected" && !!room; },
    get peers() { return peers; },
    serverNowMs: () => performance.now() + serverPerfDelta,
    connect,
    disconnect,
    updateProfile(patch) {
      lastProfile = { ...lastProfile, ...patch };
      sendJson({ t: "profile", name: lastProfile.name, paint: lastProfile.paint, rim: lastProfile.rim });
    },
    setHostConfig(patch) {
      sendJson({ t: "hostConfig", ...patch });
    },
    startSession(opts) {
      sendJson({ t: "startSession", ...opts });
    },
    sendRaceFinish(raceId, timeMs) {
      sendJson({ t: "raceFinish", raceId, timeMs });
    },
    toRoam() {
      sendJson({ t: "toRoam" });
    },
    backLobby() {
      sendJson({ t: "backLobby" });
    },
    sendPose,
    samplePeers
  };
}

export function gridStartPose(baseStart, slot = 0, wide = false) {
  if (!baseStart || !slot) return baseStart;
  const hd = baseStart.heading || 0;
  const fx = Math.sin(hd), fz = Math.cos(hd);
  const rx = -fz, rz = fx;
  const row = Math.floor(slot / 2);
  const side = (slot % 2 === 0 ? -1 : 1) * (wide ? 1.9 : 1.35);
  const back = row * 7.2 + (slot % 2 ? 3.2 : 0);
  return {
    x: baseStart.x - fx * back + rx * side,
    z: baseStart.z - fz * back + rz * side,
    heading: hd
  };
}
