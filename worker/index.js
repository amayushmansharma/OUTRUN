import { DurableObject } from "cloudflare:workers";

const MAX_PLAYERS = 8;
const VALID_MAPS = new Set(["highway", "forest"]);
const VALID_MODES = new Set(["free", "race"]);
const VALID_CONDS = new Set(["sun", "overcast", "golden", "mist", "rain", "moon"]);

function sanitizeText(val, fallback, maxLen = 18) {
  if (typeof val !== "string") return fallback;
  const cleaned = val.replace(/[\r\n\t<>]/g, "").trim().slice(0, maxLen);
  return cleaned || fallback;
}

function isFiniteArray(arr, len) {
  return Array.isArray(arr) && arr.length === len && arr.every(n => typeof n === "number" && Number.isFinite(n));
}

function defaultRouteForMap(map) {
  return map === "highway" ? "bayshore" : "waldrunde";
}

export class OutrunRoom extends DurableObject {
  constructor(ctx, env) {
    super(ctx, env);
    this.room = {
      hostId: null,
      map: "highway",
      mode: "free",
      route: "bayshore",
      cond: "sun",
      phase: "lobby",
      raceId: 0,
      startAtMs: 0,
      slots: {},
      results: []
    };

    ctx.blockConcurrencyWhile(async () => {
      this.ctx.storage.sql.exec(`
        CREATE TABLE IF NOT EXISTS room_kv (
          k TEXT PRIMARY KEY,
          v TEXT NOT NULL
        )
      `);
      const rows = this.ctx.storage.sql.exec("SELECT v FROM room_kv WHERE k = 'state'").toArray();
      if (rows.length > 0) {
        try {
          Object.assign(this.room, JSON.parse(rows[0].v));
        } catch {}
      }
    });
  }

  saveState() {
    this.ctx.storage.sql.exec(
      "INSERT INTO room_kv (k, v) VALUES ('state', ?) ON CONFLICT(k) DO UPDATE SET v = excluded.v",
      JSON.stringify(this.room)
    );
  }

  getPeers() {
    const list = [];
    for (const ws of this.ctx.getWebSockets()) {
      const meta = ws.deserializeAttachment();
      if (meta && meta.id) list.push({ ws, meta });
    }
    return list;
  }

  reconcileHost(peers) {
    const aliveIds = new Set(peers.map(p => p.meta.id));
    if (this.room.hostId && aliveIds.has(this.room.hostId)) return false;
    if (peers.length === 0) {
      this.room.hostId = null;
      this.room.phase = "lobby";
      this.room.slots = {};
      this.room.results = [];
      return true;
    }
    peers.sort((a, b) => (a.meta.joinedAt || 0) - (b.meta.joinedAt || 0));
    this.room.hostId = peers[0].meta.id;
    return true;
  }

  roomPayload(peers) {
    return {
      t: "roomState",
      room: {
        ...this.room,
        players: peers.map(({ meta }) => ({
          id: meta.id,
          name: meta.name,
          paint: meta.paint,
          rim: meta.rim,
          progress: meta.progress || 0
        }))
      }
    };
  }

  sendJson(ws, payload) {
    try {
      ws.send(JSON.stringify(payload));
    } catch {}
  }

  broadcast(payload, exceptWs = null) {
    const raw = JSON.stringify(payload);
    for (const ws of this.ctx.getWebSockets()) {
      if (ws === exceptWs) continue;
      try {
        ws.send(raw);
      } catch {}
    }
  }

  async fetch(request) {
    if (request.headers.get("Upgrade") !== "websocket") {
      return new Response("Expected WebSocket upgrade", { status: 426 });
    }

    const existing = this.getPeers();
    if (existing.length >= MAX_PLAYERS) {
      return new Response("Room is full", { status: 409 });
    }

    const url = new URL(request.url);
    const reqMap = VALID_MAPS.has(url.searchParams.get("map")) ? url.searchParams.get("map") : null;
    const isCreator = existing.length === 0;
    const id = crypto.randomUUID().slice(0, 8);
    const meta = {
      id,
      name: sanitizeText(url.searchParams.get("name"), `Driver-${id.slice(0, 3).toUpperCase()}`),
      paint: sanitizeText(url.searchParams.get("paint"), "indigo", 24),
      rim: sanitizeText(url.searchParams.get("rim"), "silver", 24),
      joinedAt: Date.now(),
      progress: 0
    };

    if (isCreator) {
      const m = reqMap || "highway";
      this.room.hostId = id;
      this.room.map = m;
      this.room.mode = "free";
      this.room.route = defaultRouteForMap(m);
      this.room.cond = "sun";
      this.room.phase = "lobby";
      this.room.slots = { [id]: 0 };
      this.room.results = [];
      this.saveState();
    } else if (!this.room.hostId) {
      this.room.hostId = id;
      this.saveState();
    }

    const pair = new WebSocketPair();
    const [client, server] = Object.values(pair);

    this.ctx.acceptWebSocket(server, [id]);
    server.serializeAttachment(meta);

    const peers = this.getPeers();
    this.sendJson(server, {
      t: "welcome",
      selfId: id,
      serverNowMs: Date.now(),
      room: this.roomPayload(peers).room
    });

    this.broadcast({
      t: "peerJoin",
      player: { id: meta.id, name: meta.name, paint: meta.paint, rim: meta.rim, progress: 0 },
      hostId: this.room.hostId
    }, server);

    return new Response(null, { status: 101, webSocket: client });
  }

  async webSocketMessage(ws, raw) {
    if (typeof raw !== "string" || raw.length > 2048) return;
    let msg;
    try {
      msg = JSON.parse(raw);
    } catch {
      return;
    }
    if (!msg || typeof msg.t !== "string") return;

    const meta = ws.deserializeAttachment();
    if (!meta || !meta.id) return;

    if (msg.t === "ping") {
      this.sendJson(ws, { t: "pong", c: Number(msg.c) || 0, s: Date.now() });
      return;
    }

    if (msg.t === "p") {
      if (!isFiniteArray(msg.pos, 3) || !isFiniteArray(msg.quat, 4) || !isFiniteArray(msg.vel, 3)) return;
      const spd = typeof msg.spd === "number" && Number.isFinite(msg.spd) ? msg.spd : 0;
      const prog = typeof msg.prog === "number" && Number.isFinite(msg.prog) ? Math.max(0, Math.min(1, msg.prog)) : 0;
      if (Math.abs(prog - (meta.progress || 0)) > 0.01) {
        meta.progress = prog;
        ws.serializeAttachment(meta);
      }
      this.broadcast({
        t: "p",
        id: meta.id,
        ts: Date.now(),
        pos: msg.pos,
        quat: msg.quat,
        vel: msg.vel,
        spd,
        steer: typeof msg.steer === "number" && Number.isFinite(msg.steer) ? msg.steer : 0,
        brk: msg.brk ? 1 : 0,
        rev: msg.rev ? 1 : 0,
        nitro: msg.nitro ? 1 : 0,
        drift: typeof msg.drift === "number" && Number.isFinite(msg.drift) ? msg.drift : 0,
        w: isFiniteArray(msg.w, 5) ? msg.w : [0, 0, 0, 0, 0],
        prog
      }, ws);
      return;
    }

    if (msg.t === "profile") {
      meta.name = sanitizeText(msg.name, meta.name);
      meta.paint = sanitizeText(msg.paint, meta.paint, 24);
      meta.rim = sanitizeText(msg.rim, meta.rim, 24);
      ws.serializeAttachment(meta);
      this.broadcast(this.roomPayload(this.getPeers()));
      return;
    }

    const isHost = meta.id === this.room.hostId;
    if (!isHost && (msg.t === "hostConfig" || msg.t === "startSession" || msg.t === "toRoam" || msg.t === "backLobby")) {
      return;
    }

    if (msg.t === "hostConfig") {
      if (VALID_MAPS.has(msg.map) && msg.map !== this.room.map) {
        this.room.map = msg.map;
        this.room.route = defaultRouteForMap(msg.map);
      }
      if (VALID_MODES.has(msg.mode)) this.room.mode = msg.mode;
      if (typeof msg.route === "string" && /^[a-z0-9_-]{2,24}$/i.test(msg.route)) {
        this.room.route = msg.route;
      }
      if (VALID_CONDS.has(msg.cond)) this.room.cond = msg.cond;
      this.saveState();
      this.broadcast(this.roomPayload(this.getPeers()));
      return;
    }

    if (msg.t === "startSession") {
      const peers = this.getPeers();
      if (VALID_MAPS.has(msg.map) && msg.map !== this.room.map) {
        this.room.map = msg.map;
        this.room.route = defaultRouteForMap(msg.map);
      }
      if (VALID_MODES.has(msg.mode)) this.room.mode = msg.mode;
      if (typeof msg.route === "string" && /^[a-z0-9_-]{2,24}$/i.test(msg.route)) {
        this.room.route = msg.route;
      }
      if (VALID_CONDS.has(msg.cond)) this.room.cond = msg.cond;

      peers.sort((a, b) => (a.meta.joinedAt || 0) - (b.meta.joinedAt || 0));
      const slots = {};
      peers.forEach(({ ws: pws, meta: pm }, idx) => {
        slots[pm.id] = idx;
        pm.progress = 0;
        pws.serializeAttachment(pm);
      });

      this.room.raceId = (this.room.raceId || 0) + 1;
      this.room.slots = slots;
      this.room.results = [];
      this.room.phase = this.room.mode === "race" ? "countdown" : "roam";
      this.room.startAtMs = Date.now() + (this.room.mode === "race" ? 3600 : 250);
      this.saveState();

      this.broadcast({
        t: "sessionStart",
        room: this.roomPayload(peers).room
      });
      return;
    }

    if (msg.t === "raceFinish") {
      if (this.room.mode !== "race") return;
      const rid = Number(msg.raceId);
      if (rid && rid !== this.room.raceId) return;
      if (Date.now() < this.room.startAtMs) return;
      const reportedMs = typeof msg.timeMs === "number" && Number.isFinite(msg.timeMs) ? Math.max(1000, msg.timeMs) : Math.max(1000, Date.now() - this.room.startAtMs);
      const serverElapsed = Math.max(1000, Date.now() - this.room.startAtMs);
      // Accept client stopwatch when close to server elapsed clock so finish matches HUD display
      const timeMs = Math.abs(reportedMs - serverElapsed) < 6000 ? reportedMs : serverElapsed;
      if (!this.room.results.some(r => r.id === meta.id)) {
        this.room.results.push({ id: meta.id, name: meta.name, paint: meta.paint, timeMs, raceId: this.room.raceId });
        this.room.results.sort((a, b) => a.timeMs - b.timeMs);
        meta.progress = 1;
        ws.serializeAttachment(meta);
        const peers = this.getPeers();
        if (this.room.results.length >= peers.length) {
          this.room.phase = "finished";
        }
        this.saveState();
        this.broadcast({ t: "raceUpdate", phase: this.room.phase, raceId: this.room.raceId, results: this.room.results });
      }
      return;
    }

    if (msg.t === "toRoam" || msg.t === "backLobby") {
      this.room.mode = "free";
      this.room.phase = msg.t === "toRoam" ? "roam" : "lobby";
      this.room.results = [];
      this.saveState();
      this.broadcast(this.roomPayload(this.getPeers()));
    }
  }

  handleDisconnect(ws) {
    const meta = ws.deserializeAttachment();
    try { ws.close(1000, "closed"); } catch {}
    const remaining = this.getPeers().filter(p => p.ws !== ws);
    const hostChanged = this.reconcileHost(remaining);
    if (remaining.length === 0 || hostChanged) this.saveState();
    this.broadcast({
      t: "peerLeave",
      id: meta?.id || null,
      hostId: this.room.hostId,
      room: this.roomPayload(remaining).room
    }, ws);
  }

  async webSocketClose(ws) {
    this.handleDisconnect(ws);
  }

  async webSocketError(ws) {
    this.handleDisconnect(ws);
  }
}

export default {
  async fetch(request, env) {
    const url = new URL(request.url);
    if (url.pathname === "/api/health") {
      return Response.json({ ok: true, maps: ["highway", "forest"], maxPlayers: MAX_PLAYERS });
    }
    const match = url.pathname.match(/^\/ws\/room\/([a-zA-Z0-9_-]{2,16})$/);
    if (match) {
      const code = match[1].toUpperCase();
      const stub = env.ROOMS.getByName(code);
      return stub.fetch(request);
    }
    if (url.pathname.startsWith("/assets/") || /\.[a-z0-9]+$/i.test(url.pathname)) {
      return new Response("Not found", { status: 404, headers: { "content-type": "text/plain" } });
    }
    return env.ASSETS.fetch(new URL("/index.html", url));
  }
};
