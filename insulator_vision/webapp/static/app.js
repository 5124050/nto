(() => {
  "use strict";

  const canvas = document.getElementById("map");
  const ctx = canvas.getContext("2d");
  const tbody = document.querySelector("#tbl tbody");
  const counter = document.getElementById("counter");
  const statusEl = document.getElementById("status");
  const modeEl = document.getElementById("mode");
  const hintEl = document.getElementById("hint");
  const pylonsEl = document.getElementById("pylons");

  const btnStart = document.getElementById("btn-start");
  const btnStop = document.getElementById("btn-stop");
  const btnKill = document.getElementById("btn-kill");

  const STATUS_CLASS = { idle: "idle", running: "running", stopped: "stopped", killed: "killed" };
  const STATUS_TEXT = { idle: "ожидание", running: "выполняется", stopped: "остановлено", killed: "аварийный стоп" };
  const COLORS = { ok: "#2e2e2e", wear: "#8a4b1f", defect: "#c62828", unknown: "#3a4652" };

  let state = { pylons: [], insulators: [], mission: { state: "idle" }, mode: "—", map: null };
  let dpr = 1;

  /* ------------------------------------------------------------------ */
  function resize() {
    dpr = window.devicePixelRatio || 1;
    const r = canvas.getBoundingClientRect();
    canvas.width = Math.max(1, Math.floor(r.width * dpr));
    canvas.height = Math.max(1, Math.floor(r.height * dpr));
    draw();
  }
  window.addEventListener("resize", resize);

  /* ------------------------------------------------------------------ */
  function keyByPylon() {
    const byPylon = new Map();
    for (const ins of state.insulators) {
      if (!byPylon.has(ins.pylon_id)) byPylon.set(ins.pylon_id, new Map());
      byPylon.get(ins.pylon_id).set(ins.number, ins);
    }
    return byPylon;
  }

  function bounds() {
    const pts = [];
    for (const p of state.pylons) if (p.x != null) pts.push([p.x, p.y]);
    if (state.map) {
      const m = state.map;
      const w = m.width * m.resolution, h = m.height * m.resolution;
      pts.push([m.origin[0], m.origin[1]], [m.origin[0] + w, m.origin[1] + h]);
    }
    if (!pts.length) return { x0: -2, y0: -2, x1: 2, y1: 2 };
    let x0 = Infinity, y0 = Infinity, x1 = -Infinity, y1 = -Infinity;
    for (const [x, y] of pts) {
      x0 = Math.min(x0, x); y0 = Math.min(y0, y);
      x1 = Math.max(x1, x); y1 = Math.max(y1, y);
    }
    const pad = Math.max(1.2, 0.18 * Math.max(x1 - x0, y1 - y0));
    return { x0: x0 - pad, y0: y0 - pad, x1: x1 + pad, y1: y1 + pad };
  }

  function draw() {
    const W = canvas.width / dpr, H = canvas.height / dpr;
    ctx.setTransform(dpr, 0, 0, dpr, 0, 0);
    ctx.clearRect(0, 0, W, H);

    const b = bounds();
    const sx = W / Math.max(1e-6, b.x1 - b.x0);
    const sy = H / Math.max(1e-6, b.y1 - b.y0);
    const s = Math.min(sx, sy);
    const ox = (W - (b.x1 - b.x0) * s) / 2;
    const oy = (H - (b.y1 - b.y0) * s) / 2;
    const X = (x) => ox + (x - b.x0) * s;
    const Y = (y) => H - oy - (y - b.y0) * s;

    const step = niceStep((b.x1 - b.x0) / 8);
    ctx.strokeStyle = "#1d252e";
    ctx.lineWidth = 1;
    ctx.font = "11px Segoe UI, sans-serif";
    ctx.fillStyle = "#5d6b78";
    for (let gx = Math.ceil(b.x0 / step) * step; gx <= b.x1; gx += step) {
      ctx.beginPath(); ctx.moveTo(X(gx), 0); ctx.lineTo(X(gx), H); ctx.stroke();
      ctx.fillText(gx.toFixed(1), X(gx) + 3, H - 6);
    }
    for (let gy = Math.ceil(b.y0 / step) * step; gy <= b.y1; gy += step) {
      ctx.beginPath(); ctx.moveTo(0, Y(gy)); ctx.lineTo(W, Y(gy)); ctx.stroke();
      ctx.fillText(gy.toFixed(1), 4, Y(gy) - 4);
    }

    if (state.map) {
      const m = state.map;
      const w = m.width * m.resolution, h = m.height * m.resolution;
      ctx.fillStyle = "rgba(90,150,220,.06)";
      ctx.strokeStyle = "rgba(90,150,220,.35)";
      ctx.fillRect(X(m.origin[0]), Y(m.origin[1] + h), w * s, h * s);
      ctx.strokeRect(X(m.origin[0]), Y(m.origin[1] + h), w * s, h * s);
    }

    const line = state.pylons.filter((p) => p.x != null).slice().sort((a, b2) => a.x - b2.x);
    if (line.length >= 2) {
      for (let i = 0; i < line.length - 1; i++) {
        const a = line[i], c = line[i + 1];
        const dx = c.x - a.x, dy = c.y - a.y;
        const len = Math.hypot(dx, dy) || 1;
        const nx = -dy / len, ny = dx / len;
        for (const off of [-0.6, -0.2, 0.2, 0.6]) {
          ctx.beginPath();
          ctx.moveTo(X(a.x + nx * off), Y(a.y + ny * off));
          ctx.lineTo(X(c.x + nx * off), Y(c.y + ny * off));
          ctx.strokeStyle = "rgba(150,170,190,.35)";
          ctx.lineWidth = 1.4;
          ctx.stroke();
        }
      }
    }

    const byPylon = keyByPylon();
    const R = 8;
    for (const p of state.pylons) {
      if (p.x == null) continue;
      const px = X(p.x), py = Y(p.y);
      ctx.fillStyle = "#39485a";
      ctx.strokeStyle = "#5d7085";
      ctx.lineWidth = 1.5;
      ctx.beginPath();
      ctx.rect(px - 7, py - 7, 14, 14);
      ctx.fill(); ctx.stroke();

      ctx.fillStyle = "#9fb0c0";
      ctx.font = "12px Segoe UI, sans-serif";
      ctx.fillText(p.pylon_id, px + 12, py + 4);

      const found = byPylon.get(p.pylon_id) || new Map();
      const slots = [
        { n: 1, dx: 14, dy: -14 }, { n: 2, dx: -14, dy: -14 },
        { n: 3, dx: -14, dy: 14 }, { n: 4, dx: 14, dy: 14 },
      ];
      for (const sl of slots) {
        const rec = found.get(sl.n);
        const status = rec ? rec.status : "unknown";
        const cx = px + sl.dx, cy = py + sl.dy;
        ctx.beginPath();
        ctx.arc(cx, cy, R, 0, Math.PI * 2);
        ctx.fillStyle = COLORS[status] || COLORS.unknown;
        ctx.fill();
        ctx.strokeStyle = status === "unknown" ? "#4a5a6a" : "rgba(255,255,255,.55)";
        ctx.lineWidth = 1.2;
        ctx.stroke();
        ctx.fillStyle = status === "unknown" ? "#7d8b98" : "#fff";
        ctx.font = "bold 11px Segoe UI, sans-serif";
        ctx.textAlign = "center";
        ctx.textBaseline = "middle";
        ctx.fillText(String(sl.n), cx, cy + 0.5);
        ctx.textAlign = "start";
        ctx.textBaseline = "alphabetic";
      }
    }

    ctx.strokeStyle = "#35c07f";
    ctx.lineWidth = 1.2;
    ctx.beginPath();
    ctx.moveTo(X(0) - 7, Y(0)); ctx.lineTo(X(0) + 7, Y(0));
    ctx.moveTo(X(0), Y(0) - 7); ctx.lineTo(X(0), Y(0) + 7);
    ctx.stroke();
  }

  function niceStep(raw) {
    const p = Math.pow(10, Math.floor(Math.log10(raw || 1)));
    const v = raw / p;
    return (v < 1.5 ? 1 : v < 3.5 ? 2 : v < 7.5 ? 5 : 10) * p;
  }

  /* ------------------------------------------------------------------ */
  function renderTable() {
    const rows = state.insulators.slice().sort((a, b) => {
      const ax = a.x == null ? 0 : a.x, bx = b.x == null ? 0 : b.x;
      return ax - bx || a.number - b.number;
    });
    tbody.innerHTML = rows.map((r) => `
      <tr>
        <td>${esc(r.pylon_id)}</td>
        <td>${r.x == null ? "—" : r.x.toFixed(2)}</td>
        <td>${r.y == null ? "—" : r.y.toFixed(2)}</td>
        <td>${r.number}</td>
        <td><i class="swatch" style="background:${COLORS[r.status] || COLORS.unknown}"></i> ${r.color}</td>
        <td><span class="tag ${r.status}">${r.status}</span></td>
        <td>${r.confidence == null ? "—" : Number(r.confidence).toFixed(2)}</td>
      </tr>`).join("");
    counter.textContent = `${rows.length} / ${Math.max(12, state.pylons.length * 4)}`;

    pylonsEl.innerHTML = state.pylons.map((p) => `
      <li><b>${esc(p.pylon_id)}</b> · ${p.x == null ? "—" : p.x.toFixed(2)}, ${p.y == null ? "—" : p.y.toFixed(2)}
        · <span class="${p.numbering === "front" ? "front" : "back"}">${p.numbering}</span></li>`).join("");
  }

  function esc(s) {
    return String(s == null ? "" : s).replace(/[&<>"]/g, (c) => ({ "&": "&amp;", "<": "&lt;", ">": "&gt;", '"': "&quot;" }[c]));
  }

  /* ------------------------------------------------------------------ */
  function apply(data) {
    state = data;
    const ms = (data.mission && data.mission.state) || "idle";
    statusEl.textContent = STATUS_TEXT[ms] || ms;
    statusEl.className = "badge " + (STATUS_CLASS[ms] || "idle");
    modeEl.textContent = data.mode;

    const running = ms === "running";
    btnStart.disabled = running;
    btnStop.disabled = !running;
    btnKill.disabled = !running;

    hintEl.textContent = state.pylons.length
      ? `${state.pylons.length} опор · ${state.insulators.length} изоляторов`
      : "Ожидание данных миссии";

    renderTable();
    draw();
  }

  async function command(cmd) {
    try {
      const r = await fetch("/api/mission", {
        method: "POST",
        headers: { "Content-Type": "application/json" },
        body: JSON.stringify({ command: cmd }),
      });
      if (!r.ok) throw new Error(await r.text());
      poll();
    } catch (e) {
      hintEl.textContent = " : " + e.message;
    }
  }

  btnStart.addEventListener("click", () => command("start"));
  btnStop.addEventListener("click", () => command("stop"));
  btnKill.addEventListener("click", () => command("kill"));

  async function poll() {
    try {
      const r = await fetch("/api/state", { cache: "no-store" });
      if (r.ok) apply(await r.json());
    } catch (_) { /* */ }
  }

  function connect() {
    if (!window.EventSource) { setInterval(poll, 800); return; }
    const es = new EventSource("/api/stream");
    es.onmessage = (ev) => {
      try { apply(JSON.parse(ev.data)); } catch (_) {}
    };
    es.onerror = () => {
      es.close();
      setTimeout(connect, 1500);
    };
  }

  resize();
  poll();
  connect();
})();
