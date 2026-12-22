/* Directional & Drag-to-Move 1-Motor-at-a-Time Controller (/control) */
(() => {
  const state = {
    servos: [],
    pose: [90, 90, 90, 105],
    connected: false,
    lastLogId: 0,
    holdingDir: null,
    dragging: null, // { idx, startX, startY, startAng, lastSent }
    handles: {},
  };

  const $ = (id) => document.getElementById(id);

  async function api(path, opts = {}) {
    const init = { ...opts };
    if (init.json !== undefined) {
      init.method = init.method || "POST";
      init.headers = { "Content-Type": "application/json" };
      init.body = JSON.stringify(init.json);
      delete init.json;
    }
    const res = await fetch(path, init);
    return res.json();
  }

  function appendLog(entry) {
    const view = $("logView");
    const div = document.createElement("div");
    div.className = `log-line ${entry.level || "info"}`;
    div.textContent = `[${entry.ts}] ${entry.text}`;
    view.appendChild(div);
    while (view.children.length > 120) view.removeChild(view.firstChild);
    view.scrollTop = view.scrollHeight;
  }

  function setTag(text) {
    $("activeJointTag").textContent = text;
  }

  function getSpeed() { return Number($("ctrlSpeed").value) || 6; }
  function getStep()  { return Number($("ctrlStep").value) || 6; }
  function getMode()  { return $("ctrlMode").value; }
  function isInverted(idx) { return Boolean($(`inv${idx}`) && $(`inv${idx}`).checked); }

  async function sendDirection(dir, idx, modeOverride) {
    const mode = modeOverride || getMode();
    setTag(`MOVING: ${state.servos[idx]?.name?.toUpperCase() || dir.toUpperCase()}`);
    const res = await api("/api/direction", {
      json: {
        dir,
        mode,
        step: getStep(),
        speed: getSpeed(),
        invert: isInverted(idx),
      },
    });
    if (res && Array.isArray(res.pose)) {
      state.pose = res.pose;
      updateReadouts();
      drawCanvas();
    }
  }

  async function freezeMotion() {
    state.holdingDir = null;
    document.querySelectorAll(".dir-btn.active-hold").forEach((b) => b.classList.remove("active-hold"));
    setTag("STOPPED (1-MOTOR LOCK)");
    const res = await api("/api/direction", { json: { dir: "hold_stop" } });
    if (res && Array.isArray(res.pose)) {
      state.pose = res.pose;
      updateReadouts();
      drawCanvas();
    }
  }

  async function killPwm() {
    state.holdingDir = null;
    setTag("E-STOP (PWM CUT)");
    await api("/api/direction", { json: { dir: "estop" } });
  }

  function updateReadouts() {
    for (let i = 0; i < 4; i++) {
      const el = $(`ang${i}`);
      if (el) el.textContent = `${Math.round(state.pose[i])}\u00B0`;
    }
  }

  // --------------------------------------------------- Interactive Canvas
  function drawCanvas() {
    const cv = $("dragCanvas");
    const ctx = cv.getContext("2d");
    const W = cv.width, H = cv.height;
    ctx.clearRect(0, 0, W, H);

    // Grid
    ctx.strokeStyle = "#111e38";
    ctx.lineWidth = 1;
    for (let x = 0; x < W; x += 35) { ctx.beginPath(); ctx.moveTo(x, 0); ctx.lineTo(x, H); ctx.stroke(); }
    for (let y = 0; y < H; y += 35) { ctx.beginPath(); ctx.moveTo(0, y); ctx.lineTo(W, y); ctx.stroke(); }

    const [baseDeg, shDeg, elDeg, clawDeg] = state.pose;

    // 1. BASEMENT TOP-VIEW (Left <-> Right Circular Motion)
    const cx = 135, cy = 185, r = 82;
    const bMin = state.servos[0]?.min ?? 55;
    const bMax = state.servos[0]?.max ?? 125;

    // Safe sector arc (top semicircle: 180 deg + angle in canvas coords)
    ctx.strokeStyle = "#244373";
    ctx.lineWidth = 8;
    ctx.beginPath();
    ctx.arc(cx, cy, r, Math.PI + (bMin * Math.PI) / 180, Math.PI + (bMax * Math.PI) / 180, false);
    ctx.stroke();

    const baseRad = Math.PI - (baseDeg * Math.PI) / 180;
    const bx = cx + r * Math.cos(baseRad);
    const by = cy - r * Math.sin(baseRad);

    ctx.strokeStyle = "#00e5ff";
    ctx.lineWidth = 5;
    ctx.beginPath();
    ctx.moveTo(cx, cy);
    ctx.lineTo(bx, by);
    ctx.stroke();

    // Draggable Base Handle
    ctx.fillStyle = state.dragging?.idx === 0 ? "#ffffff" : "#00e5ff";
    ctx.beginPath();
    ctx.arc(bx, by, 12, 0, Math.PI * 2);
    ctx.fill();

    ctx.fillStyle = "#8ca2c4";
    ctx.font = "bold 12px Segoe UI, sans-serif";
    ctx.fillText(`\u2190 DRAG BASEMENT LEFT / RIGHT \u2192`, cx - 102, cy + 42);
    ctx.fillStyle = "#00e5ff";
    ctx.fillText(`D12 BASE: ${Math.round(baseDeg)}\u00B0  [${bMin}\u00B0..${bMax}\u00B0]`, cx - 80, cy + 60);

    // 2. SIDE KINEMATICS (Shoulder D11 Up/Down, Elbow D10 Up/Down, Claw D6)
    const ox = 395, oy = 265;
    const L1 = 96, L2 = 86;

    ctx.fillStyle = "#1a2a4a";
    ctx.fillRect(ox - 40, oy, 80, 18);
    ctx.strokeStyle = "#00e5ff";
    ctx.lineWidth = 2;
    ctx.strokeRect(ox - 40, oy, 80, 18);

    const a1 = ((180 - shDeg) * Math.PI) / 180;
    const j1x = ox + L1 * Math.cos(a1);
    const j1y = oy - L1 * Math.sin(a1);

    const a2 = a1 - ((elDeg - 90) * Math.PI) / 180;
    const j2x = j1x + L2 * Math.cos(a2);
    const j2y = j1y - L2 * Math.sin(a2);

    // Shoulder link
    ctx.strokeStyle = "#ff2bd6";
    ctx.lineWidth = 8;
    ctx.lineCap = "round";
    ctx.beginPath();
    ctx.moveTo(ox, oy);
    ctx.lineTo(j1x, j1y);
    ctx.stroke();

    // Elbow link
    ctx.strokeStyle = "#ffd400";
    ctx.lineWidth = 7;
    ctx.beginPath();
    ctx.moveTo(j1x, j1y);
    ctx.lineTo(j2x, j2y);
    ctx.stroke();

    // Claw jaws
    const cMin = state.servos[3]?.min ?? 60;
    const cMax = state.servos[3]?.max ?? 110;
    const cNorm = Math.max(0, Math.min(1, (clawDeg - cMin) / Math.max(1, cMax - cMin)));
    const spread = 0.12 + cNorm * 0.50;
    const jawLen = 32;
    const tipX = j2x + jawLen * Math.cos(a2);
    const tipY = j2y - jawLen * Math.sin(a2);

    ctx.strokeStyle = "#39ff88";
    ctx.lineWidth = 4.5;
    [a2 + spread, a2 - spread].forEach((ang) => {
      ctx.beginPath();
      ctx.moveTo(j2x, j2y);
      ctx.lineTo(j2x + jawLen * Math.cos(ang), j2y - jawLen * Math.sin(ang));
      ctx.stroke();
    });

    // Draggable joint handles
    const drawHandle = (x, y, col, active, label) => {
      ctx.fillStyle = active ? "#ffffff" : col;
      ctx.beginPath();
      ctx.arc(x, y, active ? 13 : 10, 0, Math.PI * 2);
      ctx.fill();
      ctx.strokeStyle = "#060b16";
      ctx.lineWidth = 2;
      ctx.stroke();
      ctx.fillStyle = col;
      ctx.font = "bold 11px Segoe UI, sans-serif";
      ctx.fillText(label, x + 14, y + 4);
    };

    drawHandle(j1x, j1y, "#ff2bd6", state.dragging?.idx === 1, `D11 SHOULDER ${Math.round(shDeg)}\u00B0 (\u2195)`);
    drawHandle(j2x, j2y, "#ffd400", state.dragging?.idx === 2, `D10 ELBOW ${Math.round(elDeg)}\u00B0 (\u2195)`);
    drawHandle(tipX, tipY, "#39ff88", state.dragging?.idx === 3, `D6 CLAW ${Math.round(clawDeg)}\u00B0`);

    state.handles = {
      0: { x: bx, y: by },
      1: { x: j1x, y: j1y },
      2: { x: j2x, y: j2y },
      3: { x: tipX, y: tipY },
    };

    ctx.fillStyle = "#8ca2c4";
    ctx.font = "12px Segoe UI, sans-serif";
    ctx.fillText(
      `SIDE KINEMATICS  |  SHOULDER:${Math.round(shDeg)}\u00B0   ELBOW:${Math.round(elDeg)}\u00B0   CLAW:${Math.round(clawDeg)}\u00B0`,
      265,
      24
    );
  }

  function setupCanvasDrag() {
    const cv = $("dragCanvas");
    const coords = (e) => {
      const r = cv.getBoundingClientRect();
      return {
        x: ((e.clientX - r.left) / r.width) * cv.width,
        y: ((e.clientY - r.top) / r.height) * cv.height,
      };
    };

    const baseAngleFromPoint = (p) => {
      // Point anywhere on left-side Basement dial (cx=135, cy=185) -> circular angle 55..125 deg
      const rad = Math.atan2(Math.max(4, 185 - p.y), p.x - 135);
      const deg = 180 - (rad * 180) / Math.PI;
      return isInverted(0) ? 180 - deg : deg;
    };

    cv.addEventListener("pointerdown", (e) => {
      const p = coords(e);
      let bestIdx = -1;
      if (p.x < 255) {
        bestIdx = 0; // Entire left side controls Basement circular Left/Right!
      } else {
        let bestDist = 56;
        [1, 2, 3].forEach((idx) => {
          const h = state.handles[idx];
          if (!h) return;
          const d = Math.hypot(p.x - h.x, p.y - h.y);
          if (d < bestDist) { bestDist = d; bestIdx = idx; }
        });
      }
      if (bestIdx < 0) return;

      cv.setPointerCapture(e.pointerId);
      state.dragging = {
        idx: bestIdx,
        startX: p.x,
        startY: p.y,
        startAng: state.pose[bestIdx],
        lastSentAt: 0,
        lastSentVal: Math.round(state.pose[bestIdx]),
      };
      if (bestIdx === 0) {
        const s0 = state.servos[0];
        const t0 = Math.max(s0.min, Math.min(s0.max, Math.round(baseAngleFromPoint(p))));
        state.pose[0] = t0;
        state.dragging.lastTarget = t0;
        state.dragging.lastSentVal = t0;
        state.dragging.lastSentAt = Date.now();
        updateReadouts();
        api("/api/servo", { json: { servo: 0, angle: t0, speed: getSpeed() } });
      }
      setTag(`DRAGGING: ${state.servos[bestIdx].name.toUpperCase()} ONLY`);
      drawCanvas();
    });

    cv.addEventListener("pointermove", (e) => {
      if (!state.dragging) return;
      const p = coords(e);
      const dg = state.dragging;
      const s = state.servos[dg.idx];
      const inv = isInverted(dg.idx) ? -1 : 1;

      let rawTarget;
      if (dg.idx === 0) {
        rawTarget = baseAngleFromPoint(p);
      } else if (dg.idx === 3) {
        rawTarget = dg.startAng + (p.x - dg.startX) * 0.35 * inv;
      } else {
        rawTarget = dg.startAng + (p.y - dg.startY) * 0.35 * inv;
      }

      const target = Math.max(s.min, Math.min(s.max, Math.round(rawTarget)));
      dg.lastTarget = target;
      state.pose[dg.idx] = target;
      updateReadouts();
      drawCanvas();

      const now = Date.now();
      if (target !== dg.lastSentVal && now - dg.lastSentAt >= 100) {
        dg.lastSentVal = target;
        dg.lastSentAt = now;
        api("/api/servo", { json: { servo: dg.idx, angle: target, speed: getSpeed() } });
      }
    });

    const endDrag = () => {
      if (!state.dragging) return;
      const dg = state.dragging;
      state.dragging = null;
      drawCanvas();
      if (dg.lastTarget !== undefined && dg.lastTarget !== dg.lastSentVal) {
        api("/api/servo", { json: { servo: dg.idx, angle: dg.lastTarget, speed: getSpeed() } });
      }
      setTag(`GLIDING: ${state.servos[dg.idx].name.toUpperCase()} -> ${state.pose[dg.idx]}\u00B0`);
    };
    cv.addEventListener("pointerup", endDrag);
    cv.addEventListener("pointercancel", endDrag);
  }

  // --------------------------------------------------- Ports & Status Poll
  async function refreshPorts() {
    const data = await api("/api/ports");
    const sel = $("portSelect");
    sel.innerHTML = "";
    (data.ports || []).forEach((p) => {
      const opt = document.createElement("option");
      opt.value = p.device;
      opt.textContent = `${p.device} - ${p.description}`;
      sel.appendChild(opt);
    });
    if (data.current) sel.value = data.current;
  }

  function updateLink(link) {
    state.connected = link.connected;
    const pill = $("connPill");
    if (!link.connected) {
      pill.className = "pill sim";
      pill.textContent = "SIMULATION";
      $("btnConnect").textContent = "Connect";
    } else {
      pill.className = link.transport === "wifi" ? "pill wifi" : "pill serial";
      pill.textContent = `LIVE ${link.port.replace("tcp://", "")}`;
      $("btnConnect").textContent = "Disconnect";
    }
    $("statTx").textContent = link.tx;
    $("statOk").textContent = link.ok;
    $("statErr").textContent = link.err;
  }

  async function poll() {
    try {
      const s = await api(`/api/status?since=${state.lastLogId}`);
      updateLink(s.link);
      if (!state.dragging && !state.holdingDir && Array.isArray(s.pose)) {
        state.pose = s.pose;
        updateReadouts();
        drawCanvas();
      }
      (s.logs || []).forEach((e) => {
        state.lastLogId = Math.max(state.lastLogId, e.id);
        appendLog(e);
      });
    } catch (_) {}
  }

  async function init() {
    const cfg = await api("/api/config");
    state.servos = cfg.servos;
    state.pose = [...cfg.home];
    $("ctrlSpeed").value = cfg.manual_speed;
    $("ctrlSpeedVal").textContent = `${cfg.manual_speed} \u00B0/s`;
    updateReadouts();
    drawCanvas();
    setupCanvasDrag();
    await refreshPorts();

    $("ctrlSpeed").addEventListener("input", (e) => {
      $("ctrlSpeedVal").textContent = `${e.target.value} \u00B0/s`;
    });

    $("btnConnect").addEventListener("click", async () => {
      if (state.connected) {
        const r = await api("/api/disconnect", { method: "POST" });
        updateLink(r.link);
      } else {
        const r = await api("/api/connect", { json: { port: $("portSelect").value } });
        updateLink(r.link);
      }
    });

    $("btnEStop").addEventListener("click", killPwm);
    $("btnKillAll").addEventListener("click", killPwm);
    $("btnFreezeAll").addEventListener("click", freezeMotion);
    $("btnHomeAll").addEventListener("click", () => api("/api/direction", { json: { dir: "home" } }));

    // Per-motor center buttons
    document.querySelectorAll("[data-home]").forEach((btn) => {
      btn.addEventListener("click", () => {
        const idx = Number(btn.dataset.home);
        const h = state.servos[idx].home;
        state.pose[idx] = h;
        updateReadouts();
        drawCanvas();
        api("/api/servo", { json: { servo: idx, angle: h, speed: getSpeed() } });
      });
    });

    // Directional D-Pad buttons (Hold-to-Glide OR Tap-Step)
    document.querySelectorAll(".dir-btn").forEach((btn) => {
      const dir = btn.dataset.dir;
      const idx = Number(btn.dataset.idx);

      btn.addEventListener("pointerdown", (e) => {
        e.preventDefault();
        btn.setPointerCapture(e.pointerId);
        if (getMode() === "hold") {
          state.holdingDir = dir;
          btn.classList.add("active-hold");
          sendDirection(dir, idx, "hold");
        } else {
          sendDirection(dir, idx, "step");
        }
      });

      const release = () => {
        if (state.holdingDir === dir) {
          freezeMotion();
        }
      };
      btn.addEventListener("pointerup", release);
      btn.addEventListener("pointercancel", release);
    });

    // Keyboard shortcuts (Hold key to glide slowly, release key to freeze!)
    const keyMap = {
      ArrowLeft: ["base_left", 0],    KeyA: ["base_left", 0],
      ArrowRight: ["base_right", 0],  KeyD: ["base_right", 0],
      ArrowUp: ["shoulder_up", 1],    KeyW: ["shoulder_up", 1],
      ArrowDown: ["shoulder_down", 1],KeyS: ["shoulder_down", 1],
      KeyI: ["elbow_up", 2],          KeyK: ["elbow_down", 2],
      KeyO: ["claw_open", 3],         KeyP: ["claw_close", 3],
    };

    window.addEventListener("keydown", (e) => {
      if (e.target.tagName === "INPUT" || e.target.tagName === "SELECT") return;
      if (e.code === "Space") { e.preventDefault(); freezeMotion(); return; }
      if (e.code === "Escape") { e.preventDefault(); killPwm(); return; }
      if (e.repeat) return;
      const hit = keyMap[e.code];
      if (hit) {
        e.preventDefault();
        state.holdingDir = hit[0];
        sendDirection(hit[0], hit[1], getMode());
      }
    });

    window.addEventListener("keyup", (e) => {
      const hit = keyMap[e.code];
      if (hit && state.holdingDir === hit[0] && getMode() === "hold") {
        freezeMotion();
      }
    });

    setInterval(poll, 180);
    poll();
  }

  window.addEventListener("DOMContentLoaded", init);
})();
