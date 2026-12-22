/* Directional & Drag-to-Move 1-Motor-at-a-Time Continuous-Servo Controller (/control) */
(() => {
  const state = {
    servos: [],
    pose: [90, 90, 90, 90],
    neutrals: [94, 94, 94, 94],
    connected: false,
    lastLogId: 0,
    holdingDir: null,
    dragging: null, // { idx, startX, startY, startAng, activeDir }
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

  function getPower() { return Number($("ctrlPower").value) || 100; }
  function getHold()  { return Number($("ctrlHold").value) || 120; }
  function getMode()  { return $("ctrlMode").value; }
  function isInverted(idx) { return Boolean($(`inv${idx}`) && $(`inv${idx}`).checked); }

  async function sendDirection(dir, idx, modeOverride) {
    const mode = modeOverride || getMode();
    const label = state.servos[idx]?.name?.toUpperCase() || dir.toUpperCase();
    setTag(mode === "hold" ? `GLIDING: ${label}` : `PULSE: ${label} (94\u2192peak\u219294)`);
    const res = await api("/api/direction", {
      json: {
        dir,
        mode,
        hold_ms: getHold(),
        power: getPower(),
        invert: isInverted(idx),
      },
    });
    if (res && Array.isArray(res.pose)) {
      state.pose = res.pose;
      updateReadouts();
      drawCanvas();
    }
    if (res && res.cmd && mode === "step") {
      setTimeout(() => {
        if (!state.holdingDir && !state.dragging) setTag("STOPPED @ 94 (READY)");
      }, 650 + getHold());
    }
  }

  async function releaseHold() {
    state.holdingDir = null;
    document.querySelectorAll(".dir-btn.active-hold").forEach((b) => b.classList.remove("active-hold"));
    setTag("RAMPING -> STOP (94)");
    await api("/api/direction", { json: { dir: "release" } });
    setTimeout(() => {
      if (!state.holdingDir && !state.dragging) setTag("STOPPED @ 94 (READY)");
    }, 350);
  }

  async function freezeMotion() {
    state.holdingDir = null;
    document.querySelectorAll(".dir-btn.active-hold").forEach((b) => b.classList.remove("active-hold"));
    setTag("ALL STOPPED @ 94");
    const res = await api("/api/direction", { json: { dir: "stop" } });
    if (res && Array.isArray(res.pose)) {
      state.pose = res.pose;
      updateReadouts();
      drawCanvas();
    }
  }

  async function killPwm() {
    state.holdingDir = null;
    document.querySelectorAll(".dir-btn.active-hold").forEach((b) => b.classList.remove("active-hold"));
    setTag("E-STOP -> ALL @ 94");
    await api("/api/direction", { json: { dir: "estop" } });
  }

  async function setNeutral(servoIdx, stopVal) {
    const clamped = Math.max(75, Math.min(115, Math.round(stopVal)));
    const payload = servoIdx === null ? { stop_val: clamped } : { servo: servoIdx, stop_val: clamped };
    const res = await api("/api/neutral", { json: payload });
    if (res && Array.isArray(res.neutrals)) {
      state.neutrals = res.neutrals;
      updateNeutralReadouts();
    }
  }

  function updateNeutralReadouts() {
    for (let i = 0; i < 4; i++) {
      const el = $(`nVal${i}`);
      if (el) el.textContent = state.neutrals[i];
      const btn = document.querySelector(`[data-stop="${i}"]`);
      if (btn) btn.textContent = state.neutrals[i];
    }
    const allEl = $("trimAllVal");
    if (allEl) allEl.textContent = state.neutrals[0];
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

    ctx.fillStyle = state.dragging?.idx === 0 ? "#ffffff" : "#00e5ff";
    ctx.beginPath();
    ctx.arc(bx, by, 12, 0, Math.PI * 2);
    ctx.fill();

    ctx.fillStyle = "#8ca2c4";
    ctx.font = "bold 12px Segoe UI, sans-serif";
    ctx.fillText(`\u2190 DRAG BASEMENT LEFT / RIGHT \u2192`, cx - 102, cy + 42);
    ctx.fillStyle = "#00e5ff";
    ctx.fillText(`D12 BASE: ${Math.round(baseDeg)}\u00B0  (STOP ${state.neutrals[0]})`, cx - 80, cy + 60);

    // 2. SIDE KINEMATICS (Shoulder D11 Up/Down, Elbow D10 Fwd/Back, Claw D6)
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

    ctx.strokeStyle = "#ff2bd6";
    ctx.lineWidth = 8;
    ctx.lineCap = "round";
    ctx.beginPath();
    ctx.moveTo(ox, oy);
    ctx.lineTo(j1x, j1y);
    ctx.stroke();

    ctx.strokeStyle = "#ffd400";
    ctx.lineWidth = 7;
    ctx.beginPath();
    ctx.moveTo(j1x, j1y);
    ctx.lineTo(j2x, j2y);
    ctx.stroke();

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

    const dirFromDrag = (idx, p, dg) => {
      if (idx === 0) {
        // Left of dial center (cx=135) -> base_left, right -> base_right
        const dx = p.x - 135;
        if (Math.abs(dx) < 8) return null;
        return dx < 0 ? "base_left" : "base_right";
      }
      if (idx === 1) {
        const dy = p.y - dg.startY;
        if (Math.abs(dy) < 8) return null;
        return dy < 0 ? "shoulder_up" : "shoulder_down";
      }
      if (idx === 2) {
        const dy = p.y - dg.startY;
        if (Math.abs(dy) < 8) return null;
        return dy < 0 ? "elbow_forward" : "elbow_backward";
      }
      const dx = p.x - dg.startX;
      if (Math.abs(dx) < 8) return null;
      return dx > 0 ? "claw_open" : "claw_close";
    };

    cv.addEventListener("pointerdown", (e) => {
      const p = coords(e);
      let bestIdx = -1;
      if (p.x < 255) {
        bestIdx = 0;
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
        activeDir: null,
      };
      if (bestIdx === 0) {
        const d0 = dirFromDrag(0, p, state.dragging);
        if (d0) {
          state.dragging.activeDir = d0;
          sendDirection(d0, 0, "hold");
        }
      }
      setTag(`DRAGGING: ${state.servos[bestIdx].name.toUpperCase()}`);
      drawCanvas();
    });

    cv.addEventListener("pointermove", (e) => {
      const dg = state.dragging;
      if (!dg) return;
      const p = coords(e);
      const s = state.servos[dg.idx];
      const inv = isInverted(dg.idx) ? -1 : 1;

      let rawTarget = dg.startAng;
      if (dg.idx === 0) {
        const rad = Math.atan2(Math.max(4, 185 - p.y), p.x - 135);
        const deg = 180 - (rad * 180) / Math.PI;
        rawTarget = isInverted(0) ? 180 - deg : deg;
      } else if (dg.idx === 3) {
        rawTarget = dg.startAng + (p.x - dg.startX) * 0.35 * inv;
      } else {
        rawTarget = dg.startAng + (p.y - dg.startY) * 0.35 * inv;
      }
      state.pose[dg.idx] = Math.max(s.min, Math.min(s.max, Math.round(rawTarget)));
      updateReadouts();
      drawCanvas();

      const nextDir = dirFromDrag(dg.idx, p, dg);
      if (nextDir && nextDir !== dg.activeDir) {
        dg.activeDir = nextDir;
        sendDirection(nextDir, dg.idx, "hold");
      }
    });

    const endDrag = () => {
      const dg = state.dragging;
      if (!dg) return;
      state.dragging = null;
      drawCanvas();
      if (dg.activeDir) {
        releaseHold();
      } else {
        setTag("STOPPED @ 94 (READY)");
      }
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
      if (s.player && Array.isArray(s.player.neutrals)) {
        state.neutrals = s.player.neutrals;
        updateNeutralReadouts();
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
    if (Array.isArray(cfg.neutrals)) state.neutrals = [...cfg.neutrals];
    $("ctrlPower").value = cfg.pulse_power || 100;
    $("ctrlPowerVal").textContent = `${$("ctrlPower").value}%`;
    $("ctrlHold").value = cfg.hold_ms || 120;
    $("ctrlHoldVal").textContent = `${$("ctrlHold").value} ms`;
    updateReadouts();
    updateNeutralReadouts();
    drawCanvas();
    setupCanvasDrag();
    await refreshPorts();

    $("ctrlPower").addEventListener("input", (e) => {
      $("ctrlPowerVal").textContent = `${e.target.value}%`;
    });
    $("ctrlHold").addEventListener("input", (e) => {
      $("ctrlHoldVal").textContent = `${e.target.value} ms`;
    });

    // Global & per-servo neutral SERVO_STOP (94) calibration trim
    $("trimAllDec").addEventListener("click", () => setNeutral(null, state.neutrals[0] - 1));
    $("trimAllInc").addEventListener("click", () => setNeutral(null, state.neutrals[0] + 1));
    document.querySelectorAll("[data-trim]").forEach((btn) => {
      btn.addEventListener("click", () => {
        const idx = Number(btn.dataset.trim);
        const delta = Number(btn.dataset.delta);
        setNeutral(idx, state.neutrals[idx] + delta);
      });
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

    // Per-motor center STOP (94) buttons
    document.querySelectorAll("[data-stop]").forEach((btn) => {
      btn.addEventListener("click", () => {
        const idx = Number(btn.dataset.stop);
        setTag(`STOPPED ${state.servos[idx]?.name?.toUpperCase() || idx} @ ${state.neutrals[idx]}`);
        api("/api/action", { json: { action: `stop_${idx}` } });
      });
    });

    // Directional D-Pad buttons (Smooth Pulse default, OR Hold-to-Glide + KR)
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
          releaseHold();
        }
      };
      btn.addEventListener("pointerup", release);
      btn.addEventListener("pointercancel", release);
    });

    // Keyboard shortcuts
    const keyMap = {
      ArrowLeft: ["base_left", 0],      KeyA: ["base_left", 0],
      ArrowRight: ["base_right", 0],    KeyD: ["base_right", 0],
      ArrowUp: ["shoulder_up", 1],      KeyW: ["shoulder_up", 1],
      ArrowDown: ["shoulder_down", 1],  KeyS: ["shoulder_down", 1],
      KeyI: ["elbow_forward", 2],       KeyF: ["elbow_forward", 2],
      KeyK: ["elbow_backward", 2],      KeyB: ["elbow_backward", 2],
      KeyO: ["claw_open", 3],           KeyP: ["claw_close", 3], KeyC: ["claw_close", 3],
    };

    window.addEventListener("keydown", (e) => {
      if (e.target.tagName === "INPUT" || e.target.tagName === "SELECT") return;
      if (e.code === "Space") { e.preventDefault(); freezeMotion(); return; }
      if (e.code === "Escape") { e.preventDefault(); killPwm(); return; }
      if (e.repeat) return;
      const hit = keyMap[e.code];
      if (hit) {
        e.preventDefault();
        if (getMode() === "hold") state.holdingDir = hit[0];
        sendDirection(hit[0], hit[1], getMode());
      }
    });

    window.addEventListener("keyup", (e) => {
      const hit = keyMap[e.code];
      if (hit && state.holdingDir === hit[0] && getMode() === "hold") {
        releaseHold();
      }
    });

    setInterval(poll, 180);
    poll();
  }

  window.addEventListener("DOMContentLoaded", init);
})();
