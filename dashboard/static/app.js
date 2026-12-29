/* NeuroArm 4-DOF Beast Dashboard frontend (aligned with integrated STM32 HAL main.c) */
(() => {
  const state = {
    servos: [],
    modes: [],
    pose: [70, 100, 130, 45],
    jawStop: 90,
    jawMode: 0,
    connected: false,
    transport: "sim",
    lastLogId: 0,
    channelsPreview: [],
    motion: null,
    mappings: [],
    dataset: null,
    player: { state: "stopped", t: 0, duration: 0, speed: 0.5, loop: true },
    draggingSlider: -1,
    canvasDrag: null,
    armHandles: {},
    lastManualAt: [0, 0, 0, 0],
    scrubbing: false,
  };

  const $ = (id) => document.getElementById(id);

  async function api(path, opts = {}) {
    const init = { ...opts };
    if (init.json !== undefined) {
      init.method = init.method || "POST";
      init.headers = { "Content-Type": "application/json", ...(init.headers || {}) };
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
    while (view.children.length > 200) view.removeChild(view.firstChild);
    view.scrollTop = view.scrollHeight;
  }

  function getManualSpeed() {
    return Number($("manualSpeed").value) || 55;
  }

  // --------------------------------------------------------- Motor Deck UI
  function buildServoCards() {
    const wrap = $("servoCards");
    wrap.innerHTML = "";
    state.servos.forEach((s, idx) => {
      const card = document.createElement("div");
      card.className = "servo-card";
      card.style.borderLeftColor = s.color;

      if (idx === 3) {
        // Dedicated reliable Claw / Jaw card (Open O / Stop 90 / Close K)
        card.innerHTML = `
          <div class="servo-top">
            <div>
              <span class="servo-title" style="color:${s.color}">${s.name}</span>
              <span class="servo-pin">${s.pin} &bull; STOP: <b id="sJawStop">${state.jawStop}</b></span>
            </div>
            <span class="servo-readout" id="sRead3">${s.home >= 95 ? "OPEN" : "CLOSED"}</span>
          </div>
          <div class="servo-controls">
            <input id="sRange3" type="range" min="${s.min}" max="${s.max}" value="${s.home}" style="accent-color:${s.color}">
            <input id="sNum3" type="number" min="${s.min}" max="${s.max}" value="${s.home}">
          </div>
          <div class="servo-btns">
            <button type="button" class="btn accent" id="sOpen3">&#9664;&#9654; OPEN (O)</button>
            <button type="button" class="btn accent" id="sClose3">&#9654;&#9664; CLOSE (K)</button>
            <button type="button" class="btn danger" id="sStop3">&#9632; Stop (${state.jawStop})</button>
          </div>
        `;
        wrap.appendChild(card);

        const range = card.querySelector("#sRange3");
        const num = card.querySelector("#sNum3");

        const actuateClaw = async (open) => {
          state.lastManualAt[3] = Date.now();
          const deg = open ? 135 : 45;
          state.pose[3] = deg;
          range.value = deg;
          num.value = deg;
          $("sRead3").textContent = open ? "OPEN" : "CLOSED";
          drawArm();
          await api("/api/action", { json: { action: open ? "claw_open" : "claw_close" } });
        };

        card.querySelector("#sOpen3").addEventListener("click", () => actuateClaw(true));
        card.querySelector("#sClose3").addEventListener("click", () => actuateClaw(false));
        card.querySelector("#sStop3").addEventListener("click", () => {
          state.lastManualAt[3] = Date.now();
          api("/api/action", { json: { action: "stop_3" } });
        });
        range.addEventListener("change", (e) => {
          const val = Number(e.target.value);
          if (state.jawMode === 1) {
            state.lastManualAt[3] = Date.now();
            state.pose[3] = val;
            num.value = val;
            $("sRead3").textContent = `${val}\u00B0`;
            drawArm();
            api("/api/servo", { json: { servo: 3, angle: val, speed: getManualSpeed() } });
          } else {
            actuateClaw(val >= 90);
          }
        });
        num.addEventListener("change", (e) => {
          const val = Math.max(s.min, Math.min(s.max, Number(e.target.value) || s.home));
          range.value = val;
          range.dispatchEvent(new Event("change"));
        });
        return;
      }

      // Positional joints: 0 = Base (Left=+15 / Right=-15), 1 = Shoulder (Up=-10 / Down=+10), 2 = Elbow (Up=-10 / Down=+10)
      const negBtnLbl = idx === 0 ? "\u27F2 Left (+15\u00B0)" : "\u25B2 Up (-10\u00B0)";
      const posBtnLbl = idx === 0 ? "Right (-15\u00B0) \u27F3" : "\u25BC Down (+10\u00B0)";
      const negDir = idx === 0 ? "base_left" : idx === 1 ? "shoulder_up" : "elbow_up";
      const posDir = idx === 0 ? "base_right" : idx === 1 ? "shoulder_down" : "elbow_down";
      const stepDeg = idx === 0 ? 15 : 10;
      const homeLbl = idx === 0 ? `Center (${s.home}\u00B0)` : `Return (${s.home}\u00B0)`;

      card.innerHTML = `
        <div class="servo-top">
          <div>
            <span class="servo-title" style="color:${s.color}">${s.name}</span>
            <span class="servo-pin">${s.pin} &bull; [${s.min}&deg;..${s.max}&deg;]</span>
          </div>
          <span class="servo-readout" id="sRead${idx}">${s.home}&deg;</span>
        </div>
        <div class="servo-controls">
          <input id="sRange${idx}" type="range" min="${s.min}" max="${s.max}" value="${s.home}" style="accent-color:${s.color}">
          <input id="sNum${idx}" type="number" min="${s.min}" max="${s.max}" value="${s.home}">
        </div>
        <div class="servo-btns">
          <button type="button" class="btn" id="sNeg${idx}">${negBtnLbl}</button>
          <button type="button" class="btn" id="sHome${idx}">${homeLbl}</button>
          <button type="button" class="btn" id="sPos${idx}">${posBtnLbl}</button>
          <button type="button" class="btn danger" id="sStop${idx}">&#9632; Stop</button>
        </div>
      `;
      wrap.appendChild(card);

      const range = card.querySelector(`#sRange${idx}`);
      const num = card.querySelector(`#sNum${idx}`);
      let timer = null;

      const sendAngle = (val, immediate = false) => {
        const clamped = Math.max(s.min, Math.min(s.max, Math.round(Number(val) || s.home)));
        state.lastManualAt[idx] = Date.now();
        state.pose[idx] = clamped;
        range.value = clamped;
        num.value = clamped;
        $(`sRead${idx}`).textContent = `${clamped}\u00B0`;
        drawArm();
        clearTimeout(timer);
        const fire = () =>
          api("/api/servo", {
            json: { servo: idx, angle: clamped, speed: getManualSpeed() },
          });
        if (immediate) fire();
        else timer = setTimeout(fire, 90);
      };

      const sendStepDir = async (dirName) => {
        state.lastManualAt[idx] = Date.now();
        const res = await api("/api/direction", {
          json: {
            dir: dirName,
            mode: "step",
            step: stepDeg,
            speed: getManualSpeed(),
          },
        });
        if (res && Array.isArray(res.pose)) {
          state.pose = res.pose;
          const v = Math.round(state.pose[idx]);
          range.value = v;
          num.value = v;
          $(`sRead${idx}`).textContent = `${v}\u00B0`;
          drawArm();
        }
      };

      range.addEventListener("pointerdown", () => { state.draggingSlider = idx; });
      window.addEventListener("pointerup", () => { state.draggingSlider = -1; });
      range.addEventListener("input", (e) => sendAngle(e.target.value, false));
      range.addEventListener("change", (e) => sendAngle(e.target.value, true));
      num.addEventListener("change", (e) => sendAngle(e.target.value, true));

      card.querySelector(`#sNeg${idx}`).addEventListener("click", () => sendStepDir(negDir));
      card.querySelector(`#sPos${idx}`).addEventListener("click", () => sendStepDir(posDir));
      card.querySelector(`#sHome${idx}`).addEventListener("click", () => sendAngle(s.home, true));
      card.querySelector(`#sStop${idx}`).addEventListener("click", () => {
        clearTimeout(timer);
        state.lastManualAt[idx] = Date.now();
        api("/api/action", { json: { action: `stop_${idx}` } });
      });
    });
  }

  function syncServoReadouts() {
    const now = Date.now();
    state.servos.forEach((s, idx) => {
      if (state.draggingSlider === idx) return;
      if (now - (state.lastManualAt[idx] || 0) < 750) return;
      const v = Math.round(state.pose[idx] ?? s.home);
      const r = $(`sRange${idx}`);
      const n = $(`sNum${idx}`);
      const rd = $(`sRead${idx}`);
      if (r) r.value = v;
      if (n && document.activeElement !== n) n.value = v;
      if (rd) {
        if (idx === 3 && state.jawMode === 0) {
          rd.textContent = v >= 95 ? "OPEN" : "CLOSED";
        } else {
          rd.textContent = `${v}\u00B0`;
        }
      }
    });
  }

  // --------------------------------------------------------- Ports & Link
  async function refreshPorts() {
    const data = await api("/api/ports");
    const sel = $("portSelect");
    const prev = sel.value;
    sel.innerHTML = "";
    (data.ports || []).forEach((p) => {
      const opt = document.createElement("option");
      opt.value = p.device;
      const badge = p.stm32 ? "[STM32 USB] " : p.bluetooth ? "[ESP32 BT] " : p.kind === "wifi" ? "[ESP32 Wi-Fi] " : "";
      opt.textContent = `${badge}${p.device} - ${p.description}`;
      sel.appendChild(opt);
    });
    if (data.current) sel.value = data.current;
    else if (prev) sel.value = prev;
  }

  function updateLinkBadge(link) {
    state.connected = link.connected;
    state.transport = link.transport || "sim";
    const pill = $("connPill");
    if (!link.connected) {
      pill.className = "pill sim";
      pill.textContent = "SIMULATION";
      $("btnConnect").textContent = "Connect";
    } else if (link.transport === "wifi") {
      pill.className = "pill wifi";
      pill.textContent = `WIFI ${link.port.replace("tcp://", "")}`;
      $("btnConnect").textContent = "Disconnect";
    } else {
      pill.className = "pill serial";
      pill.textContent = `LIVE ${link.port}`;
      $("btnConnect").textContent = "Disconnect";
    }
    $("statTx").textContent = link.tx;
    $("statOk").textContent = link.ok;
    $("statErr").textContent = link.err;
  }

  // --------------------------------------------------------- Signal Mapper
  function renderMapper() {
    const body = $("mapBody");
    body.innerHTML = "";
    if (!state.dataset) return;
    const chans = state.dataset.channels || [];

    state.servos.forEach((s, j) => {
      const m = state.mappings[j] || {
        channel: 0,
        mode: "raw",
        min: s.signal_min ?? s.min,
        max: s.signal_max ?? s.max,
        invert: false,
        binary: j === 3,
      };
      const tr = document.createElement("tr");
      const chOpts = chans.map((c, i) => `<option value="${i}" ${i === m.channel ? "selected" : ""}>${i}: ${c}</option>`).join("");
      const modeOpts = state.modes.map((md) => `<option value="${md}" ${md === m.mode ? "selected" : ""}>${md}</option>`).join("");
      tr.innerHTML = `
        <td style="color:${s.color};font-weight:700">${s.name}</td>
        <td><select data-k="channel" data-j="${j}">${chOpts}</select></td>
        <td><select data-k="mode" data-j="${j}">${modeOpts}</select></td>
        <td><input type="number" data-k="min" data-j="${j}" min="${s.min}" max="${s.max}" value="${m.min}"></td>
        <td><input type="number" data-k="max" data-j="${j}" min="${s.min}" max="${s.max}" value="${m.max}"></td>
        <td><input type="checkbox" data-k="invert" data-j="${j}" ${m.invert ? "checked" : ""}></td>
        <td><input type="checkbox" data-k="binary" data-j="${j}" ${m.binary ? "checked" : ""}></td>
      `;
      body.appendChild(tr);
    });
  }

  function collectMappings() {
    const out = state.servos.map((s, j) => ({
      channel: 0,
      mode: "raw",
      min: s.signal_min ?? s.min,
      max: s.signal_max ?? s.max,
      invert: false,
      binary: j === 3,
      ...(state.mappings[j] || {}),
    }));
    $("mapBody").querySelectorAll("[data-j]").forEach((el) => {
      const j = Number(el.dataset.j);
      const k = el.dataset.k;
      if (el.type === "checkbox") out[j][k] = el.checked;
      else if (k === "channel" || k === "min" || k === "max") out[j][k] = Number(el.value);
      else out[j][k] = el.value;
    });
    return out;
  }

  function applyDatasetPayload(res) {
    if (!res || !res.ok) {
      alert((res && res.error) || "Failed to extract file");
      return;
    }
    state.dataset = res.dataset;
    if (res.channels_preview) state.channelsPreview = res.channels_preview;
    state.mappings = res.mappings || [];
    state.motion = res.motion || null;
    if (res.player) state.player = res.player;

    $("inpFs").value = res.dataset.fs || 250;
    if (res.smoothing !== undefined) {
      $("inpSmooth").value = res.smoothing;
      $("smoothVal").textContent = Number(res.smoothing).toFixed(2);
    }

    const d = res.dataset;
    $("datasetMeta").innerHTML =
      `Loaded <b>${d.name}</b> &bull; Type: <b>${d.kind.toUpperCase()}</b> &bull; ` +
      `Channels: <b>${d.n_channels}</b> &bull; Samples: <b>${d.samples.toLocaleString()}</b> &bull; ` +
      `Rate: <b>${d.fs} Hz</b> &bull; Duration: <b>${d.duration}s</b>`;

    renderMapper();
    drawRawScope();
    drawMotionScope();
  }

  async function uploadFile(file) {
    if (!file) return;
    $("datasetMeta").innerHTML = `Extracting <b>${file.name}</b> (${(file.size / 1024).toFixed(1)} KB)...`;
    const fd = new FormData();
    fd.append("file", file);
    fd.append("autoplay", $("chkAutoplay").checked ? "true" : "false");
    const res = await api("/api/upload", { method: "POST", body: fd });
    applyDatasetPayload(res);
  }

  // --------------------------------------------------------- Canvas Visuals
  function drawArm() {
    const cv = $("armCanvas");
    const ctx = cv.getContext("2d");
    const W = cv.width, H = cv.height;
    ctx.clearRect(0, 0, W, H);

    ctx.strokeStyle = "#13203a";
    ctx.lineWidth = 1;
    for (let x = 0; x < W; x += 35) { ctx.beginPath(); ctx.moveTo(x, 0); ctx.lineTo(x, H); ctx.stroke(); }
    for (let y = 0; y < H; y += 35) { ctx.beginPath(); ctx.moveTo(0, y); ctx.lineTo(W, y); ctx.stroke(); }

    const [baseDeg, shDeg, elDeg, clawDeg] = state.pose;

    // 1) Left side: Base Rotation Radar (170 = Left, 70 = Center/Up, 0 = Right)
    const cx = 115, cy = 152, r = 70;
    ctx.strokeStyle = "#243b66";
    ctx.lineWidth = 3;
    ctx.beginPath();
    ctx.arc(cx, cy, r, Math.PI, 0, false);
    ctx.stroke();

    // Map baseDeg (0=Right -> 0 rad, 70=Center -> PI/2, 170=Left -> PI)
    const baseVisRad = baseDeg <= 70
      ? (baseDeg / 70.0) * (Math.PI / 2)
      : (Math.PI / 2) + ((baseDeg - 70.0) / 100.0) * (Math.PI / 2);
    const bx = cx + r * Math.cos(baseVisRad);
    const by = cy - r * Math.sin(baseVisRad);

    ctx.strokeStyle = "#00e5ff";
    ctx.lineWidth = 4.5;
    ctx.beginPath();
    ctx.moveTo(cx, cy);
    ctx.lineTo(bx, by);
    ctx.stroke();

    ctx.fillStyle = "#00e5ff";
    ctx.beginPath();
    ctx.arc(bx, by, 7, 0, Math.PI * 2);
    ctx.fill();

    ctx.fillStyle = "#8ca2c4";
    ctx.font = "11px Segoe UI, sans-serif";
    ctx.fillText(`BASE D6: ${Math.round(baseDeg)}\u00B0 (L:170 C:70 R:0)`, cx - 82, cy + 32);

    // 2) Right side: Side-view 2-link kinematic arm (Shoulder 90=Up .. 150=Down, Elbow 120=Up .. 170=Straight)
    const ox = 345, oy = 228;
    const L1 = 84, L2 = 74;

    ctx.fillStyle = "#1d2d4e";
    ctx.fillRect(ox - 34, oy, 68, 16);
    ctx.strokeStyle = "#00e5ff";
    ctx.strokeRect(ox - 34, oy, 68, 16);

    // Shoulder: 90 deg = near vertical (82 deg from +X), 150 deg = forward/low (22 deg from +X)
    const shNorm = Math.max(0, Math.min(1, (shDeg - 90) / 60));
    const a1 = ((82 - shNorm * 60) * Math.PI) / 180;
    const j1x = ox + L1 * Math.cos(a1);
    const j1y = oy - L1 * Math.sin(a1);

    // Elbow: 120 deg = bent upward (+35 deg), 170 deg = straight in line with upper arm (0 deg)
    const elNorm = Math.max(0, Math.min(1, (elDeg - 120) / 50));
    const a2 = a1 + ((35 * (1 - elNorm) - 10 * elNorm) * Math.PI) / 180;
    const j2x = j1x + L2 * Math.cos(a2);
    const j2y = j1y - L2 * Math.sin(a2);

    ctx.strokeStyle = "#ff2bd6";
    ctx.lineWidth = 7;
    ctx.lineCap = "round";
    ctx.beginPath();
    ctx.moveTo(ox, oy);
    ctx.lineTo(j1x, j1y);
    ctx.stroke();

    ctx.strokeStyle = "#ffd400";
    ctx.lineWidth = 6;
    ctx.beginPath();
    ctx.moveTo(j1x, j1y);
    ctx.lineTo(j2x, j2y);
    ctx.stroke();

    const cNorm = Math.max(0, Math.min(1, (clawDeg - 45) / 90));
    const spread = 0.09 + cNorm * 0.50;
    const jawLen = 26;
    ctx.strokeStyle = "#39ff88";
    ctx.lineWidth = 4;
    [a2 + spread, a2 - spread].forEach((ang) => {
      ctx.beginPath();
      ctx.moveTo(j2x, j2y);
      ctx.lineTo(j2x + jawLen * Math.cos(ang), j2y - jawLen * Math.sin(ang));
      ctx.stroke();
    });

    [[bx, by, "#00e5ff"], [j1x, j1y, "#ff2bd6"], [j2x, j2y, "#ffd400"]].forEach(([x, y, col]) => {
      ctx.fillStyle = col;
      ctx.beginPath();
      ctx.arc(x, y, 8, 0, Math.PI * 2);
      ctx.fill();
    });

    const tipX = j2x + jawLen * Math.cos(a2);
    const tipY = j2y - jawLen * Math.sin(a2);
    state.armHandles = {
      0: { x: bx, y: by, cx, cy },
      1: { x: j1x, y: j1y },
      2: { x: j2x, y: j2y },
      3: { x: tipX, y: tipY },
    };

    ctx.fillStyle = "#8ca2c4";
    ctx.fillText(
      `SH D5:${Math.round(shDeg)}\u00B0  |  EL D9:${Math.round(elDeg)}\u00B0  |  CLAW D10:${clawDeg >= 95 ? "OPEN" : "CLOSED"}`,
      220,
      24
    );
  }

  function setupArmCanvasDrag() {
    const cv = $("armCanvas");
    const coords = (e) => {
      const r = cv.getBoundingClientRect();
      return {
        x: ((e.clientX - r.left) / r.width) * cv.width,
        y: ((e.clientY - r.top) / r.height) * cv.height,
      };
    };

    const baseAngleFromPoint = (p) => {
      const h0 = state.armHandles[0] || { cx: 115, cy: 152 };
      const rad = Math.atan2(Math.max(4, h0.cy - p.y), p.x - h0.cx);
      // rad=0 -> 0 deg (Right), rad=PI/2 -> 70 deg (Center), rad=PI -> 170 deg (Left)
      if (rad <= Math.PI / 2) {
        return (rad / (Math.PI / 2)) * 70.0;
      }
      return 70.0 + ((rad - Math.PI / 2) / (Math.PI / 2)) * 100.0;
    };

    const applyCanvasAngle = (idx, rawDeg, forceSend) => {
      const s = state.servos[idx];
      if (!s) return;
      const target = Math.max(s.min, Math.min(s.max, Math.round(rawDeg)));
      state.pose[idx] = target;
      state.lastManualAt[idx] = Date.now();
      const r = $(`sRange${idx}`), n = $(`sNum${idx}`), rd = $(`sRead${idx}`);
      if (r) r.value = target;
      if (n) n.value = target;
      if (rd) rd.textContent = idx === 3 && state.jawMode === 0 ? (target >= 95 ? "OPEN" : "CLOSED") : `${target}\u00B0`;
      drawArm();

      const dg = state.canvasDrag;
      const now = Date.now();
      if (forceSend || (dg && target !== dg.lastSent && now - dg.lastSentAt >= 180)) {
        if (dg) { dg.lastSent = target; dg.lastSentAt = now; }
        if (idx === 3 && state.jawMode === 0) {
          if (forceSend) {
            api("/api/action", { json: { action: target >= 95 ? "claw_open" : "claw_close" } });
          }
        } else {
          api("/api/servo", { json: { servo: idx, angle: target, speed: getManualSpeed() } });
        }
      }
    };

    cv.addEventListener("pointerdown", (e) => {
      const p = coords(e);
      let idx = -1;
      if (p.x < 220) {
        idx = 0;
      } else {
        let bestDist = 55;
        [1, 2, 3].forEach((k) => {
          const h = state.armHandles[k];
          if (!h) return;
          const d = Math.hypot(p.x - h.x, p.y - h.y);
          if (d < bestDist) { bestDist = d; idx = k; }
        });
      }
      if (idx < 0) return;
      cv.setPointerCapture(e.pointerId);
      state.canvasDrag = {
        idx,
        startX: p.x,
        startY: p.y,
        startAng: state.pose[idx],
        lastSent: Math.round(state.pose[idx]),
        lastSentAt: 0,
      };
      if (idx === 0) {
        applyCanvasAngle(0, baseAngleFromPoint(p), true);
      }
    });

    cv.addEventListener("pointermove", (e) => {
      const dg = state.canvasDrag;
      if (!dg) return;
      const p = coords(e);
      if (dg.idx === 0) {
        applyCanvasAngle(0, baseAngleFromPoint(p), false);
      } else if (dg.idx === 3) {
        applyCanvasAngle(3, dg.startAng + (p.x - dg.startX) * 0.6, false);
      } else {
        applyCanvasAngle(dg.idx, dg.startAng + (p.y - dg.startY) * 0.45, false);
      }
    });

    const endDrag = () => {
      const dg = state.canvasDrag;
      if (!dg) return;
      state.canvasDrag = null;
      applyCanvasAngle(dg.idx, state.pose[dg.idx], true);
    };
    cv.addEventListener("pointerup", endDrag);
    cv.addEventListener("pointercancel", endDrag);
  }

  function drawPlayhead(ctx, W, H) {
    const dur = state.player.duration || (state.motion && state.motion.duration) || 0;
    if (dur <= 0) return;
    const x = Math.max(0, Math.min(W, (state.player.t / dur) * W));
    ctx.strokeStyle = "#ffffff";
    ctx.lineWidth = 1.5;
    ctx.beginPath();
    ctx.moveTo(x, 0);
    ctx.lineTo(x, H);
    ctx.stroke();
  }

  function drawRawScope() {
    const cv = $("rawCanvas");
    const ctx = cv.getContext("2d");
    const W = cv.width, H = cv.height;
    ctx.clearRect(0, 0, W, H);
    const chans = state.channelsPreview.slice(0, 6);
    if (!chans.length) return;

    const palette = ["#00e5ff", "#ff2bd6", "#ffd400", "#39ff88", "#9d7bff", "#ff8a3d"];
    const bandH = H / chans.length;
    chans.forEach((ch, idx) => {
      const vals = ch.values || [];
      if (vals.length < 2) return;
      const span = (ch.max - ch.min) || 1;
      const yTop = idx * bandH + 4;
      const yBot = (idx + 1) * bandH - 4;
      ctx.strokeStyle = palette[idx % palette.length];
      ctx.lineWidth = 1.3;
      ctx.beginPath();
      for (let i = 0; i < vals.length; i++) {
        const x = (i / (vals.length - 1)) * W;
        const norm = (vals[i] - ch.min) / span;
        const y = yBot - norm * (yBot - yTop);
        if (i === 0) ctx.moveTo(x, y); else ctx.lineTo(x, y);
      }
      ctx.stroke();
      ctx.fillStyle = palette[idx % palette.length];
      ctx.font = "10px Consolas, monospace";
      ctx.fillText(ch.name, 6, yTop + 10);
    });
    drawPlayhead(ctx, W, H);
  }

  function drawMotionScope() {
    const cv = $("motionCanvas");
    const ctx = cv.getContext("2d");
    const W = cv.width, H = cv.height;
    ctx.clearRect(0, 0, W, H);
    if (!state.motion || !state.motion.angles) return;

    state.motion.angles.forEach((curve, j) => {
      if (!curve || curve.length < 2) return;
      ctx.strokeStyle = state.servos[j] ? state.servos[j].color : "#fff";
      ctx.lineWidth = 1.8;
      ctx.beginPath();
      for (let i = 0; i < curve.length; i++) {
        const x = (i / (curve.length - 1)) * W;
        const y = H - 6 - (curve[i] / 180) * (H - 12);
        if (i === 0) ctx.moveTo(x, y); else ctx.lineTo(x, y);
      }
      ctx.stroke();
    });
    drawPlayhead(ctx, W, H);
  }

  // --------------------------------------------------------- Polling & Events
  async function pollStatus() {
    try {
      const s = await api(`/api/status?since=${state.lastLogId}`);
      updateLinkBadge(s.link);
      if (Array.isArray(s.pose)) {
        state.pose = s.pose;
        syncServoReadouts();
        drawArm();
      }
      if (s.player) {
        state.player = s.player;
        const dur = s.player.duration || 0;
        if (!state.scrubbing && dur > 0) {
          $("scrubber").max = dur;
          $("scrubber").value = s.player.t;
        }
        $("timeLabel").textContent = `${(s.player.t || 0).toFixed(1)}s / ${dur.toFixed(1)}s`;
        const amb = $("activeMotorBadge");
        if (amb) {
          amb.textContent = s.player.single_motor
            ? `1-BY-1 SLOW: ${(s.player.active_motor_name || "READY").toUpperCase()}`
            : `4-AXIS SLOW (V${s.player.stream_speed}%)`;
        }
        if (typeof s.player.jaw_stop === "number") {
          state.jawStop = s.player.jaw_stop;
          $("mainTrimVal").textContent = state.jawStop;
          const jsEl = $("sJawStop");
          if (jsEl) jsEl.textContent = state.jawStop;
          const stBtn = $("sStop3");
          if (stBtn) stBtn.innerHTML = `&#9632; Stop (${state.jawStop})`;
        }
        if (typeof s.player.jaw_mode === "number" && state.jawMode !== s.player.jaw_mode) {
          state.jawMode = s.player.jaw_mode;
          $("jawModeSelect").value = String(state.jawMode);
        }
        state.servos.forEach((sv, idx) => {
          const card = $(`sRange${idx}`)?.closest(".servo-card");
          if (card) {
            const isAct = s.player.state === "playing" && idx === s.player.active_motor;
            card.style.boxShadow = isAct ? `0 0 12px ${sv.color}44` : "none";
          }
        });
        drawRawScope();
        drawMotionScope();
      }
      (s.logs || []).forEach((e) => {
        state.lastLogId = Math.max(state.lastLogId, e.id);
        appendLog(e);
      });
    } catch (_) {
      /* server restarting */
    }
  }

  async function init() {
    const cfg = await api("/api/config");
    state.servos = cfg.servos;
    state.modes = cfg.modes;
    state.pose = [...cfg.home];
    state.jawStop = cfg.jaw_stop ?? 90;
    state.jawMode = cfg.jaw_mode ?? 0;

    $("manualSpeed").value = cfg.manual_speed ?? 100;
    $("manualSpeedVal").textContent = `${$("manualSpeed").value}%`;
    $("brainSpeed").value = cfg.stream_speed ?? 85;
    const initSp = Number($("brainSpeed").value);
    $("brainSpeedVal").textContent = `${initSp}%${initSp <= 40 ? " (Slow)" : ""}`;
    $("mainTrimVal").textContent = state.jawStop;
    $("jawModeSelect").value = String(state.jawMode);
    if ($("chkIrSensors")) $("chkIrSensors").checked = Boolean(cfg.ir_enabled);
    if ($("chkBuzzer")) $("chkBuzzer").checked = Boolean(cfg.buzzer_enabled);
    if (cfg.playback_speed) $("playSpeed").value = String(cfg.playback_speed);

    buildServoCards();
    drawArm();
    setupArmCanvasDrag();
    if (cfg.active_dataset) {
      applyDatasetPayload({ ok: true, ...cfg.active_dataset });
    }
    await refreshPorts();

    $("btnRefreshPorts").addEventListener("click", refreshPorts);
    $("btnConnect").addEventListener("click", async () => {
      if (state.connected) {
        const r = await api("/api/disconnect", { method: "POST" });
        updateLinkBadge(r.link);
      } else {
        const custom = $("customTarget").value.trim();
        const target = custom || $("portSelect").value;
        const r = await api("/api/connect", { json: { port: target } });
        updateLinkBadge(r.link);
      }
    });

    $("btnEStop").addEventListener("click", () => api("/api/action", { json: { action: "estop" } }));

    document.querySelectorAll("[data-action]").forEach((btn) => {
      btn.addEventListener("click", async () => {
        const res = await api("/api/action", { json: { action: btn.dataset.action } });
        if (res && Array.isArray(res.pose)) {
          state.pose = res.pose;
          syncServoReadouts();
          drawArm();
        }
      });
    });

    $("manualSpeed").addEventListener("input", (e) => {
      $("manualSpeedVal").textContent = `${e.target.value}%`;
    });

    $("brainSpeed").addEventListener("input", (e) => {
      const sp = Number(e.target.value);
      $("brainSpeedVal").textContent = `${sp}%${sp <= 40 ? " (Slow)" : ""}`;
      api("/api/player", { json: { cmd: "config", stream_speed: sp } });
    });

    $("jawModeSelect").addEventListener("change", async (e) => {
      const jm = Number(e.target.value);
      state.jawMode = jm;
      await api("/api/neutral", { json: { jaw_mode: jm } });
    });

    if ($("chkIrSensors")) {
      $("chkIrSensors").addEventListener("change", (e) => {
        api("/api/action", { json: { action: e.target.checked ? "ir_on" : "ir_off" } });
      });
    }
    if ($("chkBuzzer")) {
      $("chkBuzzer").addEventListener("change", (e) => {
        api("/api/action", { json: { action: e.target.checked ? "buzzer_on" : "buzzer_off" } });
      });
    }

    const nudgeTrim = async (delta) => {
      const next = Math.max(75, Math.min(110, state.jawStop + delta));
      const res = await api("/api/neutral", { json: { stop_val: next } });
      if (res && typeof res.jaw_stop === "number") {
        state.jawStop = res.jaw_stop;
        $("mainTrimVal").textContent = state.jawStop;
        const jsEl = $("sJawStop");
        if (jsEl) jsEl.textContent = state.jawStop;
      }
    };
    $("mainTrimDec").addEventListener("click", () => nudgeTrim(-1));
    $("mainTrimInc").addEventListener("click", () => nudgeTrim(+1));

    // Dropzone & automatic file upload
    const dz = $("dropZone");
    const fi = $("fileInput");
    dz.addEventListener("click", () => fi.click());
    fi.addEventListener("change", () => {
      if (fi.files && fi.files[0]) uploadFile(fi.files[0]);
      fi.value = "";
    });
    ["dragenter", "dragover"].forEach((ev) =>
      dz.addEventListener(ev, (e) => { e.preventDefault(); dz.classList.add("drag"); })
    );
    ["dragleave", "drop"].forEach((ev) =>
      dz.addEventListener(ev, (e) => { e.preventDefault(); dz.classList.remove("drag"); })
    );
    dz.addEventListener("drop", (e) => {
      if (e.dataTransfer && e.dataTransfer.files && e.dataTransfer.files[0]) {
        uploadFile(e.dataTransfer.files[0]);
      }
    });

    // 1-click built-in samples
    document.querySelectorAll("[data-sample]").forEach((btn) => {
      btn.addEventListener("click", async () => {
        $("datasetMeta").innerHTML = `Generating &amp; extracting <b>${btn.textContent}</b>...`;
        const res = await api("/api/sample", {
          json: { kind: btn.dataset.sample, autoplay: $("chkAutoplay").checked },
        });
        applyDatasetPayload(res);
      });
    });

    // Transport controls
    $("btnPlay").addEventListener("click", async () => {
      const res = await api("/api/player", { json: { cmd: "play" } });
      if (res && res.auto_loaded) applyDatasetPayload(res);
    });
    $("btnPause").addEventListener("click", () => api("/api/player", { json: { cmd: "pause" } }));
    $("btnStop").addEventListener("click", () => api("/api/player", { json: { cmd: "stop" } }));
    $("playSpeed").addEventListener("change", (e) =>
      api("/api/player", { json: { cmd: "config", speed: Number(e.target.value) } })
    );
    $("chkLoop").addEventListener("change", (e) =>
      api("/api/player", { json: { cmd: "config", loop: e.target.checked } })
    );
    $("chkSingleMotor").addEventListener("change", (e) =>
      api("/api/player", { json: { cmd: "config", single_motor: e.target.checked } })
    );
    $("onlyMotorSelect").addEventListener("change", (e) =>
      api("/api/player", { json: { cmd: "config", only_motor: Number(e.target.value) } })
    );
    $("scrubber").addEventListener("pointerdown", () => { state.scrubbing = true; });
    window.addEventListener("pointerup", () => { state.scrubbing = false; });
    $("scrubber").addEventListener("input", (e) =>
      api("/api/player", { json: { cmd: "seek", t: Number(e.target.value) } })
    );

    // Remap controls
    $("inpSmooth").addEventListener("input", (e) => {
      $("smoothVal").textContent = Number(e.target.value).toFixed(2);
    });
    $("btnRemap").addEventListener("click", async () => {
      const res = await api("/api/remap", {
        json: {
          mappings: collectMappings(),
          smoothing: Number($("inpSmooth").value),
          fs: Number($("inpFs").value),
        },
      });
      applyDatasetPayload(res);
    });

    // Raw console
    $("rawForm").addEventListener("submit", async (e) => {
      e.preventDefault();
      const inp = $("rawInput");
      if (!inp.value.trim()) return;
      await api("/api/raw", { json: { cmd: inp.value.trim() } });
      inp.value = "";
    });

    setInterval(pollStatus, 180);
    pollStatus();
  }

  window.addEventListener("DOMContentLoaded", init);
})();
