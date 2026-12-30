"""Flask backend for the NeuroArm 4-Servo Beast Dashboard.

Run:
    python dashboard/app.py
Then open http://127.0.0.1:5000 in your browser.
"""

from __future__ import annotations

import argparse
import collections
import io
import os
import sys
import threading
import time
import webbrowser

sys.path.insert(0, os.path.dirname(os.path.abspath(__file__)))

import numpy as np
from flask import Flask, jsonify, request, send_from_directory

from config import (
    CLAW_CLOSED,
    CLAW_OPEN,
    DEFAULT_MANUAL_SPEED,
    DEFAULT_PLAYBACK_TIMELINE_SPEED,
    DEFAULT_STREAM_SPEED,
    HOME_POSE,
    JAW_PULSE_MS_DEFAULT,
    JAW_STOP_DEFAULT,
    JAW_STOP_MAX,
    JAW_STOP_MIN,
    MAX_UPLOAD_MB,
    RETURN_POSE,
    SERVOS,
)
from player import Player
from serial_link import ArmLink
from signal_engine import (
    MODES,
    auto_map,
    compute_motion,
    demo_dataset,
    load_file,
    make_demo_eeg,
    motion_preview,
    preview,
    set_fs,
)

STATIC_DIR = os.path.join(os.path.dirname(os.path.abspath(__file__)), "static")
SAMPLES_DIR = os.path.join(os.path.dirname(os.path.dirname(os.path.abspath(__file__))), "samples")

app = Flask(__name__, static_folder=STATIC_DIR, static_url_path="/static")
app.config["MAX_CONTENT_LENGTH"] = MAX_UPLOAD_MB * 1024 * 1024


class _EventLog:
    def __init__(self, maxlen: int = 300):
        self._buf = collections.deque(maxlen=maxlen)
        self._seq = 0
        self._lock = threading.Lock()

    def add(self, text: str, level: str = "info"):
        ts = time.strftime("%H:%M:%S")
        with self._lock:
            self._seq += 1
            self._buf.append({
                "id": self._seq,
                "ts": ts,
                "level": level,
                "text": str(text),
            })
        print(f"[{ts}] [{level.upper()}] {text}", flush=True)

    def since(self, last_id: int = 0):
        with self._lock:
            return [e for e in self._buf if e["id"] > last_id]


def _sync_mcu_flags():
    if link.connected:
        link.send("I1" if ws.ir_enabled else "I0", quiet=True)
        link.send("BZ1" if ws.buzzer_enabled else "BZ0", quiet=True)


elog = _EventLog()
link = ArmLink(elog.add, on_connect=_sync_mcu_flags)
player = Player(link, elog.add)


class _Workspace:
    def __init__(self):
        self.lock = threading.Lock()
        self.dataset = None
        self.mappings = []
        self.smoothing = 0.72
        self.manual_speed = DEFAULT_MANUAL_SPEED
        self.jaw_stop = JAW_STOP_DEFAULT
        self.jaw_mode = 0        # 0 = 360 timed (default), 1 = 180 positional
        self.jaw_pulse_ms = JAW_PULSE_MS_DEFAULT
        self.ir_enabled = False      # False prevents flickering IR sensor from hijacking brain playback; toggleable via UI
        self.buzzer_enabled = False  # False keeps D7 (PA8) silent in High-Z unless explicitly toggled ON
        self.last_payload = None
        self._last_sent_speed = None


ws = _Workspace()


def _clamp_angle(idx: int, val: float) -> int:
    s = SERVOS[idx]
    return int(round(max(s["min"], min(s["max"], float(val)))))


def _send_speed_scale(pct: int):
    pct = max(10, min(200, int(pct)))
    player._last_sent_v = None
    if link.connected and ws._last_sent_speed != pct:
        link.send(f"V{pct}", quiet=True)
        ws._last_sent_speed = pct


def _activate_dataset(ds, autoplay: bool = True, smoothing: float | None = None):
    with ws.lock:
        if smoothing is not None:
            ws.smoothing = float(smoothing)
        ws.dataset = ds
        ws.mappings = auto_map(ds)
        motion = compute_motion(ds, ws.mappings, ws.smoothing)
    player.load(motion)
    ws._last_sent_speed = None
    elog.add(
        f"Extracted '{ds.name}' [{ds.kind}] -> {len(ds.channels)} ch, "
        f"{ds.summary()['samples']} samples @ {ds.summary()['fs']} Hz ({motion.duration:.1f}s)",
        "ok",
    )
    if autoplay:
        player.play()
    payload = {
        "dataset": ds.summary(),
        "channels_preview": preview(ds),
        "mappings": ws.mappings,
        "smoothing": ws.smoothing,
        "motion": motion_preview(motion),
        "player": player.status(),
    }
    ws.last_payload = payload
    return payload


# ---------------------------------------------------------------------- routes
@app.after_request
def _no_cache(resp):
    resp.headers["Cache-Control"] = "no-store, no-cache, must-revalidate, max-age=0"
    return resp


@app.get("/")
def index():
    return send_from_directory(STATIC_DIR, "index.html")


@app.get("/control")
def control_page():
    return send_from_directory(STATIC_DIR, "control.html")


@app.get("/api/config")
def api_config():
    sample_files = []
    if os.path.isdir(SAMPLES_DIR):
        sample_files = sorted(f for f in os.listdir(SAMPLES_DIR) if not f.startswith("."))
    return jsonify({
        "servos": SERVOS,
        "modes": MODES,
        "home": HOME_POSE,
        "return_pose": RETURN_POSE,
        "claw_open": CLAW_OPEN,
        "claw_closed": CLAW_CLOSED,
        "manual_speed": ws.manual_speed,
        "stream_speed": player.stream_speed,
        "playback_speed": DEFAULT_PLAYBACK_TIMELINE_SPEED,
        "jaw_stop": ws.jaw_stop,
        "jaw_mode": ws.jaw_mode,
        "jaw_pulse_ms": ws.jaw_pulse_ms,
        "ir_enabled": ws.ir_enabled,
        "buzzer_enabled": ws.buzzer_enabled,
        "active_dataset": ws.last_payload,
        "sample_files": sample_files,
    })


@app.get("/api/ports")
def api_ports():
    return jsonify({"ports": link.list_ports(), "current": link.port, "connected": link.connected})


@app.post("/api/connect")
def api_connect():
    body = request.get_json(silent=True) or {}
    port = (body.get("port") or "").strip() or None
    ws._last_sent_speed = None
    ok = link.connect(port)
    if ok and link.reported and len(link.reported) == 4:
        player.set_manual_pose([_clamp_angle(i, link.reported[i]) for i in range(4)])
    return jsonify({"ok": ok, "link": link.status()})


@app.post("/api/disconnect")
def api_disconnect():
    player.pause()
    link.disconnect()
    ws._last_sent_speed = None
    return jsonify({"ok": True, "link": link.status()})


@app.get("/api/status")
def api_status():
    since_id = int(request.args.get("since", 0) or 0)
    return jsonify({
        "link": link.status(),
        "player": player.status(),
        "pose": [round(a, 1) for a in player.pose],
        "logs": elog.since(since_id),
        "dataset": ws.dataset.summary() if ws.dataset is not None else None,
    })


@app.post("/api/neutral")
def api_neutral():
    """Adjust 360-deg Jaw neutral stop angle (75..110, default 90), jaw mode (JM0/JM1), or pulse duration."""
    body = request.get_json(silent=True) or {}
    if "stop_val" in body:
        val = int(max(JAW_STOP_MIN, min(JAW_STOP_MAX, round(float(body["stop_val"])))))
        ws.jaw_stop = val
        player.jaw_stop = val
        link.send(f"N{val}")
    if "jaw_mode" in body:
        jm = 1 if int(body["jaw_mode"]) == 1 else 0
        ws.jaw_mode = jm
        player.jaw_mode = jm
        link.send(f"JM{jm}")
    if "jaw_pulse_ms" in body:
        ms = int(max(150, min(1500, int(body["jaw_pulse_ms"]))))
        ws.jaw_pulse_ms = ms
        player.jaw_pulse_ms = ms
        link.send(f"JT{ms}")
    return jsonify({
        "ok": True,
        "jaw_stop": ws.jaw_stop,
        "jaw_mode": ws.jaw_mode,
        "jaw_pulse_ms": ws.jaw_pulse_ms,
    })


# Physical direction mapping matching Core/Src/main.c:
#   Base     (D6)  : Left = +1 (toward 170 deg), Right = -1 (toward 0 deg), Center = 70 deg
#   Shoulder (D5)  : Up   = -1 (toward 90 deg),  Down  = +1 (toward 150 deg)
#   Elbow    (D9)  : Up   = -1 (toward 120 deg), Down/Straight = +1 (toward 170 deg)
#   Claw/Jaw (D10) : Open = C1 / JO (135),       Close = C0 / JC (45)
_DIR_MAP = {
    "base_left":      (0, +1),
    "base_right":     (0, -1),
    "shoulder_up":    (1, -1),
    "shoulder_down":  (1, +1),
    "elbow_up":       (2, -1),
    "elbow_forward":  (2, -1),
    "elbow_down":     (2, +1),
    "elbow_backward": (2, +1),
    "claw_open":      (3, +1),
    "claw_close":     (3, -1),
}


@app.post("/api/direction")
def api_direction():
    body = request.get_json(silent=True) or {}
    d = (body.get("dir") or "").strip().lower()
    mode = (body.get("mode") or "step").strip().lower()   # step | hold | preset
    step = max(2, min(45, int(body.get("step", 10))))
    speed = max(10, min(150, int(body.get("speed", ws.manual_speed))))
    invert = bool(body.get("invert", False))
    ws.manual_speed = speed

    if d in ("release", "hold_stop", "freeze", "stop"):
        player.pause()
        link.clear_queue()
        link.send("STOP")
        link.send("?", quiet=True)
        time.sleep(0.03)
        if link.reported and len(link.reported) == 4:
            player.set_manual_pose([_clamp_angle(i, link.reported[i]) for i in range(4)])
        return jsonify({"ok": True, "cmd": "STOP", "pose": [round(a, 1) for a in player.pose]})

    if d == "estop":
        player.stop()
        link.clear_queue()
        link.send("!", quiet=True)
        link.send("STOP")
        return jsonify({"ok": True, "cmd": "!", "pose": [round(a, 1) for a in player.pose]})

    if d in ("return", "home"):
        player.stop()
        link.clear_queue()
        _send_speed_scale(speed)
        if d == "home":
            player.set_manual_pose([70, 150, 170, CLAW_CLOSED])
            link.send("HOME")
            sent = "HOME"
        else:
            player.set_manual_pose(RETURN_POSE)
            link.send("RETURN")
            sent = "RETURN"
        return jsonify({"ok": True, "cmd": sent, "pose": [round(a, 1) for a in player.pose]})

    if d == "base_center":
        player.pause()
        link.clear_queue()
        _send_speed_scale(speed)
        player.set_manual_motor(0, 70)
        link.send("C")
        return jsonify({"ok": True, "servo": 0, "target": 70, "cmd": "C", "pose": [round(a, 1) for a in player.pose]})

    if d == "arm_up":
        player.pause()
        link.clear_queue()
        _send_speed_scale(speed)
        player.set_manual_pose([player.pose[0], 90, 120, CLAW_CLOSED])
        link.send("W")
        return jsonify({"ok": True, "cmd": "W", "pose": [round(a, 1) for a in player.pose]})

    if d == "arm_down":
        player.pause()
        link.clear_queue()
        _send_speed_scale(speed)
        player.set_manual_pose([player.pose[0], 150, 170, CLAW_OPEN])
        link.send("S")
        return jsonify({"ok": True, "cmd": "S", "pose": [round(a, 1) for a in player.pose]})

    if d not in _DIR_MAP:
        return jsonify({"ok": False, "error": f"Unknown direction '{d}'"}), 400

    idx, sign = _DIR_MAP[d]
    if invert:
        sign = -sign

    player.pause()
    link.clear_queue()
    ws._last_sent_speed = None
    _send_speed_scale(speed)

    # Claw / Jaw: always force-actuate Open (JO / C1) or Close (JC / C0) reliably!
    if idx == 3:
        want_open = sign > 0
        target = CLAW_OPEN if want_open else CLAW_CLOSED
        player.set_manual_motor(3, target)
        if ws.jaw_mode == 1:
            sent_cmd = f"G{target}"
        else:
            dur = int(body.get("jaw_ms", ws.jaw_pulse_ms))
            sent_cmd = f"JO,{dur}" if want_open else f"JC,{dur}"
        link.send(sent_cmd)
        return jsonify({
            "ok": True,
            "servo": 3,
            "target": target,
            "cmd": sent_cmd,
            "pose": [round(a, 1) for a in player.pose],
        })

    s_cfg = SERVOS[idx]
    cur = float(player.pose[idx])
    if mode == "hold":
        target = s_cfg["max"] if sign > 0 else s_cfg["min"]
    elif mode == "preset":
        if idx == 0:
            target = 170 if sign > 0 else 0
        elif idx == 1:
            target = 150 if sign > 0 else 90
        else:
            target = 170 if sign > 0 else 120
    else:
        target = _clamp_angle(idx, cur + sign * step)

    player.set_manual_motor(idx, target)
    sent_cmd = f"{s_cfg['cmd']}{int(target)}"
    link.send(sent_cmd)
    return jsonify({
        "ok": True,
        "servo": idx,
        "target": int(target),
        "cmd": sent_cmd,
        "pose": [round(a, 1) for a in player.pose],
    })


@app.post("/api/servo")
def api_servo():
    body = request.get_json(silent=True) or {}
    speed = max(10, min(150, int(body.get("speed", ws.manual_speed))))
    ws.manual_speed = speed
    ws._last_sent_speed = None
    _send_speed_scale(speed)

    if "angles" in body and isinstance(body["angles"], list) and len(body["angles"]) == 4:
        pose = [_clamp_angle(i, body["angles"][i]) for i in range(4)]
        player.set_manual_pose(pose)
        cmd_str = f"P{pose[0]},{pose[1]},{pose[2]},{pose[3]}"
        link.send(cmd_str)
        return jsonify({"ok": True, "cmd": cmd_str, "pose": pose})

    idx = int(body.get("servo", 0))
    if not (0 <= idx < 4):
        return jsonify({"ok": False, "error": "Invalid servo index"}), 400

    angle = _clamp_angle(idx, body.get("angle", SERVOS[idx]["home"]))
    player.set_manual_motor(idx, angle)
    link.clear_queue()

    if idx == 3 and ws.jaw_mode == 0:
        cmd_str = "C1" if angle >= 95 else "C0"
    else:
        cmd_str = f"{SERVOS[idx]['cmd']}{angle}"
    link.send(cmd_str)
    return jsonify({"ok": True, "pose": [round(a, 1) for a in player.pose], "cmd": cmd_str, "active_motor": idx})


@app.post("/api/action")
def api_action():
    body = request.get_json(silent=True) or {}
    act = (body.get("action") or "").strip().lower()

    if act == "return":
        player.stop()
        player.set_manual_pose(RETURN_POSE)
        _send_speed_scale(ws.manual_speed)
        link.send("RETURN")
    elif act == "home":
        player.stop()
        player.set_manual_pose([70, 150, 170, CLAW_CLOSED])
        _send_speed_scale(ws.manual_speed)
        link.send("X")
    elif act == "arm_up":
        player.pause()
        player.set_manual_pose([player.pose[0], 90, 120, CLAW_CLOSED])
        _send_speed_scale(ws.manual_speed)
        link.send("W")
    elif act == "arm_down":
        player.pause()
        player.set_manual_pose([player.pose[0], 150, 170, CLAW_OPEN])
        _send_speed_scale(ws.manual_speed)
        link.send("S")
    elif act == "base_left":
        player.pause()
        player.set_manual_motor(0, 170)
        _send_speed_scale(ws.manual_speed)
        link.send("A")
    elif act == "base_center":
        player.pause()
        player.set_manual_motor(0, 70)
        _send_speed_scale(ws.manual_speed)
        link.send("C")
    elif act == "base_right":
        player.pause()
        player.set_manual_motor(0, 0)
        _send_speed_scale(ws.manual_speed)
        link.send("D")
    elif act == "claw_open":
        player.pause()
        player.set_manual_motor(3, CLAW_OPEN)
        link.clear_queue()
        link.send(f"G{CLAW_OPEN}" if ws.jaw_mode == 1 else f"JO,{ws.jaw_pulse_ms}")
    elif act == "claw_close":
        player.pause()
        player.set_manual_motor(3, CLAW_CLOSED)
        link.clear_queue()
        link.send(f"G{CLAW_CLOSED}" if ws.jaw_mode == 1 else f"JC,{ws.jaw_pulse_ms}")
    elif act == "demo_start":
        player.stop()
        _send_speed_scale(ws.manual_speed)
        link.send("D1")
    elif act == "demo_stop":
        player.stop()
        link.clear_queue()
        link.send("D0")
    elif act in ("stop", "estop", "stop_0", "stop_1", "stop_2"):
        player.stop()
        link.clear_queue()
        link.send("!", quiet=True)
        link.send("STOP")
    elif act == "stop_3":
        player.pause()
        link.clear_queue()
        link.send("JS")
    elif act == "ir_on":
        ws.ir_enabled = True
        link.send("I1")
    elif act == "ir_off":
        ws.ir_enabled = False
        link.send("I0")
    elif act == "buzzer_on":
        ws.buzzer_enabled = True
        link.send("BZ1")
    elif act == "buzzer_off":
        ws.buzzer_enabled = False
        link.send("BZ0")
    elif act == "buzzer_test":
        link.send("BZT")
    elif act == "query":
        link.send("?")
    else:
        return jsonify({"ok": False, "error": f"Unknown action '{act}'"}), 400

    return jsonify({"ok": True, "pose": [round(a, 1) for a in player.pose]})


@app.post("/api/raw")
def api_raw():
    body = request.get_json(silent=True) or {}
    cmd = (body.get("cmd") or "").strip()
    if not cmd:
        return jsonify({"ok": False, "error": "Empty command"}), 400
    sent = link.send(cmd)
    return jsonify({"ok": True, "sent": sent})


@app.post("/api/upload")
def api_upload():
    if "file" not in request.files:
        return jsonify({"ok": False, "error": "No file part in upload"}), 400
    f = request.files["file"]
    name = f.filename or "uploaded_data.bin"
    raw = f.read()
    if not raw:
        return jsonify({"ok": False, "error": "Uploaded file is empty"}), 400
    autoplay = str(request.form.get("autoplay", "true")).lower() not in ("0", "false", "no")
    ds = load_file(name, raw)
    payload = _activate_dataset(ds, autoplay=autoplay)
    payload["ok"] = True
    return jsonify(payload)


@app.post("/api/sample")
def api_sample():
    body = request.get_json(silent=True) or {}
    kind = (body.get("kind") or "eeg").strip()
    autoplay = bool(body.get("autoplay", True))

    if os.path.isdir(SAMPLES_DIR) and kind in os.listdir(SAMPLES_DIR):
        path = os.path.join(SAMPLES_DIR, kind)
        with open(path, "rb") as fh:
            ds = load_file(kind, fh.read())
        payload = _activate_dataset(ds, autoplay=autoplay)
        payload["ok"] = True
        return jsonify(payload)

    if kind == "eeg":
        ds = demo_dataset(seconds=36, fs=250)
    elif kind == "bci_csv":
        t, chans, data = make_demo_eeg(seconds=30, fs=125, n_ch=4, seed=7)
        lines = ["% Sample Rate = 125 Hz\ntime_s," + ",".join(chans[:4])]
        arr = np.column_stack([t] + data[:4])
        for row in arr:
            lines.append(",".join(f"{v:.3f}" for v in row))
        ds = load_file("motor_imagery_bci.csv", ("\n".join(lines)).encode("utf-8"))
    elif kind == "image":
        from PIL import Image, ImageDraw
        img = Image.new("RGB", (320, 180), (10, 14, 28))
        drw = ImageDraw.Draw(img)
        pts = [(x, int(90 + 55 * np.sin(x / 28.0) * np.cos(x / 75.0))) for x in range(0, 320, 4)]
        drw.line(pts, fill=(0, 229, 255), width=7)
        for cx in (70, 160, 250):
            drw.ellipse((cx - 18, 30, cx + 18, 66), fill=(255, 43, 214))
        buf = io.BytesIO()
        img.save(buf, format="PNG")
        ds = load_file("brainwave_scan_card.png", buf.getvalue())
    elif kind == "text":
        prose = (
            "Neural motor cortex alpha waves sweep the robotic base left and right! "
            "Beta bursts lift the shoulder high, while focused intention snaps the claw shut. "
            "Smooth trajectories glide across space; relax, release, open the jaw, and return home."
        ) * 3
        ds = load_file("neural_command_poem.txt", prose.encode("utf-8"))
    elif kind == "audio":
        from scipy.io import wavfile
        sr = 8000
        t = np.arange(sr * 12) / sr
        env = 0.5 + 0.5 * np.sin(2 * np.pi * 0.4 * t)
        chirp = np.sin(2 * np.pi * (140 + 900 * (0.5 + 0.5 * np.sin(2 * np.pi * 0.25 * t))) * t)
        beat = (np.sin(2 * np.pi * 1.5 * t) > 0.7).astype(float) * np.sin(2 * np.pi * 90 * t)
        sig = np.clip((0.55 * env * chirp + 0.45 * beat) * 30000, -32767, 32767).astype(np.int16)
        buf = io.BytesIO()
        wavfile.write(buf, sr, sig)
        ds = load_file("synth_bci_rhythm.wav", buf.getvalue())
    else:
        return jsonify({"ok": False, "error": f"Unknown sample '{kind}'"}), 400

    payload = _activate_dataset(ds, autoplay=autoplay)
    payload["ok"] = True
    return jsonify(payload)


@app.post("/api/remap")
def api_remap():
    if ws.dataset is None:
        return jsonify({"ok": False, "error": "Upload or load a file first"}), 400
    body = request.get_json(silent=True) or {}
    was_playing = (player.state == "playing")
    cur_t = player.t

    with ws.lock:
        if "fs" in body and body["fs"]:
            set_fs(ws.dataset, float(body["fs"]))
        if "mappings" in body and isinstance(body["mappings"], list):
            ws.mappings = body["mappings"]
        if "smoothing" in body:
            ws.smoothing = max(0.0, min(0.985, float(body["smoothing"])))
        motion = compute_motion(ws.dataset, ws.mappings, ws.smoothing)

    player.load(motion)
    player.seek(min(cur_t, motion.duration))
    if was_playing:
        player.play()

    res_payload = {
        "dataset": ws.dataset.summary(),
        "channels_preview": preview(ws.dataset),
        "mappings": ws.mappings,
        "smoothing": ws.smoothing,
        "motion": motion_preview(motion),
        "player": player.status(),
    }
    ws.last_payload = res_payload
    return jsonify({"ok": True, **res_payload})


@app.post("/api/player")
def api_player():
    body = request.get_json(silent=True) or {}
    cmd = (body.get("cmd") or "").strip().lower()

    if "speed" in body:
        player.speed = max(0.1, min(4.0, float(body["speed"])))
    if "loop" in body:
        player.loop = bool(body["loop"])
    if "single_motor" in body:
        player.single_motor = bool(body["single_motor"])
    if "only_motor" in body:
        player.set_only_motor(int(body["only_motor"]))
    if "stream_speed" in body:
        sp = max(10, min(150, int(body["stream_speed"])))
        player.stream_speed = sp
        ws._last_sent_speed = None
        if link.connected and player.state == "playing":
            link.send(f"V{sp}", quiet=True)
            ws._last_sent_speed = sp

    if cmd == "play":
        if ws.dataset is None:
            payload = _activate_dataset(demo_dataset(seconds=36, fs=250), autoplay=True)
            payload["ok"] = True
            payload["auto_loaded"] = True
            return jsonify(payload)
        if not player.play():
            return jsonify({"ok": False, "error": "No signal loaded yet"}), 400
    elif cmd == "pause":
        player.pause()
        link.clear_queue()
        link.send("STOP")
    elif cmd == "stop":
        player.stop()
        link.clear_queue()
        link.send("STOP")
    elif cmd == "seek":
        player.seek(float(body.get("t", 0.0)))

    return jsonify({"ok": True, "player": player.status(), "pose": [round(a, 1) for a in player.pose]})


def main():
    parser = argparse.ArgumentParser(description="NeuroArm 4-Servo Beast Dashboard")
    parser.add_argument("--host", default="127.0.0.1")
    parser.add_argument("--port", type=int, default=5000)
    parser.add_argument("--connect", default="", help="Auto-connect target (e.g. COM10 or tcp://192.168.4.1:9000)")
    parser.add_argument("--autoload", default="", help="Optional CSV/signal file path to extract and play on startup")
    parser.add_argument("--ir", action="store_true", help="Keep IR obstacle avoidance enabled on startup")
    parser.add_argument("--no-browser", action="store_true")
    args = parser.parse_args()

    ws.ir_enabled = bool(args.ir)
    elog.add("NeuroArm Beast Dashboard booted", "ok")
    if args.connect:
        ok = link.connect(args.connect)
    else:
        stm_ports = [p["device"] for p in link.list_ports() if p.get("stm32")]
        if stm_ports:
            ok = link.connect(stm_ports[0])
        else:
            link.want_connected = True
            ok = False
            elog.add("Waiting for STM32 USB hot-plug (auto-connect armed; running simulation meanwhile)", "info")

    if ok:
        elog.add(
            f"IR sensors {'ENABLED (I1)' if ws.ir_enabled else 'MUTED (I0)'} | "
            f"Buzzer D7 {'ENABLED (BZ1)' if ws.buzzer_enabled else 'SILENCED (BZ0 High-Z)'}",
            "info",
        )

    if args.autoload and os.path.isfile(args.autoload):
        with open(args.autoload, "rb") as fh:
            ds = load_file(os.path.basename(args.autoload), fh.read())
        _activate_dataset(ds, autoplay=True)

    if not args.no_browser:
        threading.Timer(0.8, lambda: webbrowser.open(f"http://{args.host}:{args.port}")).start()

    app.run(host=args.host, port=args.port, debug=False, threaded=True)


if __name__ == "__main__":
    main()
