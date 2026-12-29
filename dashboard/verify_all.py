"""Generate sample Brain EEG CSV, OpenBCI TXT, Image, and Text files in samples/
and verify all signal extractors, full-direction motion range, slow waypoint
pacing, reliable Claw Open/Close commands, Flask API routes, and ESP32 TCP link.
"""

from __future__ import annotations

import io
import json
import os
import socket
import sys
import threading
import time

import numpy as np
from PIL import Image, ImageDraw

ROOT = os.path.dirname(os.path.dirname(os.path.abspath(__file__)))
sys.path.insert(0, os.path.join(ROOT, "dashboard"))

import app as dash_app
from signal_engine import make_demo_eeg


def generate_samples(samples_dir: str):
    os.makedirs(samples_dir, exist_ok=True)

    # 1. 8-channel Brain EEG CSV (30 s @ 250 Hz with distinct multi-band sweeps)
    t, chans, data = make_demo_eeg(seconds=30, fs=250, n_ch=8, seed=42)
    arr = np.column_stack([t] + data)
    hdr = "time_s," + ",".join(chans)
    np.savetxt(
        os.path.join(samples_dir, "brain_eeg_8ch.csv"),
        arr,
        delimiter=",",
        header=hdr,
        comments="",
        fmt="%.3f",
    )

    # 2. OpenBCI 4-channel Motor-Imagery TXT
    lines = [
        "% OpenBCI Raw EEG Data",
        "% Sample Rate = 125 Hz",
        "sample_index,C3_uV,C4_uV,Pz_uV,Oz_uV",
    ]
    t2, _, d2 = make_demo_eeg(seconds=24, fs=125, n_ch=4, seed=9)
    for idx in range(len(t2)):
        lines.append(f"{idx},{d2[0][idx]:.2f},{d2[1][idx]:.2f},{d2[2][idx]:.2f},{d2[3][idx]:.2f}")
    with open(os.path.join(samples_dir, "openbci_motor_imagery.txt"), "w", encoding="utf-8") as fh:
        fh.write("\n".join(lines))

    # 3. Visual wave + silhouette PNG image
    img = Image.new("RGB", (280, 160), (12, 16, 32))
    dr = ImageDraw.Draw(img)
    pts = [(x, int(80 + 50 * np.sin(x / 24.0))) for x in range(0, 280, 4)]
    dr.line(pts, fill=(0, 229, 255), width=6)
    dr.rectangle((110, 25, 170, 135), outline=(255, 43, 214), width=4)
    img.save(os.path.join(samples_dir, "arm_silhouette.png"))

    # 4. Text choreography file
    with open(os.path.join(samples_dir, "neural_choreography.txt"), "w", encoding="utf-8") as fh:
        fh.write(
            "Alpha rhythm sweeps the base smoothly across the horizon! "
            "Beta focus lifts the shoulder and snaps the robotic claw shut. "
            "Relax, breathe, open the gripper, and glide home.\n" * 4
        )


def run_verification(samples_dir: str):
    client = dash_app.app.test_client()
    assert client.get("/").status_code == 200
    assert client.get("/control").status_code == 200

    cfg = client.get("/api/config").get_json()
    assert len(cfg["servos"]) == 4
    # Verify final integrated pinout: Base D6, Shoulder D5, Elbow D9, Claw D10
    assert "D6" in cfg["servos"][0]["pin"] and cfg["servos"][0]["min"] == 0 and cfg["servos"][0]["max"] == 170
    assert "D5" in cfg["servos"][1]["pin"] and cfg["servos"][1]["home"] == 100
    assert "D9" in cfg["servos"][2]["pin"] and cfg["servos"][2]["home"] == 130
    assert "D10" in cfg["servos"][3]["pin"]
    assert cfg["stream_speed"] == 30 and cfg["playback_speed"] == 0.5, cfg

    # Verify directional & reliable Claw Open / Close endpoints
    r_left = client.post("/api/direction", json={"dir": "base_left", "mode": "step", "step": 15}).get_json()
    assert r_left["ok"] and r_left["target"] == 85 and r_left["cmd"] == "B85", r_left

    r_open = client.post("/api/direction", json={"dir": "claw_open"}).get_json()
    assert r_open["ok"] and r_open["cmd"].startswith("JO,"), r_open

    r_close = client.post("/api/direction", json={"dir": "claw_close"}).get_json()
    assert r_close["ok"] and r_close["cmd"].startswith("JC,"), r_close

    r_neut = client.post("/api/neutral", json={"stop_val": 90, "jaw_mode": 0}).get_json()
    assert r_neut["ok"] and r_neut["jaw_stop"] == 90 and r_neut["jaw_mode"] == 0, r_neut

    client.post("/api/direction", json={"dir": "return"})

    # Verify all file uploads AND verify Brain EEG explores ALL 4 physical directions!
    for fn in ["brain_eeg_8ch.csv", "openbci_motor_imagery.txt", "arm_silhouette.png", "neural_choreography.txt"]:
        with open(os.path.join(samples_dir, fn), "rb") as fh:
            res = client.post(
                "/api/upload",
                data={"file": (fh, fn), "autoplay": "false"},
                content_type="multipart/form-data",
            ).get_json()
        assert res["ok"], f"Upload failed for {fn}: {res}"
        curves = res["motion"]["angles"]
        assert len(curves) == 4
        if fn == "brain_eeg_8ch.csv":
            b_curve, s_curve, e_curve, c_curve = [np.array(c) for c in curves]
            assert b_curve.min() <= 20.0 and b_curve.max() >= 150.0, f"Base range narrow: {b_curve.min()}..{b_curve.max()}"
            assert s_curve.min() <= 95.0 and s_curve.max() >= 145.0, f"Shoulder range narrow: {s_curve.min()}..{s_curve.max()}"
            assert e_curve.min() <= 125.0 and e_curve.max() >= 165.0, f"Elbow range narrow: {e_curve.min()}..{e_curve.max()}"
            assert c_curve.min() <= 50.0 and c_curve.max() >= 130.0, f"Claw did not toggle Open/Close: {c_curve.min()}..{c_curve.max()}"
        print(
            f"UPLOAD OK: {fn} -> kind={res['dataset']['kind']} ch={res['dataset']['n_channels']} "
            f"dur={res['dataset']['duration']}s ranges="
            f"[B:{min(curves[0]):.0f}-{max(curves[0]):.0f}, S:{min(curves[1]):.0f}-{max(curves[1]):.0f}, "
            f"E:{min(curves[2]):.0f}-{max(curves[2]):.0f}, C:{min(curves[3]):.0f}-{max(curves[3]):.0f}]"
        )

    # JSON, NumPy, and arbitrary binary uploads
    jb = json.dumps({"fs": 100, "a": list(np.sin(np.linspace(0, 12, 300))), "b": list(np.cos(np.linspace(0, 12, 300)))}).encode()
    rj = client.post("/api/upload", data={"file": (io.BytesIO(jb), "signals.json"), "autoplay": "false"}, content_type="multipart/form-data").get_json()
    assert rj["ok"] and rj["dataset"]["kind"] == "json"

    nb = io.BytesIO()
    np.save(nb, np.random.randn(4, 500))
    nb.seek(0)
    rn = client.post("/api/upload", data={"file": (nb, "matrix.npy"), "autoplay": "false"}, content_type="multipart/form-data").get_json()
    assert rn["ok"] and rn["dataset"]["kind"] == "array"

    rb = client.post("/api/upload", data={"file": (io.BytesIO(os.urandom(4096)), "mystery.dat"), "autoplay": "false"}, content_type="multipart/form-data").get_json()
    assert rb["ok"] and len(rb["motion"]["angles"]) == 4

    for sk in ["eeg", "bci_csv", "image", "text", "audio"]:
        rs = client.post("/api/sample", json={"kind": sk, "autoplay": False}).get_json()
        assert rs["ok"], f"Sample {sk} failed"

    # Mock ESP32 Wi-Fi TCP bridge end-to-end test (including slow Brain CSV playback pacing!)
    rx_cmds = []
    srv = socket.socket(socket.AF_INET, socket.SOCK_STREAM)
    srv.bind(("127.0.0.1", 0))
    srv.listen(1)
    tcp_port = srv.getsockname()[1]

    def mock_esp32():
        conn, _ = srv.accept()
        buf = b""
        while True:
            try:
                d = conn.recv(256)
            except OSError:
                break
            if not d:
                break
            buf += d
            while b"\n" in buf:
                ln, buf = buf.split(b"\n", 1)
                s = ln.decode().strip()
                rx_cmds.append(s)
                conn.sendall(b"P70,100,130,45\r\nOK\r\n" if s == "?" else b"OK\r\n")
        conn.close()

    threading.Thread(target=mock_esp32, daemon=True).start()
    rc = client.post("/api/connect", json={"port": f"tcp://127.0.0.1:{tcp_port}"}).get_json()
    assert rc["ok"] and rc["link"]["transport"] == "wifi", f"ESP32 TCP connect failed: {rc}"

    client.post("/api/servo", json={"servo": 0, "angle": 120, "speed": 55})
    client.post("/api/action", json={"action": "claw_open"})
    client.post("/api/action", json={"action": "claw_close"})
    time.sleep(0.08)

    # Start brain_eeg_8ch.csv playback for 1.2s and verify slow speed V30 + NO command flooding!
    rx_before_play = len(rx_cmds)
    with open(os.path.join(samples_dir, "brain_eeg_8ch.csv"), "rb") as fh:
        client.post("/api/upload", data={"file": (fh, "brain_eeg_8ch.csv"), "autoplay": "true"}, content_type="multipart/form-data")
    time.sleep(1.2)
    client.post("/api/action", json={"action": "estop"})
    time.sleep(0.15)
    play_cmds = rx_cmds[rx_before_play:]
    assert "V30" in play_cmds, f"Expected slow V30 speed during brain playback, got {play_cmds}"
    # Over 1.2s of slow playback, waypoint pacing must send <= 6 commands (never dozens of flooded packets!)
    assert len(play_cmds) <= 6, f"Too many commands streamed during 1.2s: {play_cmds}"

    st = client.get("/api/status").get_json()
    client.post("/api/disconnect")
    srv.close()
    print("ESP32 WIFI TCP + SLOW BRAIN PLAYBACK OK! Commands:", rx_cmds, "Reported:", st["link"]["reported"])


if __name__ == "__main__":
    sdir = os.path.join(ROOT, "samples")
    generate_samples(sdir)
    run_verification(sdir)
