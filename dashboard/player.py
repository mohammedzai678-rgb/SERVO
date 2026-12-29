"""Slow, unhurried, wait-until-finished playback of extracted Brain / File
trajectories to the STM32 4-servo robotic arm.

Why the arm never gets confused or rushed:
  1. On play(), sends `V<stream_speed>` (default V30 = 30% speed -> ~15 deg/s
     for Shoulder/Elbow, ~30 deg/s for Base) so every physical glide is slow
     and silky-smooth.
  2. Uses Wait-Until-Reached Waypoint Pacing:
     - Latches ONE clean target from the smoothed brain-signal curve.
     - Sends ONLY ONE serial command for that move.
     - Waits the FULL physical travel duration + `INTER_WAYPOINT_DWELL_S`
       (0.65 s calm settle pause) before latching & sending the next target!
     - Never floods serial commands mid-swing and never reverses a servo before
       it finishes arriving.
  3. Supports BOTH:
     - `single_motor = True` (default 5V-safe 1-by-1 mode: Base -> Shoulder ->
       Elbow -> Claw one motor after another, automatically skipping unchanged
       joints so all active directions get smooth turns).
     - `single_motor = False` (4-axis slow coordinated waypoint mode: sends one
       atomic `P<b>,<s>,<e>,<j>` packet per waypoint every ~2.5-4.5 seconds).
"""

from __future__ import annotations

import threading
import time

from config import (
    CLAW_CLOSED,
    CLAW_OPEN,
    DEFAULT_PLAYBACK_TIMELINE_SPEED,
    DEFAULT_STREAM_SPEED,
    HOME_POSE,
    INTER_WAYPOINT_DWELL_S,
    JAW_PULSE_MS_DEFAULT,
    JAW_STOP_DEFAULT,
    PLAYER_TICK_S,
    SERVOS,
    SINGLE_MOTOR_DEFAULT,
)


class Player:
    def __init__(self, link, log):
        self.link = link
        self._log = log
        self.motion = None
        self.state = "stopped"        # stopped | playing | paused
        self.t = 0.0
        self.speed = DEFAULT_PLAYBACK_TIMELINE_SPEED
        self.loop = True
        self.single_motor = SINGLE_MOTOR_DEFAULT
        self.only_motor: int = -1     # -1 = all 4 motors; 0..3 = lock to 1 motor
        self.active_motor: int = 0
        self.stream_speed = DEFAULT_STREAM_SPEED   # V10..V150 (% of STM32 smoothStep)
        self.jaw_stop = JAW_STOP_DEFAULT
        self.jaw_mode = 0                          # 0 = 360 timed (default), 1 = 180 positional
        self.jaw_pulse_ms = JAW_PULSE_MS_DEFAULT
        self.pose = list(HOME_POSE)
        self._jaw_is_open = False

        # Current waypoint tracking
        self._wp_targets: list[float] | None = None
        self._wp_start_pose: list[float] = list(HOME_POSE)
        self._wp_elapsed: float = 0.0
        self._wp_duration: float = 0.0
        self._wp_dwell: float = 0.0
        self._last_sent_v: int | None = None

        self._lock = threading.Lock()
        threading.Thread(target=self._run, daemon=True).start()

    # ------------------------------------------------------------- controls
    def load(self, motion):
        with self._lock:
            self.motion = motion
            self.t = 0.0
            self._clear_waypoint()
            self.active_motor = self.only_motor if self.only_motor in (0, 1, 2, 3) else 0
            self.state = "stopped"

    def _clear_waypoint(self):
        self._wp_targets = None
        self._wp_elapsed = 0.0
        self._wp_duration = 0.0
        self._wp_dwell = 0.0

    def _estimate_joint_travel_s(self, idx: int, start_val: float, target_val: float) -> float:
        scale = max(0.10, float(self.stream_speed) / 100.0)
        if idx == 3:
            want_open = target_val >= 95.0
            if self.jaw_mode == 0:
                return (self.jaw_pulse_ms / 1000.0 + 0.15) if (want_open != self._jaw_is_open) else 0.0
            return abs(target_val - start_val) / max(10.0, 45.0 * scale)
        delta = abs(target_val - start_val)
        if delta < 2.0:
            return 0.0
        # Match STM32 50 Hz smoothStep physical rate (Base ~80*scale deg/s avg, Arm ~36*scale deg/s avg)
        deg_per_s = (68.0 if idx == 0 else 32.0) * scale
        return max(0.45, delta / max(4.0, deg_per_s) + 0.30)

    def play(self):
        if self.motion is None:
            return False
        with self._lock:
            if self.state != "playing":
                if self.t >= self.motion.duration:
                    self.t = 0.0
                self._clear_waypoint()
                if self.only_motor in (0, 1, 2, 3):
                    self.active_motor = self.only_motor
                if self.link.connected:
                    self.link.send(f"V{int(self.stream_speed)}", quiet=True)
                    self._last_sent_v = int(self.stream_speed)
                self.state = "playing"
                mode_tag = (
                    f"ONLY {SERVOS[self.only_motor]['name']}"
                    if self.only_motor in (0, 1, 2, 3)
                    else ("1-by-1 slow sequential" if self.single_motor else "4-axis slow waypoints")
                )
                self._log(
                    f"Brain/File playback started (slow speed V{int(self.stream_speed)}%, timeline {self.speed}x, {mode_tag})",
                    "ok",
                )
        return True

    def pause(self):
        with self._lock:
            self.state = "paused"
            self._clear_waypoint()
            self.link.clear_queue()

    def stop(self):
        with self._lock:
            self.state = "stopped"
            self.t = 0.0
            self._clear_waypoint()
            self.link.clear_queue()

    def set_only_motor(self, motor_idx: int):
        with self._lock:
            self.only_motor = int(motor_idx) if int(motor_idx) in (0, 1, 2, 3) else -1
            if self.only_motor >= 0:
                self.single_motor = True
                self.active_motor = self.only_motor
            self._clear_waypoint()

    def seek(self, t: float):
        with self._lock:
            if self.motion is not None:
                self.t = max(0.0, min(float(t), self.motion.duration))
                self._clear_waypoint()

    def set_manual_motor(self, idx: int, angle: float):
        with self._lock:
            if self.state == "playing":
                self.state = "paused"
            self._clear_waypoint()
            self.link.clear_queue()
            self.active_motor = int(idx)
            self.pose[idx] = float(angle)
            if idx == 3:
                self._jaw_is_open = float(angle) >= 95.0

    def set_manual_pose(self, pose):
        with self._lock:
            if self.state == "playing":
                self.state = "paused"
            self._clear_waypoint()
            self.link.clear_queue()
            self.pose = [float(a) for a in pose]
            self._jaw_is_open = self.pose[3] >= 95.0

    # ---------------------------------------------------------------- loop
    def _send_single_joint_cmd(self, am: int, target: float) -> bool:
        if am == 3:
            want_open = target >= 95.0
            if self.jaw_mode == 0:
                if want_open == self._jaw_is_open:
                    return False
                self._jaw_is_open = want_open
                self.link.send("C1" if want_open else "C0")
                return True
            self._jaw_is_open = want_open
            self.link.send(f"G{int(round(target))}")
            return True

        cmd_char = SERVOS[am]["cmd"]
        self.link.send(f"{cmd_char}{int(round(target))}")
        return True

    def _step_single_motor_waypoint(self, dt: float):
        m = self.motion
        if m is None:
            return

        if self._wp_targets is None:
            frame_idx = min(int(self.t / m.dt), len(m.angles) - 1)
            row = m.angles[frame_idx]

            # Find active motor (if unchanged < 3 deg and unlocked, scan to next joint with real motion)
            chosen = None
            trials = [self.only_motor] if self.only_motor in (0, 1, 2, 3) else [
                (self.active_motor + k) % 4 for k in range(4)
            ]
            for cand in trials:
                tgt = float(round(row[cand]))
                if cand == 3:
                    want_open = tgt >= 95.0
                    tgt = float(CLAW_OPEN if want_open else CLAW_CLOSED)
                    if want_open != self._jaw_is_open or len(trials) == 1:
                        chosen = (cand, tgt)
                        break
                else:
                    if abs(tgt - self.pose[cand]) >= 3.5 or len(trials) == 1:
                        chosen = (cand, tgt)
                        break

            if chosen is None:
                # Current signal frame matches current pose; wait quietly
                return

            am, target = chosen
            self.active_motor = am
            self._wp_start_pose = list(self.pose)
            wp = list(self.pose)
            wp[am] = target
            self._wp_targets = wp
            self._wp_elapsed = 0.0
            self._wp_dwell = 0.0
            self._wp_duration = self._estimate_joint_travel_s(am, self.pose[am], target)

            self.link.clear_queue()
            if self._wp_duration > 0.0:
                if self._last_sent_v != int(self.stream_speed):
                    self.link.send(f"V{int(self.stream_speed)}", quiet=True)
                    self._last_sent_v = int(self.stream_speed)
                self._log(
                    f"[SIGNAL->SERVO] t={self.t:.1f}s | {SERVOS[am]['name']}: "
                    f"{self._wp_start_pose[am]:.0f}° -> {target:.0f}° "
                    f"(move={self._wp_duration:.2f}s + dwell={INTER_WAYPOINT_DWELL_S:.2f}s @ V{int(self.stream_speed)}%)",
                    "info",
                )
                self._send_single_joint_cmd(am, target)

        am = self.active_motor
        if self._wp_duration > 0.0 and self._wp_elapsed < self._wp_duration:
            self._wp_elapsed += dt
            frac = min(1.0, self._wp_elapsed / self._wp_duration)
            s_frac = frac * frac * (3.0 - 2.0 * frac)
            self.pose[am] = self._wp_start_pose[am] + (self._wp_targets[am] - self._wp_start_pose[am]) * s_frac
            return

        self.pose[am] = self._wp_targets[am]
        self._wp_dwell += dt
        if self._wp_dwell >= INTER_WAYPOINT_DWELL_S:
            self._clear_waypoint()
            if self.only_motor not in (0, 1, 2, 3):
                self.active_motor = (am + 1) % 4

    def _step_coordinated_waypoint(self, dt: float):
        m = self.motion
        if m is None:
            return

        if self._wp_targets is None:
            frame_idx = min(int(self.t / m.dt), len(m.angles) - 1)
            row = m.angles[frame_idx]
            want_open = float(row[3]) >= 95.0
            wp = [
                float(round(row[0])),
                float(round(row[1])),
                float(round(row[2])),
                float(CLAW_OPEN if want_open else CLAW_CLOSED),
            ]
            durs = [self._estimate_joint_travel_s(i, self.pose[i], wp[i]) for i in range(4)]
            max_dur = max(durs)
            if max_dur <= 0.0:
                return

            self.active_motor = int(max(range(4), key=lambda i: durs[i]))
            self._wp_start_pose = list(self.pose)
            self._wp_targets = wp
            self._wp_elapsed = 0.0
            self._wp_dwell = 0.0
            self._wp_duration = max(1.1, max_dur)
            self._jaw_is_open = want_open

            self.link.clear_queue()
            if self._last_sent_v != int(self.stream_speed):
                self.link.send(f"V{int(self.stream_speed)}", quiet=True)
                self._last_sent_v = int(self.stream_speed)
            self._log(
                f"[SIGNAL->4-AXIS] t={self.t:.1f}s | Pose=[B:{int(wp[0])}°, S:{int(wp[1])}°, E:{int(wp[2])}°, C:{int(wp[3])}°] "
                f"(move={self._wp_duration:.2f}s + dwell={INTER_WAYPOINT_DWELL_S:.2f}s @ V{int(self.stream_speed)}%)",
                "info",
            )
            self.link.send(f"P{int(wp[0])},{int(wp[1])},{int(wp[2])},{int(wp[3])}")

        if self._wp_elapsed < self._wp_duration:
            self._wp_elapsed += dt
            frac = min(1.0, self._wp_elapsed / self._wp_duration)
            s_frac = frac * frac * (3.0 - 2.0 * frac)
            for i in range(4):
                self.pose[i] = self._wp_start_pose[i] + (self._wp_targets[i] - self._wp_start_pose[i]) * s_frac
            return

        self.pose = list(self._wp_targets)
        self._wp_dwell += dt
        if self._wp_dwell >= INTER_WAYPOINT_DWELL_S:
            self._clear_waypoint()

    def _run(self):
        last = time.perf_counter()
        while True:
            time.sleep(PLAYER_TICK_S)
            now = time.perf_counter()
            dt, last = min(0.1, now - last), now
            with self._lock:
                if self.state == "playing" and self.motion is not None:
                    self.t += dt * self.speed
                    if self.t >= self.motion.duration:
                        if self.loop:
                            self.t %= max(self.motion.duration, 1e-6)
                        else:
                            self.t = self.motion.duration
                            self.state = "stopped"
                            self._clear_waypoint()
                            self._log("Playback finished", "info")
                    if self.state == "playing":
                        if self.single_motor or self.only_motor in (0, 1, 2, 3):
                            self._step_single_motor_waypoint(dt)
                        else:
                            self._step_coordinated_waypoint(dt)
            self.link.pump()

    def status(self):
        m = self.motion
        return {
            "state": self.state,
            "t": round(self.t, 3),
            "duration": round(m.duration, 3) if m is not None else 0,
            "speed": self.speed,
            "loop": self.loop,
            "single_motor": self.single_motor,
            "only_motor": self.only_motor,
            "active_motor": self.active_motor,
            "active_motor_name": SERVOS[self.active_motor % len(SERVOS)]["name"],
            "stream_speed": self.stream_speed,
            "jaw_stop": self.jaw_stop,
            "jaw_mode": self.jaw_mode,
            "jaw_pulse_ms": self.jaw_pulse_ms,
            "jaw_open": self._jaw_is_open,
        }
