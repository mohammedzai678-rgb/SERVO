"""Real-time playback of a computed motion (frames x 4 virtual angles) to the
continuous-rotation servo arm.

In `single_motor` mode (default ON), playback moves STRICTLY ONE motor at a
time using the proven smooth ramp-hold-ramp pulse (J<id>,<val>,<hold_ms>):
  1. Picks ONE motor (`active_motor`, or `only_motor` if locked to 0..3).
  2. Compares the signal's target angle against `self.pose[am]`.
  3. If |delta| >= 3 deg, sends J<am>,<70 or 110>,<hold_ms> (60..200 ms) so
     the firmware smoothly ramps 94 -> peak (300 ms), holds, and ramps back
     -> 94 (300 ms).
  4. Waits the full ramp + hold + ramp + 0.25 s calm pause (~1.0 s) before
     switching to the next motor.
"""

from __future__ import annotations

import threading
import time

from config import (
    DEFAULT_HOLD_MS,
    DEFAULT_PULSE_POWER,
    DEFAULT_STREAM_SPEED,
    HOME_POSE,
    INTER_MOTOR_DWELL_S,
    PLAYER_TICK_S,
    RAMP_DURATION_S,
    SERVO_STOP_DEFAULT,
    SERVOS,
    SINGLE_MOTOR_DEFAULT,
    compute_pulse_val,
)


class Player:
    def __init__(self, link, log):
        self.link = link
        self._log = log
        self.motion = None
        self.state = "stopped"        # stopped | playing | paused
        self.t = 0.0
        self.speed = 1.0
        self.loop = True
        self.single_motor = SINGLE_MOTOR_DEFAULT
        self.only_motor: int = -1     # -1 = sequential 1-by-1 across all 4; 0..3 = lock to 1 motor
        self.active_motor: int = 0
        self._turn_target: float | None = None
        self._turn_start_pose: float = 90.0
        self._turn_elapsed: float = 0.0
        self._turn_pulse_dur: float = 0.0
        self._turn_dwell: float = 0.0
        self.stream_speed = DEFAULT_STREAM_SPEED
        self.pulse_power = DEFAULT_PULSE_POWER
        self.hold_ms = DEFAULT_HOLD_MS
        self.neutrals = [SERVO_STOP_DEFAULT] * len(SERVOS)
        self.pose = list(HOME_POSE)
        self._lock = threading.Lock()
        threading.Thread(target=self._run, daemon=True).start()

    # ------------------------------------------------------------- controls
    def load(self, motion):
        with self._lock:
            self.motion = motion
            self.t = 0.0
            self._turn_target = None
            self._turn_elapsed = 0.0
            self._turn_pulse_dur = 0.0
            self._turn_dwell = 0.0
            self.active_motor = self.only_motor if self.only_motor in (0, 1, 2, 3) else 0
            self.state = "stopped"

    def play(self):
        if self.motion is None:
            return False
        with self._lock:
            if self.state != "playing":
                if self.t >= self.motion.duration:
                    self.t = 0.0
                self._turn_target = None
                self._turn_elapsed = 0.0
                self._turn_pulse_dur = 0.0
                self._turn_dwell = 0.0
                if self.only_motor in (0, 1, 2, 3):
                    self.active_motor = self.only_motor
                self.state = "playing"
                mode_tag = (
                    f"ONLY {SERVOS[self.only_motor]['name']}"
                    if self.only_motor in (0, 1, 2, 3)
                    else ("1-by-1 smooth pulse" if self.single_motor else "sequential pulse")
                )
                self._log(f"Playback started (power={self.pulse_power}%, hold={self.hold_ms}ms, {mode_tag})", "ok")
        return True

    def pause(self):
        with self._lock:
            self.state = "paused"
            self._turn_target = None
            self._turn_dwell = 0.0
            self.link.clear_queue()

    def stop(self):
        with self._lock:
            self.state = "stopped"
            self.t = 0.0
            self._turn_target = None
            self._turn_dwell = 0.0
            self.link.clear_queue()

    def set_only_motor(self, motor_idx: int):
        with self._lock:
            self.only_motor = int(motor_idx) if int(motor_idx) in (0, 1, 2, 3) else -1
            if self.only_motor >= 0:
                self.single_motor = True
                self.active_motor = self.only_motor
            self._turn_target = None
            self._turn_dwell = 0.0

    def seek(self, t: float):
        with self._lock:
            if self.motion is not None:
                self.t = max(0.0, min(float(t), self.motion.duration))
                self._turn_target = None

    def set_manual_motor(self, idx: int, angle: float):
        """Move strictly one motor manually (pauses playback & flushes queue)."""
        with self._lock:
            if self.state == "playing":
                self.state = "paused"
            self._turn_target = None
            self.link.clear_queue()
            self.active_motor = int(idx)
            self.pose[idx] = float(angle)

    def nudge_visual_pose(self, idx: int, delta_deg: float):
        """Update the visual pose indicator clamped to safe UI bounds."""
        with self._lock:
            s = SERVOS[idx]
            self.active_motor = int(idx)
            self.pose[idx] = max(float(s["min"]), min(float(s["max"]), self.pose[idx] + float(delta_deg)))

    def set_manual_pose(self, pose):
        with self._lock:
            if self.state == "playing":
                self.state = "paused"
            self._turn_target = None
            self.link.clear_queue()
            self.pose = [float(a) for a in pose]

    # ---------------------------------------------------------------- loop
    def _step_single_motor_turn(self, dt: float):
        m = self.motion
        if m is None:
            return
        if self.only_motor in (0, 1, 2, 3):
            self.active_motor = self.only_motor
        am = self.active_motor % len(SERVOS)

        # Start of this motor's turn: compute delta & emit ONE smooth ramp pulse
        if self._turn_target is None:
            idx = min(int(self.t / m.dt), len(m.angles) - 1)
            target = float(round(m.angles[idx][am]))
            cur = self.pose[am]
            delta = target - cur
            self._turn_target = target
            self._turn_start_pose = cur
            self._turn_elapsed = 0.0
            self._turn_dwell = 0.0

            if abs(delta) >= 3.0:
                sign = 1 if delta > 0 else -1
                val = compute_pulse_val(am, sign, self.neutrals[am], self.pulse_power)
                hold_ms = int(max(60, min(200, 50 + abs(delta) * 4.0)))
                self._turn_pulse_dur = (2.0 * RAMP_DURATION_S) + (hold_ms / 1000.0)
                self.link.clear_queue()
                if self.link.connected:
                    self.link.send(f"J{am},{val},{hold_ms}")
            else:
                # Tiny delta -> skip pulse so motor stays calm at 94
                self._turn_pulse_dur = 0.0
                self.pose[am] = target

        # Animate visual pose smoothly across the full physical pulse duration
        if self._turn_pulse_dur > 0.0 and self._turn_elapsed < self._turn_pulse_dur:
            self._turn_elapsed += dt
            frac = min(1.0, self._turn_elapsed / self._turn_pulse_dur)
            # Smoothstep matches ramp-up / hold / ramp-down visually
            s_frac = frac * frac * (3.0 - 2.0 * frac)
            self.pose[am] = self._turn_start_pose + (self._turn_target - self._turn_start_pose) * s_frac
            return

        # Pulse finished & servo back at SERVO_STOP (94): wait calm pause before next motor
        self.pose[am] = self._turn_target
        self._turn_dwell += dt
        if self._turn_dwell >= INTER_MOTOR_DWELL_S:
            self._turn_target = None
            self._turn_elapsed = 0.0
            self._turn_pulse_dur = 0.0
            self._turn_dwell = 0.0
            if self.only_motor not in (0, 1, 2, 3):
                self.active_motor = (self.active_motor + 1) % len(SERVOS)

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
                            self._turn_target = None
                            self._log("Playback finished", "info")
                    if self.state == "playing":
                        # Always enforce strict 1-motor-at-a-time ramp pulses on continuous servos
                        self._step_single_motor_turn(dt)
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
            "pulse_power": self.pulse_power,
            "hold_ms": self.hold_ms,
            "neutrals": list(self.neutrals),
        }
