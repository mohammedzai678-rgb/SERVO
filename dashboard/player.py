"""Real-time playback of a computed motion (frames x 4 angles) to the arm.

In `single_motor` mode (default ON), playback moves STRICTLY ONE motor at a
time at a slow, smooth speed (`stream_speed`, default 22 deg/s):
  1. Picks ONE motor (`active_motor`, or `only_motor` if locked to 0..3).
  2. Commands that single motor to its signal target angle and interpolates
     ONLY that motor smoothly while the other 3 motors remain 100% motionless.
  3. Waits the full physical travel time + a 0.45 s calm dwell pause before
     switching the turn to the next motor.
"""

from __future__ import annotations

import threading
import time

from config import (
    DEFAULT_STREAM_SPEED,
    HOME_POSE,
    INTER_MOTOR_DWELL_S,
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
        self.speed = 1.0
        self.loop = True
        self.single_motor = SINGLE_MOTOR_DEFAULT
        self.only_motor: int = -1     # -1 = sequential 1-by-1 across all 4; 0..3 = lock to 1 motor
        self.active_motor: int = 0
        self._turn_target: float | None = None
        self._turn_dwell: float = 0.0
        self.stream_speed = DEFAULT_STREAM_SPEED
        self.pose = list(HOME_POSE)
        self._lock = threading.Lock()
        threading.Thread(target=self._run, daemon=True).start()

    # ------------------------------------------------------------- controls
    def load(self, motion):
        with self._lock:
            self.motion = motion
            self.t = 0.0
            self._turn_target = None
            self._turn_dwell = 0.0
            self.active_motor = self.only_motor if self.only_motor in (0, 1, 2, 3) else 0
            self.state = "stopped"

    def play(self):
        if self.motion is None:
            return False
        with self._lock:
            if self.state != "playing":
                if self.link.connected:
                    self.link.send(f"V{int(self.stream_speed)}")
                if self.t >= self.motion.duration:
                    self.t = 0.0
                self._turn_target = None
                self._turn_dwell = 0.0
                if self.only_motor in (0, 1, 2, 3):
                    self.active_motor = self.only_motor
                self.state = "playing"
                mode_tag = (
                    f"ONLY {SERVOS[self.only_motor]['name']}"
                    if self.only_motor in (0, 1, 2, 3)
                    else ("1-by-1 slow sequential" if self.single_motor else "4-motor simultaneous")
                )
                self._log(f"Playback started ({self.stream_speed} deg/s, {mode_tag})", "ok")
        return True

    def pause(self):
        with self._lock:
            self.state = "paused"
            self._turn_target = None
            self.link.clear_queue()

    def stop(self):
        with self._lock:
            self.state = "stopped"
            self.t = 0.0
            self._turn_target = None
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

        # Start of this motor's turn: latch ONE clean target angle & send ONCE
        if self._turn_target is None:
            idx = min(int(self.t / m.dt), len(m.angles) - 1)
            target = float(round(m.angles[idx][am]))
            self._turn_target = target
            self._turn_dwell = 0.0
            cmd_char = SERVOS[am]["cmd"]
            self.link.clear_queue()
            if self.link.connected:
                self.link.send(f"V{int(self.stream_speed)}", quiet=True)
                self.link.send(f"{cmd_char}{int(round(target))}")

        # Smoothly advance UI readout at stream_speed to match physical motor
        cur = self.pose[am]
        diff = self._turn_target - cur
        max_step = max(4.0, float(self.stream_speed)) * dt
        if abs(diff) > max_step:
            self.pose[am] = cur + (max_step if diff > 0 else -max_step)
            return

        # Reached target: hold completely still for INTER_MOTOR_DWELL_S before next motor!
        self.pose[am] = self._turn_target
        self._turn_dwell += dt
        if self._turn_dwell >= INTER_MOTOR_DWELL_S:
            self._turn_target = None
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
                        if self.single_motor:
                            self._step_single_motor_turn(dt)
                        else:
                            idx = min(int(self.t / m.dt), len(self.motion.angles) - 1)
                            self.pose = [float(a) for a in self.motion.angles[idx]]
                            self.link.queue_pose(self.pose)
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
        }
