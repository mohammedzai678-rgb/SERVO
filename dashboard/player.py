"""Real-time playback of a computed motion (frames x 4 angles) to the arm.

In `single_motor` mode (default ON for direct STM32 5V USB power), ONLY ONE
motor is allowed to change at any moment: playback rotates an active turn slot
round-robin (Base -> Shoulder -> Elbow -> Claw) so every joint responds to the
extracted Brain/CSV/Image/Text/Audio signal without ever moving two motors
simultaneously.
"""

from __future__ import annotations

import threading
import time

from config import (
    DEFAULT_STREAM_SPEED,
    HOME_POSE,
    PLAYER_TICK_S,
    SERVOS,
    SINGLE_MOTOR_DEFAULT,
    SINGLE_MOTOR_SLOT_S,
)


class Player:
    def __init__(self, link, log):
        self.link = link
        self._log = log
        self.motion = None
        self.state = "stopped"      # stopped | playing | paused
        self.t = 0.0
        self.speed = 1.0
        self.loop = True
        self.single_motor = SINGLE_MOTOR_DEFAULT
        self.active_motor: int = 0
        self._slot_elapsed: float = 0.0
        self.stream_speed = DEFAULT_STREAM_SPEED
        self.pose = list(HOME_POSE)
        self._lock = threading.Lock()
        threading.Thread(target=self._run, daemon=True).start()

    # ------------------------------------------------------------- controls
    def load(self, motion):
        with self._lock:
            self.motion = motion
            self.t = 0.0
            self._slot_elapsed = 0.0
            self.active_motor = 0
            self.state = "stopped"

    def play(self):
        if self.motion is None:
            return False
        if self.state != "playing":
            if self.link.connected:
                self.link.send(f"V{int(self.stream_speed)}")
            if self.t >= self.motion.duration:
                self.t = 0.0
            self._slot_elapsed = 0.0
            self.state = "playing"
            mode_tag = "1-motor-at-a-time 5V safe" if self.single_motor else "4-motor simultaneous"
            self._log(f"Playback started ({self.speed:g}x, {mode_tag})", "ok")
        return True

    def pause(self):
        with self._lock:
            self.state = "paused"
            self.link.clear_queue()

    def stop(self):
        with self._lock:
            self.state = "stopped"
            self.t = 0.0
            self.link.clear_queue()

    def seek(self, t: float):
        if self.motion is not None:
            self.t = max(0.0, min(float(t), self.motion.duration))
            if self.state != "playing":
                self._apply_frame()

    def set_manual_motor(self, idx: int, angle: float):
        """Move strictly one motor manually (freezes playback & flushes queue)."""
        with self._lock:
            if self.state == "playing":
                self.state = "paused"
            self.link.clear_queue()
            self.active_motor = int(idx)
            self.pose[idx] = float(angle)

    def set_manual_pose(self, pose):
        with self._lock:
            if self.state == "playing":
                self.state = "paused"
            self.link.clear_queue()
            self.pose = [float(a) for a in pose]

    # ---------------------------------------------------------------- loop
    def _apply_frame(self):
        m = self.motion
        if m is None:
            return
        idx = min(int(self.t / m.dt), len(m.angles) - 1)
        target_row = m.angles[idx]

        if self.single_motor:
            am = self.active_motor % len(SERVOS)
            self.pose[am] = float(target_row[am])
            self.link.queue_single_motor(am, self.pose[am])
        else:
            self.pose = [float(a) for a in target_row]
            self.link.queue_pose(self.pose)

    def _run(self):
        last = time.perf_counter()
        while True:
            time.sleep(PLAYER_TICK_S)
            now = time.perf_counter()
            dt, last = now - last, now
            with self._lock:
                if self.state == "playing" and self.motion is not None:
                    self.t += dt * self.speed
                    if self.single_motor:
                        self._slot_elapsed += dt
                        if self._slot_elapsed >= SINGLE_MOTOR_SLOT_S:
                            self._slot_elapsed = 0.0
                            self.active_motor = (self.active_motor + 1) % len(SERVOS)
                    if self.t >= self.motion.duration:
                        if self.loop:
                            self.t %= max(self.motion.duration, 1e-6)
                        else:
                            self.t = self.motion.duration
                            self.state = "stopped"
                            self._log("Playback finished", "info")
                    self._apply_frame()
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
            "active_motor": self.active_motor,
            "active_motor_name": SERVOS[self.active_motor % len(SERVOS)]["name"],
            "stream_speed": self.stream_speed,
        }
