"""Shared configuration for the robotic-arm dashboard.

Tightened ("lessed") safe angles and ultra-slow default speeds (14 deg/s)
with strict one-motor-at-a-time execution for direct STM32 5V USB power.
Keep SERVOS limits in sync with Core/Inc/servo.h.
"""

BAUDRATE = 115200

# Order matters: index 0..3 == Base (Basement), Shoulder, Elbow, Claw.
SERVOS = [
    {"key": "base",     "name": "Basement", "motion": "Left / Right Circular", "cmd": "B", "pin": "D12 / PA6 (TIM3_CH1)", "min": 55, "max": 125, "home": 90,  "color": "#00e5ff"},
    {"key": "shoulder", "name": "Shoulder", "motion": "Up / Down Lift",        "cmd": "S", "pin": "D11 / PA7 (TIM3_CH2)", "min": 60, "max": 120, "home": 90,  "color": "#ff2bd6"},
    {"key": "elbow",    "name": "Elbow",    "motion": "Up / Down Forearm",     "cmd": "E", "pin": "D10 / PB6 (TIM4_CH1)", "min": 60, "max": 120, "home": 90,  "color": "#ffd400"},
    {"key": "claw",     "name": "Claw",     "motion": "Open / Close Gripper",  "cmd": "G", "pin": "D6 / PB10 (TIM2_CH3)", "min": 60, "max": 110, "home": 105, "color": "#39ff88"},
]

CLAW_OPEN = 110
CLAW_CLOSED = 60

HOME_POSE = [s["home"] for s in SERVOS]

# Playback / streaming (ultra-slow, smooth, wait-until-finished 1-motor turns)
SINGLE_MOTOR_DEFAULT = True
INTER_MOTOR_DWELL_S = 0.70    # calm pause after active motor finishes before next motor starts
PLAYER_TICK_S = 0.02          # player thread period (50 Hz)
STREAM_PERIOD_S = 0.10        # gentle serial command pacing
DEFAULT_STREAM_SPEED = 6      # ultra-slow 6 deg/s during file playback
DEFAULT_MANUAL_SPEED = 6      # ultra-slow 6 deg/s for manual & directional moves

MAX_UPLOAD_MB = 300
