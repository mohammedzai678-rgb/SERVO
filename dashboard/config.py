"""Shared configuration for the robotic-arm dashboard.

Keep SERVOS limits & pins in sync with Core/Inc/servo.h (the STM32 firmware
also clamps every command to these non-extreme safe limits and enforces
strict single-motor-at-a-time motion for direct Nucleo 5V operation).
"""

BAUDRATE = 115200

# Order matters: index 0..3 == Base, Shoulder, Elbow, Claw.
SERVOS = [
    {"key": "base",     "name": "Base",     "cmd": "B", "pin": "D12 / PA6 (TIM3_CH1)", "min": 30, "max": 150, "home": 90,  "color": "#00e5ff"},
    {"key": "shoulder", "name": "Shoulder", "cmd": "S", "pin": "D11 / PA7 (TIM3_CH2)", "min": 35, "max": 145, "home": 90,  "color": "#ff2bd6"},
    {"key": "elbow",    "name": "Elbow",    "cmd": "E", "pin": "D10 / PB6 (TIM4_CH1)", "min": 35, "max": 145, "home": 90,  "color": "#ffd400"},
    {"key": "claw",     "name": "Claw",     "cmd": "G", "pin": "D6 / PB10 (TIM2_CH3)", "min": 45, "max": 125, "home": 125, "color": "#39ff88"},
]

CLAW_OPEN = 125
CLAW_CLOSED = 45

HOME_POSE = [s["home"] for s in SERVOS]

# Playback / streaming (tuned for smooth, low-current Nucleo 5V direct power)
SINGLE_MOTOR_DEFAULT = True
SINGLE_MOTOR_SLOT_S = 0.65    # seconds each motor gets per turn during file playback
PLAYER_TICK_S = 0.02          # player thread period (50 Hz)
STREAM_PERIOD_S = 0.06        # max command rate to board (~16 Hz, gentle on 5V)
DEFAULT_STREAM_SPEED = 110    # deg/s sent with "V" before playback
DEFAULT_MANUAL_SPEED = 60     # deg/s for manual slider moves

MAX_UPLOAD_MB = 300
