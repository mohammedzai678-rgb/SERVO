"""Shared configuration for the continuous-rotation robotic-arm dashboard.

Matches the proven STM32 calibration in Core/Inc/servo.h:
  - Pulse formula : 500 + (value * 1900) / 180  (us)
  - SERVO_STOP    : 94  (1492 us neutral deadband stop)
  - Directions    : 70 (Left / Up / Forward / Close), 110 (Right / Down / Backward / Open)
  - Ramp profile  : 30 steps x 10 ms up -> 120 ms hold -> 30 steps x 10 ms down -> 94
  - Strictly ONE motor moves at a time (safe on direct STM32 5V USB power).
"""

BAUDRATE = 115200

# Continuous-servo proven calibration constants (sync with Core/Inc/servo.h)
SERVO_STOP_DEFAULT = 94
SERVO_STOP_MIN = 75
SERVO_STOP_MAX = 115
SERVO_VAL_MIN_SAFE = 60
SERVO_VAL_MAX_SAFE = 125

RAMP_STEPS = 30
RAMP_DELAY_MS = 10
RAMP_DURATION_S = (RAMP_STEPS * RAMP_DELAY_MS) / 1000.0  # 0.30 s accel + 0.30 s decel
DEFAULT_HOLD_MS = 120
DEFAULT_PULSE_POWER = 100  # 100% == exact proven 70 / 110 offsets around 94

# Order matters: index 0..3 == Base (Basement), Shoulder, Elbow, Claw.
SERVOS = [
    {
        "key": "base", "name": "Basement", "motion": "Left / Right Circular",
        "cmd": "B", "pin": "D12 / PA6 (TIM3_CH1)",
        "min": 55, "max": 125, "home": 90, "color": "#00e5ff",
        "neutral": SERVO_STOP_DEFAULT, "neg_val": 70, "pos_val": 110,
        "neg_cmd": "L", "pos_cmd": "R",
    },
    {
        "key": "shoulder", "name": "Shoulder", "motion": "Up / Down Lift",
        "cmd": "S", "pin": "D11 / PA7 (TIM3_CH2)",
        "min": 60, "max": 120, "home": 90, "color": "#ff2bd6",
        "neutral": SERVO_STOP_DEFAULT, "neg_val": 70, "pos_val": 110,
        "neg_cmd": "U", "pos_cmd": "D",
    },
    {
        "key": "elbow", "name": "Elbow", "motion": "Forward / Backward Forearm",
        "cmd": "E", "pin": "D10 / PB6 (TIM4_CH1)",
        "min": 60, "max": 120, "home": 90, "color": "#ffd400",
        "neutral": SERVO_STOP_DEFAULT, "neg_val": 70, "pos_val": 110,
        "neg_cmd": "F", "pos_cmd": "B",
    },
    {
        "key": "claw", "name": "Claw", "motion": "Open / Close Gripper",
        "cmd": "G", "pin": "D6 / PB10 (TIM2_CH3)",
        "min": 60, "max": 110, "home": 90, "color": "#39ff88",
        "neutral": SERVO_STOP_DEFAULT, "neg_val": 70, "pos_val": 110,
        "neg_cmd": "C", "pos_cmd": "O",
    },
]

CLAW_OPEN = 110
CLAW_CLOSED = 60

HOME_POSE = [s["home"] for s in SERVOS]

# Playback / streaming (smooth 1-motor-at-a-time ramp-hold-ramp pulses)
SINGLE_MOTOR_DEFAULT = True
INTER_MOTOR_DWELL_S = 0.25    # calm pause after 300ms decel back to 94 before next motor
PLAYER_TICK_S = 0.02          # player thread period (50 Hz)
STREAM_PERIOD_S = 0.10        # gentle serial command pacing
DEFAULT_STREAM_SPEED = 12     # playback intensity/pacing reference (2..30)
DEFAULT_MANUAL_SPEED = 12     # manual reference speed (2..30)

MAX_UPLOAD_MB = 300


def compute_pulse_val(servo_idx: int, sign: int, neutral: int | None = None, power_pct: int = DEFAULT_PULSE_POWER) -> int:
    """Compute a safe continuous-servo target value around neutral (default 94).

    At power_pct=100 and neutral=94, returns the exact proven values:
      sign < 0 -> 70  (offset -24)
      sign > 0 -> 110 (offset +16)
    """
    s = SERVOS[servo_idx]
    stop_v = SERVO_STOP_DEFAULT if neutral is None else int(neutral)
    stop_v = max(SERVO_STOP_MIN, min(SERVO_STOP_MAX, stop_v))
    base_neg_delta = s["neg_val"] - s["neutral"]  # -24
    base_pos_delta = s["pos_val"] - s["neutral"]  # +16
    scale = max(0.30, min(1.0, float(power_pct) / 100.0))
    delta = int(round((base_pos_delta if sign > 0 else base_neg_delta) * scale))
    if delta == 0:
        delta = 1 if sign > 0 else -1
    val = stop_v + delta
    return max(SERVO_VAL_MIN_SAFE, min(SERVO_VAL_MAX_SAFE, val))
