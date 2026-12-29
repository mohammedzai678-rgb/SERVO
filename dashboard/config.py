"""Shared configuration for the 4-Servo NeuroArm Dashboard.

Matches the integrated STM32 HAL firmware in Core/Src/main.c:
  - Base     : D6  / PB10 (TIM2_CH3) -> 0 deg (Right) .. 70 deg (Center) .. 170 deg (Left)
  - Shoulder : D5  / PB4  (TIM3_CH1) -> 90 deg (Up)   .. 150 deg (Down), Return = 100 deg
  - Elbow    : D9  / PC7  (TIM3_CH2) -> 120 deg (Up)  .. 170 deg (Straight/Down), Return = 130 deg
  - Jaw/Claw : D10 / PB6  (TIM4_CH1) -> 360-deg timed open (135 / C1 / O) & close (45 / C0 / K),
                                        stops at jawStop = 90 (tunable 75..110; optional 180-deg JM1)
  - Sensors  : IR Left = A0 (PA0), IR Right = A1 (PA1), Buzzer = D7 (PA8)
  - UARTs    : USART2 USB (PA2/PA3) + USART1 ESP32 Wireless (D8=PA9 / D2=PA10) @ 115200 8N1
"""

BAUDRATE = 115200

JAW_OPEN_DEG = 135
JAW_CLOSE_DEG = 45
JAW_STOP_DEFAULT = 90
JAW_STOP_MIN = 75
JAW_STOP_MAX = 110
JAW_PULSE_MS_DEFAULT = 480

# Order matters: index 0..3 == Base, Shoulder, Elbow, Claw (Jaw).
SERVOS = [
    {
        "key": "base",
        "name": "Base",
        "motion": "Left (170°) / Center (70°) / Right (0°)",
        "cmd": "B",
        "pin": "D6 / PB10 (TIM2_CH3)",
        "min": 0,
        "max": 170,
        "signal_min": 5,
        "signal_max": 165,
        "home": 70,
        "color": "#00e5ff",
    },
    {
        "key": "shoulder",
        "name": "Shoulder",
        "motion": "Up (90°) / Down (150°)",
        "cmd": "U",
        "pin": "D5 / PB4 (TIM3_CH1)",
        "min": 80,
        "max": 160,
        "signal_min": 90,
        "signal_max": 150,
        "home": 100,
        "color": "#ff2bd6",
    },
    {
        "key": "elbow",
        "name": "Elbow",
        "motion": "Up (120°) / Straight-Down (170°)",
        "cmd": "E",
        "pin": "D9 / PC7 (TIM3_CH2)",
        "min": 95,
        "max": 175,
        "signal_min": 120,
        "signal_max": 170,
        "home": 130,
        "color": "#ffd400",
    },
    {
        "key": "claw",
        "name": "Claw (Jaw)",
        "motion": "Open (O / C1) / Close (K / C0)",
        "cmd": "G",
        "pin": "D10 / PB6 (TIM4_CH1)",
        "min": 45,
        "max": 135,
        "signal_min": 45,
        "signal_max": 135,
        "home": 45,
        "color": "#39ff88",
    },
]

CLAW_OPEN = JAW_OPEN_DEG
CLAW_CLOSED = JAW_CLOSE_DEG

# Return pose on boot / 'R' ('H'): Base=70, Shoulder=100, Elbow=130, Claw=Closed(45)
RETURN_POSE = [70, 100, 130, CLAW_CLOSED]
# Home pose ('X' / 'HOME'): Base=70, Shoulder=150, Elbow=170, Claw=Closed(45)
HOME_POSE = list(RETURN_POSE)

# Slow, smooth, wait-until-reached Brain/File playback settings
SINGLE_MOTOR_DEFAULT = True
DEFAULT_PLAYBACK_TIMELINE_SPEED = 0.5   # slow 0.5x timeline progression for brain signals
DEFAULT_STREAM_SPEED = 30               # V30 -> 30% STM32 speed (~15 deg/s arm, ~30 deg/s base)
DEFAULT_MANUAL_SPEED = 55               # V55 -> calm, smooth manual glide speed (10..200%)
INTER_WAYPOINT_DWELL_S = 0.65           # calm settle pause after reaching each target
PLAYER_TICK_S = 0.03                    # player loop period (~33 Hz)
STREAM_PERIOD_S = 0.12                  # minimum spacing on manual drag updates

MAX_UPLOAD_MB = 300
