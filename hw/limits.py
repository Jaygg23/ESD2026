"""Actuator and safety limits — the only place these numbers live (AGENTS.md section 3-2).

Changing any value here needs an approved plan and a `rules:` or `hw:` commit
that says which value moved from what to what.
"""

# GPIO12 Fan PWM duty cycle limits [0.0 .. 1.0]
# Approved by student decision on 2026-12-09 12:52 (7V battery supply, 0~100% range authorized)
FAN_GPIO_BCM = 12
FAN_PWM_FREQ_HZ = 250       # Smooth DMA PWM frequency for YDM4010S05 brushless DC fan
FAN_MIN_DUTY = 0.0
FAN_MAX_DUTY = 1.0

# Maximum duty change per control step at 30 Hz (prevents violent current/thrust spikes)
FAN_MAX_SLEW_PER_STEP = 0.12

# Valid target setpoint height bounds inside visible 10-40 cm acrylic tube scale [cm]
# Heights are TRUE ball-centre heights (calib.py height_correction_points, v4 spec).
# 2026-12-11: white-board ticks at 5 cm steps. 2026-12-12 (student): 5 cm dropped (physical limit),
# HEIGHT_MAX_CM 42.0 -> 44.0 because the ceiling is now in true cm (old 42 reading ~ true 37).
HEIGHT_MIN_CM = 0.0
HEIGHT_MAX_CM = 44.0
VALID_SETPOINTS_CM = (10, 15, 20, 25, 30, 35, 40)

# Vision loss safety: consecutive undetected frames before automatic safe ramp-down / cutoff
LOST_BALL_MAX_FRAMES = 15   # 0.5 s at 30 Hz

# Safe Q-learning PID parameter bounds (prevents unstable gains on physical hardware)
KP_BOUNDS = (0.002, 0.060)
KI_BOUNDS = (0.000, 0.030)
KD_BOUNDS = (0.000, 0.040)

# Seconds a command may sit continuously at max limit with height < 1.0 cm before stall cutoff
STALL_TIMEOUT_S = 5.0


def clamp(value: float, low: float, high: float, name: str = "command") -> tuple[float, bool]:
    """Clip a command into [low, high] and report whether it was clipped.

    Returns (clipped_value, was_clipped). Log was_clipped: a controller that
    keeps hitting its limits is saturating, and the log should show it.
    """
    if low > high:
        raise ValueError(f"{name}: low limit {low} is above high limit {high}")
    if value < low:
        return low, True
    if value > high:
        return high, True
    return value, False
