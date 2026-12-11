"""Unit tests and positive controls for FanPWMDriver safety limits (AGENTS.md section 3-2, 5-4)."""

import math
import sys
from pathlib import Path

ROOT = Path(__file__).resolve().parents[1]
if str(ROOT) not in sys.path:
    sys.path.insert(0, str(ROOT))

from hw.fan_pwm import FanPWMDriver
from hw.limits import (
    FAN_MAX_DUTY,
    FAN_MAX_SLEW_PER_STEP,
    FAN_MIN_DUTY,
    HEIGHT_MAX_CM,
    HEIGHT_MIN_CM,
    VALID_SETPOINTS_CM,
)


def test_clamp_and_slew_and_estop():
    drv = FanPWMDriver(dry_run=True)

    # Out-of-range negative duty must clip to FAN_MIN_DUTY and flag was_clipped=True (positive control)
    duty, clipped = drv.set_duty(-0.2)
    assert duty == FAN_MIN_DUTY and clipped is True

    # Sudden jump from 0.0 -> 1.0 must be rate-limited by FAN_MAX_SLEW_PER_STEP
    duty, clipped = drv.set_duty(1.0, apply_slew_limit=True)
    assert math.isclose(duty, FAN_MAX_SLEW_PER_STEP, abs_tol=1e-9)
    assert clipped is False

    # Out-of-range >1.0 must flag was_clipped=True
    duty, clipped = drv.set_duty(1.5, apply_slew_limit=False)
    assert math.isclose(duty, FAN_MAX_DUTY, abs_tol=1e-9)
    assert clipped is True

    # Emergency stop must immediately drop output to 0.0 bypassing slew limiter
    drv.emergency_stop()
    assert drv.current_duty == 0.0

    # Target setpoint table must sit strictly inside hardware safety height bounds
    assert HEIGHT_MIN_CM <= min(VALID_SETPOINTS_CM)
    assert max(VALID_SETPOINTS_CM) <= HEIGHT_MAX_CM

    drv.close()


if __name__ == "__main__":
    test_clamp_and_slew_and_estop()
    print("PASS: test_fan_limits.py all safety limit and positive control checks passed")
