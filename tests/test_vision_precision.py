"""Unit & positive-control tests for HeightStateEstimator in src/sensing/vision.py."""

import math
import sys
from pathlib import Path
import numpy as np

ROOT = Path(__file__).resolve().parents[1]
if str(ROOT) not in sys.path:
    sys.path.insert(0, str(ROOT))

from src.sensing.vision import HeightStateEstimator


def test_constant_velocity_ramp_tracking():
    rng = np.random.default_rng(7)
    est = HeightStateEstimator()
    est.reset(h_cm=5.0, v_cm_s=0.0)

    dt = 1.0 / 30.0
    errs = []
    vel_est = 0.0
    for k in range(1, 91):  # 3.0 s constant +20 cm/s ramp
        true_h = 5.0 + 20.0 * (k * dt)
        noisy_h = true_h + float(rng.normal(0.0, 0.03))
        h_est, vel_est, rejected = est.update(noisy_h, detected=True, dt=dt)
        assert rejected is False
        errs.append(h_est - true_h)

    rmse = float(np.sqrt(np.mean(np.square(errs))))
    assert rmse < 0.10, f"Tracking height RMSE {rmse:.4f} cm exceeded 0.10 cm"
    assert abs(vel_est - 20.0) < 1.0, f"Steady velocity error too high: {vel_est:.2f} cm/s"


def test_positive_control_outlier_spike_rejection():
    """Positive control: single-frame +15.0 cm spike must be rejected without corrupting estimate."""
    est = HeightStateEstimator()
    est.reset(h_cm=15.0, v_cm_s=0.0)
    dt = 1.0 / 30.0

    for _ in range(10):
        est.update(15.0, detected=True, dt=dt)

    h_est, v_est, rejected = est.update(30.0, detected=True, dt=dt)
    assert rejected is True, "Expected +15 cm glitch spike to be rejected"
    assert abs(h_est - 15.0) < 0.5, f"Spurious spike corrupted estimate: {h_est:.2f} cm"
    assert abs(v_est) < 2.0


def test_positive_control_dropout_coasting():
    """Positive control: brief detection dropouts coast smoothly without NaN or jump."""
    est = HeightStateEstimator()
    est.reset(h_cm=12.0, v_cm_s=15.0)
    dt = 1.0 / 30.0

    prev_h = 12.0
    for _ in range(3):
        h_est, v_est, rejected = est.update(float("nan"), detected=False, dt=dt)
        assert rejected is False
        assert math.isfinite(h_est) and math.isfinite(v_est)
        assert h_est > prev_h
        prev_h = h_est


if __name__ == "__main__":
    test_constant_velocity_ramp_tracking()
    test_positive_control_outlier_spike_rejection()
    test_positive_control_dropout_coasting()
    print("PASS: test_vision_precision.py all alpha-beta tracking and outlier checks passed")
