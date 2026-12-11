"""Unit tests & positive controls for src/ctrl/pid.py and src/ctrl/run_pid.py."""

import csv
import subprocess
import sys
import tempfile
from pathlib import Path

ROOT = Path(__file__).resolve().parents[1]
if str(ROOT) not in sys.path:
    sys.path.insert(0, str(ROOT))

from hw.limits import (
    HEIGHT_MAX_CM,
    KD_BOUNDS,
    KI_BOUNDS,
    KP_BOUNDS,
    LOST_BALL_MAX_FRAMES,
    VALID_SETPOINTS_CM,
)
from sim.plant import load_plant_params
from src.ctrl.pid import (
    BallLevitationController,
    load_pid_config,
    simulate_closed_loop,
)
from src.ctrl.run_pid import VisionSample, run_closed_loop


def test_all_5_to_40cm_closed_loop_setpoints():
    plant_params = load_plant_params()
    cfg = load_pid_config()

    for target in VALID_SETPOINTS_CM:
        _, _, _, m = simulate_closed_loop(float(target), cfg, plant_params, duration_s=12.0)
        assert m["peak_cm"] < HEIGHT_MAX_CM, f"Target {target} cm hit ceiling: peak={m['peak_cm']:.2f}"
        assert m["overshoot_cm"] < 2.5, f"Target {target} cm overshoot {m['overshoot_cm']:.2f} cm"
        assert abs(m["steady_err_cm"]) < 0.5, f"Target {target} cm steady error {m['steady_err_cm']:.3f}"
        assert m["settling_time_s"] < 10.0, f"Target {target} cm failed to settle: {m['settling_time_s']}"


def test_battery_thrust_mismatch_robustness():
    """Positive control: +/-3% airflow drift must still converge without hitting over_height."""
    plant_params = load_plant_params()
    cfg = load_pid_config()
    for target in (15.0, 30.0):
        for scale in (0.97, 1.03):
            _, _, _, m = simulate_closed_loop(target, cfg, plant_params, duration_s=14.0, thrust_scale=scale)
            assert m["peak_cm"] < HEIGHT_MAX_CM
            assert abs(m["steady_err_cm"]) < 0.6, (
                f"Drift scale={scale} at {target} cm had steady err {m['steady_err_cm']:.3f}"
            )


def test_positive_control_gain_clamping():
    """Positive control: out-of-range gains must clamp strictly to hw/limits.py bounds."""
    ctrl = BallLevitationController()
    c_kp, c_ki, c_kd = ctrl.set_gains(kp=1.0, ki=-0.5, kd=1.0)
    assert c_kp is True and c_ki is True and c_kd is True
    assert ctrl.config.kp == KP_BOUNDS[1]
    assert ctrl.config.ki == KI_BOUNDS[0]
    assert ctrl.config.kd == KD_BOUNDS[1]


def test_end_to_end_dry_run_and_check_log():
    with tempfile.TemporaryDirectory() as tmpdir:
        out_csv = Path(tmpdir) / "pid_dry_20cm.csv"
        summary = run_closed_loop(
            target_cm=20.0,
            duration_s=4.0,
            rate_hz=30.0,
            out_csv=out_csv,
            dry_run=True,
        )
        assert summary["safety_stop"] == "none"
        assert summary["final_duty"] == 0.0
        assert out_csv.exists()

        res = subprocess.run(
            [sys.executable, str(ROOT / "tools" / "check_log.py"), str(out_csv), "--rate", "30"],
            capture_output=True,
            text=True,
        )
        assert res.returncode == 0, f"check_log.py failed:\n{res.stdout}\n{res.stderr}"
        assert "PASS" in res.stdout


def test_positive_control_safety_interlocks():
    """Positive control: over_height and lost_ball trigger immediate emergency_stop."""
    with tempfile.TemporaryDirectory() as tmpdir:
        p1 = Path(tmpdir) / "estop_high.csv"
        s1 = run_closed_loop(
            target_cm=20.0,
            duration_s=1.0,
            rate_hz=30.0,
            out_csv=p1,
            dry_run=True,
            sensor_fn=lambda tick, t, u: VisionSample(True, 10.0 if tick < 4 else HEIGHT_MAX_CM + 0.5, 0.2),
        )
        assert s1["safety_stop"] == "over_height"
        assert s1["final_duty"] == 0.0
        with open(p1, encoding="utf-8") as f:
            rows1 = list(csv.DictReader(f))
        assert float(rows1[-1]["applied_duty"]) == 0.0

        p2 = Path(tmpdir) / "estop_lost.csv"
        s2 = run_closed_loop(
            target_cm=20.0,
            duration_s=2.0,
            rate_hz=30.0,
            out_csv=p2,
            dry_run=True,
            sensor_fn=lambda tick, t, u: VisionSample(tick < 2, 10.0, 0.2),
        )
        assert s2["safety_stop"] == "lost_ball"
        assert s2["final_duty"] == 0.0
        assert s2["samples"] == 2 + LOST_BALL_MAX_FRAMES


if __name__ == "__main__":
    test_all_5_to_40cm_closed_loop_setpoints()
    test_battery_thrust_mismatch_robustness()
    test_positive_control_gain_clamping()
    test_end_to_end_dry_run_and_check_log()
    test_positive_control_safety_interlocks()
    print("PASS: test_pid.py all setpoint, robustness, clamping, check_log, and safety tests passed")
