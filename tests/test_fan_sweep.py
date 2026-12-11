"""Dry-run & positive-control safety tests for src/ctrl/fan_sweep.py (AGENTS.md section 5-4)."""

import csv
import subprocess
import sys
import tempfile
from pathlib import Path

ROOT = Path(__file__).resolve().parents[1]
if str(ROOT) not in sys.path:
    sys.path.insert(0, str(ROOT))

from hw.limits import HEIGHT_MAX_CM, LOST_BALL_MAX_FRAMES
from src.ctrl.fan_sweep import SweepSample, parse_steps, run_fan_sweep


def test_dry_run_sweep_and_check_log():
    with tempfile.TemporaryDirectory() as tmpdir:
        out_csv = Path(tmpdir) / "sweep_dry.csv"
        summary = run_fan_sweep(
            profile=[0.0, 0.65, 0.75, 0.0],
            step_s=0.5,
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


def test_positive_control_over_height_estop():
    """Positive control: height >= HEIGHT_MAX_CM must immediately trigger emergency stop."""
    with tempfile.TemporaryDirectory() as tmpdir:
        out_csv = Path(tmpdir) / "over_height.csv"

        def inject_over_height(tick: int, rel_t: float, applied_duty: float) -> SweepSample:
            h = 10.0 if tick < 5 else (HEIGHT_MAX_CM + 1.0)
            return SweepSample(rel_t, True, 300.0, 160.0, 35.0, h, 0.2)

        summary = run_fan_sweep(
            profile=[0.80],
            step_s=1.0,
            rate_hz=30.0,
            out_csv=out_csv,
            dry_run=True,
            sensor_fn=inject_over_height,
        )
        assert summary["safety_stop"] == "over_height"
        assert summary["final_duty"] == 0.0
        assert summary["samples"] == 6
        with open(out_csv, encoding="utf-8") as f:
            rows = list(csv.DictReader(f))
        assert float(rows[-1]["applied_duty"]) == 0.0
        assert rows[-1]["safety_stop"] == "over_height"


def test_positive_control_lost_ball_estop():
    """Positive control: LOST_BALL_MAX_FRAMES undetected frames must trigger emergency stop."""
    with tempfile.TemporaryDirectory() as tmpdir:
        out_csv = Path(tmpdir) / "lost_ball.csv"

        def inject_lost_ball(tick: int, rel_t: float, applied_duty: float) -> SweepSample:
            return SweepSample(rel_t, tick < 3, 300.0, 160.0, 35.0, 10.0, 0.2)

        summary = run_fan_sweep(
            profile=[0.80],
            step_s=2.0,
            rate_hz=30.0,
            out_csv=out_csv,
            dry_run=True,
            sensor_fn=inject_lost_ball,
        )
        assert summary["safety_stop"] == "lost_ball"
        assert summary["final_duty"] == 0.0
        assert summary["samples"] == 3 + LOST_BALL_MAX_FRAMES


def test_steps_and_kick_until_cm():
    steps = parse_steps("0.0:0.2,1.0:2.0,0.82:0.3,0.0:0.2")
    assert steps == [(0.0, 0.2), (1.0, 2.0), (0.82, 0.3), (0.0, 0.2)]

    with tempfile.TemporaryDirectory() as tmpdir:
        out_csv = Path(tmpdir) / "kick_sweep.csv"

        def rising_sensor(tick: int, rel_t: float, applied_duty: float) -> SweepSample:
            # Reach 18.0 cm quickly during step 1 (ticks >= 6)
            h = 2.5 if tick < 6 else 18.5
            return SweepSample(rel_t, True, 500.0, 308.0, 75.0, h, 0.2)

        summary = run_fan_sweep(
            steps=steps,
            kick_until_cm=18.0,
            rate_hz=30.0,
            out_csv=out_csv,
            dry_run=True,
            sensor_fn=rising_sensor,
        )
        assert summary["safety_stop"] == "none"
        assert summary["kick_exit_tick"] == 6
        assert summary["final_duty"] == 0.0
        # step 0 = 6 ticks (0..5), step 1 = 1 tick (6), step 2 = 9 ticks (7..15), step 3 = 6 ticks (16..21) => 22 total
        assert summary["samples"] == 22

        with open(out_csv, encoding="utf-8") as f:
            rows = list(csv.DictReader(f))
        assert rows[6]["step_idx"] == "1" and float(rows[6]["requested_duty"]) == 1.0
        assert rows[7]["step_idx"] == "2" and float(rows[7]["requested_duty"]) == 0.82

        res = subprocess.run(
            [sys.executable, str(ROOT / "tools" / "check_log.py"), str(out_csv), "--rate", "30"],
            capture_output=True,
            text=True,
        )
        assert res.returncode == 0, f"check_log.py failed:\n{res.stdout}\n{res.stderr}"
        assert "PASS" in res.stdout


if __name__ == "__main__":
    test_dry_run_sweep_and_check_log()
    test_positive_control_over_height_estop()
    test_positive_control_lost_ball_estop()
    test_steps_and_kick_until_cm()
    print("PASS: test_fan_sweep.py all dry-run check_log and safety interlock tests passed")
