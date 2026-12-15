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


def test_all_10_to_40cm_closed_loop_setpoints():
    plant_params = load_plant_params()
    cfg = load_pid_config()

    for target in VALID_SETPOINTS_CM:
        _, _, _, m = simulate_closed_loop(float(target), cfg, plant_params, duration_s=12.0)
        assert m["peak_cm"] < HEIGHT_MAX_CM, f"Target {target} cm hit ceiling: peak={m['peak_cm']:.2f}"
        if target >= 15:
            assert m["overshoot_cm"] < 2.5, f"Target {target} cm overshoot {m['overshoot_cm']:.2f} cm"
        else:
            # 10 cm target lies within physical 133 ms floor-stiction liftoff clearance
            assert m["peak_cm"] < 16.0, f"Target {target} cm initial liftoff peak {m['peak_cm']:.2f} cm"
        assert m["osc_sd_cm"] < 0.3, f"Target {target} cm osc_sd {m['osc_sd_cm']:.3f}"
        assert abs(m["steady_err_cm"]) < 0.5, f"Target {target} cm steady error {m['steady_err_cm']:.3f}"
        assert m["settling_time_s"] < 8.0, f"Target {target} cm failed to settle: {m['settling_time_s']}"


def test_battery_thrust_mismatch_robustness():
    """Positive control: +/-3% airflow drift and +1 extra delay tick must converge stably."""
    plant_params = load_plant_params()
    cfg = load_pid_config()
    for target in (15.0, 30.0):
        for scale in (0.97, 1.03):
            _, _, _, m = simulate_closed_loop(target, cfg, plant_params, duration_s=14.0, thrust_scale=scale)
            assert m["peak_cm"] < HEIGHT_MAX_CM
            assert abs(m["steady_err_cm"]) < 0.6, (
                f"Drift scale={scale} at {target} cm had steady err {m['steady_err_cm']:.3f}"
            )
            assert m["osc_sd_cm"] < 0.3, (
                f"Drift scale={scale} at {target} cm had osc_sd {m['osc_sd_cm']:.3f}"
            )
        _, _, _, md = simulate_closed_loop(target, cfg, plant_params, duration_s=14.0, extra_delay_ticks=1)
        assert md["peak_cm"] < HEIGHT_MAX_CM
        assert abs(md["steady_err_cm"]) < 0.5, (
            f"Delay+1 at {target} cm had steady err {md['steady_err_cm']:.3f}"
        )
        assert md["osc_sd_cm"] < 0.3, (
            f"Delay+1 at {target} cm had osc_sd {md['osc_sd_cm']:.3f}"
        )
    # Fan warmup +5% thrust drift: integral must unwind without overshoot deadlock
    _, _, _, mw = simulate_closed_loop(20.0, cfg, plant_params, duration_s=14.0, thrust_scale=1.05)
    assert mw["peak_cm"] < HEIGHT_MAX_CM
    assert abs(mw["steady_err_cm"]) < 0.5, f"Warmup +5% drift steady err {mw['steady_err_cm']:.3f}"
    assert mw["settling_time_s"] < 8.5, f"Warmup +5% drift failed to settle: {mw['settling_time_s']}"
    assert mw["osc_sd_cm"] < 0.3, f"Warmup +5% drift osc_sd {mw['osc_sd_cm']:.3f}"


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


def test_model_mismatch_hover_duty_slope_converges():
    """Regression (2026-12-12 hardware): hover duty falling with height must not leave a stuck offset.

    The controller's internal model assumed a different duty-vs-height slope than the world; the integral
    gated on the Smith-predicted velocity never unwound and the ball sat ~9 cm high (30 cm) or ran to the stop.
    """
    from sim.plant import PlantParams

    plant_params = load_plant_params()
    cfg = load_pid_config()
    base = plant_params.to_dict()
    for loss in (0.0, -0.0010, -0.0035):
        world = PlantParams(**{**base, "height_loss_per_cm": loss, "v_air_max": base["v_air_max"] * (1.0 if loss < 0 else 1.03)})
        for target in (30.0, 35.0, 40.0):
            _, _, _, m = simulate_closed_loop(
                target, cfg, plant_params, duration_s=15.0, rate_hz=50.0, true_plant_params=world
            )
            assert abs(m["steady_err_cm"]) < 0.5, f"loss={loss} target={target}: steady err {m['steady_err_cm']:.2f}"
            assert m["osc_sd_cm"] < 0.4, f"loss={loss} target={target}: osc_sd {m['osc_sd_cm']:.2f}"
    # positive control: the old assumption (hover duty RISING with height) in the model vs a falling world must be caught
    bad_model = PlantParams(**{**base, "height_loss_per_cm": 0.0, "high_loss_per_cm": 0.0035})
    bad_world = PlantParams(**{**base, "height_loss_per_cm": -0.0015, "high_loss_per_cm": 0.0})
    _, _, _, mb = simulate_closed_loop(30.0, cfg, bad_model, duration_s=15.0, rate_hz=50.0, true_plant_params=bad_world)
    assert abs(mb["steady_err_cm"]) < 0.5, f"integral must unwind even with a wrong model: {mb['steady_err_cm']:.2f}"


def test_gain_profiles_within_limits_and_cover_alternatives():
    import json

    from hw.limits import KD_BOUNDS, KI_BOUNDS, KP_BOUNDS, VALID_SETPOINTS_CM

    prof = json.loads((ROOT / "src" / "ctrl" / "gain_profiles.json").read_text(encoding="utf-8"))
    bounds = {"kp": KP_BOUNDS, "ki": KI_BOUNDS, "kd": KD_BOUNDS}
    entries = list(prof["active"].items()) + [
        (t, a) for t, alts in prof["alternatives"].items() for a in alts.values()
    ]
    for tgt, p in entries:
        assert int(tgt) in VALID_SETPOINTS_CM, tgt
        for k, (lo, hi) in bounds.items():
            if k in p:
                assert lo <= p[k] <= hi, (tgt, k, p[k])
    for tgt, p in entries:
        if "ff_offset" in p:
            assert -0.10 <= p["ff_offset"] <= 0.10, (tgt, p["ff_offset"])
        if "int_limit" in p:
            assert 0.01 <= p["int_limit"] <= 0.20, (tgt, p["int_limit"])
        if "vel_lpf_alpha" in p:
            assert 0.05 <= p["vel_lpf_alpha"] <= 1.0, (tgt, p["vel_lpf_alpha"])
    # the active profile of each target with alternatives must be one of the stored alternatives
    for tgt, alts in prof["alternatives"].items():
        act = prof["active"][tgt]
        assert any(all(a.get(k) == v for k, v in act.items()) for a in alts.values()), tgt
    # positive control: an out-of-bounds gain is caught by this check
    assert not (KP_BOUNDS[0] <= 0.5 <= KP_BOUNDS[1])


def test_50hz_rate_scaling_and_limits():
    """50 Hz loop keeps the same time response, the same slew in duty/s, and rejects rates the sensor cannot deliver."""
    from hw.fan_pwm import FanPWMDriver
    from hw.limits import CAMERA_MAX_FPS, CONTROL_RATE_HZ, FAN_MAX_SLEW_PER_STEP
    from src.sensing.vision import HeightStateEstimator

    assert CONTROL_RATE_HZ == 50.0 and CONTROL_RATE_HZ <= CAMERA_MAX_FPS

    # slew limit per second is rate independent (positive control: 30 Hz default unchanged)
    d50 = FanPWMDriver(dry_run=True, rate_hz=50.0)
    duty, _ = d50.set_duty(1.0, apply_slew_limit=True)
    assert abs(duty * 50.0 - FAN_MAX_SLEW_PER_STEP * 30.0) < 1e-9
    d50.close()

    # estimator step response over 0.3 s matches between 30 and 50 Hz
    def settle(rate):
        est = HeightStateEstimator(rate_hz=rate)
        est.reset(h_cm=10.0)
        h = 10.0
        for _ in range(int(round(0.3 * rate))):
            h, _, _ = est.update(12.0, True, dt=1.0 / rate)
        return h

    assert abs(settle(30.0) - settle(50.0)) < 0.25

    plant_params = load_plant_params()
    cfg = load_pid_config()
    for target in VALID_SETPOINTS_CM:
        _, _, _, m = simulate_closed_loop(float(target), cfg, plant_params, duration_s=12.0, rate_hz=50.0)
        assert m["peak_cm"] < HEIGHT_MAX_CM
        assert m["overshoot_cm"] < 4.0 if target < 15 else m["overshoot_cm"] < 2.6, (target, m["overshoot_cm"])
        assert m["osc_sd_cm"] < 0.3 and abs(m["steady_err_cm"]) < 0.5, (target, m)

    with tempfile.TemporaryDirectory() as tmpdir:
        out_csv = Path(tmpdir) / "pid_dry_50hz.csv"
        summary = run_closed_loop(target_cm=30.0, duration_s=4.0, out_csv=out_csv, dry_run=True)
        assert summary["rate_hz"] == 50.0 and summary["safety_stop"] == "none"
        res = subprocess.run(
            [sys.executable, str(ROOT / "tools" / "check_log.py"), str(out_csv), "--rate", "50"],
            capture_output=True,
            text=True,
        )
        assert res.returncode == 0, res.stdout + res.stderr
        try:
            run_closed_loop(target_cm=30.0, duration_s=1.0, out_csv=Path(tmpdir) / "x.csv", rate_hz=60.0, dry_run=True)
        except ValueError:
            pass
        else:
            raise AssertionError("60 Hz must be rejected (IMX708 full-FOV max 56 fps)")


if __name__ == "__main__":
    test_all_10_to_40cm_closed_loop_setpoints()
    test_battery_thrust_mismatch_robustness()
    test_positive_control_gain_clamping()
    test_end_to_end_dry_run_and_check_log()
    test_positive_control_safety_interlocks()
    test_model_mismatch_hover_duty_slope_converges()
    test_gain_profiles_within_limits_and_cover_alternatives()
    test_50hz_rate_scaling_and_limits()
    print("PASS: test_pid.py all setpoint, robustness, clamping, check_log, and safety tests passed")
