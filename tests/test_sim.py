"""Unit tests & positive-control physics checks for sim/plant.py (AGENTS.md section 4-6, 5-4)."""

import csv
import math
import sys
from pathlib import Path
import numpy as np

ROOT = Path(__file__).resolve().parents[1]
if str(ROOT) not in sys.path:
    sys.path.insert(0, str(ROOT))

from sim.plant import (
    BallLevitationPlant,
    PlantParams,
    load_plant_params,
    simulate_open_loop,
)


def _sweep_rmse(csv_path: Path, params: PlantParams, start_idx: int = 0) -> float:
    with open(csv_path, encoding="utf-8") as f:
        rows = list(csv.DictReader(f))[start_idx:-1]
    duties = [float(r["applied_duty"]) for r in rows]
    meas = np.array([float(r["height_cm"]) for r in rows], dtype=np.float64)
    w0 = float(rows[0]["applied_duty"]) if start_idx > 0 else 0.0
    pred = simulate_open_loop(duties, params, dt=1.0 / 30.0, h0_cm=float(rows[0]["height_cm"]), w0=w0)
    return float(np.sqrt(np.mean((pred - meas) ** 2)))


def test_fitted_replay_and_perturbation_sensitivity():
    # open-loop 30 Hz sweep logs (reading domain) are replayed with their own fit, not the 50 Hz closed-loop model
    params = load_plant_params(ROOT / "sim" / "plant_params_sweep_fit.json")
    sweep_paths = [
        ("sweep-02", ROOT / "logs" / "2026-12-11-fan-sweep-02.csv", 0),
        ("sweep-03", ROOT / "logs" / "2026-12-11-fan-sweep-03.csv", 0),
        ("sweep-04", ROOT / "logs" / "2026-12-11-fan-sweep-04.csv", 0),
    ]
    rmses = {name: _sweep_rmse(p, params, s) for name, p, s in sweep_paths}
    mean_rmse = float(np.mean(list(rmses.values())))
    for name, rmse in rmses.items():
        assert rmse < 5.0, f"{name} replay RMSE {rmse:.2f} cm exceeded 5.0 cm bound"

    # Positive control: halving airflow velocity v_air_max must degrade replay RMSE by >= 2x
    bad_params = PlantParams(**{**params.to_dict(), "v_air_max": params.v_air_max * 0.5})
    bad_mean = float(np.mean([_sweep_rmse(p, bad_params, s) for _, p, s in sweep_paths]))
    assert bad_mean >= 2.0 * mean_rmse, (
        f"Perturbation test failed: perturbed mean RMSE {bad_mean:.2f} vs baseline {mean_rmse:.2f}"
    )
    print(f"Replay RMSEs [cm]: { {k: round(v, 3) for k, v in rmses.items()} } | bad_0.5x={bad_mean:.2f}")


def _hold_windows_rmse(params, files, horizon=48, stride=25):
    """Open-loop multi-step prediction from measured (h, v) with the logged applied duty (50 Hz hold logs)."""
    k = 50.0 / 30.0
    p = PlantParams(**{**params.to_dict(), "sensor_noise_cm": 0.0, "delay_ticks": max(1, int(round(params.delay_ticks * k)))})
    errs = []
    for f in files:
        rows = list(csv.DictReader(open(f, encoding="utf-8")))
        h = np.array([float(r["height_cm"]) for r in rows])
        v = np.array([float(r["v_est_cm_s"]) for r in rows])
        u = np.array([float(r["applied_duty"]) for r in rows])
        t = np.array([float(r["t"]) for r in rows])
        ok = np.array([r["detected"] == "1" for r in rows]) & (t > 2.5) & (u > 0)
        for i in range(30, len(h) - horizon, stride):
            if not ok[i : i + horizon].all():
                continue
            plant = BallLevitationPlant(p)
            plant.reset(h_cm=float(h[i]), v_cm_s=float(v[i]), w_fan=float(u[i - 8 : i].mean()))
            hp = [plant.step(float(u[i + j]), dt=0.02) for j in range(horizon)]
            errs.append(np.array(hp) - h[i + 1 : i + 1 + horizon])
    return float(np.sqrt(np.mean(np.concatenate(errs) ** 2)))


def test_hold_log_prediction_and_positive_control():
    files = sorted((ROOT / "logs").glob("2026-12-12-v5*-pi-hold50hz-*cm.csv"))
    assert len(files) >= 7, f"expected committed 50 Hz hold logs, found {len(files)}"
    good = _hold_windows_rmse(load_plant_params(), files)
    old = _hold_windows_rmse(load_plant_params(ROOT / "sim" / "plant_params_sweep_fit.json"), files)
    print(f"50 Hz hold-log 1.0 s-ahead RMSE: identified {good:.2f} cm vs sweep-fit {old:.2f} cm")
    assert good < 4.5, good
    assert old > 1.15 * good, (old, good)  # the check can tell a wrong model from the identified one


def test_physics_positive_controls():
    params = load_plant_params()
    det_params = PlantParams(**{**params.to_dict(), "sensor_noise_cm": 0.0})

    # 1) u=0 keeps resting ball at h_rest
    p0 = BallLevitationPlant(det_params)
    p0.reset()
    for _ in range(60):
        h = p0.step(0.0)
    assert math.isclose(h, det_params.h_rest_cm, abs_tol=1e-4)

    # 2) Releasing ball at h=20cm with u=0 falls cleanly back to h_rest
    p_drop = BallLevitationPlant(det_params)
    p_drop.reset(h_cm=20.0, v_cm_s=0.0, w_fan=0.0)
    for _ in range(45):
        h = p_drop.step(0.0)
    assert math.isclose(h, det_params.h_rest_cm, abs_tol=0.1), f"Ball failed to fall to rest: h={h:.2f}"

    # 3) u=1.0 overcomes floor stiction and lifts ball well above h_rest
    p_up = BallLevitationPlant(det_params)
    p_up.reset()
    peak = 0.0
    for _ in range(90):
        peak = max(peak, p_up.step(1.0))
    assert peak > 15.0, f"u=1.0 failed to lift off: peak={peak:.2f} cm"

    # 4) Higher sustained airborne duty produces strictly higher height than lower duty
    def run_from_mid(u: float) -> float:
        p = BallLevitationPlant(det_params)
        p.reset(h_cm=15.0, v_cm_s=0.0, w_fan=u)
        for _ in range(25):
            h_res = p.step(u)
        return h_res

    assert run_from_mid(0.90) > run_from_mid(0.82) > run_from_mid(0.70)


def test_equilibrium_hover_duty():
    params = load_plant_params()
    det_params = PlantParams(**{**params.to_dict(), "sensor_noise_cm": 0.0})
    plant = BallLevitationPlant(det_params)

    for target_cm in (10.0, 15.0, 20.0, 25.0, 30.0, 35.0, 40.0):
        u_eq = plant.hover_duty_for_height(target_cm)
        plant.reset(h_cm=target_cm, v_cm_s=0.0, w_fan=u_eq)
        for _ in range(90):  # 3.0 s @ 30 Hz
            h = plant.step(u_eq)
        assert abs(h - target_cm) <= 0.5, f"Equilibrium drift at {target_cm} cm: u_eq={u_eq:.4f} -> h={h:.2f} cm"


if __name__ == "__main__":
    test_fitted_replay_and_perturbation_sensitivity()
    test_hold_log_prediction_and_positive_control()
    test_physics_positive_controls()
    test_equilibrium_hover_duty()
    print("PASS: test_sim.py all fitted replay, perturbation, physics, and hover equilibrium checks passed")
