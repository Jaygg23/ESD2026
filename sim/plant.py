"""Physics-informed 2nd-order 1D ball levitation plant model & CSV system identification.

Captures:
- Pure actuator transport delay (ticks) + asymmetric fan/airflow spin-up/down lag (tau_up_s, tau_down_s)
- Nonlinear fan airflow curve vs height attenuation along the acrylic tube
- Quadratic aerodynamic drag relative to ball vertical velocity + gravity
- Floor stiction/lip threshold (higher fan thrust required to lift from floor than to hover)
"""

from __future__ import annotations

import argparse
from collections import deque
import csv
from dataclasses import asdict, dataclass
import json
import math
from pathlib import Path
import sys
from typing import Sequence

import numpy as np

ROOT = Path(__file__).resolve().parents[1]
if str(ROOT) not in sys.path:
    sys.path.insert(0, str(ROOT))

DEFAULT_PLANT_PARAMS_PATH = Path(__file__).resolve().parent / "plant_params.json"


@dataclass(frozen=True)
class PlantParams:
    h_rest_cm: float = 2.49
    h_max_cm: float = 45.0
    tau_up_s: float = 0.72
    tau_down_s: float = 0.72
    delay_ticks: int = 1
    w_dead: float = 0.15
    air_gamma: float = 1.40
    v_air_max: float = 650.0
    height_loss_per_cm: float = 0.0025
    # v4: extra airflow loss above high_loss_start_cm (true cm); 0.0 keeps the legacy fitted behaviour
    high_loss_start_cm: float = 28.0
    high_loss_per_cm: float = 0.0
    drag_coeff: float = 0.0040
    floor_stiction_accel: float = 260.0
    sensor_noise_cm: float = 0.0
    gravity_cm_s2: float = 981.0
    n_substeps: int = 6

    def to_dict(self) -> dict[str, object]:
        return asdict(self)


def scale_delay_to_rate(params: PlantParams, rate_hz: float) -> PlantParams:
    """Re-express the transport delay (fitted at 30 Hz ticks) in ticks of another loop rate."""
    k = float(rate_hz) / 30.0
    if abs(k - 1.0) < 1e-9:
        return params
    return PlantParams(**{**params.to_dict(), "delay_ticks": max(1, int(round(params.delay_ticks * k)))})


def load_plant_params(path: Path | str = DEFAULT_PLANT_PARAMS_PATH) -> PlantParams:
    """Load fitted plant parameters JSON into an immutable PlantParams object."""
    with open(path, encoding="utf-8") as f:
        d = json.load(f)
    return PlantParams(
        h_rest_cm=float(d["h_rest_cm"]),
        h_max_cm=float(d["h_max_cm"]),
        tau_up_s=float(d["tau_up_s"]),
        tau_down_s=float(d["tau_down_s"]),
        delay_ticks=int(d["delay_ticks"]),
        w_dead=float(d["w_dead"]),
        air_gamma=float(d["air_gamma"]),
        v_air_max=float(d["v_air_max"]),
        height_loss_per_cm=float(d["height_loss_per_cm"]),
        high_loss_start_cm=float(d.get("high_loss_start_cm", 28.0)),
        high_loss_per_cm=float(d.get("high_loss_per_cm", 0.0)),
        drag_coeff=float(d["drag_coeff"]),
        floor_stiction_accel=float(d["floor_stiction_accel"]),
        sensor_noise_cm=float(d.get("sensor_noise_cm", 0.0)),
        gravity_cm_s2=float(d.get("gravity_cm_s2", 981.0)),
        n_substeps=int(d.get("n_substeps", 6)),
    )


def save_plant_params(params: PlantParams, path: Path | str = DEFAULT_PLANT_PARAMS_PATH, metadata: dict[str, object] | None = None) -> None:
    out = params.to_dict()
    if metadata:
        out["fit_metadata"] = metadata
    Path(path).parent.mkdir(parents=True, exist_ok=True)
    with open(path, "w", encoding="utf-8") as f:
        json.dump(out, f, indent=2)


class BallLevitationPlant:
    """Sub-stepped 2nd-order + asymmetric motor lag levitation simulator."""

    def __init__(self, params: PlantParams | None = None, seed: int = 42):
        self.params = params or PlantParams()
        self.rng = np.random.default_rng(seed)
        self.h_cm = self.params.h_rest_cm
        self.v_cm_s = 0.0
        self.w_fan = 0.0
        self._delay_buf: deque[float] = deque([0.0] * max(1, self.params.delay_ticks + 1))

    def reset(
        self,
        h_cm: float | None = None,
        v_cm_s: float = 0.0,
        w_fan: float = 0.0,
    ) -> float:
        p = self.params
        self.h_cm = float(p.h_rest_cm if h_cm is None else max(p.h_rest_cm, min(p.h_max_cm, h_cm)))
        self.v_cm_s = float(v_cm_s)
        self.w_fan = float(max(0.0, min(1.0, w_fan)))
        self._delay_buf = deque([self.w_fan] * max(1, p.delay_ticks + 1))
        return self.h_cm

    def height_attenuation(self, height_cm: float) -> float:
        """Airflow attenuation factor along the tube (single definition shared by plant and controller)."""
        p = self.params
        loss = p.height_loss_per_cm * max(0.0, height_cm - p.h_rest_cm)
        loss += p.high_loss_per_cm * max(0.0, height_cm - p.high_loss_start_cm)
        return max(0.2, 1.0 - loss)

    def _duty_for_air_velocity(self, v_req_cm_s: float, height_cm: float) -> float:
        """Invert steady airflow curve for desired vertical air velocity at height_cm."""
        p = self.params
        h_atten = self.height_attenuation(height_cm)
        eff_ratio = max(0.0, min(1.0, v_req_cm_s / max(1e-6, p.v_air_max * h_atten)))
        norm_w = eff_ratio ** (1.0 / max(0.2, p.air_gamma))
        w_eq = p.w_dead + (1.0 - p.w_dead) * norm_w
        return max(0.0, min(1.0, w_eq))

    def hover_duty_for_height(self, height_cm: float) -> float:
        """Return equilibrium steady-state fan duty u_ff that sustains h = height_cm."""
        p = self.params
        v_req = math.sqrt(p.gravity_cm_s2 / max(1e-6, p.drag_coeff))
        return self._duty_for_air_velocity(v_req, height_cm)

    def unstick_duty(self) -> float:
        """Return minimum steady fan duty required to overcome gravity + floor stiction."""
        p = self.params
        v_req = math.sqrt((p.gravity_cm_s2 + p.floor_stiction_accel) / max(1e-6, p.drag_coeff))
        return self._duty_for_air_velocity(v_req, p.h_rest_cm)

    def step(self, requested_duty: float, dt: float = 1.0 / 30.0) -> float:
        """Advance plant by dt seconds and return (optionally noisy) height_cm."""
        p = self.params
        u_clamped = max(0.0, min(1.0, float(requested_duty)))
        self._delay_buf.append(u_clamped)
        u_eff = self._delay_buf.popleft()

        n_sub = max(1, p.n_substeps)
        dt_sub = dt / n_sub
        denom_w = max(1e-4, 1.0 - p.w_dead)

        h = self.h_cm
        v = self.v_cm_s
        w = self.w_fan

        for _ in range(n_sub):
            tau = p.tau_up_s if u_eff > w else p.tau_down_s
            tau = max(1e-3, tau)
            w += (dt_sub / tau) * (u_eff - w)
            w = max(0.0, min(1.0, w))

            w_drive = max(0.0, w - p.w_dead) / denom_w
            h_atten = self.height_attenuation(h)
            v_air = p.v_air_max * (w_drive ** p.air_gamma) * h_atten

            rel_v = v_air - v
            accel = p.drag_coeff * rel_v * abs(rel_v) - p.gravity_cm_s2

            if h <= p.h_rest_cm + 0.15 and v <= 0.0:
                accel -= p.floor_stiction_accel

            v += accel * dt_sub
            h += v * dt_sub

            if h <= p.h_rest_cm:
                h = p.h_rest_cm
                if v < 0.0:
                    v = 0.0
            elif h >= p.h_max_cm:
                h = p.h_max_cm
                if v > 0.0:
                    v = 0.0

        self.h_cm = h
        self.v_cm_s = v
        self.w_fan = w

        if p.sensor_noise_cm > 0.0:
            meas = h + float(self.rng.normal(0.0, p.sensor_noise_cm))
            return max(p.h_rest_cm, min(p.h_max_cm, meas))
        return h


def simulate_open_loop(
    duties: Sequence[float],
    params: PlantParams,
    dt: float = 1.0 / 30.0,
    h0_cm: float | None = None,
    v0_cm_s: float = 0.0,
    w0: float = 0.0,
) -> np.ndarray:
    """Deterministic open-loop rollout returning predicted height_cm array."""
    det_params = PlantParams(**{**params.to_dict(), "sensor_noise_cm": 0.0})
    plant = BallLevitationPlant(det_params)
    plant.reset(h_cm=h0_cm, v_cm_s=v0_cm_s, w_fan=w0)
    out = np.empty(len(duties), dtype=np.float64)
    for i, u in enumerate(duties):
        out[i] = plant.step(float(u), dt=dt)
    return out


def _load_sweep_segment(csv_path: Path) -> tuple[str, np.ndarray, np.ndarray, float, float]:
    """Load (name, applied_duties, measured_heights, w0, h0) from a sweep CSV."""
    with open(csv_path, encoding="utf-8") as f:
        rows = list(csv.DictReader(f))
    if not rows:
        raise ValueError(f"Empty CSV: {csv_path}")

    # For Sweep 01 (long 21 s 0.0..0.95 ramp), start at 0.80 step (row 375) so fitting focuses
    # equally on liftoff threshold (0.85 -> 0.90) vs sweeps 02/03/04.
    start_idx = 0
    if "sweep-01" in csv_path.name and len(rows) > 400:
        start_idx = 375
        w0 = float(rows[start_idx]["applied_duty"])
    else:
        w0 = 0.0

    seg = rows[start_idx:]
    duties = np.array([float(r["applied_duty"]) for r in seg], dtype=np.float64)
    heights = np.array([float(r["height_cm"]) for r in seg], dtype=np.float64)
    # Exclude safety cut zeroed final row when predicting last tick height before cutoff
    h0 = float(seg[0]["height_cm"])
    return csv_path.name, duties, heights, w0, h0


def fit_plant_to_csvs(
    csv_paths: Sequence[Path | str],
    seed: int = 42,
) -> tuple[PlantParams, dict[str, float]]:
    """Fit PlantParams to recorded fan sweep logs via random search + Nelder-Mead simplex."""
    segments = [_load_sweep_segment(Path(p)) for p in csv_paths]
    h_rest = float(np.median([seg[4] for seg in segments]))
    dt = 1.0 / 30.0

    # Fit parameter vector theta:
    # [tau_up_s, tau_down_s, w_dead, air_gamma, v_air_max, height_loss_per_cm, drag_coeff, floor_stiction_accel]
    bounds = np.array([
        [0.15, 1.30],     # tau_up_s
        [0.15, 1.50],     # tau_down_s
        [0.05, 0.35],     # w_dead
        [1.00, 2.20],     # air_gamma
        [520.0, 950.0],   # v_air_max
        [0.0, 0.0006],    # height_loss_per_cm (real 10-30cm hover duty is nearly flat)
        [0.0020, 0.0080], # drag_coeff
        [180.0, 550.0],   # floor_stiction_accel
    ], dtype=np.float64)

    def vec_to_params(vec: np.ndarray, delay_ticks: int) -> PlantParams:
        v = np.clip(vec, bounds[:, 0], bounds[:, 1])
        return PlantParams(
            h_rest_cm=round(h_rest, 3),
            h_max_cm=45.0,
            tau_up_s=float(v[0]),
            tau_down_s=float(v[1]),
            delay_ticks=delay_ticks,
            w_dead=float(v[2]),
            air_gamma=float(v[3]),
            v_air_max=float(v[4]),
            height_loss_per_cm=float(v[5]),
            drag_coeff=float(v[6]),
            floor_stiction_accel=float(v[7]),
            sensor_noise_cm=0.0,
            gravity_cm_s2=981.0,
            n_substeps=6,
        )

    def eval_loss(vec: np.ndarray, delay_ticks: int) -> tuple[float, dict[str, float]]:
        p = vec_to_params(vec, delay_ticks)
        rmses: dict[str, float] = {}
        losses = []
        # Equilibrium prior across 10..30 cm matching directly measured real hover duty ~[0.802..0.814]
        pl = BallLevitationPlant(p)
        eq_pen = 0.0
        for h_chk in (10.0, 30.0):
            uh = pl.hover_duty_for_height(h_chk)
            if uh < 0.802:
                eq_pen += 1000.0 * (0.802 - uh) ** 2
            elif uh > 0.814:
                eq_pen += 1000.0 * (uh - 0.814) ** 2

        for name, duties, heights, w0, h0 in segments:
            # Exclude final over_height cutoff tick where applied_duty jumped to 0.0 identically at trigger
            pred = simulate_open_loop(duties[:-1], p, dt=dt, h0_cm=h0, w0=w0)
            err = pred - heights[:-1]
            rmse = float(np.sqrt(np.mean(err ** 2)))
            rmses[name] = rmse
            losses.append(rmse)
        return float(np.mean(losses) + eq_pen), rmses

    def nelder_mead(x0: np.ndarray, delay_ticks: int, max_iter: int = 260) -> tuple[np.ndarray, float]:
        n = len(x0)
        step = 0.08 * (bounds[:, 1] - bounds[:, 0])
        simplex = [np.clip(x0.copy(), bounds[:, 0], bounds[:, 1])]
        for i in range(n):
            pt = x0.copy()
            pt[i] = pt[i] + step[i] if pt[i] + step[i] <= bounds[i, 1] else pt[i] - step[i]
            simplex.append(np.clip(pt, bounds[:, 0], bounds[:, 1]))
        vals = [eval_loss(s, delay_ticks)[0] for s in simplex]

        for _ in range(max_iter):
            order = np.argsort(vals)
            simplex = [simplex[i] for i in order]
            vals = [vals[i] for i in order]
            if vals[-1] - vals[0] < 1e-4:
                break
            centroid = np.mean(simplex[:-1], axis=0)
            xr = np.clip(centroid + 1.0 * (centroid - simplex[-1]), bounds[:, 0], bounds[:, 1])
            vr = eval_loss(xr, delay_ticks)[0]
            if vals[0] <= vr < vals[-2]:
                simplex[-1], vals[-1] = xr, vr
            elif vr < vals[0]:
                xe = np.clip(centroid + 2.0 * (xr - centroid), bounds[:, 0], bounds[:, 1])
                ve = eval_loss(xe, delay_ticks)[0]
                if ve < vr:
                    simplex[-1], vals[-1] = xe, ve
                else:
                    simplex[-1], vals[-1] = xr, vr
            else:
                xc = np.clip(centroid + 0.5 * (simplex[-1] - centroid), bounds[:, 0], bounds[:, 1])
                vc = eval_loss(xc, delay_ticks)[0]
                if vc < vals[-1]:
                    simplex[-1], vals[-1] = xc, vc
                else:
                    for i in range(1, n + 1):
                        simplex[i] = simplex[0] + 0.5 * (simplex[i] - simplex[0])
                        vals[i] = eval_loss(simplex[i], delay_ticks)[0]
        return simplex[0], vals[0]

    rng = np.random.default_rng(seed)
    priors = [
        np.array([0.65, 0.65, 0.10, 1.30, 620.0, 0.0002, 0.0046, 290.0]),
        np.array([0.50, 0.80, 0.15, 1.40, 660.0, 0.0005, 0.0043, 330.0]),
        np.array([0.75, 0.55, 0.12, 1.20, 600.0, 0.0001, 0.0050, 260.0]),
    ]

    best_vec = priors[0]
    best_delay = 3
    best_score = float("inf")

    for delay in (3, 4, 5, 6):
        cands = list(priors)
        for _ in range(45):
            cands.append(rng.uniform(bounds[:, 0], bounds[:, 1]))
        scored = [(eval_loss(c, delay)[0], c) for c in cands]
        scored.sort(key=lambda t: t[0])
        for _, seed_vec in scored[:2]:
            opt_vec, opt_val = nelder_mead(seed_vec, delay, max_iter=240)
            if opt_val < best_score:
                best_score = opt_val
                best_vec = opt_vec
                best_delay = delay

    best_params = vec_to_params(best_vec, best_delay)
    _, per_log_rmse = eval_loss(best_vec, best_delay)
    return best_params, per_log_rmse


def main() -> int:
    p = argparse.ArgumentParser(description="Fit or inspect 1D ball levitation plant simulator.")
    p.add_argument("--fit", nargs="+", type=Path, required=True, help="sweep CSV paths to fit")
    p.add_argument("--out", type=Path, default=DEFAULT_PLANT_PARAMS_PATH, help="output plant_params.json")
    args = p.parse_args()

    params, rmses = fit_plant_to_csvs(args.fit)
    plant = BallLevitationPlant(params)
    hover_table = {str(h): round(plant.hover_duty_for_height(float(h)), 4) for h in range(10, 41, 5)}
    meta = {
        "fitted_logs": [str(x) for x in args.fit],
        "per_log_rmse_cm": {k: round(v, 3) for k, v in rmses.items()},
        "mean_rmse_cm": round(float(np.mean(list(rmses.values()))), 3),
        "hover_duty_by_cm": hover_table,
    }
    save_plant_params(params, args.out, metadata=meta)
    print(f"Saved fitted parameters to {args.out}")
    print("Per-log RMSE [cm]:", meta["per_log_rmse_cm"], f"| mean={meta['mean_rmse_cm']:.3f} cm")
    print("Equilibrium hover duty table [10..40 cm]:", hover_table)
    return 0


if __name__ == "__main__":
    raise SystemExit(main())
