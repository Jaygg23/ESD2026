"""Full-state Feedforward + Actuator-Lag Lead + Anti-Windup PID Controller.

Follows AGENTS.md sections 3-2 & 8-D:
- All height & gain bounds strictly imported and clamped via `hw/limits.py`
- Equilibrium feedforward u_ff(target_cm) and fan-lag observer queried from `sim/plant.py`
- Floor-stiction launch assist + conditional anti-windup + derivative on velocity
"""

from __future__ import annotations

import argparse
from dataclasses import asdict, dataclass
import json
import math
from pathlib import Path
import sys
from typing import Sequence

import numpy as np

ROOT = Path(__file__).resolve().parents[2]
if str(ROOT) not in sys.path:
    sys.path.insert(0, str(ROOT))

from hw.limits import (
    FAN_MAX_DUTY,
    FAN_MAX_SLEW_PER_STEP,
    FAN_MIN_DUTY,
    HEIGHT_MAX_CM,
    HEIGHT_MIN_CM,
    KD_BOUNDS,
    KI_BOUNDS,
    KP_BOUNDS,
    VALID_SETPOINTS_CM,
    clamp,
)
from sim.plant import BallLevitationPlant, PlantParams, load_plant_params

DEFAULT_PID_PARAMS_PATH = Path(__file__).resolve().parent / "pid_params.json"


@dataclass(frozen=True)
class PIDConfig:
    kp: float = 0.034
    ki: float = 0.022
    kd: float = 0.013
    kw: float = 4.20
    ff_offset: float = 0.0
    launch_duty: float = 1.0
    launch_unstick_h_cm: float = 2.75
    brake_max_target_cm: float = 12.5
    brake_w_margin: float = 0.045
    int_band_cm: float = 8.0
    int_limit: float = 0.08
    vel_lpf_alpha: float = 1.0

    def clamped(self) -> PIDConfig:
        kp_c, _ = clamp(self.kp, KP_BOUNDS[0], KP_BOUNDS[1], "kp")
        ki_c, _ = clamp(self.ki, KI_BOUNDS[0], KI_BOUNDS[1], "ki")
        kd_c, _ = clamp(self.kd, KD_BOUNDS[0], KD_BOUNDS[1], "kd")
        return PIDConfig(
            kp=float(kp_c),
            ki=float(ki_c),
            kd=float(kd_c),
            kw=float(max(0.0, min(8.0, self.kw))),
            ff_offset=float(max(-0.10, min(0.10, self.ff_offset))),
            launch_duty=float(max(FAN_MIN_DUTY, min(FAN_MAX_DUTY, self.launch_duty))),
            launch_unstick_h_cm=float(max(2.54, min(6.0, self.launch_unstick_h_cm))),
            brake_max_target_cm=float(max(0.0, min(40.0, self.brake_max_target_cm))),
            brake_w_margin=float(max(0.0, min(0.20, self.brake_w_margin))),
            int_band_cm=float(max(1.0, min(20.0, self.int_band_cm))),
            int_limit=float(max(0.01, min(0.20, self.int_limit))),
            vel_lpf_alpha=float(max(0.05, min(1.0, self.vel_lpf_alpha))),
        )

    def to_dict(self) -> dict[str, object]:
        return asdict(self)


def load_pid_config(path: Path | str = DEFAULT_PID_PARAMS_PATH) -> PIDConfig:
    with open(path, encoding="utf-8") as f:
        d = json.load(f)
    return PIDConfig(
        kp=float(d["kp"]),
        ki=float(d["ki"]),
        kd=float(d["kd"]),
        kw=float(d.get("kw", 4.2)),
        ff_offset=float(d.get("ff_offset", 0.0)),
        launch_duty=float(d.get("launch_duty", 1.0)),
        launch_unstick_h_cm=float(d.get("launch_unstick_h_cm", 2.75)),
        brake_max_target_cm=float(d.get("brake_max_target_cm", 12.5)),
        brake_w_margin=float(d.get("brake_w_margin", 0.045)),
        int_band_cm=float(d.get("int_band_cm", 8.0)),
        int_limit=float(d.get("int_limit", 0.08)),
        vel_lpf_alpha=float(d.get("vel_lpf_alpha", 1.0)),
    ).clamped()


def save_pid_config(
    cfg: PIDConfig,
    path: Path | str = DEFAULT_PID_PARAMS_PATH,
    metadata: dict[str, object] | None = None,
) -> None:
    out = cfg.clamped().to_dict()
    if metadata:
        out["tune_metadata"] = metadata
    Path(path).parent.mkdir(parents=True, exist_ok=True)
    with open(path, "w", encoding="utf-8") as f:
        json.dump(out, f, indent=2)


@dataclass
class ControlStep:
    u_cmd: float
    was_clipped: bool
    err_cm: float
    p_term: float
    i_term: float
    d_term: float
    w_term: float
    u_ff: float
    mode: str
    w_hat: float


class BallLevitationController:
    """Feedforward + internal airflow observer + anti-windup PID controller."""

    def __init__(self, config: PIDConfig | None = None, plant_params: PlantParams | None = None):
        self.config = (config or PIDConfig()).clamped()
        self.plant_params = plant_params or load_plant_params()
        self._plant_model = BallLevitationPlant(self.plant_params)
        self.w_hat = 0.0
        self._integral = 0.0
        self._vel_filt = 0.0
        self._vel_init = False
        self._phase = "launch"
        self._seated_ticks = 0
        self._last_u_raw = 0.0
        self._last_clipped = False

    def reset(self, w_init: float = 0.0) -> None:
        self.w_hat = float(max(0.0, min(1.0, w_init)))
        self._integral = 0.0
        self._vel_filt = 0.0
        self._vel_init = False
        self._phase = "launch"
        self._seated_ticks = 0
        self._last_u_raw = 0.0
        self._last_clipped = False

    def set_gains(self, kp: float, ki: float, kd: float, kw: float | None = None) -> tuple[bool, bool, bool]:
        """Update PID gains dynamically while enforcing hw/limits.py gain bounds."""
        kp_c, kp_clip = clamp(kp, KP_BOUNDS[0], KP_BOUNDS[1], "kp")
        ki_c, ki_clip = clamp(ki, KI_BOUNDS[0], KI_BOUNDS[1], "ki")
        kd_c, kd_clip = clamp(kd, KD_BOUNDS[0], KD_BOUNDS[1], "kd")
        new_kw = self.config.kw if kw is None else float(max(0.0, min(8.0, kw)))
        self.config = PIDConfig(
            **{**self.config.to_dict(), "kp": kp_c, "ki": ki_c, "kd": kd_c, "kw": new_kw}
        ).clamped()
        return kp_clip, ki_clip, kd_clip

    def notify_applied_duty(self, applied_duty: float, dt: float = 1.0 / 30.0) -> float:
        """Advance internal fan-state observer w_hat using actual slew-limited duty."""
        u = float(max(0.0, min(1.0, applied_duty)))
        tau = self.plant_params.tau_up_s if u > self.w_hat else self.plant_params.tau_down_s
        tau = max(1e-3, tau)
        self.w_hat += (dt / tau) * (u - self.w_hat)
        self.w_hat = float(max(0.0, min(1.0, self.w_hat)))
        return self.w_hat

    def update(
        self,
        target_cm: float,
        h_est_cm: float,
        v_est_cm_s: float,
        dt: float = 1.0 / 30.0,
    ) -> ControlStep:
        """Compute next PWM duty command [0.0, 1.0] for given state estimate."""
        cfg = self.config
        ref_cm, _ = clamp(float(target_cm), HEIGHT_MIN_CM, HEIGHT_MAX_CM, "target_cm")
        err_cm = ref_cm - float(h_est_cm)

        if not self._vel_init:
            self._vel_filt = float(v_est_cm_s)
            self._vel_init = True
        else:
            a = cfg.vel_lpf_alpha
            self._vel_filt = a * float(v_est_cm_s) + (1.0 - a) * self._vel_filt

        u_ff = self._plant_model.hover_duty_for_height(ref_cm) + cfg.ff_offset

        # Phase transitions: launch (overcome stiction) -> optional catch-brake -> track
        h_lift = max(0.0, ref_cm - self.plant_params.h_rest_cm)
        eff_unstick_h = min(cfg.launch_unstick_h_cm, self.plant_params.h_rest_cm + 0.08 + 0.03 * h_lift)

        if ref_cm <= self.plant_params.h_rest_cm + 0.5:
            self._phase = "track"
        elif self._phase == "launch":
            if h_est_cm >= eff_unstick_h or self._vel_filt >= 1.5:
                self._phase = "brake" if ref_cm <= cfg.brake_max_target_cm else "track"
                self._seated_ticks = 0
        elif self._phase == "brake":
            margin = cfg.brake_w_margin + 0.003 * max(0.0, ref_cm - 5.0)
            if self.w_hat <= u_ff + margin or self._vel_filt <= -1.0:
                self._phase = "track"
        elif self._phase == "track":
            if (
                ref_cm > eff_unstick_h + 0.5
                and h_est_cm <= self.plant_params.h_rest_cm + 0.25
                and abs(self._vel_filt) < 1.0
            ):
                self._seated_ticks += 1
                if self._seated_ticks >= 25:
                    self._phase = "launch"
                    self._seated_ticks = 0
            else:
                self._seated_ticks = 0

        if self._phase == "launch":
            stage2_duty = min(cfg.launch_duty, 0.905 + 0.010 * h_lift)
            raw_launch = cfg.launch_duty if self.w_hat < 0.85 else stage2_duty
            u_cmd, was_clipped = clamp(raw_launch, FAN_MIN_DUTY, FAN_MAX_DUTY, "launch_duty")
            self._last_u_raw = raw_launch
            self._last_clipped = was_clipped
            return ControlStep(
                u_cmd=u_cmd,
                was_clipped=was_clipped,
                err_cm=err_cm,
                p_term=0.0,
                i_term=self._integral,
                d_term=0.0,
                w_term=0.0,
                u_ff=u_ff,
                mode="launch",
                w_hat=self.w_hat,
            )

        if self._phase == "brake":
            self._last_u_raw = 0.0
            self._last_clipped = False
            return ControlStep(
                u_cmd=0.0,
                was_clipped=False,
                err_cm=err_cm,
                p_term=0.0,
                i_term=self._integral,
                d_term=0.0,
                w_term=0.0,
                u_ff=u_ff,
                mode="brake",
                w_hat=self.w_hat,
            )

        # Airborne closed-loop feedback with conditional anti-windup
        p_term = cfg.kp * err_cm
        d_term = -cfg.kd * self._vel_filt
        w_term = -cfg.kw * (self.w_hat - u_ff)

        if abs(err_cm) <= cfg.int_band_cm and cfg.ki > 0.0:
            sat_high = self._last_clipped and (self._last_u_raw >= FAN_MAX_DUTY) and (err_cm > 0.0)
            sat_low = self._last_clipped and (self._last_u_raw <= FAN_MIN_DUTY) and (err_cm < 0.0)
            if not (sat_high or sat_low):
                self._integral = float(
                    max(-cfg.int_limit, min(cfg.int_limit, self._integral + cfg.ki * err_cm * dt))
                )

        i_term = self._integral
        u_raw = u_ff + p_term + i_term + d_term + w_term
        u_cmd, was_clipped = clamp(u_raw, FAN_MIN_DUTY, FAN_MAX_DUTY, "pid_duty")
        self._last_u_raw = u_raw
        self._last_clipped = was_clipped

        return ControlStep(
            u_cmd=u_cmd,
            was_clipped=was_clipped,
            err_cm=err_cm,
            p_term=p_term,
            i_term=i_term,
            d_term=d_term,
            w_term=w_term,
            u_ff=u_ff,
            mode="track",
            w_hat=self.w_hat,
        )


def compute_step_metrics(
    ts_s: Sequence[float],
    heights_cm: Sequence[float],
    ref_cm: float,
    steady_start_s: float = 5.0,
    settle_band_cm: float = 1.5,
) -> dict[str, float]:
    """Compute canonical closed-loop step metrics per docs/metrics.md."""
    t_arr = np.asarray(ts_s, dtype=np.float64)
    h_arr = np.asarray(heights_cm, dtype=np.float64)
    if len(t_arr) < 2:
        return {
            "overshoot_cm": 0.0,
            "settling_time_s": float("inf"),
            "rmse_ss_cm": float("inf"),
            "osc_sd_cm": float("inf"),
            "steady_err_cm": float("inf"),
            "iae_cm_s": float("inf"),
            "rise_s": float("inf"),
            "peak_cm": float(h_arr[0]) if len(h_arr) else 0.0,
        }

    err = ref_cm - h_arr
    peak_cm = float(np.max(h_arr))
    overshoot_cm = max(0.0, peak_cm - ref_cm)

    # Settling time: earliest time after which |ref - h| stays <= settle_band_cm for the rest of the run
    outside = np.where(np.abs(err) > settle_band_cm)[0]
    if len(outside) == 0:
        settling_time_s = float(t_arr[0])
    elif outside[-1] == len(t_arr) - 1:
        settling_time_s = float("inf")
    else:
        settling_time_s = float(t_arr[outside[-1] + 1] - t_arr[0])

    # Rise time: 90% of step span (h0 -> ref_cm)
    h0 = float(h_arr[0])
    target90 = h0 + 0.9 * (ref_cm - h0)
    if ref_cm >= h0:
        reached = np.where(h_arr >= target90)[0]
    else:
        reached = np.where(h_arr <= target90)[0]
    rise_s = float(t_arr[reached[0]] - t_arr[0]) if len(reached) > 0 else float("inf")

    # Steady-state window (from steady_start_s or last 40% if shorter)
    t_rel = t_arr - t_arr[0]
    ss_mask = t_rel >= steady_start_s
    if not np.any(ss_mask):
        n_tail = max(2, int(round(0.4 * len(h_arr))))
        ss_slice = h_arr[-n_tail:]
    else:
        ss_slice = h_arr[ss_mask]

    ss_err_arr = ref_cm - ss_slice
    rmse_ss_cm = float(np.sqrt(np.mean(ss_err_arr ** 2)))
    steady_err_cm = float(np.mean(ss_err_arr))
    osc_sd_cm = float(np.std(ss_slice, ddof=1)) if len(ss_slice) >= 2 else 0.0

    dt_avg = float((t_arr[-1] - t_arr[0]) / max(1, len(t_arr) - 1))
    iae_cm_s = float(np.sum(np.abs(err)) * dt_avg)

    return {
        "overshoot_cm": overshoot_cm,
        "settling_time_s": settling_time_s,
        "rmse_ss_cm": rmse_ss_cm,
        "osc_sd_cm": osc_sd_cm,
        "steady_err_cm": steady_err_cm,
        "iae_cm_s": iae_cm_s,
        "rise_s": rise_s,
        "peak_cm": peak_cm,
    }


def simulate_closed_loop(
    target_cm: float,
    cfg: PIDConfig,
    plant_params: PlantParams,
    duration_s: float = 12.0,
    rate_hz: float = 30.0,
    thrust_scale: float = 1.0,
) -> tuple[np.ndarray, np.ndarray, np.ndarray, dict[str, float]]:
    """Run closed-loop simulation using exact FanPWMDriver slew limit and BallLevitationPlant."""
    p_sim = PlantParams(
        **{
            **plant_params.to_dict(),
            "v_air_max": plant_params.v_air_max * thrust_scale,
            "sensor_noise_cm": 0.0,
        }
    )
    plant = BallLevitationPlant(p_sim)
    plant.reset()
    ctrl = BallLevitationController(cfg, plant_params)
    ctrl.reset(w_init=0.0)

    dt = 1.0 / rate_hz
    n_ticks = int(round(duration_s * rate_hz)) + 1
    ts = np.empty(n_ticks, dtype=np.float64)
    hs = np.empty(n_ticks, dtype=np.float64)
    us = np.empty(n_ticks, dtype=np.float64)

    applied = 0.0
    v_prev = 0.0
    h_cur = plant.h_cm

    for k in range(n_ticks):
        ts[k] = k * dt
        hs[k] = h_cur
        step = ctrl.update(target_cm, h_cur, v_prev, dt=dt)

        # Mirror FanPWMDriver slew limiter accurately
        u_tgt, _ = clamp(step.u_cmd, FAN_MIN_DUTY, FAN_MAX_DUTY, "sim_duty")
        if u_tgt > 0.0:
            delta = u_tgt - applied
            if delta > FAN_MAX_SLEW_PER_STEP:
                applied = applied + FAN_MAX_SLEW_PER_STEP
            elif delta < -FAN_MAX_SLEW_PER_STEP:
                applied = applied - FAN_MAX_SLEW_PER_STEP
            else:
                applied = u_tgt
        else:
            applied = 0.0

        us[k] = applied
        ctrl.notify_applied_duty(applied, dt=dt)
        h_next = plant.step(applied, dt=dt)
        v_prev = (h_next - h_cur) / dt
        h_cur = h_next

    metrics = compute_step_metrics(ts, hs, ref_cm=target_cm, steady_start_s=max(5.0, duration_s - 4.0))
    return ts, hs, us, metrics


def tune_pid_on_sim(plant_params: PlantParams, seed: int = 42) -> tuple[PIDConfig, dict[str, dict[str, float]]]:
    """Search for one-shot damped (kp, ki, kd, kw, launch_unstick_h_cm) across 5..40 cm."""
    bounds = np.array([
        [0.020, 0.048],         # kp
        [0.012, KI_BOUNDS[1]],  # ki
        [0.008, 0.020],         # kd
        [2.50, 4.80],           # kw
        [2.60, 3.00],           # launch_unstick_h_cm
    ], dtype=np.float64)

    targets = list(VALID_SETPOINTS_CM)

    def vec_to_cfg(vec: np.ndarray) -> PIDConfig:
        v = np.clip(vec, bounds[:, 0], bounds[:, 1])
        return PIDConfig(
            kp=float(v[0]),
            ki=float(v[1]),
            kd=float(v[2]),
            kw=float(v[3]),
            ff_offset=0.0,
            launch_duty=1.0,
            launch_unstick_h_cm=float(v[4]),
            brake_max_target_cm=12.5,
            brake_w_margin=0.045,
            int_band_cm=8.0,
            int_limit=0.08,
            vel_lpf_alpha=1.0,
        ).clamped()

    def eval_cost(vec: np.ndarray) -> float:
        cfg = vec_to_cfg(vec)
        total = 0.0
        for scale in (1.0, 0.97, 1.03):
            weight = 1.0 if scale == 1.0 else 0.5
            for ref in targets:
                _, _, _, m = simulate_closed_loop(float(ref), cfg, plant_params, duration_s=11.0, thrust_scale=scale)
                st = m["settling_time_s"] if math.isfinite(m["settling_time_s"]) else 16.0
                over_pen = (
                    4.5 * m["overshoot_cm"]
                    + 18.0 * max(0.0, m["overshoot_cm"] - 2.0)
                    + (100.0 if m["peak_cm"] >= HEIGHT_MAX_CM else 0.0)
                )
                cost_r = over_pen + 1.4 * st + 20.0 * m["rmse_ss_cm"] + 0.15 * m["iae_cm_s"]
                total += weight * cost_r
        return float(total)

    rng = np.random.default_rng(seed)
    priors = [
        np.array([0.034, 0.022, 0.013, 4.20, 2.75]),
        np.array([0.030, 0.020, 0.012, 3.60, 2.70]),
        np.array([0.038, 0.024, 0.014, 4.50, 2.80]),
        np.array([0.028, 0.018, 0.011, 3.20, 2.75]),
    ]
    cands = list(priors)
    for _ in range(36):
        cands.append(rng.uniform(bounds[:, 0], bounds[:, 1]))

    scored = sorted(((eval_cost(c), c) for c in cands), key=lambda x: x[0])

    # Local Nelder-Mead polish around top 2 seeds
    best_vec = scored[0][1]
    best_cost = scored[0][0]
    for _, x0 in scored[:2]:
        n = len(x0)
        step = 0.10 * (bounds[:, 1] - bounds[:, 0])
        simplex = [np.clip(x0.copy(), bounds[:, 0], bounds[:, 1])]
        for i in range(n):
            pt = x0.copy()
            pt[i] = pt[i] + step[i] if pt[i] + step[i] <= bounds[i, 1] else pt[i] - step[i]
            simplex.append(np.clip(pt, bounds[:, 0], bounds[:, 1]))
        vals = [eval_cost(s) for s in simplex]
        for _ in range(60):
            order = np.argsort(vals)
            simplex = [simplex[i] for i in order]
            vals = [vals[i] for i in order]
            if vals[-1] - vals[0] < 1e-2:
                break
            centroid = np.mean(simplex[:-1], axis=0)
            xr = np.clip(centroid + 1.0 * (centroid - simplex[-1]), bounds[:, 0], bounds[:, 1])
            vr = eval_cost(xr)
            if vals[0] <= vr < vals[-2]:
                simplex[-1], vals[-1] = xr, vr
            elif vr < vals[0]:
                xe = np.clip(centroid + 2.0 * (xr - centroid), bounds[:, 0], bounds[:, 1])
                ve = eval_cost(xe)
                simplex[-1], vals[-1] = (xe, ve) if ve < vr else (xr, vr)
            else:
                xc = np.clip(centroid + 0.5 * (simplex[-1] - centroid), bounds[:, 0], bounds[:, 1])
                vc = eval_cost(xc)
                if vc < vals[-1]:
                    simplex[-1], vals[-1] = xc, vc
                else:
                    for i in range(1, n + 1):
                        simplex[i] = simplex[0] + 0.5 * (simplex[i] - simplex[0])
                        vals[i] = eval_cost(simplex[i])
        if vals[0] < best_cost:
            best_cost = vals[0]
            best_vec = simplex[0]

    best_cfg = vec_to_cfg(best_vec)
    summary: dict[str, dict[str, float]] = {}
    for ref in targets:
        _, _, _, m = simulate_closed_loop(float(ref), best_cfg, plant_params, duration_s=12.0, thrust_scale=1.0)
        summary[str(ref)] = {k: round(float(v), 3) for k, v in m.items()}
    return best_cfg, summary


def main() -> int:
    p = argparse.ArgumentParser(description="Tune or evaluate full-state feedforward PID controller.")
    p.add_argument("--tune", action="store_true", help="tune PID gains on fitted sim/plant.py across 5..40 cm")
    p.add_argument("--out", type=Path, default=DEFAULT_PID_PARAMS_PATH, help="output pid_params.json path")
    p.add_argument("--plant", type=Path, default=None, help="optional plant_params.json override")
    args = p.parse_args()

    plant_params = load_plant_params(args.plant) if args.plant else load_plant_params()
    if args.tune:
        cfg, summary = tune_pid_on_sim(plant_params)
        save_pid_config(cfg, args.out, metadata={"nominal_5_to_40cm": summary})
        print(f"Saved tuned PID config to {args.out}:")
        print(json.dumps(cfg.to_dict(), indent=2))
        print("\nSimulated step performance (nominal fitted plant, 12.0 s):")
        print(f"{'Target':>6} | {'Rise[s]':>7} | {'Over[cm]':>8} | {'Settle[s]':>9} | {'SS_Err[cm]':>10} | {'RMSE_SS':>7} | {'IAE':>6}")
        for ref in VALID_SETPOINTS_CM:
            m = summary[str(ref)]
            print(
                f"{ref:4d}cm | {m['rise_s']:7.2f} | {m['overshoot_cm']:8.2f} | "
                f"{m['settling_time_s']:9.2f} | {m['steady_err_cm']:+10.3f} | {m['rmse_ss_cm']:7.3f} | {m['iae_cm_s']:6.2f}"
            )
    else:
        cfg = load_pid_config(args.out)
        print(json.dumps(cfg.to_dict(), indent=2))
    return 0


if __name__ == "__main__":
    raise SystemExit(main())
