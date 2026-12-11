"""Full-state Feedforward + Actuator-Lag Lead + Anti-Windup PID Controller.

Follows AGENTS.md sections 3-2 & 8-D:
- All height & gain bounds strictly imported and clamped via `hw/limits.py`
- Equilibrium feedforward u_ff(target_cm) and fan-lag observer queried from `sim/plant.py`
- Floor-stiction launch assist + conditional anti-windup + derivative on velocity
"""

from __future__ import annotations

import argparse
from collections import deque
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
    kp: float = 0.0125
    ki: float = 0.0030
    kd: float = 0.0028
    kw: float = 1.80
    ff_offset: float = 0.0
    launch_duty: float = 1.0
    launch_unstick_h_cm: float = 2.68
    brake_max_target_cm: float = 17.5
    brake_w_margin: float = 0.02
    brake_duty: float = 0.35
    brake_ticks_low: int = 4
    brake_ticks_mid: int = 2
    u_min_track: float = 0.45
    floor_u_min: float = 0.70
    int_band_cm: float = 12.0
    int_vmax_cm_s: float = 8.0
    int_limit: float = 0.10
    vel_lpf_alpha: float = 0.55
    # v3 hold-control options (defaults keep the legacy behaviour: glide/down-damp/cushion all off)
    glide_rate_cm_s: float = 0.0
    glide_tau_s: float = 0.55
    glide_tau_high_s: float = 0.90
    glide_min_target_cm: float = 12.0
    down_scale: float = 1.0
    down_max: float = 0.032
    down_err_band_cm: float = 3.5
    cushion_h_cm: float = 0.0
    cushion_v_cm_s: float = -1.5
    cushion_margin: float = 0.008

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
            brake_duty=float(max(0.05, min(FAN_MAX_DUTY, self.brake_duty))),
            brake_ticks_low=int(max(0, min(15, int(round(self.brake_ticks_low))))),
            brake_ticks_mid=int(max(0, min(15, int(round(self.brake_ticks_mid))))),
            u_min_track=float(max(0.05, min(0.75, self.u_min_track))),
            floor_u_min=float(max(0.05, min(0.90, self.floor_u_min))),
            int_band_cm=float(max(1.0, min(25.0, self.int_band_cm))),
            int_vmax_cm_s=float(max(0.5, min(50.0, self.int_vmax_cm_s))),
            int_limit=float(max(0.01, min(0.20, self.int_limit))),
            vel_lpf_alpha=float(max(0.05, min(1.0, self.vel_lpf_alpha))),
            glide_rate_cm_s=float(max(0.0, min(40.0, self.glide_rate_cm_s))),
            glide_tau_s=float(max(0.1, min(3.0, self.glide_tau_s))),
            glide_tau_high_s=float(max(0.1, min(3.0, self.glide_tau_high_s))),
            glide_min_target_cm=float(max(0.0, min(40.0, self.glide_min_target_cm))),
            down_scale=float(max(0.1, min(1.0, self.down_scale))),
            down_max=float(max(0.005, min(0.20, self.down_max))),
            down_err_band_cm=float(max(0.0, min(10.0, self.down_err_band_cm))),
            cushion_h_cm=float(max(0.0, min(8.0, self.cushion_h_cm))),
            cushion_v_cm_s=float(max(-20.0, min(0.0, self.cushion_v_cm_s))),
            cushion_margin=float(max(0.0, min(0.10, self.cushion_margin))),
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
        kw=float(d.get("kw", 1.80)),
        ff_offset=float(d.get("ff_offset", 0.0)),
        launch_duty=float(d.get("launch_duty", 1.0)),
        launch_unstick_h_cm=float(d.get("launch_unstick_h_cm", 2.68)),
        brake_max_target_cm=float(d.get("brake_max_target_cm", 17.5)),
        brake_w_margin=float(d.get("brake_w_margin", 0.02)),
        brake_duty=float(d.get("brake_duty", 0.35)),
        brake_ticks_low=int(d.get("brake_ticks_low", 4)),
        brake_ticks_mid=int(d.get("brake_ticks_mid", 2)),
        u_min_track=float(d.get("u_min_track", 0.45)),
        floor_u_min=float(d.get("floor_u_min", 0.70)),
        int_band_cm=float(d.get("int_band_cm", 12.0)),
        int_vmax_cm_s=float(d.get("int_vmax_cm_s", 8.0)),
        int_limit=float(d.get("int_limit", 0.10)),
        vel_lpf_alpha=float(d.get("vel_lpf_alpha", 0.55)),
        glide_rate_cm_s=float(d.get("glide_rate_cm_s", 0.0)),
        glide_tau_s=float(d.get("glide_tau_s", 0.55)),
        glide_tau_high_s=float(d.get("glide_tau_high_s", 0.90)),
        glide_min_target_cm=float(d.get("glide_min_target_cm", 12.0)),
        down_scale=float(d.get("down_scale", 1.0)),
        down_max=float(d.get("down_max", 0.032)),
        down_err_band_cm=float(d.get("down_err_band_cm", 3.5)),
        cushion_h_cm=float(d.get("cushion_h_cm", 0.0)),
        cushion_v_cm_s=float(d.get("cushion_v_cm_s", -1.5)),
        cushion_margin=float(d.get("cushion_margin", 0.008)),
    ).clamped()


_BIAS_CACHE: dict[str, dict[int, float]] = {}


def setpoint_bias_cm(target_cm: float, path: Path | str = DEFAULT_PID_PARAMS_PATH) -> float:
    """Per-setpoint visual bias [cm] added to the control reference only (logged ref_cm stays the nominal target)."""
    key = str(path)
    if key not in _BIAS_CACHE:
        try:
            with open(path, encoding="utf-8") as f:
                raw = json.load(f).get("setpoint_bias_cm", {})
            _BIAS_CACHE[key] = {int(round(float(k))): float(v) for k, v in raw.items()}
        except (OSError, ValueError):
            _BIAS_CACHE[key] = {}
    return float(_BIAS_CACHE[key].get(int(round(float(target_cm))), 0.0))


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
    """Feedforward + Smith-Predictor FIFO delay observer + anti-windup PID controller."""

    def __init__(self, config: PIDConfig | None = None, plant_params: PlantParams | None = None):
        self.config = (config or PIDConfig()).clamped()
        self.plant_params = plant_params or load_plant_params()
        self._plant_model = BallLevitationPlant(self.plant_params)
        self.w_hat = 0.0
        self._u_pipe: deque[float] = deque([0.0] * max(1, self.plant_params.delay_ticks + 1))
        self._integral = 0.0
        self._vel_filt = 0.0
        self._vel_init = False
        self._phase = "launch"
        self._brake_rem = 0
        self._launch_creep_s = 0.0
        self._seated_ticks = 0
        self._last_u_raw = 0.0
        self._last_clipped = False
        self._ref_traj: float | None = None
        self._ref_was_launch = True

    def reset(self, w_init: float = 0.0) -> None:
        w0 = float(max(0.0, min(1.0, w_init)))
        self.w_hat = w0
        self._u_pipe = deque([w0] * max(1, self.plant_params.delay_ticks + 1))
        self._integral = 0.0
        self._vel_filt = 0.0
        self._vel_init = False
        self._phase = "launch"
        self._brake_rem = 0
        self._launch_creep_s = 0.0
        self._seated_ticks = 0
        self._last_u_raw = 0.0
        self._last_clipped = False
        self._ref_traj = None
        self._ref_was_launch = True

    def _shape_reference(self, ref_target: float, h_cm: float, dt: float) -> float:
        """Glide the internal reference toward ref_target after liftoff (avoids overshoot and later sag)."""
        cfg = self.config
        if cfg.glide_rate_cm_s <= 0.0 or ref_target <= cfg.glide_min_target_cm:
            self._ref_traj = None
            self._ref_was_launch = True
            return ref_target
        if self._phase == "launch":
            self._ref_traj = min(ref_target, max(h_cm + 2.0, 8.0))
            self._ref_was_launch = True
            return self._ref_traj
        if self._ref_traj is None:
            self._ref_traj = min(ref_target, max(h_cm + 1.5, 8.0))
            self._ref_was_launch = False
        elif self._ref_was_launch:
            self._ref_traj = min(ref_target, max(h_cm + 1.5, 8.0))
            self._ref_was_launch = False
        tau = cfg.glide_tau_high_s if ref_target >= 35.0 else cfg.glide_tau_s
        diff = ref_target - self._ref_traj
        step_lim = cfg.glide_rate_cm_s * dt
        raw = diff * (dt / max(1e-3, tau)) if abs(diff) < 8.0 else math.copysign(step_lim, diff)
        self._ref_traj += max(-step_lim, min(step_lim, raw))
        return self._ref_traj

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
        """Advance Smith-Predictor FIFO pipeline and delayed fan-state observer w_hat."""
        u = float(max(0.0, min(1.0, applied_duty)))
        self._u_pipe.append(u)
        u_eff = self._u_pipe.popleft()
        tau = self.plant_params.tau_up_s if u_eff > self.w_hat else self.plant_params.tau_down_s
        tau = max(1e-3, tau)
        self.w_hat += (dt / tau) * (u_eff - self.w_hat)
        self.w_hat = float(max(0.0, min(1.0, self.w_hat)))
        return self.w_hat

    def _predict_ahead(self, h0: float, v0: float, dt: float = 1.0 / 30.0) -> tuple[float, float, float]:
        """Roll state (h, v, w) forward across in-flight delayed commands (Smith Predictor)."""
        p = self.plant_params
        h = float(h0)
        v = float(v0)
        w = float(self.w_hat)
        denom_w = max(1e-4, 1.0 - p.w_dead)
        n_sub = 2
        dt_sub = dt / n_sub
        for u_eff in self._u_pipe:
            for _ in range(n_sub):
                tau = p.tau_up_s if u_eff > w else p.tau_down_s
                w += (dt_sub / max(1e-3, tau)) * (u_eff - w)
                w = max(0.0, min(1.0, w))
                # Shift airflow evaluation by learned equilibrium offset so steady prediction stays unbiased
                w_eff = max(0.0, min(1.0, w - self._integral))
                w_drive = max(0.0, w_eff - p.w_dead) / denom_w
                h_atten = max(0.2, 1.0 - p.height_loss_per_cm * max(0.0, h - p.h_rest_cm))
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
        return h, v, w

    def update(
        self,
        target_cm: float,
        h_est_cm: float,
        v_est_cm_s: float,
        dt: float = 1.0 / 30.0,
    ) -> ControlStep:
        """Compute next PWM duty command [0.0, 1.0] using Smith-Predictor state."""
        cfg = self.config
        ref_target, _ = clamp(float(target_cm), HEIGHT_MIN_CM, HEIGHT_MAX_CM, "target_cm")
        ref_cm = self._shape_reference(ref_target, float(h_est_cm), dt)
        err_meas = ref_cm - float(h_est_cm)

        if not self._vel_init:
            self._vel_filt = float(v_est_cm_s)
            self._vel_init = True
        else:
            a = cfg.vel_lpf_alpha
            self._vel_filt = a * float(v_est_cm_s) + (1.0 - a) * self._vel_filt

        u_ff = self._plant_model.hover_duty_for_height(ref_cm) + cfg.ff_offset
        w_unstick = self._plant_model.unstick_duty()
        h_p, v_p, w_p = self._predict_ahead(float(h_est_cm), self._vel_filt, dt=dt)

        # Phase transitions: launch (overcome stiction) -> optional soft slew-brake -> track
        h_lift = max(0.0, ref_cm - self.plant_params.h_rest_cm)
        eff_unstick_h = min(cfg.launch_unstick_h_cm, self.plant_params.h_rest_cm + 0.05 + 0.008 * h_lift)

        if ref_cm <= self.plant_params.h_rest_cm + 0.5:
            self._phase = "track"
        elif self._phase == "launch":
            if w_p >= (w_unstick - 0.025) and (
                h_est_cm >= eff_unstick_h or self._vel_filt >= 1.5
            ):
                if ref_cm <= 12.5 and cfg.brake_ticks_low > 0:
                    self._phase = "brake"
                    self._brake_rem = cfg.brake_ticks_low
                elif ref_cm <= cfg.brake_max_target_cm and cfg.brake_ticks_mid > 0:
                    self._phase = "brake"
                    self._brake_rem = cfg.brake_ticks_mid
                else:
                    self._phase = "track"
                self._seated_ticks = 0
                self._launch_creep_s = 0.0
        elif self._phase == "brake":
            if self._brake_rem <= 0 or v_p <= 0.0:
                self._phase = "track"
        elif self._phase == "track":
            if (
                ref_cm > eff_unstick_h + 0.5
                and h_est_cm <= self.plant_params.h_rest_cm + 0.20
                and abs(self._vel_filt) < 1.0
            ):
                self._seated_ticks += 1
                if self._seated_ticks >= 25:
                    self._phase = "launch"
                    self._seated_ticks = 0
                    self._launch_creep_s = 0.0
            else:
                self._seated_ticks = 0

        if self._phase == "launch":
            if w_p < (w_unstick - 0.015):
                raw_launch = cfg.launch_duty
                self._launch_creep_s = 0.0
            else:
                if self.w_hat >= (w_unstick - 0.005):
                    self._launch_creep_s += dt
                raw_launch = min(
                    cfg.launch_duty,
                    w_unstick + 0.004 + 0.0015 * h_lift + 0.04 * self._launch_creep_s,
                )
            u_cmd, was_clipped = clamp(raw_launch, FAN_MIN_DUTY, FAN_MAX_DUTY, "launch_duty")
            self._last_u_raw = raw_launch
            self._last_clipped = was_clipped
            return ControlStep(
                u_cmd=u_cmd,
                was_clipped=was_clipped,
                err_cm=err_meas,
                p_term=0.0,
                i_term=self._integral,
                d_term=0.0,
                w_term=0.0,
                u_ff=u_ff,
                mode="launch",
                w_hat=self.w_hat,
            )

        if self._phase == "brake":
            self._brake_rem -= 1
            raw_brake = cfg.brake_duty
            u_cmd, was_clipped = clamp(raw_brake, FAN_MIN_DUTY, FAN_MAX_DUTY, "brake_duty")
            self._last_u_raw = raw_brake
            self._last_clipped = was_clipped
            return ControlStep(
                u_cmd=u_cmd,
                was_clipped=was_clipped,
                err_cm=err_meas,
                p_term=0.0,
                i_term=self._integral,
                d_term=0.0,
                w_term=0.0,
                u_ff=u_ff,
                mode="brake",
                w_hat=self.w_hat,
            )

        # Airborne closed-loop feedback on Smith-predicted (h_p, v_p, w_p)
        err_p = ref_cm - h_p
        p_term = cfg.kp * err_p
        d_term = -cfg.kd * v_p

        cushion_on = cfg.cushion_h_cm > 0.0
        if cushion_on:
            u_lo = cfg.u_min_track
        else:
            u_lo = cfg.floor_u_min if (h_p < 8.5 and v_p < 0.0) else cfg.u_min_track
        allow_int = (
            abs(err_meas) <= cfg.int_band_cm
            and abs(v_p) <= cfg.int_vmax_cm_s
        )
        if allow_int and cfg.ki > 0.0:
            sat_high = self._last_clipped and (self._last_u_raw >= FAN_MAX_DUTY) and (err_meas > 0.0)
            sat_low = self._last_clipped and (self._last_u_raw <= u_lo) and (err_meas < 0.0)
            if not (sat_high or sat_low):
                self._integral = float(
                    max(-cfg.int_limit, min(cfg.int_limit, self._integral + cfg.ki * err_meas * dt))
                )

        i_term = self._integral
        u_eq = u_ff + i_term
        w_term = -cfg.kw * (w_p - u_eq)
        du = p_term + d_term + w_term
        if (
            cfg.down_scale < 1.0
            and self._ref_traj is not None
            and du < 0.0
            and (ref_target - float(h_est_cm)) >= -cfg.down_err_band_cm
        ):
            du = max(-cfg.down_max, du * cfg.down_scale)
        u_raw = u_eq + du
        if (
            cushion_on
            and float(h_est_cm) < cfg.cushion_h_cm
            and self._vel_filt < cfg.cushion_v_cm_s
            and ref_target >= 4.5
        ):
            u_lo = min(FAN_MAX_DUTY, u_eq + cfg.cushion_margin)
        u_cmd, was_clipped = clamp(u_raw, u_lo, FAN_MAX_DUTY, "pid_duty")
        self._last_u_raw = u_raw
        self._last_clipped = was_clipped

        return ControlStep(
            u_cmd=u_cmd,
            was_clipped=was_clipped,
            err_cm=err_meas,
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
    extra_delay_ticks: int = 0,
) -> tuple[np.ndarray, np.ndarray, np.ndarray, dict[str, float]]:
    """Run closed-loop simulation using exact FanPWMDriver slew limit and BallLevitationPlant."""
    p_sim = PlantParams(
        **{
            **plant_params.to_dict(),
            "v_air_max": plant_params.v_air_max * thrust_scale,
            "delay_ticks": max(0, plant_params.delay_ticks + int(extra_delay_ticks)),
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
        [0.008, 0.022],         # kp
        [0.0018, 0.0055],       # ki
        [0.0018, 0.0055],       # kd
        [1.20, 2.80],           # kw
        [2.56, 2.80],           # launch_unstick_h_cm
    ], dtype=np.float64)

    targets = list(VALID_SETPOINTS_CM)

    def vec_to_cfg(vec: np.ndarray) -> PIDConfig:
        v = np.clip(vec, bounds[:, 0], bounds[:, 1])
        return PIDConfig(
            kp=float(v[0]),
            ki=float(v[1]),
            kd=float(v[2]),
            kw=float(v[3]),
            launch_unstick_h_cm=float(v[4]),
        ).clamped()

    robust_cases = [
        (0.97, 0, 0.6),
        (1.03, 0, 0.6),
        (1.00, 1, 0.6),
    ]

    def eval_cost(vec: np.ndarray) -> float:
        cfg = vec_to_cfg(vec)
        total = 0.0
        for ref in targets:
            _, _, _, m = simulate_closed_loop(float(ref), cfg, plant_params, duration_s=12.0, thrust_scale=1.0)
            st = m["settling_time_s"] if math.isfinite(m["settling_time_s"]) else 16.0
            over_excess = max(0.0, m["overshoot_cm"] - 2.0) if ref >= 15 else max(0.0, m["peak_cm"] - 15.5)
            over_pen = (
                2.5 * m["overshoot_cm"]
                + 25.0 * over_excess
                + (120.0 if m["peak_cm"] >= HEIGHT_MAX_CM else 0.0)
            )
            total += (
                over_pen
                + 1.6 * st
                + 22.0 * m["rmse_ss_cm"]
                + 28.0 * m["osc_sd_cm"]
                + 0.15 * m["iae_cm_s"]
            )
        for scale, extra_delay, weight in robust_cases:
            for ref in (10, 20, 30):
                _, _, _, m = simulate_closed_loop(
                    float(ref),
                    cfg,
                    plant_params,
                    duration_s=14.0,
                    thrust_scale=scale,
                    extra_delay_ticks=extra_delay,
                )
                st = m["settling_time_s"] if math.isfinite(m["settling_time_s"]) else 18.0
                over_excess = max(0.0, m["overshoot_cm"] - 2.5) if ref >= 15 else max(0.0, m["peak_cm"] - 17.0)
                total += weight * (
                    2.0 * m["overshoot_cm"]
                    + 20.0 * over_excess
                    + (100.0 if m["peak_cm"] >= HEIGHT_MAX_CM else 0.0)
                    + 1.4 * st
                    + 22.0 * m["rmse_ss_cm"]
                    + 28.0 * m["osc_sd_cm"]
                    + 0.15 * m["iae_cm_s"]
                )
        return float(total)

    rng = np.random.default_rng(seed)
    priors = [
        np.array([0.0125, 0.0030, 0.0028, 1.80, 2.68]),
        np.array([0.0138, 0.0028, 0.0030, 2.20, 2.68]),
        np.array([0.0115, 0.0025, 0.0026, 1.60, 2.66]),
        np.array([0.0150, 0.0032, 0.0034, 2.40, 2.70]),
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
