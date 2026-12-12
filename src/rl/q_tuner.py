"""Tabular Q-Learning PID gain scheduler trained offline on fitted sim/plant.py.

Follows AGENTS.md sections 3-2, 4-6, and 8-D:
- No random physical fan exploration: trained strictly offline on simulator
- All gain adjustments remain inside a conservative safety box AND clamped via hw/limits.py
- Online inference runs deterministic greedy policy (online_alpha = 0.0 by default)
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
    CONTROL_RATE_HZ,
    REFERENCE_RATE_HZ,
    KD_BOUNDS,
    KI_BOUNDS,
    KP_BOUNDS,
    clamp,
)
from sim.plant import BallLevitationPlant, PlantParams, load_plant_params, scale_delay_to_rate
from src.ctrl.pid import (
    DEFAULT_PID_PARAMS_PATH,
    BallLevitationController,
    PIDConfig,
    compute_step_metrics,
    load_pid_config,
)

DEFAULT_Q_TABLE_PATH = Path(__file__).resolve().parent / "q_table.json"

# 7 discrete Markovian PID gain presets: (kp, ki, kd) all strictly inside hw/limits.py
GAIN_PRESETS: tuple[tuple[float, float, float], ...] = (
    (0.0300, 0.0045, 0.0130),  # 0: Soft (low noise gain)
    (0.0340, 0.0050, 0.0150),  # 1: Medium-soft
    (0.0400, 0.0055, 0.0180),  # 2: Baseline v4 (pid_params.json)
    (0.0460, 0.0060, 0.0210),  # 3: Stiff, matched damping
    (0.0520, 0.0065, 0.0240),  # 4: Strong disturbance recovery
    (0.0400, 0.0085, 0.0180),  # 5: Sag compensation (integral-heavy)
    (0.0460, 0.0095, 0.0210),  # 6: Stiff + integral-heavy
)
ACTIONS = GAIN_PRESETS
N_ACTIONS = len(GAIN_PRESETS)
N_STATES = 3 * 3 * 2  # err_bin (3) x vel_bin (3) x osc_bin (2) = 18


def discretize_state(abs_err_cm: float, v_est_cm_s: float, osc_sd_cm: float) -> int:
    """Map tracking error magnitude, vertical velocity, and oscillation SD into 0..17."""
    if abs_err_cm < 1.0:
        err_bin = 0
    elif abs_err_cm < 3.0:
        err_bin = 1
    else:
        err_bin = 2

    if v_est_cm_s < -4.0:
        vel_bin = 0
    elif v_est_cm_s <= 4.0:
        vel_bin = 1
    else:
        vel_bin = 2

    osc_bin = 0 if osc_sd_cm < 0.7 else 1
    return (err_bin * 3 + vel_bin) * 2 + osc_bin


@dataclass(frozen=True)
class QTunerConfig:
    update_interval_ticks: int = 10
    kp_step: float = 0.0020
    ki_step: float = 0.0008
    kd_step: float = 0.0012
    kp_range: tuple[float, float] = KP_BOUNDS
    ki_range: tuple[float, float] = KI_BOUNDS
    kd_range: tuple[float, float] = KD_BOUNDS
    presets: tuple[tuple[float, float, float], ...] = GAIN_PRESETS
    alpha: float = 0.12
    gamma: float = 0.92
    epsilon_start: float = 0.35
    epsilon_end: float = 0.05
    online_alpha: float = 0.0

    def validated(self) -> QTunerConfig:
        """Clamp every preset and safety range against hw/limits.py absolute bounds."""
        kp_lo = max(KP_BOUNDS[0], min(KP_BOUNDS[1], float(self.kp_range[0])))
        kp_hi = max(kp_lo, min(KP_BOUNDS[1], float(self.kp_range[1])))
        ki_lo = max(KI_BOUNDS[0], min(KI_BOUNDS[1], float(self.ki_range[0])))
        ki_hi = max(ki_lo, min(KI_BOUNDS[1], float(self.ki_range[1])))
        kd_lo = max(KD_BOUNDS[0], min(KD_BOUNDS[1], float(self.kd_range[0])))
        kd_hi = max(kd_lo, min(KD_BOUNDS[1], float(self.kd_range[1])))
        clamped_presets: list[tuple[float, float, float]] = []
        for kp, ki, kd in self.presets:
            kp_c, _ = clamp(float(kp), KP_BOUNDS[0], KP_BOUNDS[1], "preset_kp")
            ki_c, _ = clamp(float(ki), KI_BOUNDS[0], KI_BOUNDS[1], "preset_ki")
            kd_c, _ = clamp(float(kd), KD_BOUNDS[0], KD_BOUNDS[1], "preset_kd")
            clamped_presets.append((float(kp_c), float(ki_c), float(kd_c)))
        return QTunerConfig(
            update_interval_ticks=max(2, int(self.update_interval_ticks)),
            kp_step=max(1e-5, float(self.kp_step)),
            ki_step=max(1e-5, float(self.ki_step)),
            kd_step=max(1e-5, float(self.kd_step)),
            kp_range=(kp_lo, kp_hi),
            ki_range=(ki_lo, ki_hi),
            kd_range=(kd_lo, kd_hi),
            presets=tuple(clamped_presets),
            alpha=max(0.0, min(1.0, float(self.alpha))),
            gamma=max(0.0, min(0.999, float(self.gamma))),
            epsilon_start=max(0.0, min(1.0, float(self.epsilon_start))),
            epsilon_end=max(0.0, min(1.0, float(self.epsilon_end))),
            online_alpha=max(0.0, min(1.0, float(self.online_alpha))),
        )

    def to_dict(self) -> dict[str, object]:
        d = asdict(self)
        d["kp_range"] = list(self.kp_range)
        d["ki_range"] = list(self.ki_range)
        d["kd_range"] = list(self.kd_range)
        d["presets"] = [list(p) for p in self.presets]
        return d

    @classmethod
    def from_dict(cls, d: dict[str, object]) -> QTunerConfig:
        raw_presets = d.get("presets")
        presets = (
            tuple((float(p[0]), float(p[1]), float(p[2])) for p in raw_presets)
            if raw_presets
            else GAIN_PRESETS
        )
        return cls(
            update_interval_ticks=int(d.get("update_interval_ticks", 10)),
            kp_step=float(d.get("kp_step", 0.0020)),
            ki_step=float(d.get("ki_step", 0.0008)),
            kd_step=float(d.get("kd_step", 0.0012)),
            kp_range=(float(d["kp_range"][0]), float(d["kp_range"][1])),
            ki_range=(float(d["ki_range"][0]), float(d["ki_range"][1])),
            kd_range=(float(d["kd_range"][0]), float(d["kd_range"][1])),
            presets=presets,
            alpha=float(d.get("alpha", 0.12)),
            gamma=float(d.get("gamma", 0.92)),
            epsilon_start=float(d.get("epsilon_start", 0.35)),
            epsilon_end=float(d.get("epsilon_end", 0.05)),
            online_alpha=float(d.get("online_alpha", 0.0)),
        ).validated()


class QLearningPIDTuner:
    """Discrete state-action Q-learning scheduler for online (kp, ki, kd) tuning."""

    def __init__(
        self,
        config: QTunerConfig | None = None,
        q_table: np.ndarray | None = None,
        training_summary: dict[str, object] | None = None,
    ):
        self.config = (config or QTunerConfig()).validated()
        if q_table is not None:
            arr = np.asarray(q_table, dtype=np.float64)
            if arr.shape != (N_STATES, N_ACTIONS):
                raise ValueError(f"Expected Q-table shape {(N_STATES, N_ACTIONS)}, got {arr.shape}")
            self.q_table = arr.copy()
        else:
            self.q_table = np.zeros((N_STATES, N_ACTIONS), dtype=np.float64)
        self.training_summary: dict[str, object] = dict(training_summary or {})
        self._win_err: list[float] = []
        self._win_h: list[float] = []
        self._win_v: list[float] = []
        self._last_state: int | None = None
        self._last_action: int | None = None
        self.n_updates: int = 0
        self.rate_hz: float = REFERENCE_RATE_HZ

    def reset(self) -> None:
        self._win_err.clear()
        self._win_h.clear()
        self._win_v.clear()
        self._last_state = None
        self._last_action = None
        self.n_updates = 0

    def apply_action_to_gains(
        self,
        kp: float,
        ki: float,
        kd: float,
        action_idx: int,
    ) -> tuple[float, float, float]:
        """Select Markovian PID gain preset and enforce strict hw/limits.py bounds."""
        _ = (kp, ki, kd)
        preset_kp, preset_ki, preset_kd = self.config.presets[int(action_idx)]
        kp_c, _ = clamp(float(preset_kp), KP_BOUNDS[0], KP_BOUNDS[1], "kp")
        ki_c, _ = clamp(float(preset_ki), KI_BOUNDS[0], KI_BOUNDS[1], "ki")
        kd_c, _ = clamp(float(preset_kd), KD_BOUNDS[0], KD_BOUNDS[1], "kd")
        return float(kp_c), float(ki_c), float(kd_c)

    def select_action(
        self,
        state: int,
        training: bool = False,
        rng: np.random.Generator | None = None,
        epsilon: float = 0.0,
    ) -> int:
        if training and rng is not None and float(rng.random()) < epsilon:
            return int(rng.integers(0, N_ACTIONS))
        return int(np.argmax(self.q_table[int(state)]))

    def step(
        self,
        ctrl: BallLevitationController,
        err_cm: float,
        h_est_cm: float,
        v_est_cm_s: float,
        mode: str,
        training: bool = False,
        rng: np.random.Generator | None = None,
        epsilon: float = 0.0,
    ) -> dict[str, object]:
        """Observe one 30 Hz control step and update PID gains every update_interval_ticks in track mode."""
        if mode != "track":
            return {"updated": False, "state": None, "action": None, "reward": None}

        self._win_err.append(float(err_cm))
        self._win_h.append(float(h_est_cm))
        self._win_v.append(float(v_est_cm_s))

        interval = max(2, int(round(self.config.update_interval_ticks * self.rate_hz / REFERENCE_RATE_HZ)))
        if len(self._win_err) < interval:
            return {"updated": False, "state": None, "action": None, "reward": None}

        mean_abs_err = float(np.mean(np.abs(self._win_err)))
        osc_sd = float(np.std(self._win_h, ddof=1)) if len(self._win_h) >= 2 else 0.0
        mean_v = float(np.mean(self._win_v))
        mean_abs_v = float(np.mean(np.abs(self._win_v)))

        reward = -(1.0 * mean_abs_err + 1.4 * osc_sd + 0.15 * mean_abs_v / 10.0)
        if mean_abs_err < 1.0 and osc_sd < 0.5:
            reward += 1.0

        state = discretize_state(mean_abs_err, mean_v, osc_sd)

        lr = self.config.alpha if training else self.config.online_alpha
        if lr > 0.0 and self._last_state is not None and self._last_action is not None:
            q_prev = self.q_table[self._last_state, self._last_action]
            td_target = reward + self.config.gamma * float(np.max(self.q_table[state]))
            self.q_table[self._last_state, self._last_action] = q_prev + lr * (td_target - q_prev)

        action = self.select_action(state, training=training, rng=rng, epsilon=epsilon)
        new_kp, new_ki, new_kd = self.apply_action_to_gains(
            ctrl.config.kp, ctrl.config.ki, ctrl.config.kd, action
        )
        ctrl.set_gains(new_kp, new_ki, new_kd)

        self._last_state = state
        self._last_action = action
        self._win_err.clear()
        self._win_h.clear()
        self._win_v.clear()
        self.n_updates += 1

        return {
            "updated": True,
            "state": state,
            "action": action,
            "reward": reward,
            "osc_sd": osc_sd,
            "mean_abs_err": mean_abs_err,
        }

    def save(self, path: Path | str = DEFAULT_Q_TABLE_PATH) -> None:
        p = Path(path)
        p.parent.mkdir(parents=True, exist_ok=True)
        payload = {
            "config": self.config.to_dict(),
            "n_states": N_STATES,
            "n_actions": N_ACTIONS,
            "actions": [list(a) for a in ACTIONS],
            "q_table": self.q_table.tolist(),
            "training_summary": self.training_summary,
        }
        with open(p, "w", encoding="utf-8") as f:
            json.dump(payload, f, indent=2)

    @classmethod
    def load(cls, path: Path | str = DEFAULT_Q_TABLE_PATH) -> QLearningPIDTuner:
        with open(path, encoding="utf-8") as f:
            d = json.load(f)
        cfg = QTunerConfig.from_dict(d["config"])
        q_table = np.asarray(d["q_table"], dtype=np.float64)
        summary = d.get("training_summary", {})
        return cls(config=cfg, q_table=q_table, training_summary=summary)


def simulate_disturbed_episode(
    target_cm: float,
    pid_cfg: PIDConfig,
    plant_params: PlantParams,
    tuner: QLearningPIDTuner | None = None,
    duration_s: float = 14.0,
    rate_hz: float = 30.0,
    seed: int = 42,
    thrust_scale: float = 1.0,
    extra_delay_ticks: int = 0,
    disturbance_scale: float = 1.0,
    sensor_noise_cm: float = 0.08,
    training: bool = False,
    epsilon: float = 0.0,
) -> tuple[dict[str, float], float]:
    """Run stochastic disturbed simulation matching hardware turbulence & slew limits."""
    rng = np.random.default_rng(seed)
    rate_k = rate_hz / REFERENCE_RATE_HZ
    p_sim = PlantParams(
        **{
            **plant_params.to_dict(),
            "v_air_max": plant_params.v_air_max * float(thrust_scale),
            "delay_ticks": max(
                0, scale_delay_to_rate(plant_params, rate_hz).delay_ticks + int(round(extra_delay_ticks * rate_k))
            ),
            "sensor_noise_cm": float(sensor_noise_cm),
        }
    )
    slew = FAN_MAX_SLEW_PER_STEP / rate_k
    plant = BallLevitationPlant(p_sim, seed=seed)
    plant.reset()

    ctrl = BallLevitationController(pid_cfg, plant_params, rate_hz=rate_hz)
    ctrl.reset(w_init=0.0)
    if tuner is not None:
        tuner.rate_hz = rate_hz
        tuner.reset()

    dt = 1.0 / rate_hz
    n_ticks = int(round(duration_s * rate_hz)) + 1
    ts = np.empty(n_ticks, dtype=np.float64)
    hs_true = np.empty(n_ticks, dtype=np.float64)

    applied = 0.0
    h_meas_prev = plant.h_cm
    v_est = 0.0
    gust = 0.0
    phase1 = float(rng.uniform(0.0, 2.0 * math.pi))
    phase2 = float(rng.uniform(0.0, 2.0 * math.pi))
    total_reward = 0.0

    for k in range(n_ticks):
        t = k * dt
        ts[k] = t
        hs_true[k] = plant.h_cm

        if k == 0:
            h_meas = plant.h_cm
        else:
            # OU random walk + low-frequency tube turbulence mirroring ~0.8-1.1 cm real oscillation
            gust += (-dt / 0.45) * gust + float(rng.normal(0.0, 0.011 * disturbance_scale / math.sqrt(rate_k)))
            wave = disturbance_scale * (
                0.012 * math.sin(2.0 * math.pi * 0.85 * t + phase1)
                + 0.008 * math.sin(2.0 * math.pi * 1.45 * t + phase2)
            )
            duty_disturbed = max(0.0, min(1.0, applied + gust + wave))
            h_meas = plant.step(duty_disturbed, dt=dt)
            a_v = 1.0 - (1.0 - 0.55) ** (1.0 / rate_k)
            v_est = a_v * ((h_meas - h_meas_prev) / dt) + (1.0 - a_v) * v_est
            h_meas_prev = h_meas

        step = ctrl.update(target_cm, h_meas, v_est, dt=dt)
        u_tgt, _ = clamp(step.u_cmd, FAN_MIN_DUTY, FAN_MAX_DUTY, "rl_sim_duty")
        if u_tgt > 0.0:
            delta = u_tgt - applied
            if delta > slew:
                applied += slew
            elif delta < -slew:
                applied -= slew
            else:
                applied = u_tgt
        else:
            applied = 0.0

        ctrl.notify_applied_duty(applied, dt=dt)
        if tuner is not None:
            info = tuner.step(
                ctrl,
                err_cm=target_cm - h_meas,
                h_est_cm=h_meas,
                v_est_cm_s=v_est,
                mode=step.mode,
                training=training,
                rng=rng,
                epsilon=epsilon,
            )
            if info["reward"] is not None:
                total_reward += float(info["reward"])

    metrics = compute_step_metrics(ts, hs_true, ref_cm=target_cm, steady_start_s=max(5.0, duration_s - 4.0))
    return metrics, total_reward


def evaluate_policy_replicated(
    tuner: QLearningPIDTuner | None,
    pid_cfg: PIDConfig,
    plant_params: PlantParams,
    target_cm: float = 20.0,
    duration_s: float = 14.0,
    seeds: Sequence[int] = (101, 202, 303, 404, 505),
    thrust_scales: Sequence[float] = (0.985, 1.000, 1.015, 1.030, 1.040),
    disturbance_scale: float = 1.0,
    eval_rate_hz: float = CONTROL_RATE_HZ,
) -> dict[str, dict[str, float]]:
    """Evaluate controller across n>=3 independent disturbance seeds (AGENTS.md section 4-6)."""
    rows: list[dict[str, float]] = []
    for i, seed in enumerate(seeds):
        ts_scale = float(thrust_scales[i % len(thrust_scales)])
        extra_d = 1 if (i % 4 == 3) else 0
        m, _ = simulate_disturbed_episode(
            rate_hz=eval_rate_hz,
            target_cm=target_cm,
            pid_cfg=pid_cfg,
            plant_params=plant_params,
            tuner=tuner,
            duration_s=duration_s,
            seed=int(seed),
            thrust_scale=ts_scale,
            extra_delay_ticks=extra_d,
            disturbance_scale=disturbance_scale,
            training=False,
        )
        # Bound finite settling time for aggregate summary if unsettled within duration_s
        m_clean = dict(m)
        if not math.isfinite(m_clean["settling_time_s"]):
            m_clean["settling_time_s"] = duration_s
        rows.append(m_clean)

    summary: dict[str, dict[str, float]] = {}
    for key in ("rmse_ss_cm", "osc_sd_cm", "overshoot_cm", "settling_time_s", "steady_err_cm", "iae_cm_s"):
        vals = np.array([r[key] for r in rows], dtype=np.float64)
        summary[key] = {
            "mean": round(float(np.mean(vals)), 4),
            "sd": round(float(np.std(vals, ddof=1)) if len(vals) >= 2 else 0.0, 4),
        }
    return summary


def train_q_tuner(
    episodes: int = 600,
    seed: int = 42,
    plant_params: PlantParams | None = None,
    pid_cfg: PIDConfig | None = None,
    tuner_cfg: QTunerConfig | None = None,
    train_disturbance: float = 0.5,
) -> tuple[QLearningPIDTuner, dict[str, object]]:
    """Train offline Q-learning PID tuner over randomized sim/plant.py episodes."""
    p_params = plant_params or load_plant_params()
    base_cfg = (pid_cfg or load_pid_config(DEFAULT_PID_PARAMS_PATH)).clamped()
    q_cfg = (tuner_cfg or QTunerConfig()).validated()
    tuner = QLearningPIDTuner(config=q_cfg)
    rng = np.random.default_rng(seed)

    targets = (10.0, 15.0, 20.0, 25.0, 30.0, 35.0, 40.0)
    rewards_hist: list[float] = []

    for ep in range(episodes):
        frac = ep / max(1, episodes - 1)
        eps = q_cfg.epsilon_start + frac * (q_cfg.epsilon_end - q_cfg.epsilon_start)
        ref = float(targets[int(rng.integers(0, len(targets)))])
        t_scale = float(rng.uniform(0.985, 1.040))
        extra_d = 1 if float(rng.random()) < 0.35 else 0
        _, ep_rew = simulate_disturbed_episode(
            target_cm=ref,
            pid_cfg=base_cfg,
            plant_params=p_params,
            tuner=tuner,
            duration_s=12.0,
            seed=int(rng.integers(1, 1_000_000)),
            thrust_scale=t_scale,
            extra_delay_ticks=extra_d,
            disturbance_scale=train_disturbance,
            sensor_noise_cm=0.08,
            rate_hz=CONTROL_RATE_HZ,
            training=True,
            epsilon=eps,
        )
        rewards_hist.append(round(float(ep_rew), 3))

    eval_seeds = (101, 202, 303, 404, 505)
    baseline_eval = evaluate_policy_replicated(
        None, base_cfg, p_params, target_cm=20.0, duration_s=14.0, seeds=eval_seeds, disturbance_scale=1.0
    )
    q_eval = evaluate_policy_replicated(
        tuner, base_cfg, p_params, target_cm=20.0, duration_s=14.0, seeds=eval_seeds, disturbance_scale=1.0
    )
    q_high_dist_control = evaluate_policy_replicated(
        tuner, base_cfg, p_params, target_cm=20.0, duration_s=14.0, seeds=eval_seeds, disturbance_scale=3.0
    )

    n_early = max(1, episodes // 5)
    summary: dict[str, object] = {
        "episodes": episodes,
        "seed": seed,
        "early_mean_reward": round(float(np.mean(rewards_hist[:n_early])), 3),
        "late_mean_reward": round(float(np.mean(rewards_hist[-n_early:])), 3),
        "baseline_eval_n5": baseline_eval,
        "q_eval_n5": q_eval,
        "q_high_disturbance_control_n5": q_high_dist_control,
    }
    tuner.training_summary = summary
    return tuner, summary


def main() -> int:
    p = argparse.ArgumentParser(description="Offline Q-Learning PID gain tuner trainer & evaluator.")
    p.add_argument("--train", action="store_true", help="run offline Q-learning training on sim/plant.py")
    p.add_argument("--episodes", type=int, default=600, help="number of training episodes")
    p.add_argument("--seed", type=int, default=42, help="training RNG seed")
    p.add_argument("--out", type=Path, default=DEFAULT_Q_TABLE_PATH, help="output q_table.json path")
    args = p.parse_args()

    if args.train:
        tuner, summary = train_q_tuner(episodes=args.episodes, seed=args.seed)
        tuner.save(args.out)
        print(f"Saved Q-table to {args.out} (episodes={args.episodes}, seed={args.seed})")
        print(f"Reward trend: early={summary['early_mean_reward']} -> late={summary['late_mean_reward']}")
        print("Replicated Eval (n=5, target=20cm, 14s):")
        print("  Baseline PID :", json.dumps(summary["baseline_eval_n5"]))
        print("  Q-Learning   :", json.dumps(summary["q_eval_n5"]))
        print("  High-Dist(3x):", json.dumps(summary["q_high_disturbance_control_n5"]))
    else:
        tuner = QLearningPIDTuner.load(args.out)
        print(f"Loaded Q-table from {args.out}:", json.dumps(tuner.training_summary, indent=2))
    return 0


if __name__ == "__main__":
    raise SystemExit(main())
