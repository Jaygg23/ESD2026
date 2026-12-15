"""ROS-independent logic of the six nodes (testable without rclpy).

The rclpy nodes in nodes.py are thin wrappers around these classes, so the control behaviour is the
same code that run_pid.py exercises (BallLevitationController, HeightStateEstimator, QLearningPIDTuner).
"""

from __future__ import annotations

import json
import math
from dataclasses import dataclass
from pathlib import Path
import sys

ROOT = Path(__file__).resolve().parents[2]
if str(ROOT) not in sys.path:
    sys.path.insert(0, str(ROOT))

from hw.limits import FAN_MAX_DUTY, HEIGHT_MAX_CM, LOST_BALL_MAX_FRAMES, STALL_TIMEOUT_S
from sim.plant import load_plant_params
from src.ctrl.pid import BallLevitationController, PIDConfig, load_pid_config
from src.sensing.vision import HeightStateEstimator

PROFILES_PATH = ROOT / "src" / "ctrl" / "gain_profiles.json"
MODES = ("launch", "brake", "track", "estop", "idle")


def mode_code(mode: str) -> float:
    return float(MODES.index(mode)) if mode in MODES else float(len(MODES))


def resolve_profile(cfg: PIDConfig, target_cm: int, picks: dict[str, str] | None = None, use_profiles: bool = True):
    """Same selection rule as run_pid.py: per-target profile (or picked alternative) -> (cfg, q_enabled)."""
    q_on = True
    if not use_profiles:
        return cfg, q_on
    prof_all = json.loads(PROFILES_PATH.read_text(encoding="utf-8"))
    picks = picks or {}
    key = str(int(target_cm))
    prof = prof_all["alternatives"][key][picks[key]] if key in picks else prof_all["active"].get(key)
    if prof:
        ov = {k: float(prof[k]) for k in ("kp", "ki", "kd", "kw", "vel_lpf_alpha", "ff_offset", "int_limit") if k in prof}
        if ov:
            cfg = PIDConfig(**{**cfg.to_dict(), **ov}).clamped()
        if prof.get("q") is False:
            q_on = False
    return cfg, q_on


class EstimatorCore:
    """/ball/raw -> /ball/state (alpha-beta height and velocity)."""

    def __init__(self, rate_hz: float):
        self.rate_hz = rate_hz
        self.est = HeightStateEstimator(dt_default=1.0 / rate_hz, rate_hz=rate_hz)
        self.est.reset(h_cm=None)
        self._prev_t: float | None = None

    def update(self, t_s: float, detected: bool, height_cm: float) -> tuple[float, float]:
        dt = 1.0 / self.rate_hz if self._prev_t is None else max(1e-4, t_s - self._prev_t)
        self._prev_t = t_s
        h, v, _ = self.est.update(height_cm, detected, dt=dt)
        return float(h), float(v)


@dataclass
class ControlOut:
    u_cmd: float
    err_cm: float
    mode: str
    kp: float
    ki: float
    kd: float
    ref_cm: float


class ControllerCore:
    def __init__(self, cfg: PIDConfig, rate_hz: float):
        self.rate_hz = rate_hz
        self.ctrl = BallLevitationController(cfg.clamped(), load_plant_params(), rate_hz=rate_hz)
        self.ctrl.reset(w_init=0.0)
        self.target_cm = 0.0
        self._prev_t: float | None = None
        self.estop = False

    def set_gains(self, kp: float, ki: float, kd: float) -> None:
        self.ctrl.set_gains(kp, ki, kd)

    def update(self, t_s: float, h_est: float, v_est: float, applied_duty_prev: float | None) -> ControlOut:
        dt = 1.0 / self.rate_hz if self._prev_t is None else max(1e-4, t_s - self._prev_t)
        first = self._prev_t is None
        self._prev_t = t_s
        c = self.ctrl.config
        if self.estop or self.target_cm <= 0.0:
            return ControlOut(0.0, self.target_cm - h_est, "estop" if self.estop else "idle", c.kp, c.ki, c.kd, self.target_cm)
        if not first and applied_duty_prev is not None:
            self.ctrl.notify_applied_duty(applied_duty_prev, dt=dt)  # same order as run_pid.py, one tick later
        step = self.ctrl.update(self.target_cm, h_est, v_est, dt=dt)
        c = self.ctrl.config
        return ControlOut(float(step.u_cmd), float(step.err_cm), step.mode, c.kp, c.ki, c.kd, self.target_cm)


class TunerCore:
    """Q-learning gain scheduler wrapped for topic I/O (no direct handle on the controller)."""

    class _Proxy:
        def __init__(self, kp: float, ki: float, kd: float):
            self.config = PIDConfig(kp=kp, ki=ki, kd=kd)

        def set_gains(self, kp: float, ki: float, kd: float, kw=None):
            self.config = PIDConfig(**{**self.config.to_dict(), "kp": kp, "ki": ki, "kd": kd})
            return False, False, False

    def __init__(self, rate_hz: float, enabled: bool = True):
        self.enabled = enabled
        self.tuner = None
        self.proxy = None
        if enabled:
            from src.rl.q_tuner import DEFAULT_Q_TABLE_PATH, QLearningPIDTuner

            self.tuner = QLearningPIDTuner.load(DEFAULT_Q_TABLE_PATH)
            self.tuner.rate_hz = rate_hz
            self.tuner.reset()

    def step(self, err_cm: float, h_est: float, v_est: float, mode: str, kp: float, ki: float, kd: float):
        """Return new (kp, ki, kd) if the tuner updated this tick, else None."""
        if not self.enabled or self.tuner is None:
            return None
        self.proxy = self._Proxy(kp, ki, kd)
        info = self.tuner.step(self.proxy, err_cm=err_cm, h_est_cm=h_est, v_est_cm_s=v_est, mode=mode, training=False)
        if info.get("updated"):
            c = self.proxy.config
            return float(c.kp), float(c.ki), float(c.kd)
        return None


class SupervisorCore:
    """Safety interlocks identical to run_pid.py (over_height, lost_ball, stall_timeout) plus run duration."""

    def __init__(self, rate_hz: float, duration_s: float):
        self.rate_hz = rate_hz
        self.duration_s = duration_s
        self.lost = 0
        self.stall_s = 0.0
        self.reason = "none"
        self._t0: float | None = None

    def update(self, t_s: float, detected: bool, height_cm: float, applied_duty: float) -> str:
        """Return 'none' while running, otherwise the latched stop reason ('done' = normal end)."""
        if self.reason != "none":
            return self.reason
        if self._t0 is None:
            self._t0 = t_s
        dt = 1.0 / self.rate_hz
        if detected and height_cm >= HEIGHT_MAX_CM:
            self.reason = "over_height"
        else:
            self.lost = self.lost + 1 if not detected else 0
            if self.lost >= LOST_BALL_MAX_FRAMES:
                self.reason = "lost_ball"
            else:
                if applied_duty >= FAN_MAX_DUTY - 1e-6 and (not detected or height_cm < 1.0):
                    self.stall_s += dt
                else:
                    self.stall_s = 0.0
                if self.stall_s >= STALL_TIMEOUT_S:
                    self.reason = "stall_timeout"
        if self.reason == "none" and (t_s - self._t0) >= self.duration_s:
            self.reason = "done"
        return self.reason


class HostWatchdog:
    """Host-side last line of defence: no fresh command for timeout_s -> fan off (latched)."""

    def __init__(self, timeout_s: float = 0.2):
        self.timeout_s = timeout_s
        self.last_cmd_t: float | None = None
        self.tripped = False

    def feed(self, now_s: float) -> None:
        if not self.tripped:
            self.last_cmd_t = now_s

    def check(self, now_s: float, grace_start_s: float | None = None) -> bool:
        ref = self.last_cmd_t if self.last_cmd_t is not None else grace_start_s
        if ref is not None and (now_s - ref) > self.timeout_s:
            self.tripped = True
        return self.tripped
