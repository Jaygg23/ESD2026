"""Reinforcement Learning (Q-Learning) PID gain tuning package."""

from __future__ import annotations

from typing import Any


def __getattr__(name: str) -> Any:
    if name in {
        "ACTIONS",
        "DEFAULT_Q_TABLE_PATH",
        "GAIN_PRESETS",
        "N_ACTIONS",
        "N_STATES",
        "QLearningPIDTuner",
        "QTunerConfig",
        "discretize_state",
        "evaluate_policy_replicated",
        "train_q_tuner",
    }:
        from src.rl import q_tuner

        return getattr(q_tuner, name)
    raise AttributeError(f"module 'src.rl' has no attribute {name!r}")
