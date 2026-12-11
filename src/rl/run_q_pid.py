"""Interactive & CLI 30 Hz closed-loop Q-Learning tuned PID runner.

Follows AGENTS.md sections 3-2, 4-5, and 8-D:
- Prompts: '공이 뜰 위치를 입력하세요(5-40cm까지 5cm 단위로 입력): '
- Loads offline-trained Q-table (src/rl/q_table.json) and adjusts (kp, ki, kd) dynamically
  inside safety bounds + hw/limits.py using identical 30 Hz vision/GPIO loop
"""

from __future__ import annotations

import argparse
import json
from pathlib import Path
import sys

ROOT = Path(__file__).resolve().parents[2]
if str(ROOT) not in sys.path:
    sys.path.insert(0, str(ROOT))

from src.ctrl.pid import DEFAULT_PID_PARAMS_PATH, load_pid_config
from src.ctrl.run_pid import prompt_target_cm, run_closed_loop
from src.rl.q_tuner import DEFAULT_Q_TABLE_PATH, QLearningPIDTuner


def main() -> int:
    p = argparse.ArgumentParser(description="Interactive & CLI 30 Hz Q-Learning PID controller runner.")
    p.add_argument("--target", type=float, default=None, help="target height in cm (5..40); prompts if omitted")
    p.add_argument("--duration", type=float, default=14.0, help="run duration in seconds")
    p.add_argument("--rate", type=float, default=30.0, help="control loop rate in Hz")
    p.add_argument("--out", type=Path, default=None, help="output CSV path")
    p.add_argument("--save-verify-img", type=Path, default=None, help="optional verification JPEG path saved at exit")
    p.add_argument("--params", type=Path, default=DEFAULT_PID_PARAMS_PATH, help="base pid_params.json path")
    p.add_argument("--q-table", type=Path, default=DEFAULT_Q_TABLE_PATH, help="trained q_table.json path")
    p.add_argument("--dry-run", action="store_true", help="simulate GPIO & physics without actuating hardware")
    args = p.parse_args()

    target_cm = prompt_target_cm() if args.target is None else float(args.target)
    cfg = load_pid_config(args.params)
    tuner = QLearningPIDTuner.load(args.q_table)
    out_csv = args.out or Path(f"logs/q_pid_{int(round(target_cm))}cm.csv")

    summary = run_closed_loop(
        target_cm=target_cm,
        duration_s=args.duration,
        rate_hz=args.rate,
        out_csv=out_csv,
        save_verify_img=args.save_verify_img,
        pid_cfg=cfg,
        dry_run=args.dry_run,
        q_tuner=tuner,
    )
    m = summary["metrics"]
    print(
        f"Q-PID finished: target={target_cm:.1f}cm samples={summary['samples']} "
        f"stop={summary['safety_stop']} q_updates={tuner.n_updates} final_duty={summary['final_duty']:.2f} | "
        f"rise={m['rise_s']}s over={m['overshoot_cm']}cm settle={m['settling_time_s']}s "
        f"rmse_ss={m['rmse_ss_cm']}cm osc_sd={m['osc_sd_cm']}cm out={out_csv}"
    )
    return 0


if __name__ == "__main__":
    raise SystemExit(main())
