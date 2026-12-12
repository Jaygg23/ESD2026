"""Interactive & CLI 30 Hz closed-loop Q-Learning tuned PID runner.

Follows AGENTS.md sections 3-2, 4-5, and 8-D:
- Prompts: '공이 뜰 위치를 입력하세요(10-40cm까지 5cm 단위로 입력): '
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

from hw.limits import CONTROL_RATE_HZ, HEIGHT_MAX_CM, HEIGHT_MIN_CM
from src.ctrl.pid import DEFAULT_PID_PARAMS_PATH, load_pid_config
from src.ctrl.run_pid import prompt_target_cm, run_closed_loop
from src.rl.q_tuner import DEFAULT_Q_TABLE_PATH, QLearningPIDTuner


def main() -> int:
    p = argparse.ArgumentParser(description="Interactive & CLI 30 Hz Q-Learning PID controller runner.")
    p.add_argument("--target", type=float, default=None, help="target height in cm (10..40); prompts if omitted")
    p.add_argument("--sequence", type=str, default=None, help="comma-separated setpoint heights in cm, e.g. 10,15,20,25,30,35,40")
    p.add_argument("--hold", type=float, default=10.0, help="hold duration in seconds per stage when --sequence is set")
    p.add_argument("--duration", type=float, default=14.0, help="run duration in seconds (single target)")
    p.add_argument("--rate", type=float, default=CONTROL_RATE_HZ, help="control loop rate in Hz (max 56)")
    p.add_argument("--out", type=Path, default=None, help="output CSV path")
    p.add_argument("--save-verify-img", type=Path, default=None, help="optional verification JPEG path saved at exit")
    p.add_argument("--save-stage-dir", type=Path, default=None, help="optional directory for per-stage verification JPEGs")
    p.add_argument("--params", type=Path, default=DEFAULT_PID_PARAMS_PATH, help="base pid_params.json path")
    p.add_argument("--q-table", type=Path, default=DEFAULT_Q_TABLE_PATH, help="trained q_table.json path")
    p.add_argument("--dry-run", action="store_true", help="simulate GPIO & physics without actuating hardware")
    args = p.parse_args()

    schedule: list[tuple[float, float]] | None = None
    if args.sequence:
        vals = [float(x.strip()) for x in args.sequence.split(",") if x.strip()]
        if not vals:
            raise ValueError("--sequence produced no heights")
        for v in vals:
            if not (HEIGHT_MIN_CM <= v <= HEIGHT_MAX_CM):
                raise ValueError(f"Sequence height {v} out of [{HEIGHT_MIN_CM}, {HEIGHT_MAX_CM}]")
        schedule = [(v, float(args.hold)) for v in vals]
        target_cm = schedule[0][0]
        duration_s = sum(h for _, h in schedule)
        out_csv = args.out or Path("logs/q_pid_sequence.csv")
    else:
        target_cm = prompt_target_cm() if args.target is None else float(args.target)
        duration_s = args.duration
        out_csv = args.out or Path(f"logs/q_pid_{int(round(target_cm))}cm.csv")

    cfg = load_pid_config(args.params)
    tuner = QLearningPIDTuner.load(args.q_table)

    summary = run_closed_loop(
        target_cm=target_cm,
        duration_s=duration_s,
        rate_hz=args.rate,
        out_csv=out_csv,
        save_verify_img=args.save_verify_img,
        pid_cfg=cfg,
        dry_run=args.dry_run,
        q_tuner=tuner,
        target_schedule=schedule,
        save_stage_dir=args.save_stage_dir,
    )
    if summary.get("stage_metrics"):
        print(
            f"Q-PID sequence finished: stages={len(summary['stage_metrics'])} samples={summary['samples']} "
            f"stop={summary['safety_stop']} q_updates={tuner.n_updates} final_duty={summary['final_duty']:.2f} out={out_csv}"
        )
        for st in summary["stage_metrics"]:
            print(
                f"  Stage {st['stage']} ({st['target_cm']:4.1f}cm): mean={st['mean_h_cm']:5.2f}cm "
                f"rmse_tail={st['rmse_tail_cm']:.3f}cm osc_sd={st['osc_sd_cm']:.3f}cm "
                f"range=[{st['min_cm']:.2f}, {st['peak_cm']:.2f}]cm"
            )
    else:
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
