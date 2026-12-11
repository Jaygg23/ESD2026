"""Open-loop 30 Hz fan PWM step sweep with hardware safety interlocks.

Follows AGENTS.md sections 3-2, 4-5, and 8-D:
- All actuator/safety limits imported strictly from hw/limits.py
- Strict 30 Hz fixed-rate control/vision loop with zero disk I/O inside loop
- Immediate emergency stop on over-height, consecutive lost-ball frames, or stall
"""

from __future__ import annotations

import argparse
import csv
from dataclasses import dataclass
import json
from pathlib import Path
import sys
import time
from typing import Callable, Sequence

ROOT = Path(__file__).resolve().parents[2]
if str(ROOT) not in sys.path:
    sys.path.insert(0, str(ROOT))

from hw.fan_pwm import FanPWMDriver
from hw.limits import (
    FAN_GPIO_BCM,
    FAN_MAX_DUTY,
    FAN_PWM_FREQ_HZ,
    HEIGHT_MAX_CM,
    LOST_BALL_MAX_FRAMES,
    STALL_TIMEOUT_S,
)


@dataclass
class SweepSample:
    frame_ts_s: float
    detected: bool
    u_px: float
    v_px: float
    radius_px: float
    height_cm: float
    proc_ms: float


DEFAULT_PROFILE: tuple[float, ...] = (0.0, 0.65, 0.70, 0.75, 0.80, 0.85, 0.90, 0.95, 0.0)


def parse_profile(profile_str: str) -> list[float]:
    vals = [float(tok.strip()) for tok in profile_str.split(",") if tok.strip()]
    if not vals:
        raise ValueError("Duty profile must contain at least one float value")
    return vals


def parse_steps(steps_str: str) -> list[tuple[float, float]]:
    """Parse comma-separated `duty:duration_s` schedule into (duty, duration_s) pairs."""
    pairs: list[tuple[float, float]] = []
    for tok in steps_str.split(","):
        tok = tok.strip()
        if not tok:
            continue
        if ":" not in tok:
            raise ValueError(f"Invalid step '{tok}': expected duty:duration_s")
        d_str, dur_str = tok.split(":", 1)
        duty = float(d_str.strip())
        dur_s = float(dur_str.strip())
        if dur_s <= 0:
            raise ValueError(f"Step duration must be positive, got {dur_s}")
        pairs.append((duty, dur_s))
    if not pairs:
        raise ValueError("Steps schedule must contain at least one entry")
    return pairs


def _default_synthetic_sensor(tick: int, rel_t: float, applied_duty: float) -> SweepSample:
    """Lightweight dry-run plant stub (no OpenCV dependency)."""
    h_cm = 2.5 + max(0.0, applied_duty - 0.55) * 45.0
    return SweepSample(
        frame_ts_s=rel_t,
        detected=True,
        u_px=560.0 - h_cm * 10.0,
        v_px=154.0,
        radius_px=36.0,
        height_cm=h_cm,
        proc_ms=0.5,
    )


def run_fan_sweep(
    profile: Sequence[float] = DEFAULT_PROFILE,
    step_s: float = 3.0,
    rate_hz: float = 30.0,
    out_csv: Path = Path("logs/fan_sweep.csv"),
    dry_run: bool = False,
    sensor_fn: Callable[[int, float, float], SweepSample] | None = None,
    steps: Sequence[tuple[float, float]] | None = None,
    kick_until_cm: float | None = None,
) -> dict[str, object]:
    """Execute a step-wise fan PWM sweep at fixed 30 Hz and save CSV log."""
    if rate_hz <= 0:
        raise ValueError("rate_hz must be positive")
    if steps is not None:
        schedule = [(float(d), float(dur)) for d, dur in steps]
        if not schedule or any(dur <= 0 for _, dur in schedule):
            raise ValueError("All step durations must be positive")
    else:
        if step_s <= 0:
            raise ValueError("step_s must be positive")
        schedule = [(float(d), float(step_s)) for d in profile]

    step_target_ticks = [max(1, int(round(dur * rate_hz))) for _, dur in schedule]
    max_total_ticks = sum(step_target_ticks)
    period_s = 1.0 / rate_hz

    driver = FanPWMDriver(gpio_bcm=FAN_GPIO_BCM, freq_hz=FAN_PWM_FREQ_HZ, dry_run=dry_run)
    cam = None
    detector = None
    camera_settings: dict[str, object] = {}

    if not dry_run and sensor_fn is None:
        from src.sensing.calib import load_calibration
        from src.sensing.vision import BallDetector, PiCameraStream

        calib = load_calibration()
        detector = BallDetector(calib)
        cam = PiCameraStream(calib, rate_hz=rate_hz)
        camera_settings = cam.start()
        for warm_i in range(5):
            warm_frame, _ = cam.read_bgr()
            if warm_i >= 3:
                detector.detect_bgr(warm_frame, frame_ts_s=0.0)

    rows: list[dict[str, object]] = []
    safety_stop = "none"
    lost_frames = 0
    stall_s = 0.0
    applied_duty = 0.0
    step_idx = 0
    step_elapsed_ticks = 0
    kick_exit_tick: int | None = None

    try:
        t_origin: float | None = None
        perf_t0 = time.perf_counter()

        for tick in range(max_total_ticks):
            if step_idx >= len(schedule):
                break
            req_duty = schedule[step_idx][0]

            if cam is not None and detector is not None:
                frame_bgr, sensor_ts = cam.read_bgr()
                if t_origin is None:
                    t_origin = sensor_ts
                rel_t = sensor_ts - t_origin
                m = detector.detect_bgr(frame_bgr, frame_ts_s=rel_t)
                meas = SweepSample(
                    frame_ts_s=m.frame_ts_s,
                    detected=m.detected,
                    u_px=m.u_px,
                    v_px=m.v_px,
                    radius_px=m.radius_px,
                    height_cm=m.height_cm,
                    proc_ms=m.proc_ms,
                )
            else:
                target_t = perf_t0 + tick * period_s
                rem = target_t - time.perf_counter()
                if rem > 0.016:
                    time.sleep(rem - 0.016)
                while time.perf_counter() < target_t:
                    pass
                rel_t = time.perf_counter() - perf_t0
                fn = sensor_fn or _default_synthetic_sensor
                meas = fn(tick, rel_t, applied_duty)

            # Safety interlocks (AGENTS.md section 3-2)
            was_clipped = False
            if meas.detected and meas.height_cm >= HEIGHT_MAX_CM:
                safety_stop = "over_height"
                driver.emergency_stop()
                applied_duty = 0.0
            else:
                if not meas.detected:
                    lost_frames += 1
                else:
                    lost_frames = 0

                if lost_frames >= LOST_BALL_MAX_FRAMES:
                    safety_stop = "lost_ball"
                    driver.emergency_stop()
                    applied_duty = 0.0
                else:
                    if req_duty >= FAN_MAX_DUTY - 1e-6 and (not meas.detected or meas.height_cm < 1.0):
                        stall_s += period_s
                    else:
                        stall_s = 0.0

                    if stall_s >= STALL_TIMEOUT_S:
                        safety_stop = "stall_timeout"
                        driver.emergency_stop()
                        applied_duty = 0.0
                    else:
                        applied_duty, was_clipped = driver.set_duty(req_duty, apply_slew_limit=True)

            logged_step_idx = step_idx
            rows.append(
                {
                    "t": f"{rel_t:.6f}",
                    "tick": tick,
                    "step_idx": logged_step_idx,
                    "requested_duty": f"{req_duty:.4f}",
                    "applied_duty": f"{applied_duty:.4f}",
                    "was_clipped": 1 if was_clipped else 0,
                    "detected": 1 if meas.detected else 0,
                    "height_cm": f"{meas.height_cm:.4f}",
                    "u_px": f"{meas.u_px:.2f}" if meas.detected else "nan",
                    "v_px": f"{meas.v_px:.2f}" if meas.detected else "nan",
                    "radius_px": f"{meas.radius_px:.2f}",
                    "proc_ms": f"{meas.proc_ms:.3f}",
                    "safety_stop": safety_stop,
                }
            )

            if safety_stop != "none":
                break

            step_elapsed_ticks += 1
            kick_triggered = (
                kick_until_cm is not None
                and req_duty >= 0.99
                and meas.detected
                and meas.height_cm >= kick_until_cm
            )
            if kick_triggered:
                if kick_exit_tick is None:
                    kick_exit_tick = tick
                step_idx += 1
                step_elapsed_ticks = 0
            elif step_elapsed_ticks >= step_target_ticks[step_idx]:
                step_idx += 1
                step_elapsed_ticks = 0
    finally:
        driver.emergency_stop()
        final_duty = driver.current_duty
        driver.close()
        if cam is not None:
            cam.close()

    out_csv.parent.mkdir(parents=True, exist_ok=True)
    fieldnames = [
        "t",
        "tick",
        "step_idx",
        "requested_duty",
        "applied_duty",
        "was_clipped",
        "detected",
        "height_cm",
        "u_px",
        "v_px",
        "radius_px",
        "proc_ms",
        "safety_stop",
    ]
    with open(out_csv, "w", newline="", encoding="utf-8") as f:
        writer = csv.DictWriter(f, fieldnames=fieldnames)
        writer.writeheader()
        writer.writerows(rows)

    summary: dict[str, object] = {
        "profile": [d for d, _ in schedule],
        "steps": [[d, dur] for d, dur in schedule],
        "step_s": step_s if steps is None else None,
        "kick_until_cm": kick_until_cm,
        "kick_exit_tick": kick_exit_tick,
        "rate_hz": rate_hz,
        "dry_run": dry_run,
        "backend": driver.backend,
        "samples": len(rows),
        "safety_stop": safety_stop,
        "final_duty": final_duty,
        "camera_settings": camera_settings,
    }
    meta_path = out_csv.with_suffix(".meta.json")
    with open(meta_path, "w", encoding="utf-8") as mf:
        json.dump(summary, mf, indent=2)

    return summary


def main() -> int:
    p = argparse.ArgumentParser(description="Open-loop 30 Hz fan PWM step sweep.")
    p.add_argument(
        "--profile",
        type=str,
        default=",".join(f"{x:.2f}" for x in DEFAULT_PROFILE),
        help="comma-separated duty profile in [0.0, 1.0]",
    )
    p.add_argument("--step-s", type=float, default=3.0, help="seconds per step")
    p.add_argument(
        "--steps",
        type=str,
        default=None,
        help="comma-separated duty:duration_s pairs overriding --profile/--step-s",
    )
    p.add_argument(
        "--kick-until-cm",
        type=float,
        default=None,
        help="exit any >=0.99 launch step to the next step once ball height reaches this cm",
    )
    p.add_argument("--rate", type=float, default=30.0, help="loop rate in Hz")
    p.add_argument("--out", type=Path, required=True, help="output CSV path")
    p.add_argument("--dry-run", action="store_true", help="simulate GPIO without actuating physical fan")
    args = p.parse_args()

    steps = parse_steps(args.steps) if args.steps is not None else None
    profile = parse_profile(args.profile)
    summary = run_fan_sweep(
        profile=profile,
        step_s=args.step_s,
        rate_hz=args.rate,
        out_csv=args.out,
        dry_run=args.dry_run,
        steps=steps,
        kick_until_cm=args.kick_until_cm,
    )
    print(
        f"Sweep finished: samples={summary['samples']} safety_stop={summary['safety_stop']} "
        f"final_duty={summary['final_duty']:.2f} out={args.out}"
    )
    return 0


if __name__ == "__main__":
    raise SystemExit(main())
