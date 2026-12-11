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
) -> dict[str, object]:
    """Execute a step-wise fan PWM sweep at fixed 30 Hz and save CSV log."""
    if rate_hz <= 0 or step_s <= 0:
        raise ValueError("rate_hz and step_s must be positive")

    step_ticks = max(1, int(round(step_s * rate_hz)))
    total_ticks = len(profile) * step_ticks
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
        for _ in range(5):
            cam.read_bgr()

    rows: list[dict[str, object]] = []
    safety_stop = "none"
    lost_frames = 0
    stall_s = 0.0
    applied_duty = 0.0

    try:
        t_origin: float | None = None
        perf_t0 = time.perf_counter()

        for tick in range(total_ticks):
            step_idx = min(len(profile) - 1, tick // step_ticks)
            req_duty = float(profile[step_idx])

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

            rows.append(
                {
                    "t": f"{rel_t:.6f}",
                    "tick": tick,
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
        "profile": list(profile),
        "step_s": step_s,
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
    p.add_argument("--rate", type=float, default=30.0, help="loop rate in Hz")
    p.add_argument("--out", type=Path, required=True, help="output CSV path")
    p.add_argument("--dry-run", action="store_true", help="simulate GPIO without actuating physical fan")
    args = p.parse_args()

    profile = parse_profile(args.profile)
    summary = run_fan_sweep(
        profile=profile,
        step_s=args.step_s,
        rate_hz=args.rate,
        out_csv=args.out,
        dry_run=args.dry_run,
    )
    print(
        f"Sweep finished: samples={summary['samples']} safety_stop={summary['safety_stop']} "
        f"final_duty={summary['final_duty']:.2f} out={args.out}"
    )
    return 0


if __name__ == "__main__":
    raise SystemExit(main())
