"""Interactive & CLI 30 Hz closed-loop PID controller runner for 1D ball levitation.

Follows AGENTS.md sections 3-2, 4-5, and 8-D:
- Prompts: '공이 뜰 위치를 입력하세요(5-40cm까지 5cm 단위로 입력): '
- Uses zero-drop ROI-only PiCameraStream readout + alpha-beta estimator + feedforward PID
- Enforces over_height, lost_ball, stall_timeout safety interlocks from hw/limits.py
"""

from __future__ import annotations

import argparse
import csv
from dataclasses import dataclass
import json
import math
from pathlib import Path
import sys
import time
from typing import Callable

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
    VALID_SETPOINTS_CM,
)
from sim.plant import BallLevitationPlant, PlantParams, load_plant_params
from src.ctrl.pid import (
    DEFAULT_PID_PARAMS_PATH,
    BallLevitationController,
    PIDConfig,
    compute_step_metrics,
    load_pid_config,
)
from src.sensing.vision import HeightStateEstimator


@dataclass
class VisionSample:
    detected: bool
    height_cm: float
    proc_ms: float


PROMPT_TEXT = "공이 뜰 위치를 입력하세요(5-40cm까지 5cm 단위로 입력): "


def prompt_target_cm() -> float:
    """Prompt user interactively for a target height in VALID_SETPOINTS_CM (5..40 by 5)."""
    valid_set = set(VALID_SETPOINTS_CM)
    while True:
        raw = input(PROMPT_TEXT).strip()
        try:
            val = int(raw)
        except ValueError:
            print(f"잘못된 입력입니다. {VALID_SETPOINTS_CM} 중 정수를 입력하세요.")
            continue
        if val in valid_set:
            return float(val)
        print(f"범위를 벗어났습니다. {VALID_SETPOINTS_CM} 중 하나를 입력하세요.")


def run_closed_loop(
    target_cm: float,
    duration_s: float = 12.0,
    rate_hz: float = 30.0,
    out_csv: Path | None = None,
    save_verify_img: Path | None = None,
    pid_cfg: PIDConfig | None = None,
    plant_params: PlantParams | None = None,
    dry_run: bool = False,
    sensor_fn: Callable[[int, float, float], VisionSample] | None = None,
    q_tuner: object | None = None,
) -> dict[str, object]:
    """Execute fixed-rate 30 Hz closed-loop ball levitation control and log metrics."""
    if rate_hz <= 0 or duration_s <= 0:
        raise ValueError("rate_hz and duration_s must be positive")

    cfg = (pid_cfg or load_pid_config(DEFAULT_PID_PARAMS_PATH)).clamped()
    p_params = plant_params or load_plant_params()
    if out_csv is None:
        out_csv = Path(f"logs/pid_{int(round(target_cm))}cm.csv")

    period_s = 1.0 / rate_hz
    total_ticks = max(2, int(round(duration_s * rate_hz)) + 1)

    driver = FanPWMDriver(gpio_bcm=FAN_GPIO_BCM, freq_hz=FAN_PWM_FREQ_HZ, dry_run=dry_run)
    ctrl = BallLevitationController(cfg, p_params)
    ctrl.reset(w_init=0.0)
    if q_tuner is not None and hasattr(q_tuner, "reset"):
        q_tuner.reset()
    estimator = HeightStateEstimator(dt_default=period_s)
    estimator.reset(h_cm=None)

    cam = None
    detector = None
    sim_plant = None
    camera_settings: dict[str, object] = {}

    if not dry_run and sensor_fn is None:
        from src.sensing.calib import load_calibration
        from src.sensing.vision import BallDetector, PiCameraStream

        calib = load_calibration()
        detector = BallDetector(calib)
        cam = PiCameraStream(calib, rate_hz=rate_hz)
        camera_settings = cam.start()
        for warm_i in range(5):
            warm_roi, _ = cam.read_bgr_roi(detector.bbox)
            if warm_i >= 3:
                detector.detect_roi_bgr(warm_roi, frame_ts_s=0.0)
    elif sensor_fn is None:
        det_p = PlantParams(**{**p_params.to_dict(), "sensor_noise_cm": 0.0})
        sim_plant = BallLevitationPlant(det_p)
        sim_plant.reset()

    rows: list[dict[str, object]] = []
    ts_list: list[float] = []
    hs_list: list[float] = []
    safety_stop = "none"
    lost_frames = 0
    stall_s = 0.0
    applied_duty = 0.0
    prev_rel_t: float | None = None

    try:
        t_origin: float | None = None
        perf_t0 = time.perf_counter()

        for tick in range(total_ticks):
            if cam is not None and detector is not None:
                roi_bgr, sensor_ts = cam.read_bgr_roi(detector.bbox)
                if t_origin is None:
                    t_origin = sensor_ts
                rel_t = sensor_ts - t_origin
                m = detector.detect_roi_bgr(roi_bgr, frame_ts_s=rel_t)
                sample = VisionSample(detected=m.detected, height_cm=m.height_cm, proc_ms=m.proc_ms)
            else:
                target_t = perf_t0 + tick * period_s
                rem = target_t - time.perf_counter()
                if rem > 0.016:
                    time.sleep(rem - 0.016)
                while time.perf_counter() < target_t:
                    pass
                rel_t = time.perf_counter() - perf_t0
                if sensor_fn is not None:
                    sample = sensor_fn(tick, rel_t, applied_duty)
                else:
                    assert sim_plant is not None
                    h_sim = sim_plant.h_cm if tick == 0 else sim_plant.step(applied_duty, dt=period_s)
                    sample = VisionSample(detected=True, height_cm=h_sim, proc_ms=0.5)

            dt = period_s if prev_rel_t is None else max(1e-4, rel_t - prev_rel_t)
            prev_rel_t = rel_t

            h_est_cm, v_est_cm_s, _ = estimator.update(sample.height_cm, sample.detected, dt=dt)

            if sample.detected and sample.height_cm >= HEIGHT_MAX_CM:
                safety_stop = "over_height"
                driver.emergency_stop()
                applied_duty = 0.0
                u_cmd = 0.0
                was_clipped = False
                err_cm = target_cm - sample.height_cm
                mode = "estop"
                w_hat = ctrl.w_hat
            else:
                if not sample.detected:
                    lost_frames += 1
                else:
                    lost_frames = 0

                if lost_frames >= LOST_BALL_MAX_FRAMES:
                    safety_stop = "lost_ball"
                    driver.emergency_stop()
                    applied_duty = 0.0
                    u_cmd = 0.0
                    was_clipped = False
                    err_cm = target_cm - h_est_cm
                    mode = "estop"
                    w_hat = ctrl.w_hat
                else:
                    step = ctrl.update(target_cm, h_est_cm, v_est_cm_s, dt=dt)
                    u_cmd = step.u_cmd
                    err_cm = step.err_cm
                    mode = step.mode
                    w_hat = step.w_hat

                    if applied_duty >= FAN_MAX_DUTY - 1e-6 and (not sample.detected or sample.height_cm < 1.0):
                        stall_s += dt
                    else:
                        stall_s = 0.0

                    if stall_s >= STALL_TIMEOUT_S:
                        safety_stop = "stall_timeout"
                        driver.emergency_stop()
                        applied_duty = 0.0
                        was_clipped = False
                        mode = "estop"
                    else:
                        applied_duty, drv_clipped = driver.set_duty(u_cmd, apply_slew_limit=True)
                        was_clipped = bool(step.was_clipped or drv_clipped)
                        ctrl.notify_applied_duty(applied_duty, dt=dt)
                        if q_tuner is not None:
                            q_tuner.step(
                                ctrl,
                                err_cm=err_cm,
                                h_est_cm=h_est_cm,
                                v_est_cm_s=v_est_cm_s,
                                mode=mode,
                                training=False,
                            )

            ts_list.append(rel_t)
            hs_list.append(sample.height_cm if sample.detected else h_est_cm)

            rows.append(
                {
                    "t": f"{rel_t:.6f}",
                    "tick": tick,
                    "ref_cm": f"{target_cm:.2f}",
                    "height_cm": f"{sample.height_cm:.4f}" if sample.detected else "nan",
                    "h_est_cm": f"{h_est_cm:.4f}",
                    "v_est_cm_s": f"{v_est_cm_s:.3f}",
                    "err_cm": f"{err_cm:.4f}",
                    "u_cmd": f"{u_cmd:.4f}",
                    "applied_duty": f"{applied_duty:.4f}",
                    "was_clipped": 1 if was_clipped else 0,
                    "detected": 1 if sample.detected else 0,
                    "w_hat": f"{w_hat:.4f}",
                    "mode": mode,
                    "kp": f"{ctrl.config.kp:.5f}",
                    "ki": f"{ctrl.config.ki:.5f}",
                    "kd": f"{ctrl.config.kd:.5f}",
                    "proc_ms": f"{sample.proc_ms:.3f}",
                    "safety_stop": safety_stop,
                }
            )

            if safety_stop != "none":
                break
    except KeyboardInterrupt:
        safety_stop = "user_interrupt"
    finally:
        # Capture verification overlay right before closing camera/stopping fan if requested
        if save_verify_img is not None and cam is not None and detector is not None:
            try:
                import cv2

                full_bgr, _ = cam.read_bgr()
                full_meas = detector.detect_bgr(full_bgr, frame_ts_s=0.0)
                vis = detector.draw_overlay(full_bgr, full_meas)
                uc_ref, vc_ref = detector.calib.height_cm_to_pixel(float(target_cm))
                eh_u, eh_v = detector.calib.axis_unit_vec
                perp_u, perp_v = -eh_v, eh_u
                span = 45 if detector.calib.frame_width >= 1000 else 24
                p1 = (int(round(uc_ref - span * perp_u)), int(round(vc_ref - span * perp_v)))
                p2 = (int(round(uc_ref + span * perp_u)), int(round(vc_ref + span * perp_v)))
                cv2.line(vis, p1, p2, (0, 0, 255), 2)
                save_verify_img.parent.mkdir(parents=True, exist_ok=True)
                cv2.imwrite(str(save_verify_img), vis)
            except Exception:
                pass
        driver.emergency_stop()
        final_duty = driver.current_duty
        driver.close()
        if cam is not None:
            cam.close()

    out_csv.parent.mkdir(parents=True, exist_ok=True)
    fieldnames = [
        "t",
        "tick",
        "ref_cm",
        "height_cm",
        "h_est_cm",
        "v_est_cm_s",
        "err_cm",
        "u_cmd",
        "applied_duty",
        "was_clipped",
        "detected",
        "w_hat",
        "mode",
        "kp",
        "ki",
        "kd",
        "proc_ms",
        "safety_stop",
    ]
    with open(out_csv, "w", newline="", encoding="utf-8") as f:
        writer = csv.DictWriter(f, fieldnames=fieldnames)
        writer.writeheader()
        writer.writerows(rows)

    metrics = compute_step_metrics(ts_list, hs_list, ref_cm=target_cm, steady_start_s=max(5.0, duration_s - 4.0))
    det_rate_pct = 100.0 * sum(int(r["detected"]) for r in rows) / max(1, len(rows))

    summary: dict[str, object] = {
        "target_cm": target_cm,
        "duration_s": duration_s,
        "rate_hz": rate_hz,
        "dry_run": dry_run,
        "backend": driver.backend,
        "samples": len(rows),
        "detect_rate_pct": round(det_rate_pct, 2),
        "safety_stop": safety_stop,
        "final_duty": final_duty,
        "q_tuner_enabled": q_tuner is not None,
        "pid_config": ctrl.config.to_dict(),
        "metrics": {k: (round(v, 3) if math.isfinite(v) else "inf") for k, v in metrics.items()},
        "camera_settings": camera_settings,
    }
    meta_path = out_csv.with_suffix(".meta.json")
    with open(meta_path, "w", encoding="utf-8") as mf:
        json.dump(summary, mf, indent=2)

    return summary


def main() -> int:
    p = argparse.ArgumentParser(description="Interactive & CLI 30 Hz closed-loop ball levitation controller.")
    p.add_argument("--target", type=float, default=None, help="target height in cm (5..40); prompts if omitted")
    p.add_argument("--duration", type=float, default=12.0, help="run duration in seconds")
    p.add_argument("--rate", type=float, default=30.0, help="control loop rate in Hz")
    p.add_argument("--out", type=Path, default=None, help="output CSV path")
    p.add_argument("--save-verify-img", type=Path, default=None, help="optional verification JPEG path saved at exit")
    p.add_argument("--params", type=Path, default=DEFAULT_PID_PARAMS_PATH, help="pid_params.json path")
    p.add_argument("--kp", type=float, default=None)
    p.add_argument("--ki", type=float, default=None)
    p.add_argument("--kd", type=float, default=None)
    p.add_argument("--kw", type=float, default=None)
    p.add_argument("--dry-run", action="store_true", help="simulate GPIO & physics without actuating hardware")
    args = p.parse_args()

    target_cm = prompt_target_cm() if args.target is None else float(args.target)
    cfg = load_pid_config(args.params)
    overrides = {
        k: v
        for k, v in (("kp", args.kp), ("ki", args.ki), ("kd", args.kd), ("kw", args.kw))
        if v is not None
    }
    if overrides:
        cfg = PIDConfig(**{**cfg.to_dict(), **overrides}).clamped()

    out_csv = args.out or Path(f"logs/pid_{int(round(target_cm))}cm.csv")
    summary = run_closed_loop(
        target_cm=target_cm,
        duration_s=args.duration,
        rate_hz=args.rate,
        out_csv=out_csv,
        save_verify_img=args.save_verify_img,
        pid_cfg=cfg,
        dry_run=args.dry_run,
    )
    m = summary["metrics"]
    print(
        f"Closed-loop finished: target={target_cm:.1f}cm samples={summary['samples']} "
        f"stop={summary['safety_stop']} final_duty={summary['final_duty']:.2f} | "
        f"rise={m['rise_s']}s over={m['overshoot_cm']}cm settle={m['settling_time_s']}s "
        f"rmse_ss={m['rmse_ss_cm']}cm out={out_csv}"
    )
    return 0


if __name__ == "__main__":
    raise SystemExit(main())
