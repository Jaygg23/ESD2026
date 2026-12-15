"""Interactive & CLI closed-loop (default 50 Hz) PID controller runner for 1D ball levitation.

Follows AGENTS.md sections 3-2, 4-5, and 8-D:
- Prompts: '공이 뜰 위치를 입력하세요(10-40cm까지 5cm 단위로 입력): '
- Uses zero-drop ROI-only PiCameraStream readout + alpha-beta estimator + feedforward PID
- Enforces over_height, lost_ball, stall_timeout safety interlocks from hw/limits.py
"""

from __future__ import annotations

import argparse
import csv
from dataclasses import dataclass
import json
import math
import os
from pathlib import Path
import subprocess
import sys
import time
from typing import Callable, Sequence

ROOT = Path(__file__).resolve().parents[2]
PROFILES_PATH = Path(__file__).resolve().parent / "gain_profiles.json"
if str(ROOT) not in sys.path:
    sys.path.insert(0, str(ROOT))

from hw.fan_pwm import FanPWMDriver
from hw.limits import (
    CAMERA_MAX_FPS,
    CONTROL_RATE_HZ,
    FAN_GPIO_BCM,
    FAN_MAX_DUTY,
    FAN_PWM_FREQ_HZ,
    HEIGHT_MAX_CM,
    LOST_BALL_MAX_FRAMES,
    STALL_TIMEOUT_S,
    VALID_SETPOINTS_CM,
)
from sim.plant import BallLevitationPlant, PlantParams, load_plant_params, scale_delay_to_rate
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


PROMPT_TEXT = "공이 뜰 위치를 입력하세요(10-40cm까지 5cm 단위로 입력): "


def prompt_target_cm() -> float:
    """Prompt user interactively for a target height in VALID_SETPOINTS_CM (10..40 by 5)."""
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
    rate_hz: float = CONTROL_RATE_HZ,
    out_csv: Path | None = None,
    save_verify_img: Path | None = None,
    pid_cfg: PIDConfig | None = None,
    plant_params: PlantParams | None = None,
    dry_run: bool = False,
    sensor_fn: Callable[[int, float, float], VisionSample] | None = None,
    q_tuner: object | None = None,
    target_schedule: Sequence[tuple[float, float]] | None = None,
    save_stage_dir: Path | None = None,
) -> dict[str, object]:
    """Execute fixed-rate closed-loop ball levitation control and log metrics."""
    sched: list[tuple[float, float, float, float]] = []
    if target_schedule is not None:
        raw_sched = [(float(r), float(h)) for r, h in target_schedule]
        if not raw_sched or any(h <= 0.0 for _, h in raw_sched):
            raise ValueError("target_schedule must be non-empty with positive hold durations")
        cursor = 0.0
        for r, h in raw_sched:
            sched.append((cursor, cursor + h, r, h))
            cursor += h
        duration_s = cursor
        target_cm = sched[0][2]

    if rate_hz <= 0 or duration_s <= 0:
        raise ValueError("rate_hz and duration_s must be positive")
    if rate_hz > CAMERA_MAX_FPS:
        raise ValueError(f"rate_hz {rate_hz} exceeds the IMX708 full-FOV limit {CAMERA_MAX_FPS} fps")

    cfg = (pid_cfg or load_pid_config(DEFAULT_PID_PARAMS_PATH)).clamped()
    p_params = plant_params or load_plant_params()
    if out_csv is None:
        out_csv = Path(f"logs/pid_{int(round(target_cm))}cm.csv")

    period_s = 1.0 / rate_hz
    total_ticks = max(2, int(round(duration_s * rate_hz)) + 1)

    driver = FanPWMDriver(gpio_bcm=FAN_GPIO_BCM, freq_hz=FAN_PWM_FREQ_HZ, dry_run=dry_run, rate_hz=rate_hz)
    ctrl = BallLevitationController(cfg, p_params, rate_hz=rate_hz)
    ctrl.reset(w_init=0.0)
    if q_tuner is not None and hasattr(q_tuner, "reset"):
        q_tuner.rate_hz = rate_hz
        q_tuner.reset()
    estimator = HeightStateEstimator(dt_default=period_s, rate_hz=rate_hz)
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
        det_p = PlantParams(**{**scale_delay_to_rate(p_params, rate_hz).to_dict(), "sensor_noise_cm": 0.0})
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
    ramped_ref_cm = float(sched[0][2]) if sched else float(target_cm)
    stage_snaps: dict[int, tuple[float, object, object]] = {}

    def _draw_target_line(vis_img: object, det: object, ref_val: float) -> None:
        import cv2

        uc_ref, vc_ref = det.calib.height_cm_to_pixel(float(ref_val))
        eh_u, eh_v = det.calib.axis_unit_vec
        perp_u, perp_v = -eh_v, eh_u
        span = 45 if det.calib.frame_width >= 1000 else 24
        p1 = (int(round(uc_ref - span * perp_u)), int(round(vc_ref - span * perp_v)))
        p2 = (int(round(uc_ref + span * perp_u)), int(round(vc_ref + span * perp_v)))
        cv2.line(vis_img, p1, p2, (0, 0, 255), 2)

    def _active_stage(t_val: float) -> tuple[int, float, float, float]:
        if not sched:
            return 0, float(target_cm), t_val, float(duration_s)
        for idx, (s0, s1, ref_s, hold_s) in enumerate(sched):
            if t_val < s1 or idx == len(sched) - 1:
                return idx, ref_s, max(0.0, t_val - s0), hold_s
        return len(sched) - 1, sched[-1][2], sched[-1][3], sched[-1][3]

    try:
        t_origin: float | None = None
        perf_t0 = time.perf_counter()

        for tick in range(total_ticks):
            roi_bgr = None
            m = None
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

            stage_idx, active_ref_cm, stage_t_in, stage_hold_s = _active_stage(rel_t)
            if (
                save_stage_dir is not None
                and roi_bgr is not None
                and m is not None
                and stage_idx not in stage_snaps
                and stage_t_in >= max(0.0, stage_hold_s - 0.5)
            ):
                stage_snaps[stage_idx] = (active_ref_cm, roi_bgr.copy(), m)

            dt = period_s if prev_rel_t is None else max(1e-4, rel_t - prev_rel_t)
            prev_rel_t = rel_t

            if sched:
                max_step = 3.5 * dt
                diff = active_ref_cm - ramped_ref_cm
                if abs(diff) <= max_step:
                    ramped_ref_cm = active_ref_cm
                else:
                    ramped_ref_cm += math.copysign(max_step, diff)
            else:
                ramped_ref_cm = active_ref_cm

            h_est_cm, v_est_cm_s, _ = estimator.update(sample.height_cm, sample.detected, dt=dt)

            if sample.detected and sample.height_cm >= HEIGHT_MAX_CM:
                safety_stop = "over_height"
                driver.emergency_stop()
                applied_duty = 0.0
                u_cmd = 0.0
                was_clipped = False
                err_cm = active_ref_cm - sample.height_cm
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
                    err_cm = active_ref_cm - h_est_cm
                    mode = "estop"
                    w_hat = ctrl.w_hat
                else:
                    step = ctrl.update(
                        ramped_ref_cm, h_est_cm, v_est_cm_s, dt=dt
                    )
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
                    "ref_cm": f"{active_ref_cm:.2f}",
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
                end_ref = sched[-1][2] if sched else target_cm
                _draw_target_line(vis, detector, end_ref)
                save_verify_img.parent.mkdir(parents=True, exist_ok=True)
                cv2.imwrite(str(save_verify_img), vis)
            except Exception:
                pass
        if save_stage_dir is not None and detector is not None and stage_snaps:
            try:
                import cv2
                import numpy as np

                save_stage_dir.mkdir(parents=True, exist_ok=True)
                x0, y0, x1, y1 = detector.bbox
                fh, fw = detector.calib.frame_height, detector.calib.frame_width
                for s_idx, (s_ref, s_roi, s_meas) in sorted(stage_snaps.items()):
                    canvas = np.zeros((fh, fw, 3), dtype=np.uint8)
                    canvas[y0:y1, x0:x1] = s_roi
                    vis = detector.draw_overlay(canvas, s_meas)
                    _draw_target_line(vis, detector, s_ref)
                    out_p = save_stage_dir / f"stage_{s_idx + 1:02d}_{int(round(s_ref))}cm.jpg"
                    cv2.imwrite(str(out_p), vis)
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

    stage_metrics: list[dict[str, object]] = []
    if sched:
        import numpy as np

        t_arr = np.asarray(ts_list, dtype=np.float64)
        h_arr = np.asarray(hs_list, dtype=np.float64)
        for s_idx, (s0, s1, s_ref, hold_s) in enumerate(sched):
            m_all = (t_arr >= s0) & (t_arr < s1)
            if not np.any(m_all):
                continue
            h_seg = h_arr[m_all]
            tail_start = max(s0, s1 - min(5.0, 0.5 * hold_s))
            m_tail = (t_arr >= tail_start) & (t_arr < s1)
            h_tail = h_arr[m_tail] if np.any(m_tail) else h_seg
            err_tail = s_ref - h_tail
            stage_metrics.append(
                {
                    "stage": s_idx + 1,
                    "target_cm": s_ref,
                    "samples": int(np.sum(m_all)),
                    "mean_h_cm": round(float(np.mean(h_tail)), 3),
                    "rmse_tail_cm": round(float(np.sqrt(np.mean(err_tail ** 2))), 3),
                    "osc_sd_cm": round(float(np.std(h_tail, ddof=1)) if len(h_tail) >= 2 else 0.0, 3),
                    "peak_cm": round(float(np.max(h_seg)), 3),
                    "min_cm": round(float(np.min(h_seg)), 3),
                }
            )

    summary: dict[str, object] = {
        "target_cm": target_cm,
        "duration_s": duration_s,
        "schedule": [(r, h) for _, _, r, h in sched] if sched else None,
        "stage_metrics": stage_metrics,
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
        "pi_environment_end": read_pi_environment(),
    }
    meta_path = out_csv.with_suffix(".meta.json")
    with open(meta_path, "w", encoding="utf-8") as mf:
        json.dump(summary, mf, indent=2)

    return summary


def read_pi_environment() -> dict[str, object]:
    """Snapshot of the board state for the run metadata (temperature, throttle flags, load). Never raises."""
    env: dict[str, object] = {}

    def _vc(arg: str) -> str | None:
        try:
            r = subprocess.run(["vcgencmd", *arg.split()], capture_output=True, text=True, timeout=1.0)
            return r.stdout.strip() if r.returncode == 0 else None
        except Exception:
            return None

    temp = _vc("measure_temp")
    thr = _vc("get_throttled")
    clk = _vc("measure_clock arm")
    try:
        env["temp_c"] = float(temp.split("=")[1].split("'")[0]) if temp else None
    except Exception:
        env["temp_c"] = None
    try:
        flags = int(thr.split("=")[1], 16) if thr else None
    except Exception:
        flags = None
    env["throttled_hex"] = hex(flags) if flags is not None else None
    if flags is not None:
        env["undervoltage_now"] = bool(flags & 0x1)
        env["freq_capped_now"] = bool(flags & 0x2)
        env["throttled_now"] = bool(flags & 0x4)
        env["undervoltage_since_boot"] = bool(flags & 0x10000)
        env["throttled_since_boot"] = bool(flags & 0x40000)
    try:
        env["arm_clock_hz"] = int(clk.split("=")[1]) if clk else None
    except Exception:
        env["arm_clock_hz"] = None
    try:
        env["loadavg_1m"] = round(os.getloadavg()[0], 2)
    except Exception:
        env["loadavg_1m"] = None
    return env


def main() -> int:
    p = argparse.ArgumentParser(description="Interactive & CLI 30 Hz closed-loop ball levitation controller.")
    p.add_argument("--target", type=float, default=None, help="target height in cm (10..40); prompts if omitted")
    p.add_argument("--duration", type=float, default=12.0, help="run duration in seconds")
    p.add_argument("--rate", type=float, default=CONTROL_RATE_HZ, help="control loop rate in Hz (max 56: IMX708 full-FOV limit)")
    p.add_argument("--out", type=Path, default=None, help="output CSV path")
    p.add_argument("--save-verify-img", type=Path, default=None, help="optional verification JPEG path saved at exit")
    p.add_argument("--params", type=Path, default=DEFAULT_PID_PARAMS_PATH, help="pid_params.json path")
    p.add_argument("--kp", type=float, default=None)
    p.add_argument("--ki", type=float, default=None)
    p.add_argument("--kd", type=float, default=None)
    p.add_argument("--kw", type=float, default=None)
    p.add_argument("--dry-run", action="store_true", help="simulate GPIO & physics without actuating hardware")
    p.add_argument("--no-q", action="store_true", help="disable the Q-learning gain scheduler (plain PID)")
    p.add_argument("--q-table", type=Path, default=None, help="trained q_table.json (default: src/rl/q_table.json)")
    p.add_argument("--loop", action="store_true", help="prompt for a target repeatedly; hold each for --duration then stop the fan ('q' quits)")
    p.add_argument("--inputs", type=str, default=None, help="comma-separated scripted prompt answers for --loop (testing)")
    p.add_argument("--no-profile", action="store_true", help="ignore src/ctrl/gain_profiles.json (use pid_params.json for every target)")
    p.add_argument("--pick", type=str, default=None, help='choose alternative profiles, e.g. "35=3,40=1" (see gain_profiles.json)')
    args = p.parse_args()

    cfg = load_pid_config(args.params)
    overrides = {
        k: v
        for k, v in (("kp", args.kp), ("ki", args.ki), ("kd", args.kd), ("kw", args.kw))
        if v is not None
    }
    if overrides:
        cfg = PIDConfig(**{**cfg.to_dict(), **overrides}).clamped()

    tuner = None
    if not args.no_q:
        from src.rl.q_tuner import DEFAULT_Q_TABLE_PATH, QLearningPIDTuner

        tuner = QLearningPIDTuner.load(args.q_table or DEFAULT_Q_TABLE_PATH)

    profiles = None if args.no_profile else json.loads(PROFILES_PATH.read_text(encoding="utf-8"))
    picks = dict(x.split("=") for x in args.pick.split(",")) if args.pick else {}

    def for_target(tgt: int):
        """Return (pid cfg, q tuner) for this target: gain profile first, explicit CLI gains on top."""
        c, t = cfg, tuner
        prof = None
        if profiles is not None:
            prof = (
                profiles["alternatives"][str(tgt)][picks[str(tgt)]]
                if str(tgt) in picks
                else profiles["active"].get(str(tgt))
            )
        if prof:
            ov = {k: float(prof[k]) for k in ("kp", "ki", "kd", "kw", "vel_lpf_alpha", "ff_offset", "int_limit") if k in prof and getattr(args, k, None) is None}
            if ov:
                c = PIDConfig(**{**c.to_dict(), **ov}).clamped()
            if prof.get("q") is False:
                t = None
            print(f"[profile] {tgt} cm: {ov or 'default gains'} q={'on' if t is not None else 'off'}")
        return c, t

    if args.loop:
        scripted = [s.strip() for s in args.inputs.split(",")] if args.inputs else None
        valid = set(VALID_SETPOINTS_CM)
        while True:
            if scripted is not None:
                if not scripted:
                    break
                raw = scripted.pop(0)
            else:
                raw = input(PROMPT_TEXT + "(종료: q) ").strip()
            if raw.lower() in ("q", "quit", "exit", "종료"):
                break
            try:
                tgt = int(raw)
            except ValueError:
                print(f"잘못된 입력입니다. {VALID_SETPOINTS_CM} 중 정수 또는 q 를 입력하세요.")
                continue
            if tgt not in valid:
                print(f"범위를 벗어났습니다. {VALID_SETPOINTS_CM} 중 하나를 입력하세요.")
                continue
            stamp = time.strftime("%H%M%S")
            out_csv = args.out or Path(f"logs/hold_{tgt}cm_{stamp}.csv")
            cfg_t, tuner_t = for_target(tgt)
            summary = run_closed_loop(
                target_cm=float(tgt),
                duration_s=args.duration,
                rate_hz=args.rate,
                out_csv=out_csv,
                save_verify_img=args.save_verify_img,
                pid_cfg=cfg_t,
                dry_run=args.dry_run,
                q_tuner=tuner_t,
            )
            m = summary["metrics"]
            print(
                f"[hold] target={tgt}cm stop={summary['safety_stop']} rmse_ss={m['rmse_ss_cm']}cm "
                f"osc_sd={m['osc_sd_cm']}cm peak={m['peak_cm']}cm out={out_csv}"
            )
            if summary["safety_stop"] != "none":
                print("안전 정지가 발생해 루프를 종료합니다.")
                break
        return 0

    target_cm = prompt_target_cm() if args.target is None else float(args.target)
    out_csv = args.out or Path(f"logs/pid_{int(round(target_cm))}cm.csv")
    cfg_t, tuner_t = for_target(int(round(target_cm)))
    summary = run_closed_loop(
        target_cm=target_cm,
        duration_s=args.duration,
        rate_hz=args.rate,
        out_csv=out_csv,
        save_verify_img=args.save_verify_img,
        pid_cfg=cfg_t,
        dry_run=args.dry_run,
        q_tuner=tuner_t,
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
