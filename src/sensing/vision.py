"""Real-time vision sensing for 1D ball levitation using Picamera2 + OpenCV.

Follows AGENTS.md sections 4-4, 4-5, 5-5, and 8-D:
- Forces IMX708 2304x1296 full-FOV sensor mode -> 640x360 @ locked 30.0 Hz
- Locks Auto-Exposure and Auto-White-Balance after initial convergence and logs actual values
- Restricts HSV color + contour detection strictly inside the tilted acrylic tube ROI
- Converts (u_px, v_px) -> height_cm solely via src.sensing.calib.TubeCalibration
"""

from __future__ import annotations

import argparse
import csv
import json
import math
import time
from dataclasses import dataclass
from pathlib import Path
import sys
import numpy as np

ROOT = Path(__file__).resolve().parents[2]
if str(ROOT) not in sys.path:
    sys.path.insert(0, str(ROOT))

from src.sensing.calib import TubeCalibration, load_calibration


@dataclass
class BallMeasurement:
    frame_ts_s: float
    detected: bool
    u_px: float
    v_px: float
    radius_px: float
    height_cm: float
    proc_ms: float


class HeightStateEstimator:
    """30 Hz alpha-beta position/velocity tracker with jump-glitch outlier rejection."""

    def __init__(
        self,
        alpha: float = 0.55,
        beta: float = 0.18,
        max_jump_cm: float = 6.5,
        dt_default: float = 1.0 / 30.0,
        max_consecutive_rejects: int = 3,
        rate_hz: float = 30.0,
    ):
        # alpha/beta were tuned at 30 Hz: keep the same time response at other rates
        k = float(rate_hz) / 30.0
        if abs(k - 1.0) > 1e-9:
            alpha = 1.0 - (1.0 - float(alpha)) ** (1.0 / k)
            beta = float(beta) / (k * k)
            dt_default = 1.0 / float(rate_hz)
        self.alpha = float(alpha)
        self.beta = float(beta)
        self.max_jump_cm = float(max_jump_cm)
        self.dt_default = float(dt_default)
        self.max_consecutive_rejects = int(max_consecutive_rejects)
        self.h_cm = 0.0
        self.v_cm_s = 0.0
        self._initialized = False
        self._consec_rejects = 0

    def reset(self, h_cm: float | None = None, v_cm_s: float = 0.0) -> None:
        self._consec_rejects = 0
        self.v_cm_s = float(v_cm_s)
        if h_cm is None:
            self.h_cm = 0.0
            self._initialized = False
        else:
            self.h_cm = float(h_cm)
            self._initialized = True

    def update(
        self,
        h_meas_cm: float,
        detected: bool,
        dt: float | None = None,
    ) -> tuple[float, float, bool]:
        """Advance state and return (h_est_cm, v_est_cm_s, rejected_outlier)."""
        step_dt = self.dt_default if (dt is None or dt <= 1e-6) else float(dt)

        if not self._initialized:
            if detected and math.isfinite(h_meas_cm):
                self.h_cm = float(h_meas_cm)
                self.v_cm_s = 0.0
                self._initialized = True
            return self.h_cm, self.v_cm_s, False

        h_pred = self.h_cm + self.v_cm_s * step_dt
        v_pred = self.v_cm_s

        if not detected or not math.isfinite(h_meas_cm):
            self.h_cm = h_pred
            self.v_cm_s = v_pred * 0.9
            return self.h_cm, self.v_cm_s, False

        innov = float(h_meas_cm) - h_pred
        if abs(innov) > self.max_jump_cm:
            if self._consec_rejects < self.max_consecutive_rejects - 1:
                self._consec_rejects += 1
                self.h_cm = h_pred
                self.v_cm_s = v_pred * 0.95
                return self.h_cm, self.v_cm_s, True
            # Re-lock after consecutive large jumps so tracker never diverges permanently
            self._consec_rejects = 0
            self.h_cm = float(h_meas_cm)
            self.v_cm_s = 0.0
            return self.h_cm, self.v_cm_s, False

        self._consec_rejects = 0
        self.h_cm = h_pred + self.alpha * innov
        self.v_cm_s = v_pred + (self.beta / step_dt) * innov
        return self.h_cm, self.v_cm_s, False


class BallDetector:
    """OpenCV HSV + tube-cylinder ROI convex-hull contour detector."""

    def __init__(self, calib: TubeCalibration | None = None):
        import cv2

        self._cv2 = cv2
        self.calib = calib or load_calibration()
        full_mask, self.bbox = self.calib.build_roi_mask_and_bbox()
        x0, y0, x1, y1 = self.bbox
        self.roi_mask_u8 = (full_mask[y0:y1, x0:x1].astype(np.uint8)) * 255
        self.roi_mask_half_u8 = self.roi_mask_u8[::2, ::2].copy()
        self.hsv_lower = np.array(self.calib.hsv_lower, dtype=np.uint8)
        self.hsv_upper = np.array(self.calib.hsv_upper, dtype=np.uint8)
        k_close = 7 if self.calib.frame_width >= 1000 else 5
        self.close_kernel = cv2.getStructuringElement(cv2.MORPH_ELLIPSE, (k_close, k_close))
        self.kernel = cv2.getStructuringElement(cv2.MORPH_ELLIPSE, (3, 3))
        self._last_height_cm = 0.0
        self._last_u_px: float | None = None
        self._last_v_px: float | None = None

    def _no_detection(self, frame_ts_s: float, t0: float) -> BallMeasurement:
        return BallMeasurement(
            frame_ts_s=frame_ts_s,
            detected=False,
            u_px=float("nan"),
            v_px=float("nan"),
            radius_px=0.0,
            height_cm=self._last_height_cm,
            proc_ms=(time.perf_counter() - t0) * 1e3,
        )

    def detect_roi_bgr(self, roi_bgr: np.ndarray, frame_ts_s: float | None = None) -> BallMeasurement:
        """Detect orange ball inside pre-cropped tube ROI using coarse-to-fine local-patch hull tracking."""
        cv2 = self._cv2
        t0 = time.perf_counter()
        if frame_ts_s is None:
            frame_ts_s = t0

        x0, y0, _, _ = self.bbox
        h_roi, w_roi = roi_bgr.shape[:2]

        # Stage 1: coarse 2x subsample locates ball bbox (~2 ms on Pi 3 for 1280x720)
        px0, py0, px1, py1 = 0, 0, w_roi, h_roi
        if self.calib.frame_width >= 1000:
            half_bgr = roi_bgr[::2, ::2]
            hsv_h = cv2.cvtColor(half_bgr, cv2.COLOR_BGR2HSV)
            mask_h = cv2.inRange(hsv_h, self.hsv_lower, self.hsv_upper)
            mask_h = cv2.bitwise_and(mask_h, self.roi_mask_half_u8)
            cnts_h, _ = cv2.findContours(mask_h, cv2.RETR_EXTERNAL, cv2.CHAIN_APPROX_SIMPLE)

            best_bbox = None
            best_cscore = 0.0
            min_half_area = self.calib.min_contour_area_px * 0.15
            for cnt in cnts_h:
                area = cv2.contourArea(cnt)
                if area < min_half_area:
                    continue
                bx, by, bw, bh = cv2.boundingRect(cnt)
                cu_est = x0 + (bx + 0.5 * bw) * 2.0
                cv_est = y0 + (by + 0.5 * bh) * 2.0
                cont = 1.0
                if self._last_u_px is not None and self._last_v_px is not None:
                    dist = math.hypot(cu_est - self._last_u_px, cv_est - self._last_v_px)
                    cont = 1.0 / (1.0 + (dist / 120.0) ** 2)
                cscore = area * cont
                if cscore > best_cscore:
                    best_cscore = cscore
                    best_bbox = (bx, by, bw, bh)

            if best_bbox is None:
                return self._no_detection(frame_ts_s, t0)

            bx, by, bw, bh = best_bbox
            px0 = max(0, 2 * bx - 28)
            py0 = max(0, 2 * by - 28)
            px1 = min(w_roi, 2 * (bx + bw) + 28)
            py1 = min(h_roi, 2 * (by + bh) + 28)

        # Stage 2: fine native-resolution HSV + glare-close + convexHull on padded local patch
        patch = roi_bgr[py0:py1, px0:px1]
        patch_mask = self.roi_mask_u8[py0:py1, px0:px1]
        hsv = cv2.cvtColor(patch, cv2.COLOR_BGR2HSV)
        mask = cv2.inRange(hsv, self.hsv_lower, self.hsv_upper)
        mask = cv2.bitwise_and(mask, patch_mask)
        mask = cv2.morphologyEx(mask, cv2.MORPH_CLOSE, self.close_kernel)
        mask = cv2.morphologyEx(mask, cv2.MORPH_OPEN, self.kernel)
        mask = cv2.bitwise_and(mask, patch_mask)

        contours, _ = cv2.findContours(mask, cv2.RETR_EXTERNAL, cv2.CHAIN_APPROX_SIMPLE)
        best_hull = None
        best_hull_area = 0.0
        best_centroid: tuple[float, float] | None = None
        best_score = 0.0

        off_u = x0 + px0
        off_v = y0 + py0
        for cnt in contours:
            area = cv2.contourArea(cnt)
            if area < self.calib.min_contour_area_px:
                continue
            hull = cv2.convexHull(cnt)
            hull_area = float(cv2.contourArea(hull))
            perim = float(cv2.arcLength(hull, True))
            if perim <= 1e-6:
                continue
            circ = min(1.0, (4.0 * math.pi * hull_area) / (perim * perim))
            if circ < 0.35:
                continue
            m = cv2.moments(hull)
            if m["m00"] <= 1e-6:
                continue
            cu = float(m["m10"] / m["m00"]) + off_u
            cv = float(m["m01"] / m["m00"]) + off_v
            cont_weight = 1.0
            if self._last_u_px is not None and self._last_v_px is not None:
                dist = math.hypot(cu - self._last_u_px, cv - self._last_v_px)
                cont_weight = 1.0 / (1.0 + (dist / 120.0) ** 2)
            score = hull_area * circ * cont_weight
            if score > best_score:
                best_score = score
                best_hull = hull
                best_hull_area = hull_area
                best_centroid = (cu, cv)

        if best_hull is None or best_centroid is None:
            return self._no_detection(frame_ts_s, t0)

        u_px, v_px = best_centroid
        radius_px = float(math.sqrt(best_hull_area / math.pi))
        height_cm = self.calib.pixel_to_height_cm(u_px, v_px)
        self._last_height_cm = height_cm
        self._last_u_px = u_px
        self._last_v_px = v_px
        proc_ms = (time.perf_counter() - t0) * 1e3

        return BallMeasurement(
            frame_ts_s=frame_ts_s,
            detected=True,
            u_px=u_px,
            v_px=v_px,
            radius_px=radius_px,
            height_cm=height_cm,
            proc_ms=proc_ms,
        )

    def detect_bgr(self, frame_bgr: np.ndarray, frame_ts_s: float | None = None) -> BallMeasurement:
        """Detect orange ball inside tube ROI from a full BGR uint8 frame."""
        x0, y0, x1, y1 = self.bbox
        return self.detect_roi_bgr(frame_bgr[y0:y1, x0:x1], frame_ts_s=frame_ts_s)

    def draw_overlay(self, frame_bgr: np.ndarray, meas: BallMeasurement) -> np.ndarray:
        """Draw tilted tube ROI boundary, cm ruler ticks (0..40cm), and detected ball."""
        cv2 = self._cv2
        vis = frame_bgr.copy()
        scale = max(1.0, self.calib.frame_width / 640.0)
        tick_half = int(round(18 * scale))
        dot_r = max(3, int(round(3 * scale)))
        tick_font = 0.38 * scale
        banner_font = 0.6 * scale
        thick = max(1, int(round(scale)))

        # Draw ROI contour
        full_mask, _ = self.calib.build_roi_mask_and_bbox()
        roi_u8 = (full_mask.astype(np.uint8)) * 255
        cnts, _ = cv2.findContours(roi_u8, cv2.RETR_EXTERNAL, cv2.CHAIN_APPROX_SIMPLE)
        cv2.drawContours(vis, cnts, -1, (0, 230, 255), thick)

        # Draw centerline and 5 cm ticks (0..40 cm)
        u_start, v_start = self.calib.height_cm_to_pixel(0.0, ruler=True)
        u_end, v_end = self.calib.height_cm_to_pixel(40.0, ruler=True)
        cv2.line(
            vis,
            (int(round(u_start)), int(round(v_start))),
            (int(round(u_end)), int(round(v_end))),
            (180, 180, 180),
            1,
        )
        eh_u, eh_v = self.calib.axis_unit_vec
        perp_u, perp_v = -eh_v, eh_u
        for cm in range(0, 41, 5):
            uc, vc = self.calib.height_cm_to_pixel(float(cm), ruler=True)
            p1 = (int(round(uc - tick_half * perp_u)), int(round(vc - tick_half * perp_v)))
            p2 = (int(round(uc + tick_half * perp_u)), int(round(vc + tick_half * perp_v)))
            cv2.line(vis, p1, p2, (255, 110, 0), thick)
            cv2.circle(vis, (int(round(uc)), int(round(vc))), dot_r, (255, 80, 0), -1)
            cv2.putText(
                vis,
                f"{cm}cm",
                (int(round(uc - 14 * scale)), int(round(vc - 22 * scale))),
                cv2.FONT_HERSHEY_SIMPLEX,
                tick_font,
                (255, 110, 0),
                thick,
                cv2.LINE_AA,
            )

        if meas.detected:
            c = (int(round(meas.u_px)), int(round(meas.v_px)))
            r = max(4, int(round(meas.radius_px)))
            cv2.circle(vis, c, r, (0, 255, 0), max(2, thick))
            cv2.circle(vis, c, dot_r, (0, 255, 0), -1)
            cv2.putText(
                vis,
                f"h={meas.height_cm:.2f} cm ({meas.proc_ms:.1f} ms)",
                (int(12 * scale), int(24 * scale)),
                cv2.FONT_HERSHEY_SIMPLEX,
                banner_font,
                (0, 255, 0),
                max(2, thick),
                cv2.LINE_AA,
            )
        else:
            cv2.putText(
                vis,
                "BALL NOT DETECTED",
                (int(12 * scale), int(24 * scale)),
                cv2.FONT_HERSHEY_SIMPLEX,
                banner_font,
                (0, 0, 255),
                max(2, thick),
                cv2.LINE_AA,
            )
        return vis


class PiCameraStream:
    """Deterministic 30 Hz Picamera2 stream with locked exposure & white balance."""

    def __init__(self, calib: TubeCalibration | None = None, rate_hz: float = 30.0):
        from picamera2 import Picamera2

        self.calib = calib or load_calibration()
        self.rate_hz = rate_hz
        self.frame_period_us = int(round(1_000_000.0 / rate_hz))
        self.picam2 = Picamera2()
        self.camera_settings: dict[str, object] = {}

    def start(self) -> dict[str, object]:
        cfg = self.picam2.create_video_configuration(
            sensor={"output_size": (2304, 1296)},
            main={"size": (self.calib.frame_width, self.calib.frame_height), "format": "RGB888"},
            controls={"FrameDurationLimits": (self.frame_period_us, self.frame_period_us)},
            buffer_count=4,
        )
        self.picam2.configure(cfg)
        self.picam2.start()
        # Lock motorized focus at mid-tube distance (~38 cm = 2.6 diopters) to prevent focus hunting
        try:
            self.picam2.set_controls({"AfMode": 0, "LensPosition": 2.6})
        except Exception:
            pass
        # Let AE/AWB settle briefly, then lock them for consistent HSV thresholds (AGENTS.md 4-4)
        time.sleep(1.0)
        meta = self.picam2.capture_metadata()
        exp_us = int(meta.get("ExposureTime", 15000))
        gain = float(meta.get("AnalogueGain", 1.2))
        cgains = tuple(float(x) for x in meta.get("ColourGains", (1.9, 2.0)))
        # Ensure exposure fits comfortably inside frame period
        max_exp_us = int(self.frame_period_us * 0.85)
        if exp_us > max_exp_us:
            # Shorter exposure at a higher frame rate: trade it for analogue gain to keep the HSV brightness
            gain = min(16.0, gain * exp_us / max_exp_us)
            exp_us = max_exp_us

        self.picam2.set_controls(
            {
                "AeEnable": False,
                "AwbEnable": False,
                "ExposureTime": exp_us,
                "AnalogueGain": gain,
                "ColourGains": cgains,
                "FrameDurationLimits": (self.frame_period_us, self.frame_period_us),
            }
        )
        time.sleep(0.2)
        self.camera_settings = {
            "rate_hz": self.rate_hz,
            "frame_period_us": self.frame_period_us,
            "exposure_us": exp_us,
            "analogue_gain": round(gain, 4),
            "colour_gains": [round(cgains[0], 4), round(cgains[1], 4)],
            "sensor_mode": [2304, 1296],
            "frame_size": [self.calib.frame_width, self.calib.frame_height],
        }
        return self.camera_settings

    def read_bgr(self) -> tuple[np.ndarray, float]:
        """Capture latest BGR frame (Picamera2 RGB888 stream is BGR in memory) and timestamp."""
        req = self.picam2.capture_request()
        try:
            arr = req.make_array("main").copy()
            meta = req.get_metadata()
            # SensorTimestamp is in nanoseconds on monotonic clock
            ts_ns = meta.get("SensorTimestamp")
            ts_s = (ts_ns * 1e-9) if ts_ns is not None else time.monotonic()
            return arr, ts_s
        finally:
            req.release()

    def read_bgr_roi(self, bbox: tuple[int, int, int, int]) -> tuple[np.ndarray, float]:
        """Capture ONLY the tube ROI slice (avoids full HD 2.76 MB memcpy at 30 Hz)."""
        x0, y0, x1, y1 = bbox
        req = self.picam2.capture_request()
        try:
            arr = req.make_array("main")
            roi = arr[y0:y1, x0:x1].copy()
            meta = req.get_metadata()
            ts_ns = meta.get("SensorTimestamp")
            ts_s = (ts_ns * 1e-9) if ts_ns is not None else time.monotonic()
            return roi, ts_s
        finally:
            req.release()

    def close(self) -> None:
        try:
            self.picam2.stop()
        except Exception:
            pass
        try:
            self.picam2.close()
        except Exception:
            pass


def run_static_sensor_log(duration_s: float, rate_hz: float, out_csv: Path, preview_path: Path | None) -> int:
    """Capture a fixed-rate vision CSV log (fan OFF) to validate sensing and check_log.py."""
    import cv2

    calib = load_calibration()
    detector = BallDetector(calib)
    cam = PiCameraStream(calib, rate_hz=rate_hz)
    out_csv.parent.mkdir(parents=True, exist_ok=True)

    settings = cam.start()
    meta_path = out_csv.with_suffix(".meta.json")
    with open(meta_path, "w", encoding="utf-8") as mf:
        json.dump(settings, mf, indent=2)

    total_ticks = int(round(duration_s * rate_hz)) + 1
    rows: list[dict[str, object]] = []

    try:
        # Warm up 5 frames + OpenCV kernel/caches before tick 0
        for warm_i in range(5):
            warm_roi, _ = cam.read_bgr_roi(detector.bbox)
            if warm_i >= 3:
                detector.detect_roi_bgr(warm_roi, frame_ts_s=0.0)

        t_origin = None
        for tick in range(total_ticks):
            roi_bgr, sensor_ts = cam.read_bgr_roi(detector.bbox)
            if t_origin is None:
                t_origin = sensor_ts
            rel_t = sensor_ts - t_origin
            meas = detector.detect_roi_bgr(roi_bgr, frame_ts_s=rel_t)

            rows.append(
                {
                    "t": f"{rel_t:.6f}",
                    "tick": tick,
                    "u_px": f"{meas.u_px:.2f}" if meas.detected else "nan",
                    "v_px": f"{meas.v_px:.2f}" if meas.detected else "nan",
                    "detected": 1 if meas.detected else 0,
                    "height_cm": f"{meas.height_cm:.4f}",
                    "ref_cm": "0.0000",
                    "err_cm": f"{0.0 - meas.height_cm:.4f}",
                    "duty": "0.0000",
                    "clipped": 0,
                    "kp": "0.0000",
                    "ki": "0.0000",
                    "kd": "0.0000",
                    "proc_ms": f"{meas.proc_ms:.3f}",
                }
            )

        if preview_path is not None:
            full_bgr, _ = cam.read_bgr()
            full_meas = detector.detect_bgr(full_bgr, frame_ts_s=0.0)
            preview_path.parent.mkdir(parents=True, exist_ok=True)
            overlay = detector.draw_overlay(full_bgr, full_meas)
            cv2.imwrite(str(preview_path), overlay)
    finally:
        cam.close()

    fieldnames = [
        "t",
        "tick",
        "u_px",
        "v_px",
        "detected",
        "height_cm",
        "ref_cm",
        "err_cm",
        "duty",
        "clipped",
        "kp",
        "ki",
        "kd",
        "proc_ms",
    ]
    with open(out_csv, "w", newline="", encoding="utf-8") as f:
        writer = csv.DictWriter(f, fieldnames=fieldnames)
        writer.writeheader()
        writer.writerows(rows)

    det_count = sum(int(r["detected"]) for r in rows)
    heights = [float(r["height_cm"]) for r in rows if int(r["detected"]) == 1]
    procs = [float(r["proc_ms"]) for r in rows]
    print(
        f"Saved {len(rows)} samples to {out_csv} | detected={det_count}/{len(rows)} "
        f"| height_cm={np.mean(heights):.3f}+/-{np.std(heights):.3f} "
        f"| proc_ms={np.mean(procs):.2f} (max {np.max(procs):.2f})"
    )
    return 0


def main() -> int:
    p = argparse.ArgumentParser(description="Vision ball height logger (fan OFF validation).")
    p.add_argument("--duration", type=float, default=5.0, help="logging duration in seconds")
    p.add_argument("--rate", type=float, default=30.0, help="camera frame rate in Hz")
    p.add_argument("--out", type=Path, required=True, help="output CSV path")
    p.add_argument("--save-preview", type=Path, default=None, help="optional annotated JPEG path")
    args = p.parse_args()
    return run_static_sensor_log(args.duration, args.rate, args.out, args.save_preview)


if __name__ == "__main__":
    raise SystemExit(main())
