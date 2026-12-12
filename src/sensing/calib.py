"""Single pixel-to-physical conversion module (AGENTS.md section 5-5 & 8-D).

All (u_px, v_px) <-> height_cm conversions and acrylic-tube ROI geometry live
exclusively in this module so no duplicate scale constants can diverge.
"""

from __future__ import annotations

import json
import math
from dataclasses import dataclass
from pathlib import Path
import numpy as np

DEFAULT_CALIB_PATH = Path(__file__).resolve().parent / "calib_params.json"


@dataclass(frozen=True)
class TubeCalibration:
    frame_width: int
    frame_height: int
    ball_diameter_cm: float
    u0_px: float
    v0_px: float
    u_top_px: float
    v_top_px: float
    px_per_cm: float
    tube_half_width_px: float
    s_min_px: float
    s_max_px: float
    hsv_lower: tuple[int, int, int]
    hsv_upper: tuple[int, int, int]
    min_contour_area_px: float
    homography_a: float | None = None
    homography_b: float | None = None
    homography_c: float | None = None
    crop_uv_bounds: tuple[int, int, int, int] | None = None
    tube_half_width_top_px: float | None = None
    # Monotone (homography_reading_cm, true_ball_center_cm) pairs measured by eye against the ruler (v4 spec).
    height_correction_points: tuple[tuple[float, float], ...] | None = None

    def _reading_to_true_cm(self, reading_cm: float) -> float:
        pts = self.height_correction_points
        if not pts:
            return reading_cm
        if reading_cm <= pts[0][0]:
            return reading_cm + (pts[0][1] - pts[0][0])
        if reading_cm >= pts[-1][0]:
            return reading_cm + (pts[-1][1] - pts[-1][0])
        for (r0, t0), (r1, t1) in zip(pts, pts[1:]):
            if reading_cm <= r1:
                return t0 + (t1 - t0) * (reading_cm - r0) / (r1 - r0)
        return reading_cm

    def _true_to_reading_cm(self, true_cm: float) -> float:
        pts = self.height_correction_points
        if not pts:
            return true_cm
        if true_cm <= pts[0][1]:
            return true_cm - (pts[0][1] - pts[0][0])
        if true_cm >= pts[-1][1]:
            return true_cm - (pts[-1][1] - pts[-1][0])
        for (r0, t0), (r1, t1) in zip(pts, pts[1:]):
            if true_cm <= t1:
                return r0 + (r1 - r0) * (true_cm - t0) / (t1 - t0)
        return true_cm

    @property
    def axis_unit_vec(self) -> tuple[float, float]:
        """Unit vector e_h pointing from h=0 (fan bottom) along tube toward +h (open top)."""
        du = self.u_top_px - self.u0_px
        dv = self.v_top_px - self.v0_px
        norm = math.hypot(du, dv)
        if norm < 1e-6:
            raise ValueError("Invalid tube calibration: zero-length tube axis")
        return (du / norm, dv / norm)

    def _half_width_at_s(self, s_px: np.ndarray | float) -> np.ndarray | float:
        """Return tube ROI half-width in pixels (constant or linearly tapered)."""
        if self.tube_half_width_top_px is None:
            return self.tube_half_width_px
        top_s = max(1.0, math.hypot(self.u_top_px - self.u0_px, self.v_top_px - self.v0_px))
        frac = np.clip(np.asarray(s_px, dtype=np.float32) / top_s, 0.0, 1.0)
        return self.tube_half_width_px + (self.tube_half_width_top_px - self.tube_half_width_px) * frac

    def pixel_to_axial_and_perp_px(self, u_px: float, v_px: float) -> tuple[float, float]:
        """Project image pixel (u_px, v_px) onto tube centerline axis.

        Returns:
            (s_px, perp_px): axial displacement in pixels from h=0 origin, and
            signed perpendicular offset in pixels from tube centerline.
        """
        eh_u, eh_v = self.axis_unit_vec
        du = u_px - self.u0_px
        dv = v_px - self.v0_px
        s_px = du * eh_u + dv * eh_v
        perp_px = -du * eh_v + dv * eh_u
        return s_px, perp_px

    def pixel_to_height_cm(self, u_px: float, v_px: float) -> float:
        """Convert ball centroid pixel (u_px, v_px) to physical height h [cm]."""
        s_px, _ = self.pixel_to_axial_and_perp_px(u_px, v_px)
        if self.homography_a is not None:
            b = self.homography_b if self.homography_b is not None else 0.0
            c = self.homography_c if self.homography_c is not None else 0.0
            denom = c * s_px + 1.0
            if abs(denom) < 1e-6:
                raise ValueError(f"Singular homography denominator at s_px={s_px}")
            return self._reading_to_true_cm((self.homography_a * s_px + b) / denom)
        if self.px_per_cm <= 0:
            raise ValueError(f"px_per_cm must be positive, got {self.px_per_cm}")
        return self._reading_to_true_cm(s_px / self.px_per_cm)

    def height_cm_to_pixel(self, height_cm: float, ruler: bool = False) -> tuple[float, float]:
        """Convert physical height h [cm] back to centerline image pixel (u_px, v_px).

        ruler=True skips the true-height correction and returns the pixel of the printed ruler tick itself.
        """
        if not ruler:
            height_cm = self._true_to_reading_cm(height_cm)
        eh_u, eh_v = self.axis_unit_vec
        if self.homography_a is not None:
            b = self.homography_b if self.homography_b is not None else 0.0
            c = self.homography_c if self.homography_c is not None else 0.0
            denom = self.homography_a - c * height_cm
            if abs(denom) < 1e-9:
                raise ValueError(f"Singular inverse homography at height_cm={height_cm}")
            s_px = (height_cm - b) / denom
        else:
            s_px = height_cm * self.px_per_cm
        return (self.u0_px + s_px * eh_u, self.v0_px + s_px * eh_v)

    def is_inside_tube(self, u_px: float, v_px: float) -> bool:
        """Return True iff pixel (u_px, v_px) lies inside the valid crop and tube cylinder."""
        if self.crop_uv_bounds is not None:
            u_min, v_min, u_max, v_max = self.crop_uv_bounds
            if not (u_min <= u_px < u_max and v_min <= v_px < v_max):
                return False
        s_px, perp_px = self.pixel_to_axial_and_perp_px(u_px, v_px)
        half_w = float(self._half_width_at_s(s_px))
        return (self.s_min_px <= s_px <= self.s_max_px) and (abs(perp_px) <= half_w)

    def build_roi_mask_and_bbox(self) -> tuple[np.ndarray, tuple[int, int, int, int]]:
        """Precompute boolean ROI mask (H, W) and tight crop bbox (x0, y0, x1, y1)."""
        us = np.arange(self.frame_width, dtype=np.float32)[None, :]
        vs = np.arange(self.frame_height, dtype=np.float32)[:, None]
        eh_u, eh_v = self.axis_unit_vec
        du = us - self.u0_px
        dv = vs - self.v0_px
        s_px = du * eh_u + dv * eh_v
        perp_px = -du * eh_v + dv * eh_u
        half_w = self._half_width_at_s(s_px)
        mask = (
            (s_px >= self.s_min_px)
            & (s_px <= self.s_max_px)
            & (np.abs(perp_px) <= half_w)
        )
        if self.crop_uv_bounds is not None:
            u_min, v_min, u_max, v_max = self.crop_uv_bounds
            mask &= (us >= u_min) & (us < u_max) & (vs >= v_min) & (vs < v_max)
        ys, xs = np.nonzero(mask)
        if len(xs) == 0:
            raise ValueError("Tube ROI mask is empty; check calibration coordinates")
        bbox = (int(xs.min()), int(ys.min()), int(xs.max()) + 1, int(ys.max()) + 1)
        return mask, bbox


def load_calibration(path: Path | str = DEFAULT_CALIB_PATH) -> TubeCalibration:
    """Load calibration JSON from disk into an immutable TubeCalibration object."""
    with open(path, encoding="utf-8") as f:
        d = json.load(f)
    homo = d.get("homography_s_to_h")
    crop = d.get("crop_uv_bounds")
    taper = d.get("tube_half_width_top_px")
    corr = d.get("height_correction_points")
    return TubeCalibration(
        frame_width=int(d["frame_width"]),
        frame_height=int(d["frame_height"]),
        ball_diameter_cm=float(d["ball_diameter_cm"]),
        u0_px=float(d["u0_px"]),
        v0_px=float(d["v0_px"]),
        u_top_px=float(d["u_top_px"]),
        v_top_px=float(d["v_top_px"]),
        px_per_cm=float(d["px_per_cm"]),
        tube_half_width_px=float(d["tube_half_width_px"]),
        s_min_px=float(d["s_min_px"]),
        s_max_px=float(d["s_max_px"]),
        hsv_lower=tuple(int(x) for x in d["hsv_lower"]),
        hsv_upper=tuple(int(x) for x in d["hsv_upper"]),
        min_contour_area_px=float(d["min_contour_area_px"]),
        homography_a=float(homo[0]) if homo is not None else None,
        homography_b=float(homo[1]) if homo is not None else None,
        homography_c=float(homo[2]) if homo is not None else None,
        crop_uv_bounds=tuple(int(x) for x in crop) if crop is not None else None,
        tube_half_width_top_px=float(taper) if taper is not None else None,
        height_correction_points=(
            tuple((float(a), float(b)) for a, b in corr) if corr else None
        ),
    )
