"""Unit tests & positive controls for pixel <-> height_cm conversion (AGENTS.md section 5-4, 5-5)."""

import math
import sys
from pathlib import Path

ROOT = Path(__file__).resolve().parents[1]
if str(ROOT) not in sys.path:
    sys.path.insert(0, str(ROOT))

from src.sensing.calib import load_calibration


def test_full_range_sweep_and_roundtrip():
    cal = load_calibration()
    assert abs(cal.pixel_to_height_cm(cal.u0_px, cal.v0_px)) < 1e-9

    prev_u = None
    for step in range(81):  # 0.0 .. 40.0 cm in 0.5 cm steps
        h_cm = step * 0.5
        u_px, v_px = cal.height_cm_to_pixel(h_cm)
        recovered_cm = cal.pixel_to_height_cm(u_px, v_px)
        assert math.isclose(recovered_cm, h_cm, abs_tol=1e-6), f"Roundtrip mismatch at {h_cm} cm"
        if prev_u is not None:
            assert u_px < prev_u, "Expected u_px to decrease as height_cm increases"
        prev_u = u_px


def test_positive_control_background_rejection():
    """Positive control: pixels outside white-board crop or outside tube must be rejected."""
    cal = load_calibration()
    assert cal.is_inside_tube(cal.u0_px, cal.v0_px) is True
    for h_cm in (5.0, 15.0, 25.0, 40.0):
        uh, vh = cal.height_cm_to_pixel(h_cm)
        assert cal.is_inside_tube(uh, vh) is True

    # Outside user's white-board crop [98, 39, 640, 276]
    assert cal.is_inside_tube(97.0, 160.0) is False
    assert cal.is_inside_tube(300.0, 38.0) is False
    assert cal.is_inside_tube(300.0, 276.0) is False

    # Inside white-board crop vertically/laterally but outside acrylic tube cylinder (e.g., ruler digits)
    assert cal.is_inside_tube(300.0, 60.0) is False
    assert cal.is_inside_tube(635.0, 80.0) is False
    assert cal.is_inside_tube(315.0, 330.0) is False

    mask, bbox = cal.build_roi_mask_and_bbox()
    assert mask.shape == (360, 640)
    assert bool(mask[int(round(cal.v0_px)), int(round(cal.u0_px))]) is True
    assert bool(mask[160, 97]) is False
    assert bool(mask[38, 300]) is False
    assert bool(mask[276, 300]) is False
    assert bool(mask[60, 300]) is False
    assert bbox[0] >= 98 and bbox[1] >= 39 and bbox[2] <= 640 and bbox[3] <= 276


if __name__ == "__main__":
    test_full_range_sweep_and_roundtrip()
    test_positive_control_background_rejection()
    print("PASS: test_calib.py all conversion sweeps and positive controls passed")
