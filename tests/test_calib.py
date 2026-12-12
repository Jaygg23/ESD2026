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
    assert (cal.frame_width, cal.frame_height) == (1280, 720)
    assert cal.is_inside_tube(cal.u0_px, cal.v0_px) is True
    for h_cm in (10.0, 15.0, 25.0, 40.0, 42.0):
        uh, vh = cal.height_cm_to_pixel(h_cm)
        assert cal.is_inside_tube(uh, vh) is True

    # Outside user's white-board crop [90, 78, 1280, 552]
    assert cal.is_inside_tube(89.0, 320.0) is False
    assert cal.is_inside_tube(600.0, 77.0) is False
    assert cal.is_inside_tube(600.0, 552.0) is False

    # Inside white-board crop vertically/laterally but outside acrylic tube cylinder (e.g., ruler digits)
    assert cal.is_inside_tube(600.0, 120.0) is False
    assert cal.is_inside_tube(1270.0, 160.0) is False
    assert cal.is_inside_tube(630.0, 660.0) is False

    mask, bbox = cal.build_roi_mask_and_bbox()
    assert mask.shape == (720, 1280)
    assert bool(mask[int(round(cal.v0_px)), int(round(cal.u0_px))]) is True
    assert bool(mask[320, 89]) is False
    assert bool(mask[77, 600]) is False
    assert bool(mask[552, 600]) is False
    assert bool(mask[120, 600]) is False
    assert bbox[0] >= 90 and bbox[1] >= 78 and bbox[2] <= 1280 and bbox[3] <= 552


def test_true_height_correction_matches_student_offsets():
    """v4: old homography reading -> true height offsets from student feedback; ruler ticks unaffected."""
    cal = load_calibration()
    expect = {10.0: 8.0, 20.0: 17.0, 29.0: 25.5, 35.0: 31.0, 40.0: 35.5, 45.0: 40.0}
    for reading, true in expect.items():
        u, v = cal.height_cm_to_pixel(reading, ruler=True)
        assert math.isclose(cal.pixel_to_height_cm(u, v), true, abs_tol=1e-6)
    # true 40 cm must lie inside the widened crop (old reading ~45 cm)
    u40, v40 = cal.height_cm_to_pixel(40.0)
    assert cal.is_inside_tube(u40 - 47.0, v40), "ball left edge at true 40 cm must stay inside crop"
    # monotone true height over the full range
    prev = -1.0
    for step in range(0, 520):
        u, v = cal.height_cm_to_pixel(step * 0.1, ruler=True)
        h = cal.pixel_to_height_cm(u, v)
        assert h > prev
        prev = h


if __name__ == "__main__":
    test_full_range_sweep_and_roundtrip()
    test_positive_control_background_rejection()
    test_true_height_correction_matches_student_offsets()
    print("PASS: test_calib.py all conversion sweeps and positive controls passed")
