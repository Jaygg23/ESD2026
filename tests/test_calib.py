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
    # Origin check: resting center (u0, v0) must map to 0.0 cm
    assert abs(cal.pixel_to_height_cm(cal.u0_px, cal.v0_px)) < 1e-9

    # Sweep 0.0 .. 30.0 cm every 0.5 cm: verify round-trip accuracy and strict monotonicity
    prev_u = None
    for step in range(61):
        h_cm = step * 0.5
        u_px, v_px = cal.height_cm_to_pixel(h_cm)
        recovered_cm = cal.pixel_to_height_cm(u_px, v_px)
        assert math.isclose(recovered_cm, h_cm, abs_tol=1e-6), f"Roundtrip mismatch at {h_cm} cm"
        # Camera view has fan on the right (+u) and open top on the left (-u), so u must strictly decrease
        if prev_u is not None:
            assert u_px < prev_u, "Expected u_px to decrease as height_cm increases"
        prev_u = u_px


def test_positive_control_background_rejection():
    """Positive control: known orange wire outside right fan wall and background above tube must be rejected."""
    cal = load_calibration()
    # Center of resting ball is inside tube
    assert cal.is_inside_tube(cal.u0_px, cal.v0_px) is True
    # 15 cm height along centerline is inside tube
    u15, v15 = cal.height_cm_to_pixel(15.0)
    assert cal.is_inside_tube(u15, v15) is True

    # Known orange jumper wire region on right side of frame (u=580, v=230 in 640x360) MUST be outside ROI
    assert cal.is_inside_tube(580.0, 230.0) is False
    # Background above white foamboard (u=300, v=40 in 640x360) MUST be outside ROI
    assert cal.is_inside_tube(300.0, 40.0) is False

    mask, bbox = cal.build_roi_mask_and_bbox()
    assert mask.shape == (360, 640)
    assert bool(mask[int(round(cal.v0_px)), int(round(cal.u0_px))]) is True
    assert bool(mask[230, 580]) is False
    assert bbox[2] < 540, f"ROI right bound {bbox[2]} failed to exclude right-side jumper wires"


if __name__ == "__main__":
    test_full_range_sweep_and_roundtrip()
    test_positive_control_background_rejection()
    print("PASS: test_calib.py all conversion sweeps and positive controls passed")
