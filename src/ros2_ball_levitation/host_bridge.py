"""Pi-host hardware bridge: camera -> UDP samples, UDP duty commands -> fan PWM (with watchdog).

Runs as plain Python on the Pi host (picamera2/cv2/lgpio live there, not in the ROS container).
--sim replaces camera+fan by the plant simulator so the whole ROS stack can be tested without the fan.
Safety: duty clamp + slew limit stay in hw/fan_pwm.py (hw/limits.py); the fan is forced to 0.0 in `finally`,
on an estop command, and when no command arrives for --watchdog seconds (ROS stack died).
"""

from __future__ import annotations

import argparse
from pathlib import Path
import select
import signal
import socket
import sys
import time

ROOT = Path(__file__).resolve().parents[2]
if str(ROOT) not in sys.path:
    sys.path.insert(0, str(ROOT))

from hw.fan_pwm import FanPWMDriver
from hw.limits import CAMERA_MAX_FPS, CONTROL_RATE_HZ, FAN_GPIO_BCM, FAN_PWM_FREQ_HZ
from sim.plant import BallLevitationPlant, PlantParams, load_plant_params, scale_delay_to_rate
from src.ros2_ball_levitation.core import HostWatchdog
from src.ros2_ball_levitation.protocol import (
    HOST,
    PORT_CMD,
    PORT_SAMPLE,
    Sample,
    pack_sample,
    unpack_cmd,
)


def main() -> int:
    ap = argparse.ArgumentParser(description=__doc__)
    ap.add_argument("--rate", type=float, default=CONTROL_RATE_HZ)
    ap.add_argument("--sim", action="store_true", help="no camera / no fan: plant simulator (dry-run driver)")
    ap.add_argument("--watchdog", type=float, default=0.2, help="seconds without a command before the fan is forced off")
    ap.add_argument("--cmd-wait", type=float, default=0.017, help="max seconds to wait for the command of each sample")
    ap.add_argument("--max-seconds", type=float, default=60.0, help="hard stop of this bridge")
    args = ap.parse_args()
    if args.rate > CAMERA_MAX_FPS:
        raise SystemExit(f"rate {args.rate} exceeds camera limit {CAMERA_MAX_FPS}")

    # SIGTERM (kill, docker stop, systemd) must run the `finally` that forces the fan off
    signal.signal(signal.SIGTERM, lambda *_: (_ for _ in ()).throw(SystemExit(0)))
    period = 1.0 / args.rate
    driver = FanPWMDriver(gpio_bcm=FAN_GPIO_BCM, freq_hz=FAN_PWM_FREQ_HZ, dry_run=args.sim, rate_hz=args.rate)
    out = socket.socket(socket.AF_INET, socket.SOCK_DGRAM)
    inp = socket.socket(socket.AF_INET, socket.SOCK_DGRAM)
    inp.bind((HOST, PORT_CMD))
    inp.setblocking(False)

    cam = detector = plant = None
    if args.sim:
        p = load_plant_params()
        plant = BallLevitationPlant(PlantParams(**{**scale_delay_to_rate(p, args.rate).to_dict(), "sensor_noise_cm": 0.0}))
        plant.reset()
    else:
        from src.sensing.calib import load_calibration
        from src.sensing.vision import BallDetector, PiCameraStream

        calib = load_calibration()
        detector = BallDetector(calib)
        cam = PiCameraStream(calib, rate_hz=args.rate)
        cam.start()
        for i in range(5):
            roi, _ = cam.read_bgr_roi(detector.bbox)
            if i >= 3:
                detector.detect_roi_bgr(roi, frame_ts_s=0.0)

    wd = HostWatchdog(args.watchdog)
    last_duty_cmd = 0.0
    applied = 0.0
    stopped = False
    t_origin: float | None = None
    perf0 = time.perf_counter()
    tick = 0
    lat_ms: list[float] = []
    sent_at: dict[float, float] = {}
    misses = 0
    import threading
    lock = threading.Lock()
    state = {"applied": 0.0, "stopped": False, "last_cmd": 0.0}
    run_flag = {"on": True}

    def receiver() -> None:
        while run_flag["on"]:
            r, _, _ = select.select([inp], [], [], 0.05)
            if not r:
                continue
            try:
                data, _ = inp.recvfrom(64)
                c = unpack_cmd(data)
            except (BlockingIOError, ValueError):
                continue
            now_p = time.perf_counter()
            with lock:
                wd.feed(now_p)
                if c.estop:
                    state["stopped"] = True
                if c.t_s in sent_at:
                    lat_ms.append((now_p - sent_at[c.t_s]) * 1000.0)
                if state["stopped"]:
                    driver.emergency_stop()
                    state["applied"] = 0.0
                else:
                    state["last_cmd"] = c.duty
                    state["applied"], _ = driver.set_duty(c.duty, apply_slew_limit=True)

    rx = threading.Thread(target=receiver, daemon=True)
    rx.start()
    try:
        while True:
            now = time.perf_counter() - perf0
            if now > args.max_seconds:
                print("[bridge] max-seconds reached")
                break
            if cam is not None:
                roi, sensor_ts = cam.read_bgr_roi(detector.bbox)
                t_origin = sensor_ts if t_origin is None else t_origin
                rel_t = sensor_ts - t_origin
                m = detector.detect_roi_bgr(roi, frame_ts_s=rel_t)
                det, height, proc = m.detected, m.height_cm, m.proc_ms
            else:
                target_t = perf0 + tick * period
                rem = target_t - time.perf_counter()
                if rem > 0:
                    time.sleep(rem)
                rel_t = time.perf_counter() - perf0
                height = plant.h_cm if tick == 0 else plant.step(applied, dt=period)
                det, proc = True, 0.5

            # send the sample and go straight back to the camera; a receiver thread applies each command on arrival
            # (waiting here would stretch the loop past the camera frame period)
            with lock:
                applied_snapshot = state["applied"]
            out.sendto(pack_sample(Sample(rel_t, tick, det, float(height), float(proc), float(applied_snapshot))), (HOST, PORT_SAMPLE))
            sent_at[rel_t] = time.perf_counter()
            if len(sent_at) > 50:
                sent_at.pop(next(iter(sent_at)))
            with lock:
                if wd.check(time.perf_counter()) and not state["stopped"]:
                    print("[bridge] watchdog: no command, fan off")
                    state["stopped"] = True
                if state["stopped"]:
                    driver.emergency_stop()
                    state["applied"] = 0.0
                    state["last_cmd"] = 0.0
            if args.sim:
                applied = state["applied"]
            tick += 1
    except KeyboardInterrupt:
        pass
    finally:
        import numpy as _np

        run_flag["on"] = False
        rx.join(timeout=1.0)
        print(f"[bridge] ticks={tick} cmd_misses={misses} cmds_timed={len(lat_ms)}", flush=True)
        if lat_ms:
            print(f"[bridge] ticks={tick} cmd_misses={misses} cmd_latency_ms mean={_np.mean(lat_ms):.1f} p95={_np.percentile(lat_ms,95):.1f} max={max(lat_ms):.1f}", flush=True)
        try:
            driver.emergency_stop()
        finally:
            driver.close()
            if cam is not None:
                cam.close()
    return 0


if __name__ == "__main__":
    raise SystemExit(main())
