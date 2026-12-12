"""Tests for the ROS-independent core of the phase 6 stack (no rclpy needed) with positive controls."""

import sys
from pathlib import Path

import numpy as np

ROOT = Path(__file__).resolve().parents[1]
if str(ROOT) not in sys.path:
    sys.path.insert(0, str(ROOT))

from hw.fan_pwm import FanPWMDriver
from hw.limits import HEIGHT_MAX_CM, LOST_BALL_MAX_FRAMES, STALL_TIMEOUT_S
from sim.plant import BallLevitationPlant, PlantParams, load_plant_params, scale_delay_to_rate
from src.ctrl.pid import load_pid_config
from src.ros2_ball_levitation.core import (
    ControllerCore,
    EstimatorCore,
    HostWatchdog,
    SupervisorCore,
    TunerCore,
    resolve_profile,
)
from src.ros2_ball_levitation.protocol import Command, Sample, pack_cmd, pack_sample, unpack_cmd, unpack_sample

RATE = 50.0


def test_protocol_roundtrip_and_bad_size():
    s = Sample(1.25, 7, True, 33.3, 9.1, 0.8)
    assert unpack_sample(pack_sample(s)) == s
    c = Command(3, 2.5, 0.77, True)
    assert unpack_cmd(pack_cmd(c)) == c
    for bad in (b"", b"x" * 5):
        for fn in (unpack_sample, unpack_cmd):
            try:
                fn(bad)
            except ValueError:
                continue
            raise AssertionError("bad payload accepted")


def _run_stack(target: int, picks=None, duration=15.0):
    """In-memory replica of the ROS topic chain: host (plant + slew driver) -> estimator -> controller -> tuner."""
    p = load_plant_params()
    plant = BallLevitationPlant(PlantParams(**{**scale_delay_to_rate(p, RATE).to_dict(), "sensor_noise_cm": 0.0}))
    plant.reset()
    driver = FanPWMDriver(gpio_bcm=12, freq_hz=1000, dry_run=True, rate_hz=RATE)
    cfg, q_on = resolve_profile(load_pid_config(), target, picks)
    est, ctl, tun = EstimatorCore(RATE), ControllerCore(cfg, RATE), TunerCore(RATE, q_on)
    sup = SupervisorCore(RATE, duration)
    ctl.target_cm = float(target)
    applied, cmd, hs, us, n_tuner = 0.0, 0.0, [], [], 0
    for tick in range(int(duration * RATE) + 1):
        t = tick / RATE
        h = plant.h_cm if tick == 0 else plant.step(applied, dt=1.0 / RATE)  # host side, applied from previous command
        h_est, v_est = est.update(t, True, h)
        out = ctl.update(t, h_est, v_est, applied if tick else None)
        new = tun.step(out.err_cm, h_est, v_est, out.mode, out.kp, out.ki, out.kd)
        if new:
            ctl.set_gains(*new)
            n_tuner += 1
        reason = sup.update(t, True, h, applied)
        if reason != "none":
            ctl.estop = True
        cmd = 0.0 if ctl.estop else out.u_cmd
        applied, _ = driver.set_duty(cmd, apply_slew_limit=True)
        hs.append(h)
        us.append(applied)
    return np.array(hs), np.array(us), sup.reason, n_tuner, q_on


def test_stack_holds_targets_in_simulation():
    for target, picks in ((20, None), (30, None), (35, None), (40, {"40": "3"})):
        hs, us, reason, n_tuner, q_on = _run_stack(target, picks)
        tail = hs[-int(5 * RATE):]
        assert reason == "done", (target, reason)
        assert abs(tail.mean() - target) < 1.0 and tail.std() < 1.0, (target, tail.mean(), tail.std())
        assert np.ptp(us) > 0.1, "control loop did not move the fan (test premise)"
        assert (n_tuner > 0) == q_on, (target, n_tuner, q_on)  # Q-tuner active exactly when the profile says so
    # positive control: a wrong target does fail the same check
    hs, *_ = _run_stack(30)
    assert abs(hs[-int(5 * RATE):].mean() - 25.0) > 3.0


def test_supervisor_interlocks_and_positive_controls():
    s = SupervisorCore(RATE, 100.0)
    assert s.update(0.0, True, 30.0, 0.8) == "none"
    assert s.update(0.02, True, HEIGHT_MAX_CM + 0.5, 0.8) == "over_height"
    assert s.update(0.04, True, 10.0, 0.8) == "over_height"  # latched
    s = SupervisorCore(RATE, 100.0)
    r = "none"
    for i in range(LOST_BALL_MAX_FRAMES):
        r = s.update(i / RATE, False, 0.0, 0.8)
    assert r == "lost_ball"
    s = SupervisorCore(RATE, 100.0)
    r = "none"
    for i in range(int((STALL_TIMEOUT_S + 1.0) * RATE)):
        r = s.update(i / RATE, True, 0.5, 1.0)
        if r != "none":
            break
    assert r == "stall_timeout"
    s = SupervisorCore(RATE, 1.0)
    r = "none"
    for i in range(int(1.5 * RATE)):
        r = s.update(i / RATE, True, 30.0, 0.8)
    assert r == "done"


def test_host_watchdog_trips_and_latches():
    wd = HostWatchdog(0.2)
    assert not wd.check(5.0)  # no command ever: fan is already off, nothing to trip
    wd.feed(10.0)
    assert not wd.check(10.1)
    assert wd.check(10.35)
    wd.feed(10.4)  # a late command must not re-arm a tripped watchdog
    assert wd.check(10.41)


if __name__ == "__main__":
    test_protocol_roundtrip_and_bad_size()
    test_stack_holds_targets_in_simulation()
    test_supervisor_interlocks_and_positive_controls()
    test_host_watchdog_trips_and_latches()
    print("PASS: test_ros_core.py protocol, in-memory stack, supervisor, and watchdog checks passed")
