"""Six rclpy nodes of the ball-levitation stack (ROS 2 jazzy, std_msgs only -> no colcon build needed).

  vision_node     UDP sample (host_bridge) -> /ball/raw  [t, tick, detected, height_cm, proc_ms, applied_duty]
  estimator_node  /ball/raw   -> /ball/state [t, tick, detected, height_cm, h_est, v_est, applied_duty]
  controller_node /ball/state + /control/target + /tuner/gains + /safety/estop -> /fan/duty_cmd [t, duty], /control/debug
  q_tuner_node    /control/debug -> /tuner/gains [kp, ki, kd]   (Q-learning gain scheduler)
  fan_driver_node /fan/duty_cmd + /safety/estop -> UDP command to host_bridge (duty clamp/slew/watchdog live on the host)
  supervisor_node /ball/state -> /safety/estop (String reason), /control/target, CSV run log

Run all six in one process (default, lowest memory on the Pi 3) or each alone with --node NAME.
"""

from __future__ import annotations

import argparse
import csv
from pathlib import Path
import socket
import sys
import threading
import time

ROOT = Path(__file__).resolve().parents[2]
if str(ROOT) not in sys.path:
    sys.path.insert(0, str(ROOT))

import rclpy
from rclpy.executors import SingleThreadedExecutor
from rclpy.node import Node
from rclpy.qos import QoSProfile, ReliabilityPolicy, DurabilityPolicy, HistoryPolicy
from std_msgs.msg import Float64, Float64MultiArray, String

from hw.limits import CONTROL_RATE_HZ
from src.ctrl.pid import load_pid_config
from src.ros2_ball_levitation.core import (
    ControllerCore,
    EstimatorCore,
    SupervisorCore,
    TunerCore,
    mode_code,
    resolve_profile,
)
from src.ros2_ball_levitation.protocol import (
    HOST,
    PORT_CMD,
    PORT_SAMPLE,
    Command,
    pack_cmd,
    unpack_sample,
)

SENSOR_QOS = QoSProfile(history=HistoryPolicy.KEEP_LAST, depth=5, reliability=ReliabilityPolicy.BEST_EFFORT)
LATCHED_QOS = QoSProfile(
    history=HistoryPolicy.KEEP_LAST, depth=1, reliability=ReliabilityPolicy.RELIABLE, durability=DurabilityPolicy.TRANSIENT_LOCAL
)


def arr(*vals: float) -> Float64MultiArray:
    m = Float64MultiArray()
    m.data = [float(v) for v in vals]
    return m


class VisionNode(Node):
    def __init__(self):
        super().__init__("vision_node")
        self.pub = self.create_publisher(Float64MultiArray, "/ball/raw", SENSOR_QOS)
        self.sock = socket.socket(socket.AF_INET, socket.SOCK_DGRAM)
        self.sock.setsockopt(socket.SOL_SOCKET, socket.SO_REUSEADDR, 1)
        self.sock.bind((HOST, PORT_SAMPLE))
        self.sock.settimeout(0.2)
        self._run = True
        self.thread = threading.Thread(target=self._loop, daemon=True)
        self.thread.start()

    def _loop(self) -> None:
        while self._run:
            try:
                data, _ = self.sock.recvfrom(256)
            except socket.timeout:
                continue
            except OSError:
                break
            try:
                s = unpack_sample(data)
            except ValueError:
                continue
            self.pub.publish(arr(s.t_s, s.tick, 1.0 if s.detected else 0.0, s.height_cm, s.proc_ms, s.applied_duty))

    def destroy_node(self):
        self._run = False
        self.sock.close()
        return super().destroy_node()


class EstimatorNode(Node):
    def __init__(self, rate_hz: float):
        super().__init__("estimator_node")
        self.core = EstimatorCore(rate_hz)
        self.pub = self.create_publisher(Float64MultiArray, "/ball/state", SENSOR_QOS)
        self.create_subscription(Float64MultiArray, "/ball/raw", self.cb, SENSOR_QOS)

    def cb(self, m: Float64MultiArray) -> None:
        t, tick, det, h, proc, applied = m.data[:6]
        h_est, v_est = self.core.update(t, det > 0.5, h)
        self.pub.publish(arr(t, tick, det, h, h_est, v_est, applied))


class ControllerNode(Node):
    def __init__(self, rate_hz: float, cfg):
        super().__init__("controller_node")
        self.stopped = False
        self.core = ControllerCore(cfg, rate_hz)
        self.pub_cmd = self.create_publisher(Float64MultiArray, "/fan/duty_cmd", SENSOR_QOS)
        self.pub_dbg = self.create_publisher(Float64MultiArray, "/control/debug", SENSOR_QOS)
        self.create_subscription(Float64MultiArray, "/ball/state", self.cb, SENSOR_QOS)
        self.create_subscription(Float64, "/control/target", self.cb_target, LATCHED_QOS)
        self.create_subscription(Float64MultiArray, "/tuner/gains", self.cb_gains, SENSOR_QOS)
        self.create_subscription(String, "/safety/estop", self.cb_estop, LATCHED_QOS)

    def cb_target(self, m: Float64) -> None:
        self.core.target_cm = float(m.data)

    def cb_gains(self, m: Float64MultiArray) -> None:
        kp, ki, kd = m.data[:3]
        self.core.set_gains(kp, ki, kd)

    def cb_estop(self, m: String) -> None:
        self.core.estop = True
        self.stopped = True

    def cb(self, m: Float64MultiArray) -> None:
        t, tick, det, h, h_est, v_est, applied = m.data[:7]
        out = self.core.update(t, h_est, v_est, applied)
        self.pub_cmd.publish(arr(t, out.u_cmd))
        self.pub_dbg.publish(arr(t, tick, out.err_cm, out.u_cmd, mode_code(out.mode), out.kp, out.ki, out.kd, out.ref_cm, h_est, v_est))


class QTunerNode(Node):
    def __init__(self, rate_hz: float, enabled: bool):
        super().__init__("q_tuner_node")
        self.core = TunerCore(rate_hz, enabled)
        self.pub = self.create_publisher(Float64MultiArray, "/tuner/gains", SENSOR_QOS)
        self.create_subscription(Float64MultiArray, "/control/debug", self.cb, SENSOR_QOS)

    def cb(self, m: Float64MultiArray) -> None:
        t, tick, err, u, mc, kp, ki, kd, ref, h_est, v_est = m.data[:11]
        from src.ros2_ball_levitation.core import MODES

        mode = MODES[int(mc)] if int(mc) < len(MODES) else "track"
        new = self.core.step(err, h_est, v_est, mode, kp, ki, kd)
        if new is not None:
            self.pub.publish(arr(*new))


class FanDriverNode(Node):
    def __init__(self):
        super().__init__("fan_driver_node")
        self.sock = socket.socket(socket.AF_INET, socket.SOCK_DGRAM)
        self.seq = 0
        self.estop = False
        self.create_subscription(Float64MultiArray, "/fan/duty_cmd", self.cb, SENSOR_QOS)
        self.create_subscription(String, "/safety/estop", self.cb_estop, LATCHED_QOS)

    def _send(self, t: float, duty: float, estop: bool) -> None:
        self.seq += 1
        self.sock.sendto(pack_cmd(Command(self.seq, t, duty, estop)), (HOST, PORT_CMD))

    def cb(self, m: Float64MultiArray) -> None:
        t, duty = m.data[:2]
        self._send(t, 0.0 if self.estop else duty, self.estop)

    def cb_estop(self, m: String) -> None:
        self.estop = True
        for _ in range(3):
            self._send(0.0, 0.0, True)


class SupervisorNode(Node):
    def __init__(self, rate_hz: float, target_cm: float, duration_s: float, log_path: Path | None):
        super().__init__("supervisor_node")
        self.core = SupervisorCore(rate_hz, duration_s)
        self.target_cm = target_cm
        self.pub_target = self.create_publisher(Float64, "/control/target", LATCHED_QOS)
        self.pub_estop = self.create_publisher(String, "/safety/estop", LATCHED_QOS)
        self.create_subscription(Float64MultiArray, "/ball/state", self.cb, SENSOR_QOS)
        self.create_subscription(Float64MultiArray, "/control/debug", self.cb_dbg, SENSOR_QOS)
        self.reason = "none"
        self.dbg = None
        self.started = False
        self.rows: list[list[float]] = []
        self.log_path = log_path
        self.n_rows = 0

    def cb_dbg(self, m: Float64MultiArray) -> None:
        self.dbg = list(m.data)

    def cb(self, m: Float64MultiArray) -> None:
        t, tick, det, h, h_est, v_est, applied = m.data[:7]
        if not self.started:
            self.started = True
            msg = Float64()
            msg.data = float(self.target_cm)
            self.pub_target.publish(msg)
        if self.reason == "none":
            self.reason = self.core.update(t, det > 0.5, h, applied)
            if self.reason != "none":
                s = String()
                s.data = self.reason
                self.pub_estop.publish(s)
                self.get_logger().info(f"stop reason: {self.reason}")
        d = self.dbg or [t, tick, 0.0, 0.0, 4.0, 0.0, 0.0, 0.0, self.target_cm, h_est, v_est]
        self.rows.append([t, tick, det, h, h_est, v_est, d[8], d[2], d[3], applied, d[5], d[6], d[7], d[4]])

    def write_log(self) -> None:
        if self.log_path is None or not self.rows:
            return
        self.log_path.parent.mkdir(parents=True, exist_ok=True)
        with open(self.log_path, "w", newline="", encoding="utf-8") as f:
            w = csv.writer(f)
            w.writerow(["t", "tick", "detected", "height_cm", "h_est_cm", "v_est_cm_s", "ref_cm", "err_cm", "u_cmd", "applied_duty", "kp", "ki", "kd", "mode_code"])
            w.writerows(self.rows)


def main() -> int:
    ap = argparse.ArgumentParser(description=__doc__)
    ap.add_argument("--target", type=int, required=True)
    ap.add_argument("--duration", type=float, default=15.0)
    ap.add_argument("--rate", type=float, default=CONTROL_RATE_HZ)
    ap.add_argument("--no-q", action="store_true")
    ap.add_argument("--no-profile", action="store_true")
    ap.add_argument("--pick", type=str, default=None, help='e.g. "35=3,40=1"')
    ap.add_argument("--out", type=Path, default=None)
    ap.add_argument("--group", choices=("all", "sense", "control"), default="all", help="which nodes this process hosts (split over 2 processes to use 2 CPU cores)")
    args = ap.parse_args()

    picks = dict(x.split("=") for x in args.pick.split(",")) if args.pick else {}
    cfg, q_on = resolve_profile(load_pid_config(), args.target, picks, not args.no_profile)
    q_on = q_on and not args.no_q
    out = args.out or Path(f"logs/ros_{args.target}cm_{time.strftime('%H%M%S')}.csv")

    rclpy.init()
    nodes = []
    sup = None
    if args.group in ("all", "sense"):
        nodes += [VisionNode(), EstimatorNode(args.rate)]
    if args.group in ("all", "control"):
        nodes += [ControllerNode(args.rate, cfg), QTunerNode(args.rate, q_on), FanDriverNode()]
    if args.group in ("all", "sense"):
        sup = SupervisorNode(args.rate, float(args.target), args.duration, out)
        nodes.append(sup)
    ex = SingleThreadedExecutor()
    for n in nodes:
        ex.add_node(n)
    print(f"[ros] 6 nodes up: target={args.target} cm q={'on' if q_on else 'off'} kp={cfg.kp} ki={cfg.ki} kd={cfg.kd} out={out}", flush=True)

    def monitor() -> None:
        t0 = time.time()
        while time.time() - t0 < args.duration + 15.0:
            time.sleep(0.05)
            if sup is not None and sup.reason != "none":
                time.sleep(0.5)  # let the estop command reach the host
                break
            if sup is None and any(getattr(n, "stopped", False) for n in nodes):
                time.sleep(0.3)
                break
        ex.shutdown()

    threading.Thread(target=monitor, daemon=True).start()
    try:
        ex.spin()
    finally:
        if sup is not None:
            sup.write_log()
            print(f"[ros] stop={sup.reason} samples={len(sup.rows)} log={out}", flush=True)
        for n in nodes:
            n.destroy_node()
        rclpy.shutdown()
    return 0 if sup is None or sup.reason in ("done", "none") else 1


if __name__ == "__main__":
    raise SystemExit(main())
