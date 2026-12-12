"""UDP wire protocol between the Pi host hardware bridge and the ROS 2 container (loopback only).

host_bridge.py (camera + fan, plain Python on the Pi host)  <->  vision_node / fan_driver_node (container, --network host)
"""

from __future__ import annotations

import struct
from dataclasses import dataclass

HOST = "127.0.0.1"
PORT_SAMPLE = 5601  # host -> ROS: one datagram per camera frame
PORT_CMD = 5602  # ROS -> host: one datagram per control tick

_SAMPLE = struct.Struct("<dIBddd")  # t_s, tick, detected, height_cm, proc_ms, applied_duty
_CMD = struct.Struct("<IddB")  # seq, t_s, duty_cmd, estop(0/1)


@dataclass(frozen=True)
class Sample:
    t_s: float
    tick: int
    detected: bool
    height_cm: float
    proc_ms: float
    applied_duty: float


@dataclass(frozen=True)
class Command:
    seq: int
    t_s: float
    duty: float
    estop: bool


def pack_sample(s: Sample) -> bytes:
    return _SAMPLE.pack(s.t_s, s.tick, 1 if s.detected else 0, s.height_cm, s.proc_ms, s.applied_duty)


def unpack_sample(b: bytes) -> Sample:
    if len(b) != _SAMPLE.size:
        raise ValueError(f"bad sample size {len(b)}")
    t, tick, det, h, p, d = _SAMPLE.unpack(b)
    return Sample(t, tick, bool(det), h, p, d)


def pack_cmd(c: Command) -> bytes:
    return _CMD.pack(c.seq, c.t_s, c.duty, 1 if c.estop else 0)


def unpack_cmd(b: bytes) -> Command:
    if len(b) != _CMD.size:
        raise ValueError(f"bad command size {len(b)}")
    seq, t, duty, es = _CMD.unpack(b)
    return Command(seq, t, duty, bool(es))
