#!/usr/bin/env python
"""Play a robot_runtime-style /ee/command trajectory on the EE relay's wire (fullbody/ee_wire.py). No ROS.

    data/xr-env/bin/python -m xr_camera_teleop.tools.ee_play [--trajectory sim_check] [--addr tcp://127.0.0.1:5593]

It stands in for deploy/ee_command_relay.py + a model: binds the relay's PUB and publishes at --rate Hz what Flux
would publish (palm targets in robot_runtime's torso_link frame, raw Dex3 radians). Silent segments publish
nothing (a stalled model / relay). tools/ee_sim_test.py runs it against the sim and measures the result.

Trajectory `sim_check` (poses from robot_runtime: g1-kinematics FK at zero arm joints = ee_runtime's /ee/home, and
scripts/ee-start-pose.py's V3 "right arm active" clip start):
  home            static home, hands open
  to_v3_start     4 s to the V3 start (left arm resting beside the body, right arm ready), fingers to the clip's
  v3_start        static
  reach_out/hold/back   the right palm 12 cm forward, 4 cm in, 3 cm up and back (half-cosine)
  close1/open1/close2/open2   the right hand closes into a grasp (thumb_2 requested past SONIC's limit) and opens
  dropout         nothing published for 2.5 s: hold, then the node's timeout (hold_s) -> STANDBY
  resume          the V3 start published again: the node re-engages by itself
  end_home        back to home
"""
from __future__ import annotations

import argparse
import json
import math
import time
from dataclasses import dataclass
from pathlib import Path
from typing import Callable, Optional

import numpy as np

from xr_camera_teleop.fullbody import ee_wire
from xr_camera_teleop.fullbody.supervisor import half_cosine

# robot_runtime torso_link palm poses [x, y, z, qx, qy, qz, qw]
HOME = {"left": [0.24524, 0.15165, 0.05123, 0.0, 0.0, 0.0, 1.0],          # g1-kinematics fk(zeros(14))
        "right": [0.24524, -0.15164, 0.05123, 0.0, 0.0, 0.0, 1.0]}
V3_RIGHT = {"left": [0.0320, 0.3325, -0.1081, -0.0529, 0.4607, 0.2158, 0.8593],   # scripts/ee-start-pose.py
            "right": [0.2868, -0.1914, 0.1351, -0.0210, 0.0528, 0.2972, 0.9531]}
HANDS_OPEN = {"left": [0.0] * 7, "right": [0.0] * 7}
V3_RIGHT_HANDS = {"left": [-0.576, 0.797, 0.653, -0.544, -0.465, -0.635, -0.567],
                  "right": [-0.005, 0.194, -0.363, 0.344, 0.372, 0.344, 0.372]}
RIGHT_GRASP = [-0.3, 0.6, -1.9, 1.25, 1.45, 1.25, 1.45]      # thumb_2 -1.9: beyond SONIC's -1.75 on purpose
REACH = np.array([0.12, 0.04, 0.03])                          # right palm: forward, toward the midline, up


def slerp(q0, q1, a):
    q0, q1 = np.asarray(q0, float), np.asarray(q1, float)
    d = float(np.dot(q0, q1))
    if d < 0:
        q1, d = -q1, -d
    if d > 0.9995:
        q = q0 + a * (q1 - q0)
    else:
        th = math.acos(d)
        q = (math.sin((1 - a) * th) * q0 + math.sin(a * th) * q1) / math.sin(th)
    return q / np.linalg.norm(q)


def lerp_pose(p0, p1, a):
    p0, p1 = np.asarray(p0, float), np.asarray(p1, float)
    return np.concatenate([p0[:3] + a * (p1[:3] - p0[:3]), slerp(p0[3:], p1[3:], a)]).tolist()


def lerp(a0, a1, a):
    return (np.asarray(a0, float) + a * (np.asarray(a1, float) - np.asarray(a0, float))).tolist()


@dataclass(frozen=True)
class Segment:
    name: str
    t0: float
    duration: float
    sample: Callable[[float], Optional[dict]]   # local time -> {"left", "right", "left_hand", "right_hand"} or None

    @property
    def t1(self) -> float:
        return self.t0 + self.duration


class Trajectory:
    def __init__(self):
        self.segments: list[Segment] = []

    @property
    def duration(self) -> float:
        return self.segments[-1].t1 if self.segments else 0.0

    def add(self, name, duration, sample):
        self.segments.append(Segment(name, self.duration, float(duration), sample))
        return self

    def at(self, t: float):
        for s in self.segments:
            if t < s.t1:
                return s, s.sample(t - s.t0)
        return None, None

    def describe(self) -> list:
        return [[s.name, s.t0, s.t1] for s in self.segments]


def static(poses, hands):
    return lambda t: {"left": poses["left"], "right": poses["right"], "left_hand": hands["left"],
                      "right_hand": hands["right"]}


def move(p0, p1, h0, h1, duration):
    def f(t):
        a = half_cosine(t / duration)
        return {"left": lerp_pose(p0["left"], p1["left"], a), "right": lerp_pose(p0["right"], p1["right"], a),
                "left_hand": lerp(h0["left"], h1["left"], a), "right_hand": lerp(h0["right"], h1["right"], a)}
    return f


def sim_check() -> Trajectory:
    reach = {"left": V3_RIGHT["left"], "right": (np.asarray(V3_RIGHT["right"][:3]) + REACH).tolist()
             + V3_RIGHT["right"][3:]}
    grasp = {"left": V3_RIGHT_HANDS["left"], "right": RIGHT_GRASP}
    tr = Trajectory()
    tr.add("home", 6.0, static(HOME, HANDS_OPEN))
    tr.add("to_v3_start", 4.0, move(HOME, V3_RIGHT, HANDS_OPEN, V3_RIGHT_HANDS, 4.0))
    tr.add("v3_start", 3.0, static(V3_RIGHT, V3_RIGHT_HANDS))
    tr.add("reach_out", 4.0, move(V3_RIGHT, reach, V3_RIGHT_HANDS, V3_RIGHT_HANDS, 4.0))
    tr.add("reach_hold", 2.0, static(reach, V3_RIGHT_HANDS))
    tr.add("reach_back", 3.0, move(reach, V3_RIGHT, V3_RIGHT_HANDS, V3_RIGHT_HANDS, 3.0))
    for k in (1, 2):
        tr.add(f"close{k}", 2.0, move(V3_RIGHT, V3_RIGHT, V3_RIGHT_HANDS, grasp, 1.0))
        tr.add(f"open{k}", 2.0, move(V3_RIGHT, V3_RIGHT, grasp, V3_RIGHT_HANDS, 1.0))
    tr.add("dropout", 2.5, lambda t: None)
    tr.add("resume", 6.0, static(V3_RIGHT, V3_RIGHT_HANDS))
    tr.add("end_home", 5.0, move(V3_RIGHT, HOME, V3_RIGHT_HANDS, HANDS_OPEN, 3.0))
    return tr


TRAJECTORIES = {"sim_check": sim_check}


def wire(sample: dict, seq: int, t: float, ttl: float = 0.3) -> bytes:
    return ee_wire.encode({"v": ee_wire.VERSION, "seq": seq, "t_relay": t, "command_id": f"ee_play-{seq}",
                           "stamp": t, "ttl": ttl, "frame_id": ee_wire.FRAME_ID, **sample})


class Player:
    """Binds the relay's PUB; `publish(sample)` sends one command stamped now."""

    def __init__(self, addr: str):
        import zmq

        self.pub = zmq.Context.instance().socket(zmq.PUB)
        self.pub.setsockopt(zmq.LINGER, 0)
        self.pub.bind(addr)
        self.seq = 0

    def publish(self, sample: dict):
        self.seq += 1
        self.pub.send(wire(sample, self.seq, time.time()))

    def close(self):
        self.pub.close()


def play(tr: Trajectory, player: Player, rate_hz: float, log: Optional[Path] = None, stop=lambda: False) -> dict:
    """Play `tr` in real time. Returns {"t0": wall time of trajectory time 0, "segments": [[name, t0, t1]]}."""
    period, t0 = 1.0 / rate_hz, time.time()
    out = {"t0": t0, "rate_hz": rate_hz, "segments": tr.describe(), "published": 0}
    if log is not None:
        log.write_text(json.dumps(out))
    k = 0
    while not stop():
        seg, sample = tr.at(time.time() - t0)
        if seg is None:
            break
        if sample is not None:
            player.publish(sample)
            out["published"] += 1
        k += 1
        time.sleep(max(0.0, t0 + k * period - time.time()))
    if log is not None:
        log.write_text(json.dumps(out))
    return out


def main(argv=None) -> int:
    ap = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    ap.add_argument("--trajectory", choices=sorted(TRAJECTORIES), default="sim_check")
    ap.add_argument("--addr", default=ee_wire.DEFAULT_ADDR)
    ap.add_argument("--rate", type=float, default=30.0, help="Hz (Flux publishes ~30 Hz)")
    a = ap.parse_args(argv)
    player = Player(a.addr)
    try:
        print(json.dumps(play(TRAJECTORIES[a.trajectory](), player, a.rate)))
    finally:
        player.close()
    return 0


if __name__ == "__main__":
    raise SystemExit(main())
