"""Wire format of the EE command relay (deploy/ee_command_relay.py -> fullbody/node.py --source ee). Stdlib only.

The relay runs in the robot's ROS 2 Foxy environment (Python 3.8, no numpy needed here); the node decodes the same
bytes. One ZMQ frame per robot_runtime `/ee/command` message (robot_runtime_interfaces/EECommand), UTF-8 JSON:

    {"v": 1, "seq": n, "t_relay": unix s, "command_id": str, "stamp": s, "ttl": s, "frame_id": "torso_link",
     "left": [x, y, z, qx, qy, qz, qw], "right": [...], "left_hand": [7], "right_hand": [7]}

left/right    left_hand_palm_link / right_hand_palm_link in robot_runtime's torso_link frame (metres, unit xyzw
              quaternion), the EECommand poses unchanged.
*_hand        seven raw Dex3 motor radians per hand in DDS slot order, unchanged (the right hand's slots 3-6 are named
              index/middle in robot_runtime, middle/index in SONIC: both are slot order, nothing is reordered).
t_relay       time.time() when the relay received the message: the node's staleness clock (same machine).
stamp, ttl    the command's header stamp and valid_for, logged only (robot clock; ROS time on the robot is wall time).
The publisher binds PUB, the node connects SUB with CONFLATE (only the latest command matters).
"""
from __future__ import annotations

import json
import math

VERSION = 1
FRAME_ID = "torso_link"
N_HAND = 7
DEFAULT_ADDR = "tcp://127.0.0.1:5593"


class EEWireError(ValueError):
    pass


def _finite(values, n, name):
    try:
        out = [float(v) for v in values]
    except (TypeError, ValueError):
        raise EEWireError("%s: not numbers" % name) from None
    if len(out) != n or not all(math.isfinite(v) for v in out):
        raise EEWireError("%s: expected %d finite numbers" % (name, n))
    return out


def _pose7(values, name):
    p = _finite(values, 7, name)
    norm = math.sqrt(sum(v * v for v in p[3:]))
    if abs(norm - 1.0) > 1e-3:
        raise EEWireError("%s: quaternion norm %.6f is not 1" % (name, norm))
    return p[:3] + [v / norm for v in p[3:]]


def validate(d: dict) -> dict:
    """The message with every field checked and normalised (quaternions to unit length); raises EEWireError."""
    if not isinstance(d, dict) or d.get("v") != VERSION:
        raise EEWireError("not a version %d EE command" % VERSION)
    if d.get("frame_id") != FRAME_ID:
        raise EEWireError("frame_id %r, expected %r" % (d.get("frame_id"), FRAME_ID))
    out = {"v": VERSION, "frame_id": FRAME_ID, "command_id": str(d.get("command_id", ""))}
    try:
        out["seq"] = int(d["seq"])
    except (KeyError, TypeError, ValueError):
        raise EEWireError("seq: missing or not an integer") from None
    for key in ("t_relay", "stamp", "ttl"):
        out[key] = _finite([d.get(key)], 1, key)[0]
    for side in ("left", "right"):
        out[side] = _pose7(d.get(side, ()), side)
        out[side + "_hand"] = _finite(d.get(side + "_hand", ()), N_HAND, side + "_hand")
    return out


def encode(d: dict) -> bytes:
    return json.dumps(validate(d), separators=(",", ":")).encode()


def decode(raw: bytes) -> dict:
    try:
        d = json.loads(raw.decode())
    except (UnicodeDecodeError, ValueError):
        raise EEWireError("not JSON") from None
    return validate(d)


def from_ros(msg, seq: int, t_relay: float) -> dict:
    """An EECommand (robot_runtime_interfaces/msg/EECommand, or any object with its fields) -> wire dict."""
    def pose(p):
        return [p.position.x, p.position.y, p.position.z,
                p.orientation.x, p.orientation.y, p.orientation.z, p.orientation.w]
    return validate({"v": VERSION, "seq": seq, "t_relay": t_relay, "command_id": msg.command_id,
                     "stamp": msg.header.stamp.sec + 1e-9 * msg.header.stamp.nanosec,
                     "ttl": msg.valid_for.sec + 1e-9 * msg.valid_for.nanosec,
                     "frame_id": msg.header.frame_id, "left": pose(msg.left), "right": pose(msg.right),
                     "left_hand": list(msg.left_hand), "right_hand": list(msg.right_hand)})
