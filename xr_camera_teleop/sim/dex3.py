"""The sim's Dex3 thumb_0 in the locally inferred hand convention.

THUMB0_ZERO_OFFSET is a fit to the locally taught poses, not a manufacturer SDK conversion or a measured
mechanical travel limit. Unitree's URDF specifies +/-1.04719755 and its SDK example sends +/-1.05 directly
as DDS motor q, without this offset. Consequently, shifting the model range establishes model reachability
only; it does not authorize widening the deployment clamp. See docs/quest-sonic/DEX3_LIMIT_AUDIT.md.

Upstream's G1 + Dex3 MJCF (gear_sonic g1_29dof_with_hand.xml, the URDF's kinematics) and the locally taught poses
suggest a thumb_0 zero discrepancy: the local angle is modeled as the URDF angle minus ~1.1 rad. In
robot/thumb_shaping.py (taught from lowstate), the open thumb is at thumb_0 = -1.15 (left) / -1.08 (right), the
index pinch at -1.77..-1.99, the middle pinch at -0.37, the fist at -1.13 -- many outside the published URDF interval.
Through the MJCF, the four taught poses each put the thumb at the intended location with one
offset (thumb tip from robot/thumb_shaping.py's taught poses in the wrist_yaw frame; tests/test_sim_dex3.py):
  index and middle pinch tips laterally symmetric (index and middle fingers are)    1.07 / 1.08 rad
  fist thumb tip on the palm's mid-plane                                            1.13 rad
  open thumb's flexion plane along the fingers (the URDF thumb_0 = 0)               1.11 / 1.15 rad
Without it the sim reads every such command as a thumb turned ~60 deg toward the index side (thumb_0 clamps at the
URDF -1.047), so its flexion curls the thumb sideways past the index finger: the "weird" thumb that the real robot,
given the same commands, does not show.

The sim implements this interpretation with thumb_0 `ref = -offset` (MuJoCo rotates a hinge by qpos - qpos0,
qpos0 = ref) and its range shifted by -offset. Its qpos, upstream PD (motor_cmd q - qpos) and rt/dex3/*/state
then share the local taught coordinate, including the state SONIC uses for its per-tick hand delta clamp.
This consistency inside simulation does not independently verify the real hand's zero. The thumb's initial
pose (qpos0) is the upstream model's zero pose.
"""
from __future__ import annotations

SIDES = ("left", "right")
THUMB0_ZERO_OFFSET = 1.10        # inferred rad: model angle = local hand angle + offset; not an SDK specification

# The pinned SONIC executable's include/dex3_hands.hpp, NOT physical joint limits.
# Keep separate from apply_hardware_zero: a software clamp does not change the mechanism.
DEPLOY_MIN = {
    "left": (-1.05, -0.724, 0.0, -1.57, -1.75, -1.57, -1.75),
    "right": (-1.05, -1.05, -1.75, 0.0, 0.0, 0.0, 0.0),
}
DEPLOY_MAX = {
    "left": (1.05, 1.05, 1.75, 0.0, 0.0, 0.0, 0.0),
    "right": (1.05, 0.742, 0.0, 1.57, 1.75, 1.57, 1.75),
}


def deployment_target(side, q, max_close_ratio=1.0, current=None):
    """Reproduce SONIC's directional limit, then optional state-relative 0.25 rad delta clamp.

    Without current this is the steady command, not an integrated or measured hand pose.
    Zero-ended limits do not reject wrong-sign requests in the actual C++ implementation.
    """
    import numpy as np

    q = np.asarray(q, dtype=float)
    if q.shape != (7,) or not np.isfinite(q).all() or not np.isfinite(max_close_ratio):
        raise ValueError("expected seven finite Dex3 targets and a finite close ratio")
    ratio = np.clip(max_close_ratio, 0.2, 1.0)
    lo, hi = np.asarray(DEPLOY_MIN[side]), np.asarray(DEPLOY_MAX[side])
    out = np.where((q > 0) & (hi > 0), np.minimum(q, ratio * hi), q)
    out = np.where((q < 0) & (lo < 0), np.maximum(out, ratio * lo), out)
    if current is not None:
        current = np.asarray(current, dtype=float)
        if current.shape != (7,) or not np.isfinite(current).all():
            raise ValueError("expected seven finite measured Dex3 positions")
        out = current + np.clip(out - current, -0.25, 0.25)
    return out


def thumb0_joint(side: str) -> str:
    return f"{side}_hand_thumb_0_joint"


def apply_hardware_zero(spec, offset: float = THUMB0_ZERO_OFFSET) -> None:
    """Re-zero both thumb_0 hinges to the locally inferred convention (see the module doc)."""
    for side in SIDES:
        j = spec.joint(thumb0_joint(side))
        if j is None:
            raise KeyError(f"{thumb0_joint(side)} not in the robot model")
        lo, hi = (float(x) for x in j.range)
        j.ref = float(j.ref) - offset
        j.range = [lo - offset, hi - offset]
