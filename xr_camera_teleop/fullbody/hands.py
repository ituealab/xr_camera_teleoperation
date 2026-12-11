"""Tracked hand joints -> Dex3 finger targets (PLAN §5, D4). Pure given its retargeter.

The retarget is the repo's existing Dex3 pipeline, unchanged: WebXR joints -> wrist-local Unitree-hand points
(operator/hand_geometry.py, the same functions the camera wrapper uses) -> dex-retargeting DexPilot
(robot/vendor/hand_retargeting.py) -> thumb shaping toward poses taught on the real hands (robot/thumb_shaping.py),
returned in Dex3 motor order (thumb0, thumb1, thumb2, middle0, middle1, index0, index1).

Per side (hands.trigger_opens inverts the trigger: the idle controller hand is the fist, the trigger opens it, and a
controller-driven arm whose controller went stale also holds the fist instead of opening):
  a controller held  its trigger closes the hand: rest + trigger (rest -> closed), the analog value, so held fully
                     the hand is a fist, released it opens (whatever the arm does: CONTROLLER or PARKED). `rest`
                     and `closed` share thumb_0 (-1.10, real convention: the thumb's flexion plane along the
                     fingers, sim/dex3.py), so closing only flexes the thumb forward between the curling fingers,
                     never sweeps it sideways into them (with the old rest thumb_0 = 0 it did); no self-collision
                     anywhere along the close in the sim.
                     Side grip approaches thumb + index (29.24 mm remains under the deployment clamp);
                     B/Y opposes thumb + middle (4 mm). These are the user's two "index" fingers.
                     Both fingertips move together. Trigger + pinch keeps the unselected finger closed; releasing
                     a pinch returns to the current trigger target. B/Y wins over grip when both are held.
  otherwise, by the arm's HandMode (arms.py):
    TRACKED  the retarget of each new hand sample (settings.fingers off, or hands.retarget false: rest)
    HOLD     the last retarget (the hand is briefly lost: a grasp is not dropped)
    PARKED   rest (fingers neutral when the hand is gone)
Every output moves toward its target at <= max_rate_rad_s per joint, so a mode switch never snaps the fingers.
Controller pinch changes first retract the thumb, then align its opposition and the selected finger, then close
the thumb. This avoids the self-intersection of a direct fist/pinch interpolation; the other finger stays closed
as long as the full-close trigger remains held.
`rest` is the supervisor's hands_open (configs/fullbody.yaml aliases one into the other).
dex-retargeting needs torch: the retargeter is built with FingerTargets (~0.7 s, at node start), never inside the
50 Hz loop (built lazily on the first tracked hand it stalled the loop 0.7-0.9 s, and the arms jumped).
"""
from __future__ import annotations

from dataclasses import dataclass, fields
from typing import Optional

import numpy as np

from xr_camera_teleop.fullbody.arms import HandMode
from xr_camera_teleop.fullbody.settings import OperatorSettings
from xr_camera_teleop.fullbody.types import N_HAND_JOINTS, Hands
from xr_camera_teleop.fullbody.xr_frame import SIDES
from xr_camera_teleop.operator.filters import step_dt
from xr_camera_teleop.operator.hand_geometry import unitree_hand_points


@dataclass(frozen=True)
class HandsParams:
    rest: tuple = ((-1.10, -0.70, 0.0, 0.0, 0.0, 0.0, 0.0),             # (left, right), = postures.hands_open
                   (-1.10, 0.70, 0.0, 0.0, 0.0, 0.0, 0.0))
    closed: tuple = ((-1.10, 0.69, 1.54, -1.25, -1.45, -1.25, -1.45),   # (left, right): a trigger held fully
                     (-1.10, -0.69, -1.54, 1.25, 1.45, 1.25, 1.45))
    # tools/dex3_grasps.py --fit intersects model ranges with the actual SONIC clamp.
    # Index is the closest reachable approach (29.24 mm tip gap / ~13.4 mm mesh gap),
    # NOT fingertip contact. The deployment thumb_0 >= -1.05 prevents index opposition.
    # Middle retains the 4 mm target at (0.140, -0.060, -0.0285) m, thumb 4 mm behind.
    # Canonical LEFT poses; right mirrors every joint except thumb_0. The unused finger is supplied by trigger.
    index_pinch: tuple = (-1.050000, -0.654906, 1.745329, 0.0, 0.0, -1.570000, -0.838032)
    middle_pinch: tuple = (-0.708300, 0.648875, 0.777253, -0.431054, -1.569015, 0.0, 0.0)
    max_rate_rad_s: float = 8.0
    thumb_shaping: bool = True
    retarget: bool = True          # False: tracked hands hold rest (no retargeter, no torch); triggers still close
    trigger_opens: bool = False    # True: inverted, a held controller rests as a fist and its trigger opens it

    @classmethod
    def from_config(cls, cfg: dict) -> "HandsParams":
        unknown = set(cfg) - {f.name for f in fields(cls)}
        if unknown:
            raise KeyError(f"unknown hands parameters: {sorted(unknown)}")
        cfg = dict(cfg)
        for k in ("rest", "closed"):
            if k in cfg:
                r = cfg[k]
                cfg[k] = (tuple(r["left"]), tuple(r["right"])) if isinstance(r, dict) else tuple(map(tuple, r))
                if any(len(x) != N_HAND_JOINTS for x in cfg[k]):
                    raise ValueError(f"hands.{k}: {N_HAND_JOINTS} joints per hand")
        for k in ("index_pinch", "middle_pinch"):
            if k in cfg:
                cfg[k] = tuple(cfg[k])
                if len(cfg[k]) != N_HAND_JOINTS or not np.isfinite(cfg[k]).all():
                    raise ValueError(f"hands.{k}: {N_HAND_JOINTS} finite joints in left-hand convention")
        return cls(**cfg)

    def rest_of(self, side: str) -> np.ndarray:
        return np.asarray(self.rest[0 if side == "left" else 1], dtype=float)

    def closed_of(self, side: str) -> np.ndarray:
        return np.asarray(self.closed[0 if side == "left" else 1], dtype=float)

    def pinch_of(self, side: str, finger: str) -> np.ndarray:
        if finger not in ("index", "middle"):
            raise ValueError(f"unknown Dex3 finger: {finger}")
        q = np.asarray(getattr(self, f"{finger}_pinch"), dtype=float)
        return q * (1, -1, -1, -1, -1, -1, -1) if side == "right" else q.copy()


def controller_pinch(controller):
    """B/Y has fixed priority; side grip is a held button (also accept analog-only devices at >= 0.5)."""
    if bool(getattr(controller, "b", False)) and not bool(getattr(controller, "a", False)):
        return "middle"
    if bool(getattr(controller, "squeeze_press", False)) or float(getattr(controller, "squeeze", 0)) >= 0.5:
        return "index"
    return None


def controller_target(params: HandsParams, side: str, controller) -> np.ndarray:
    """Memoryless held controls: trigger = full close, grip = index, B/Y = middle (priority).

    A/X is a gesture modifier: while held, B/Y belongs to heading/STOP and does not command a pinch.
    The unselected finger always follows the analog trigger. Releasing all grasp controls returns rest.
    """
    def analog(name):
        value = float(getattr(controller, name, 0.0))
        return float(np.clip(value, 0.0, 1.0)) if np.isfinite(value) else 0.0

    rest, closed = params.rest_of(side), params.closed_of(side)
    if params.trigger_opens:
        q = closed + analog("trigger") * (rest - closed)
    else:
        q = rest + analog("trigger") * (closed - rest)
    finger = controller_pinch(controller)
    if finger is not None:
        active = [0, 1, 2, 3, 4] if finger == "middle" else [0, 1, 2, 5, 6]
        pinch = params.pinch_of(side, finger)
        q[active] = pinch[active]
    return q


class Dex3Retargeter:
    """(25, 3) Unitree-hand points -> Dex3 joint targets in motor order, for one side."""

    def __init__(self, thumb_shaping: bool = True):
        from xr_camera_teleop.robot.thumb_shaping import ThumbShaper
        from xr_camera_teleop.robot.vendor.hand_retargeting import HandRetargeting

        self.hr = HandRetargeting()
        self.shaper = ThumbShaper() if thumb_shaping else None

    def __call__(self, side: str, points) -> np.ndarray:
        hr = self.hr
        rt, idx, to_motor = ((hr.left_retargeting, hr.left_indices, hr.left_dex_retargeting_to_hardware)
                             if side == "left" else
                             (hr.right_retargeting, hr.right_indices, hr.right_dex_retargeting_to_hardware))
        q = np.asarray(rt.retarget(points[idx[1, :]] - points[idx[0, :]]), dtype=float)[to_motor]
        return self.shaper.shape(side, q, points) if self.shaper is not None else q


class FingerTargets:
    def __init__(self, params: HandsParams = HandsParams(), retargeter=None):
        self.p = params
        self.retargeter = (retargeter if retargeter is not None
                           else Dex3Retargeter(params.thumb_shaping) if params.retarget else None)
        self._target = {s: params.rest_of(s) for s in SIDES}
        self._out = {s: params.rest_of(s) for s in SIDES}
        self._seq = {s: None for s in SIDES}
        self._controller_kind = {s: None for s in SIDES}
        self._phase = {s: None for s in SIDES}
        self._t: Optional[float] = None

    def _controller_waypoint(self, side: str, kind) -> np.ndarray:
        """Keep hardware motion between the geometrically validated poses clear of the fingers.

        Retraction holds the finger joints; alignment holds the thumb open. A new selection during either
        phase restarts from the current output. Trigger changes in a settled pinch affect only the other finger.
        """
        if kind != self._controller_kind[side]:
            self._controller_kind[side], self._phase[side] = kind, "retract"
        target, rest = self._target[side], self.p.rest_of(side)
        phase = self._phase[side]
        if phase is None:
            return target
        waypoint = self._out[side].copy() if phase == "retract" else target.copy()
        waypoint[1:3] = rest[1:3]
        if np.max(np.abs(self._out[side] - waypoint)) < 1e-9:
            self._phase[side] = "align" if phase == "retract" else None
        return waypoint

    def step(self, now: float, hands: dict, modes: dict, settings: OperatorSettings,
             controllers: Optional[dict] = None) -> Hands:
        """`controllers`: fresh controllers by side; held grasp controls are evaluated every tick."""
        dt = step_dt(self._t, now)
        self._t = now
        for s in SIDES:
            mode, h, c = modes[s], hands[s], (controllers or {}).get(s)
            controller = settings.fingers and c is not None
            if controller:
                self._target[s], self._seq[s] = controller_target(self.p, s, c), None
            elif settings.fingers and mode is HandMode.CONTROLLER and self.p.trigger_opens:
                self._target[s], self._seq[s] = self.p.closed_of(s), None   # inverted: idle controller arm = fist
            elif (not settings.fingers or self.retargeter is None
                  or mode in (HandMode.PARKED, HandMode.CONTROLLER)):
                self._target[s], self._seq[s] = self.p.rest_of(s), None
            elif mode is HandMode.TRACKED and h.stamp.seq != self._seq[s]:
                self._seq[s] = h.stamp.seq
                self._target[s] = self.retargeter(s, unitree_hand_points(h.joints, h.T))
            if controller or mode in (HandMode.PARKED, HandMode.CONTROLLER) or not settings.fingers:
                goal = self._controller_waypoint(s, controller_pinch(c) if controller else None)
            else:
                self._controller_kind[s], self._phase[s] = None, None
                goal = self._target[s]
            step = self.p.max_rate_rad_s * dt
            delta = goal - self._out[s]
            # Preserve the straight joint-space path to each waypoint; independent clipping can collide midway.
            self._out[s] += delta * min(1.0, step / max(float(np.max(np.abs(delta))), 1e-12))
        return Hands(self._out["left"].copy(), self._out["right"].copy())
