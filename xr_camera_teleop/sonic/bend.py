"""Head bend -> SONIC version-1 joint stream, never motor commands.

The pinned collision-aware reference is capped at the validated 75% amplitude.
The deploy binary owns its usual encoder/decoder and PD output throughout both
planner and streaming modes. Only numpy is needed in the live node environment.
"""
from __future__ import annotations

import math
from pathlib import Path

import numpy as np

from xr_camera_teleop.fullbody.types import FullBodyCommand, WALKING
from xr_camera_teleop.paths import ASSETS
from xr_camera_teleop.sonic.telemetry import G1_BODY_JOINTS

# IsaacLab joint order expressed in MuJoCo body-motor indices. Stream v1 uses
# IsaacLab; DDS/debug and our repository-managed reference use MuJoCo order.
ISAAC_FROM_MUJOCO = np.array([0, 6, 12, 1, 7, 13, 2, 8, 14, 3, 9, 15, 22, 4, 10,
                             16, 23, 5, 11, 17, 24, 18, 25, 19, 26, 20, 27, 21, 28])
REFERENCE = ASSETS / "sonic" / "floor_bend_v1.npz"


class BendReference:
    def __init__(self, path: Path = REFERENCE):
        with np.load(path, allow_pickle=False) as asset:
            if tuple(asset["joint_names"]) != G1_BODY_JOINTS or float(asset["max_amplitude"]) != .75:
                raise ValueError("unsupported SONIC bend reference")
            self.joints = asset["joints"].copy()
            self.quats = asset["root_quat"].copy()
            self.jacobians = asset["arm_jacobian"].copy()
            self.limits = asset["joint_limits"].copy()
        if self.joints.shape != (41, 29) or self.quats.shape != (41, 4):
            raise ValueError("invalid SONIC bend reference dimensions")
        if not all(np.all(np.isfinite(a)) for a in (self.joints, self.quats, self.jacobians, self.limits)):
            raise ValueError("nonfinite SONIC bend reference")

    def sample(self, amount):
        u = np.clip(np.asarray(amount), 0., .75) * 40
        i = np.minimum(u.astype(int), 39)
        f = (u - i)[..., None]
        joints = (1 - f) * self.joints[i] + f * self.joints[i + 1]
        quat = (1 - f) * self.quats[i] + f * self.quats[i + 1]
        quat /= np.linalg.norm(quat, axis=-1, keepdims=True)
        return joints, quat

    def arm_offsets(self, amount, delta):
        """Damped local wrist translation, <=15 mm and <=0.08 rad/arm.

        Wrist orientations remain those of the tested reach. Large/asymmetric
        tracked motions saturate; grasp fingers are a separate unrestricted path.
        """
        u = float(np.clip(amount, 0., .75)) * 40
        i, f = min(int(u), 39), u - min(int(u), 39)
        jac = (1 - f) * self.jacobians[i] + f * self.jacobians[i + 1]
        offsets = np.zeros(29)
        for j, arm in enumerate((slice(15, 22), slice(22, 29))):
            d = np.array(delta[j], dtype=float, copy=True)
            d *= min(1., .015 / max(np.linalg.norm(d), 1e-12))
            dq = jac[j].T @ np.linalg.solve(jac[j] @ jac[j].T + .04 ** 2 * np.eye(3), d)
            dq = np.clip(dq, -.05, .05)
            dq *= min(1., .08 / max(np.linalg.norm(dq), 1e-12))
            offsets[arm] = dq
        return offsets


class BendStream:
    """Deterministic handover and bounded reference generation at the node's 50 Hz.

    A pause/stale source asks for zero and completes the standing recovery before
    returning to the planner. Walking is held until recovery and a two-second
    standing settle finish. An explicit SONIC stop always takes precedence.
    """
    def __init__(self):
        self.reference = BendReference()
        self.phase = "planner"
        self.amount = self.velocity = 0.
        self._last = self._started = self._settled = None
        self._frame = 0
        self._entry = None
        self._anchor = None
        self._offset = np.zeros(29)
        self.planner_heading_origin = 0.
        self._recover = False

    @property
    def streaming(self):
        return self.phase != "planner"

    @property
    def awaiting_upright(self):
        return self._recover and not self.streaming

    def step(self, now: float, request: float, active: bool, running: bool, cmd: FullBodyCommand,
             body_q=None, head_hold: bool = False):
        dt = .02 if self._last is None else min(.05, max(0., now - self._last))
        self._last = now
        if not running:
            self.phase = "planner"
            self.amount = self.velocity = self.planner_heading_origin = 0.
            self._recover = False
            return None
        request = float(request)
        request = min(1., max(0., request)) if math.isfinite(request) else 0.
        if active and request == 0. and not self.streaming:
            self._recover = False
        if self.streaming and not active:
            self._recover = True
        if self._recover:
            request = 0.
        if not active:
            request = 0.
        if cmd.base.mode in WALKING:
            request = 0.
        if not self.streaming:
            if request <= .001:
                return None
            self.phase, self._started, self._frame = "entering", now, 0
            stand, _ = self.reference.sample(0.)
            self._entry = stand if body_q is None else np.asarray(body_q, dtype=float).copy()
            self._anchor = None if cmd.upper is None else np.array([cmd.upper.left[:3, 3], cmd.upper.right[:3, 3]])
            self._offset[:] = 0.
            self._settled = None

        holding = active and head_hold and not self._recover
        if holding:
            self._started += dt
            if self._settled is not None:
                self._settled += dt
        elapsed = now - self._started
        goal = .75 * request if elapsed >= 1.5 else 0.
        if holding:
            goal, self.velocity = self.amount, 0.
        # Source already limits head bend to .20/s. This also bounds pause,
        # recenter, malformed jumps and synthetic callers, with finite acceleration.
        desired_velocity = np.clip((goal - self.amount) * 2., -.15, .15)
        self.velocity += np.clip(desired_velocity - self.velocity, -.3 * dt, .3 * dt)
        change = self.velocity * dt
        if abs(change) >= abs(goal - self.amount):
            self.amount, self.velocity = goal, 0.
        else:
            self.amount = float(np.clip(self.amount + change, 0., .75))
        if goal == 0. and self.amount < .0001 and abs(self.velocity) < .001 and elapsed >= 1.5:
            self.amount = self.velocity = 0.
            if self._settled is None:
                self._settled = now
            if now - self._settled >= 2.:
                self.phase = "planner"
                # Both binary handovers recapture actual stance heading. Rebase
                # subsequent planner vectors into that new frame exactly once.
                self.planner_heading_origin = cmd.facing
                return None
        else:
            self._settled = None
        self.phase = "entering" if elapsed < 1.5 else "recovering" if goal == 0. else "bending"

        # One second of future samples, replanned every tick. Extrapolation stops
        # at the current requested amount, so no unobserved deeper bend is queued.
        future = np.zeros(51) if holding else np.arange(51) * .02
        amounts = np.clip(self.amount + self.velocity * future,
                          min(self.amount, goal), max(self.amount, goal))
        joints, quats = self.reference.sample(amounts)
        if elapsed < 1.5:
            blend = .5 - .5 * np.cos(np.pi * np.clip((elapsed + future) / 1.5, 0., 1.))
            joints = self._entry + blend[:, None] * (joints - self._entry)
        target = np.zeros(29)
        if active and self._anchor is not None and cmd.upper is not None:
            delta = np.array([cmd.upper.left[:3, 3], cmd.upper.right[:3, 3]]) - self._anchor
            target = self.reference.arm_offsets(self.amount, delta) * min(1., self.amount / .4)
        self._offset += np.clip(target - self._offset, -.08 * dt, .08 * dt)
        joints += self._offset
        joints = np.clip(joints, self.reference.limits[:, 0] + .001, self.reference.limits[:, 1] - .001)
        velocity = np.gradient(joints, .02, axis=0)
        index = np.arange(self._frame, self._frame + 51, dtype=np.int64)
        self._frame += max(1, round(dt / .02))
        return dict(joint_pos=joints[:, ISAAC_FROM_MUJOCO], joint_vel=velocity[:, ISAAC_FROM_MUJOCO],
                    body_quat_w=quats, frame_index=index,
                    left_hand_joints=cmd.hands.left, right_hand_joints=cmd.hands.right)

    def planner_fields(self, fields):
        fields = dict(fields)
        if self.planner_heading_origin:
            angle = -self.planner_heading_origin
            c, s = math.cos(angle), math.sin(angle)
            for key in ("movement", "facing"):
                x, y, z = fields[key]
                fields[key] = [c * x - s * y, s * x + c * y, z]
        if self.streaming or self.awaiting_upright:
            # Keep a standing planner warm for the eventual handover. VR must be
            # absent here too: its shared buffers otherwise replace stream inputs.
            # After interrupted recovery, keep the old bent VR targets disabled
            # until the operator rises; otherwise planner handover immediately
            # reintroduces the bent torso/low wrists against the standing legs.
            fields = {k: v for k, v in fields.items() if not k.startswith("vr_")}
            fields.update(mode=0, movement=[0., 0., 0.], speed=-1., height=-1., facing=[1., 0., 0.])
        return fields
