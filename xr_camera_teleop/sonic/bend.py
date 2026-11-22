"""Head bend -> SONIC version-1 joint stream, never motor commands.

The live collision-aware reference is capped at 70% for bounded arm movement.
The deploy binary owns its usual encoder/decoder and PD output throughout both
planner and streaming modes. Only numpy is needed in the live node environment.
"""
from __future__ import annotations

import math
from pathlib import Path

import numpy as np

from xr_camera_teleop.fullbody.types import FullBodyCommand, WALKING
from xr_camera_teleop.paths import ASSETS
from xr_camera_teleop.sonic.adapter import vr_point, quat_wxyz, VR_POINT_OFFSETS
from xr_camera_teleop.sonic.telemetry import G1_BODY_JOINTS
from xr_camera_teleop.sonic.arm_kinematics import ArmKinematics, quat_to_R
from xr_camera_teleop.fullbody.frames import inv_pose, pose, interpolate_pose, rot_z, yaw_of

# IsaacLab joint order expressed in MuJoCo body-motor indices. Stream v1 uses
# IsaacLab; DDS/debug and our repository-managed reference use MuJoCo order.
ISAAC_FROM_MUJOCO = np.array([0, 6, 12, 1, 7, 13, 2, 8, 14, 3, 9, 15, 22, 4, 10,
                             16, 23, 5, 11, 17, 24, 18, 25, 19, 26, 20, 27, 21, 28])
REFERENCE = ASSETS / "sonic" / "floor_bend_v1.npz"
# Per-arm slew limits (rad/s): smooth shoulder/elbow for balance, snappy wrists for manipulation.
ARM_SLEW_RAD_S = np.array([2.5, 2.5, 2.5, 2.5, 4.0, 4.0, 4.0] * 2)
PAUSED_ARM_SLEW_RAD_S = 0.8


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



class BendStream:
    """Deterministic handover and bounded reference generation at the node's 50 Hz.

    A pause/stale source asks for zero and completes the standing recovery before
    returning to the planner. Walking is held until recovery and a two-second
    standing settle finish. An explicit SONIC stop always takes precedence.
    """
    def __init__(self):
        self.reference = BendReference()
        self.arm_kinematics = ArmKinematics()
        self.phase = "planner"
        self.amount = self.velocity = 0.
        self._last = self._started = self._settled = None
        self._frame = 0
        self._entry = None
        self._arm_q = None
        self._offset = np.zeros(29)
        self.planner_heading_origin = 0.
        self._recover = False
        self._active = False
        self._vr_rearm_until = -np.inf
        self._vr_blend_start = None

    @property
    def streaming(self):
        return self.phase != "planner"

    @property
    def awaiting_upright(self):
        return self._recover and not self.streaming

    @property
    def restoring_arms(self):
        return not self.streaming and self._vr_blend_start is not None

    def step(self, now: float, request: float, active: bool, running: bool, cmd: FullBodyCommand,
             body_q=None, head_hold: bool = False):
        dt = .02 if self._last is None else min(.05, max(0., now - self._last))
        self._last = now
        self._active = active
        if not running:
            self.phase = "planner"
            self.amount = self.velocity = self.planner_heading_origin = 0.
            self._recover = False
            self._arm_q = None
            self._offset[:] = 0.
            self._vr_rearm_until = -np.inf
            self._vr_blend_start = None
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
            self._arm_q = self._entry[15:].copy() if cmd.upper is not None else None
            self._offset[:] = 0.
            if self._arm_q is not None:
                self._offset[15:] = self._arm_q - stand[15:]
            self._settled = None

        holding = active and head_hold and not self._recover
        if holding:
            self._started += dt
            if self._settled is not None:
                self._settled += dt
        elapsed = now - self._started
        goal = .70 * request if elapsed >= 1.5 else 0.
        if holding:
            goal, self.velocity = self.amount, 0.
        # Source already limits head bend to .20/s. This also bounds pause,
        # recenter, malformed jumps and synthetic callers, with finite acceleration.
        # Slow the last part of straightening: the policy otherwise takes a
        # balancing step as the knees/waist approach their standing endpoint.
        return_speed = .08 + .07 * np.clip((self.amount - .15) / .25, 0., 1.)
        desired_velocity = np.clip((goal - self.amount) * 2., -return_speed, .15)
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
                self._vr_rearm_until = now + .5
                if body_q is not None:
                    q = body_q
                elif self._arm_q is not None:
                    q = self.reference.sample(0.)[0].copy()
                    q[15:] = self._arm_q
                else:
                    q = self.reference.sample(0.)[0] + self._offset
                self._vr_blend_start = []
                for name,link in (("left","left_wrist_yaw_link"),("right","right_wrist_yaw_link"),("torso","torso_link")):
                    T=self.arm_kinematics.fk(q,link)
                    self._vr_blend_start.append(pose(T[:3,:3],vr_point(T,name)))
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
        ref, root_quat = self.reference.sample(self.amount)
        root_R = quat_to_R(root_quat)
        if cmd.upper is not None and self._arm_q is None:
            self._arm_q = ref[15:].copy()
        if elapsed < 1.5:
            blend = .5 - .5 * np.cos(np.pi * np.clip((elapsed + future) / 1.5, 0., 1.))
            if self._arm_q is not None:
                joints[:, :15] = self._entry[:15] + blend[:, None] * (joints[:, :15] - self._entry[:15])
            else:
                joints = self._entry + blend[:, None] * (joints - self._entry)

        if self._arm_q is not None:
            prev_arm = self._arm_q.copy()
            lim_lo, lim_hi = self.reference.limits[15:, 0] + .01, self.reference.limits[15:, 1] - .01
            if active and cmd.upper is not None:
                # Map the operator's robot-torso-frame wrist poses directly into the bent
                # robot's torso_link frame (same ego-centric view relative to the robot's head).
                T_torso_ref = self.arm_kinematics.fk(ref, "torso_link")
                T_upper_torso = np.asarray(cmd.upper.torso, dtype=float)
                # Strip waist_yaw because arms.py places wrists in torso_lean (no waist_yaw).
                T_torso_lean = pose(rot_z(-yaw_of(T_upper_torso)) @ T_upper_torso[:3, :3], T_upper_torso[:3, 3])
                inv_torso_lean = inv_pose(T_torso_lean)
                goals = [T_torso_ref @ (inv_torso_lean @ np.asarray(T, dtype=float))
                         for T in (cmd.upper.left, cmd.upper.right)]
                seed = ref.copy()
                seed[15:] = np.clip(prev_arm, lim_lo, lim_hi)
                solved = self.arm_kinematics.solve(ref, seed, goals, root_R)
                target_arm = np.clip(solved[15:], lim_lo, lim_hi)
                step_lim = ARM_SLEW_RAD_S * dt
            else:
                target_arm = ref[15:].copy()
                step_lim = PAUSED_ARM_SLEW_RAD_S * dt
            cand = np.clip(prev_arm + np.clip(target_arm - prev_arm, -step_lim, step_lim), lim_lo, lim_hi)
            # Guard each arm independently against floor/torso clearance before checking wrist separation.
            for side, sl in (("left", slice(0, 7)), ("right", slice(7, 14))):
                test = ref.copy()
                test[15 + sl.start:15 + sl.stop] = cand[sl]
                if not self.arm_kinematics.safe_arm(test, ref, root_R, side):
                    chosen = ref[15 + sl.start:15 + sl.stop].copy()
                    for alpha in (.5, .25, 0.):
                        trial = prev_arm[sl] + alpha * (cand[sl] - prev_arm[sl])
                        test = ref.copy(); test[15 + sl.start:15 + sl.stop] = trial
                        if self.arm_kinematics.safe_arm(test, ref, root_R, side):
                            chosen = trial
                            break
                    else:
                        for alpha in (.75, .5, .25, 0.):
                            trial = ref[15 + sl.start:15 + sl.stop] + alpha * (prev_arm[sl] - ref[15 + sl.start:15 + sl.stop])
                            test = ref.copy(); test[15 + sl.start:15 + sl.stop] = trial
                            if self.arm_kinematics.safe_arm(test, ref, root_R, side):
                                chosen = trial
                                break
                    cand[sl] = chosen
            test = ref.copy(); test[15:] = cand
            if not self.arm_kinematics.safe(test, ref, root_R):
                for alpha in (.5, .25, 0.):
                    trial = prev_arm + alpha * (cand - prev_arm)
                    test = ref.copy(); test[15:] = trial
                    if self.arm_kinematics.safe(test, ref, root_R):
                        cand = trial
                        break
                else:
                    for alpha in (.75, .5, .25, 0.):
                        trial = ref[15:] + alpha * (prev_arm - ref[15:])
                        test = ref.copy(); test[15:] = trial
                        if self.arm_kinematics.safe(test, ref, root_R):
                            cand = trial
                            break
            self._arm_q = cand
            self._offset[:] = 0.
            self._offset[15:] = self._arm_q - ref[15:]
            # Arm joints are children of torso_link, so holding arm_q across the horizon keeps
            # the wrist pose constant in the robot's head/torso frame with zero conflict velocity.
            joints[:, 15:] = self._arm_q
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
        # Upstream only changes encoder mode on a VR false->true edge *in planner mode*.
        # During streaming its last-VR flag is frozen, so immediately restoring VR on
        # return can leave encoder mode 0 forever. Give the planner a sustained off edge.
        rearming = self._last is not None and self._last < self._vr_rearm_until
        if self.streaming or self.awaiting_upright or rearming:
            fields.update(mode=0, movement=[0., 0., 0.], speed=-1., height=-1., facing=[1., 0., 0.])
            if self.streaming or rearming or not self._active:
                fields = {k: v for k, v in fields.items() if not k.startswith("vr_")}
            elif "vr_position" in fields:
                # The body latch must not disable fresh arms after the robot has stood up.
                # Retain a neutral torso and normal standing wrist floor while waiting for a new bend.
                positions = np.array(fields["vr_position"], dtype=float).reshape(3, 3)
                rotations = np.array(fields.get("vr_orientation", [1.,0.,0.,0.]*3),dtype=float).reshape(3,4)
                for i,side in enumerate(("left","right")):
                    proxy_z=(quat_to_R(rotations[i]) @ VR_POINT_OFFSETS[side])[2]
                    positions[i,2] = max(positions[i,2], -.15+proxy_z)
                positions[2] = [-.004, 0., .404]
                fields["vr_position"] = positions.ravel().tolist()
                if "vr_orientation" in fields:
                    rotations = np.array(fields["vr_orientation"], dtype=float).reshape(3,4)
                    rotations[2] = [1.,0.,0.,0.]
                    fields["vr_orientation"] = rotations.ravel().tolist()
        if self._vr_blend_start is not None and "vr_position" in fields and "vr_orientation" in fields:
            blend = np.clip((self._last-self._vr_rearm_until)/1.5, 0., 1.)
            if blend < 1.:
                positions = np.array(fields["vr_position"]).reshape(3,3)
                rotations = np.array(fields["vr_orientation"]).reshape(3,4)
                targets = [interpolate_pose(start,pose(quat_to_R(R),p),float(blend))
                           for start,p,R in zip(self._vr_blend_start,positions,rotations)]
                fields["vr_position"] = np.concatenate([T[:3,3] for T in targets])
                fields["vr_orientation"] = np.concatenate([quat_wxyz(T[:3,:3]) for T in targets])
            else:
                self._vr_blend_start = None
        return fields
