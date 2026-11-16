"""Head pose -> torso target, operator torso frame and crouch (PLAN §5 Gövde proxy'si, Çömelme; D7, D9). Pure.

Body model (calibrated, `reset`): the torso is a rigid segment from a hip pivot up to the neck pivot n, of length
Ln = L + neck_in_head.z (L = k_L h0, calibration.py). The neck pivot sits behind and below the eyes, fixed in the
head: n = p_head + R_head neck_in_head. Using n instead of the eye point is what makes the estimate ignore head
rotation: nodding, glancing and tilting the head turn it about (roughly) the neck pivot, so n stays put, while the
eyes move several cm (a 30 deg nod moves them ~4 cm forward and 5 cm down). The head *angle* is never read as lean.

Lean: the neck's displacement from its reference, in the body yaw frame psi_body (heading.py). The reference is the
stance (stepping.py): the calibrated neck position, carried along at once when the operator walks or steps.
    theta_pitch = asin(dx_fwd / Ln)   (forward +),   theta_roll = -asin(dy_left / Ln)   (rightward +, Rx convention)
  - commanded lean = g * lean (g = gain * settings.lean_gain), clamped to the waist limits, rate-limited -> the
    torso_link target R = Rz(waist_yaw) Ry(pitch) Rx(roll) about its neutral position (the VR torso point follows;
    adapter.py).
  - the operator torso frame (frames.operator_body_frame) the wrists are measured in leans by the commanded lean / g:
    the operator's lean as far as the robot follows it. The wrists are placed in the commanded torso (arms.py), so a
    hand keeps its place relative to the operator's shoulders whatever the clamp and the rate limit do; with the raw
    lean an operator leaning past the waist limit (or a walk misread as a lean, which saturated at 90 deg) turned the
    hands with a frame the robot's torso never followed.
  - `torso_lean`: the same target without the waist-yaw share, the frame the robot wrists are placed in (arms.py):
    a glance turns the head (and the torso, as far as SONIC tracks it), never the hands.

Crouch, a discrete stationary squat (D7): drop corrected for lean, dh = (ref_z - n_z) - Ln (1 - cos pitch cos roll).
  STAND  -> SQUAT   crouching enabled, the stick idle for `stick_idle_s`, dh > enter_m for enter_hold_s
  SQUAT             height = clamp(h_stand - k_h dh, h_min, h_max) in height_step steps (hysteresis); every change of
                    the height makes SONIC replan
  SQUAT  -> RISING  dh < exit_m, the stick deflected, or crouching disabled: legs IDLE for rise_s (SONIC needs ~1.3 s
                    to stand up, P1; the source cannot see the pelvis), then STAND. A new crouch may start meanwhile.
  Deep forward bends enter BEND, never automatic kneeling. A sustained deep neck drop plus downward gaze also
  requests BEND: a real reach can lower the hips and countertranslate them, leaving little forward neck travel.
  Gaze alone never changes the lean estimate or requests a bend; upright vertical squats retain the planner.
  `floor_bend` is a slow 0..1
  request mapped by NodeCore to the SONIC streamed joint reference at 75% amplitude.
  Ordinary vertical squats continue through the SONIC locomotion planner. See LIVE_BEND.md.
"""
from __future__ import annotations

import math
from dataclasses import dataclass, fields
from enum import Enum
from typing import Optional

import numpy as np

from xr_camera_teleop.fullbody.calibration import Calibration
from xr_camera_teleop.fullbody.frames import in_yaw_frame, operator_body_frame, pose, rot_y, rot_x, rot_z
from xr_camera_teleop.fullbody.settings import OperatorSettings
from xr_camera_teleop.fullbody.types import BaseCmd, Mode
from xr_camera_teleop.operator.filters import HysteresisQuantizer, step_dt


class Crouch(str, Enum):
    STAND = "stand"
    SQUAT = "squat"
    KNEEL = "kneel"             # legacy enum, no longer entered automatically
    BEND = "bend"
    RISING = "rising"


@dataclass(frozen=True)
class PostureParams:
    neck_in_head: tuple = (-0.08, 0.0, -0.10)   # neck pivot in the head frame (m): behind and below the eyes
    shoulders_below_neck: float = 0.09          # shoulder line below the neck pivot, along the torso (m)
    torso_neutral: tuple = (-0.004, 0.0, 0.054)  # torso_link position in the pelvis frame (= postures.neutral)
    gain: float = 1.0                           # lean -> torso angle (times settings.lean_gain)
    pitch_fwd_max_deg: float = math.degrees(0.52)  # actual MJCF waist pitch/roll limits: +-0.52 rad
    pitch_back_max_deg: float = 10.0
    roll_max_deg: float = 0.0               # no sideways torso lean (user choice): pitch only
    rate_rad_s: float = 0.5                     # PLAN §5: <= 0.5 rad/s
    stick_idle_s: float = 0.5
    enter_m: float = 0.12
    enter_hold_s: float = 0.25
    exit_m: float = 0.07
    rise_s: float = 1.5
    h_stand: float = 0.8                        # SONIC squat height at dh = 0 (P1: 0.8 -> pelvis 0.79 = standing)
    k_h: float = 1.0                            # height per metre of operator drop (robot ~0.75x the operator)
    h_min: float = 0.3                          # P1: below 0.3 the squat saturates
    h_max: float = 0.75
    height_step: float = 0.03
    height_band: float = 0.6
    floor_enter_pitch_deg: float = 25.0
    floor_enter_drop_m: float = 0.25
    floor_exit_drop_m: float = 0.12
    floor_full_drop_m: float = 0.65
    floor_hold_s: float = 0.4
    floor_rate_s: float = 0.20
    # Legacy config keys remain accepted, but automatic kneeling has been removed.
    kneel_enter_m: float = 0.55
    kneel_hold_s: float = 0.5
    kneel_exit_m: float = 0.40
    kneel_rise_s: float = 2.0

    def __post_init__(self):
        if not 0 <= self.floor_exit_drop_m < self.floor_enter_drop_m < self.floor_full_drop_m:
            raise ValueError("floor drop thresholds must be ordered: exit < enter < full")
        if not math.isfinite(self.floor_rate_s) or self.floor_rate_s <= 0:
            raise ValueError("floor_rate_s must be finite and positive")
        if not math.isfinite(self.floor_hold_s) or self.floor_hold_s < 0:
            raise ValueError("floor_hold_s must be finite and nonnegative")
        if not 0 < self.floor_enter_pitch_deg < 90:
            raise ValueError("floor_enter_pitch_deg must be between 0 and 90")

    @classmethod
    def from_config(cls, cfg: dict) -> "PostureParams":
        unknown = set(cfg) - {f.name for f in fields(cls)}
        if unknown:
            raise KeyError(f"unknown posture parameters: {sorted(unknown)}")
        cfg = dict(cfg)
        if isinstance(cfg.get("torso_neutral"), dict):        # a configs/fullbody.yaml posture entry {p, rpy_deg}
            cfg["torso_neutral"] = cfg["torso_neutral"]["p"]
        return cls(**{k: tuple(v) if isinstance(v, list) else v for k, v in cfg.items()})


@dataclass(frozen=True)
class PostureOut:
    torso: np.ndarray               # torso_link target in the pelvis frame: commanded lean + waist yaw
    torso_lean: np.ndarray          # the same without the waist-yaw share: where the robot wrists are placed
    shoulders: np.ndarray           # operator shoulder frame in F: operator torso frame at the shoulder line
    pitch: float                    # operator lean (rad), unscaled
    roll: float
    drop: float                     # dh (m)
    crouch: Crouch
    height: Optional[float]         # SONIC planner squat height (ordinary vertical squats)
    floor_bend: float = 0.0         # NodeCore -> SONIC streamed joint reference, capped at 75% amplitude
    neck_drop: float = 0.0          # uncorrected depth used by the reach gate (m)
    head_pitch: float = 0.0         # downward gaze relative to the floor, only corroborates a deep reach (rad)

    @property
    def walk_blocked(self) -> bool:
        return self.crouch is not Crouch.STAND

    @property
    def legs(self) -> Optional[BaseCmd]:
        """What the crouch commands the legs (overriding walking), or None when standing."""
        if self.crouch in (Crouch.SQUAT, Crouch.BEND):
            return BaseCmd(Mode.SQUAT, height=self.height)
        if self.crouch is Crouch.KNEEL:
            return BaseCmd(Mode.KNEEL)
        if self.crouch is Crouch.RISING:
            return BaseCmd()
        return None


def neck_pivot(T_head, neck_in_head) -> np.ndarray:
    T = np.asarray(T_head, dtype=float)
    return T[:3, 3] + T[:3, :3] @ np.asarray(neck_in_head, dtype=float)


class Posture:
    def __init__(self, params: PostureParams = PostureParams()):
        self.p = params
        self._quant = HysteresisQuantizer(params.height_step, params.height_band)
        self.n0: Optional[np.ndarray] = None
        self.Ln = 0.0
        self.reset_state()

    def reset_state(self):
        self.pitch_cmd = self.roll_cmd = self.floor_bend = 0.0
        self.crouch = Crouch.STAND
        self._t: Optional[float] = None
        self._idle_since: Optional[float] = None
        self._deep_since: Optional[float] = None
        self._floor_since: Optional[float] = None
        self._rise_until = 0.0
        self._quant.reset()

    def reset(self, cal: Calibration):
        """Calibration: the neck's neutral position and the torso length."""
        self.n0 = neck_pivot(np.vstack([np.column_stack([cal.R_head, [cal.p0[0], cal.p0[1], cal.h0]]),
                                        [0.0, 0.0, 0.0, 1.0]]), self.p.neck_in_head)
        self.Ln = cal.L + self.p.neck_in_head[2]
        self.reset_state()

    # ------------------------------------------------------------------ pieces
    def neck(self, T_head) -> np.ndarray:
        return neck_pivot(T_head, self.p.neck_in_head)

    def lean(self, n, psi_body: float, ref=None) -> tuple[float, float]:
        d = in_yaw_frame(n, psi_body, self.n0 if ref is None else ref)
        return (math.asin(min(1.0, max(-1.0, d[0] / self.Ln))), -math.asin(min(1.0, max(-1.0, d[1] / self.Ln))))

    def _command(self, pitch: float, roll: float, settings: OperatorSettings, dt: float):
        p, g = self.p, self.p.gain * settings.lean_gain
        tp = min(0.52, math.radians(p.pitch_fwd_max_deg), max(-min(0.52, math.radians(p.pitch_back_max_deg)), g * pitch))
        tr = min(0.52, math.radians(p.roll_max_deg), max(-min(0.52, math.radians(p.roll_max_deg)), g * roll))
        step = p.rate_rad_s * dt
        self.pitch_cmd += min(step, max(-step, tp - self.pitch_cmd))
        self.roll_cmd += min(step, max(-step, tr - self.roll_cmd))

    def _crouch(self, now: float, drop: float, stick_deflected: bool, settings: OperatorSettings):
        p = self.p
        if stick_deflected:
            self._idle_since = None
        elif self._idle_since is None:
            self._idle_since = now
        idle = self._idle_since is not None and now - self._idle_since >= p.stick_idle_s - 1e-9
        if self.crouch is Crouch.BEND:
            if self._neck_drop < p.floor_exit_drop_m or stick_deflected or not settings.crouch_enabled:
                self.crouch, self._rise_until = Crouch.RISING, now + max(p.rise_s, self.floor_bend / p.floor_rate_s)
                self._deep_since = self._floor_since = None
            return
        wants_floor = (settings.crouch_enabled and idle and self._neck_drop > p.floor_enter_drop_m
                       and max(self._pitch, self._head_pitch) > math.radians(p.floor_enter_pitch_deg))
        if not wants_floor:
            self._floor_since = None
        elif self._floor_since is None:
            self._floor_since = now
        if wants_floor and now - self._floor_since >= p.floor_hold_s - 1e-9:
            self.crouch = Crouch.BEND
            self._quant.reset()
            return
        if self.crouch is Crouch.SQUAT:
            if drop < p.exit_m or stick_deflected or not settings.crouch_enabled:
                self.crouch, self._rise_until, self._deep_since = Crouch.RISING, now + p.rise_s, None
                self._quant.reset()
            return
        if self.crouch is Crouch.RISING and now >= self._rise_until:
            self.crouch = Crouch.STAND
        deep = settings.crouch_enabled and idle and drop > p.enter_m
        if not deep:
            self._deep_since = None
        elif self._deep_since is None:
            self._deep_since = now
        if deep and now - self._deep_since >= p.enter_hold_s - 1e-9:
            self.crouch, self._floor_since = Crouch.SQUAT, None

    # ------------------------------------------------------------------ step
    def step(self, now: float, T_head, psi_body: float, waist_yaw: float, stick_deflected: bool,
             settings: OperatorSettings, stance=None) -> PostureOut:
        """stance: the neck reference (stepping.py); the calibrated neck position if None. `stick_deflected`: the
        legs are walking (stick or a followed step): no crouch."""
        if self.n0 is None:
            raise RuntimeError("posture: not calibrated")
        p = self.p
        dt = step_dt(self._t, now)
        self._t = now
        n = neck_pivot(T_head, p.neck_in_head)
        ref = self.n0 if stance is None else np.asarray(stance, dtype=float)
        pitch, roll = self.lean(n, psi_body, ref)
        drop = float(ref[2] - n[2]) - self.Ln * (1.0 - math.cos(pitch) * math.cos(roll))
        self._command(pitch, roll, settings, dt)
        self._neck_drop, self._pitch = float(ref[2] - n[2]), pitch
        # Neck translation estimates lean about a fixed hip. During a deep reach the hips can move back/down,
        # so that estimate alone missed the live 36 cm drop / 41 deg gaze (only 13 deg inferred lean).
        # Keep the nod-proof torso estimate; use gaze only with the independent depth/idle/hold reach gates.
        T = np.asarray(T_head, dtype=float)
        self._head_pitch = math.atan2(-T[2, 0], math.hypot(T[0, 0], T[1, 0]))
        self._crouch(now, drop, stick_deflected, settings)
        goal = min(1.0, max(0.0, self._neck_drop / p.floor_full_drop_m)) if self.crouch is Crouch.BEND else 0.0
        step = p.floor_rate_s * dt
        self.floor_bend += min(step, max(-step, goal - self.floor_bend))

        R_lean = rot_y(self.pitch_cmd) @ rot_x(self.roll_cmd)
        torso_lean = pose(R_lean, p.torso_neutral)
        torso = pose(rot_z(waist_yaw) @ R_lean, p.torso_neutral)
        g = p.gain * settings.lean_gain
        T_op = operator_body_frame(n, psi_body, self.pitch_cmd / g if g > 1e-6 else 0.0,
                                   self.roll_cmd / g if g > 1e-6 else 0.0, self.Ln)
        shoulders = T_op @ pose(p=[0.0, 0.0, self.Ln - p.shoulders_below_neck])
        height = None
        if self.crouch in (Crouch.SQUAT, Crouch.BEND):
            height = min(p.h_max, max(p.h_min, self._quant(p.h_stand - p.k_h * drop)))
        return PostureOut(torso=torso, torso_lean=torso_lean, shoulders=shoulders, pitch=pitch, roll=roll,
                          drop=drop, crouch=self.crouch, height=height, floor_bend=self.floor_bend,
                          neck_drop=self._neck_drop, head_pitch=self._head_pitch)
