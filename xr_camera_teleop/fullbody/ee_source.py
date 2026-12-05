"""EE input source: a model's robot_runtime `/ee/command` stream drives SONIC's arms and Dex3 hands. Pure.

The model (Flux, robot_runtime's flux_dex3) publishes palm targets for both hands in robot_runtime's `torso_link`
frame plus 7+7 raw Dex3 radians (EECommand). deploy/ee_command_relay.py forwards each message over ZMQ
(fullbody/ee_wire.py); the node hands the latest one to this source as `OperatorData.ee`. SONIC keeps the legs
standing (planner IDLE) and tracks the wrists in VR 3-point mode; the fingers go out in the planner message's
`left/right_hand_joints`. Nothing here talks to the motors: SONIC is the only lowcmd / Dex3 writer.

Frames (all 4x4, metres):
  palm -> wrist   wrist_yaw_link = palm @ inv(PALM_IN_WRIST): the fixed `*_hand_palm_joint` of g1_body29_hand14.urdf
                  (xyz 0.0415, +-0.003, 0, no rotation; the same file, sha256 8bbf0066..., as robot_runtime's
                  g1-kinematics, whose FK produces /ee/state and the model's training targets).
  torso frames    robot_runtime's torso_link (URDF: origin 0.044 m above the waist yaw axis) and SONIC's (upstream
                  g1_29dof_with_hand.xml: 0.054 m) are the same rigid body with origins 10 mm apart along its z;
                  the shoulders sit at the same place in the pelvis frame in both (0.29178 m). A point in the URDF
                  torso frame is URDF_TORSO_IN_SONIC_TORSO @ it in SONIC's.
  pelvis          wrist targets in SONIC's pelvis frame = torso target @ URDF_TORSO_IN_SONIC_TORSO @ wrist. The torso
                  target is fixed (configs/fullbody.yaml `ee.torso`, default the upright neutral = waist 0), so the
                  model's torso-relative targets stay torso-relative whatever the pelvis does while balancing.
Checked against g1-kinematics FK and SONIC's MJCF (tests/test_fullbody_ee_source.py).

Safety on the way (the same limits as the headset path, configs/fullbody.yaml `quest.arms`, fullbody/arms.py):
torso_safety (reach sphere, front / midline limits, torso capsule; `ee.front_min_m` and `ee.reach_m` override the
front limit and the reach so a model's arm resting beside the body, nearly straight, is neither pushed forward nor
pulled in: the model's targets are FK of real joint states, the headset limits are tighter than the arm), the
pelvis-frame height floor, the two-wrist gap, then a
per-wrist PoseRateLimiter (ee.max_lin / max_ang). Fingers: clipped to SONIC's deployment limits (sim/dex3.py
DEPLOY_MIN/MAX, DEX3_LIMIT_AUDIT.md: also the wrong-sign side SONIC itself lets through), then rate limited.
Every planner message carries both hands (no field: SONIC closes them into fists).

Stream timing (`t` = relay receive time; the node and the relay share a clock):
  fresh            the newest command is at most fresh_s old.
  START            with auto_start, once while the supervisor is OFF (SONIC takes control, the robot stands).
  ENGAGE           in STANDBY once the stream has been fresh for engage_after_s (again after a timeout only with
                   auto_engage). The supervisor blends the upper body in over engage_blend_s.
  hold             ACTIVE with a stale stream: the last target is held (it is already where the limiter put it).
  timeout          no fresh command for hold_s while ACTIVE: timeout_action "standby" sends DISENGAGE (STANDBY:
                   SONIC's own upper body, hands open, legs standing); "pause" reports the input not live (PAUSED:
                   arms eased to neutral, resumes by itself when the stream is back).
The source never sends STOP: SONIC keeps the robot standing until the operator stops it.

Idle pose (`ee.idle_pose`, node --ee-idle-pose / --hold-home):
  none             the timing above: the arms are SONIC's own (STANDBY) whenever no model drives them.
  home             between model runs the arms wait in HOME (robot_runtime's /ee/home: every arm joint 0, forearms
                   forward, Dex3 open = 0 rad) instead of SONIC's lowered arms. In STANDBY with SONIC controlling the
                   source ENGAGEs without a stream (the supervisor blends in over engage_blend_s) and tracks HOME through
                   the same limits; a fresh stream takes over from wherever the limiter is (no STANDBY in between);
                   after hold_s without a fresh command the target eases back to HOME at home_max_lin / home_max_ang
                   and waits there (no DISENGAGE, no timeout). Leaving ACTIVE/PAUSED by anything else (the node's
                   shutdown DISENGAGE on `ee stop` / SIGINT, an external DISENGAGE) disarms HOME: the source stays in
                   STANDBY (SONIC's lowered arms) and engages again only for a fresh model stream, which re-arms it.
"""
from __future__ import annotations

from dataclasses import asdict, dataclass, fields, replace
from typing import Optional

import numpy as np

from xr_camera_teleop.fullbody import ee_wire
from xr_camera_teleop.fullbody.arms import ArmsParams, separate, torso_safety
from xr_camera_teleop.fullbody.frames import inv_pose, pose, rpy_pose
from xr_camera_teleop.fullbody.types import (EETarget, Event, Hands, Intent, OperatorData, OperatorInput,
                                             SourceResult, State)
from xr_camera_teleop.operator.filters import MAX_STEP_DT, PoseRateLimiter, quat_to_mat, step_dt
from xr_camera_teleop.sim.dex3 import DEPLOY_MAX, DEPLOY_MIN

SIDES = ("left", "right")
# g1_body29_hand14.urdf left/right_hand_palm_joint: the palm link in the wrist_yaw_link frame.
PALM_IN_WRIST = {"left": pose(np.eye(3), [0.0415, 0.003, 0.0]), "right": pose(np.eye(3), [0.0415, -0.003, 0.0])}
WRIST_IN_PALM = {s: inv_pose(T) for s, T in PALM_IN_WRIST.items()}
# robot_runtime / g1-kinematics torso_link expressed in SONIC's (upstream MJCF) torso_link: 10 mm lower origin.
URDF_TORSO_IN_SONIC_TORSO = pose(np.eye(3), [0.0, 0.0, -0.010])
SONIC_TORSO_IN_URDF_TORSO = inv_pose(URDF_TORSO_IN_SONIC_TORSO)
TIMEOUT_ACTIONS = ("standby", "pause")
IDLE_POSES = ("none", "home")
# HOME palms in robot_runtime's torso_link (x, y, z, qx, qy, qz, qw): g1-kinematics FK with every arm joint at 0, the
# pose robot_runtime's /ee/home drives to. Dex3 open: every finger joint at 0 rad.
HOME_PALM = {"left": (0.24524, 0.15165, 0.05123, 0.0, 0.0, 0.0, 1.0),
             "right": (0.24524, -0.15164, 0.05123, 0.0, 0.0, 0.0, 1.0)}
HOME_HAND = (0.0,) * 7


@dataclass(frozen=True)
class EEParams:
    addr: str = ee_wire.DEFAULT_ADDR   # the relay's PUB (the node connects SUB)
    fresh_s: float = 0.25              # newest command at most this old: the stream is fresh
    hold_s: float = 1.0                # ACTIVE without a fresh command this long: timeout_action
    engage_after_s: float = 0.5        # STANDBY: the stream fresh this long -> ENGAGE
    auto_engage: bool = True           # after a timeout, engage again by itself once the stream is back
    timeout_action: str = "standby"    # "standby" (DISENGAGE) or "pause" (input not live -> PAUSED, auto resume)
    max_lin: float = 0.6               # m/s per wrist (the model's own targets move < 0.3 m/s; the headset path 1.2)
    max_ang: float = 2.0               # rad/s per wrist
    hand_rate_rad_s: float = 4.0       # per Dex3 joint
    clamp_workspace: bool = True
    front_min_m: float = -0.05         # wrist x in the torso frame (headset path: 0.08, which forbids resting arms)
    reach_m: float = 0.37              # wrist within this of its shoulder: the G1's full stretch (shoulder_roll ->
                                       # wrist_yaw origin, 0.3694 m in SONIC's MJCF; headset path: 0.36, which pulls
                                       # in the V3 rest pose, 0.365 m from the shoulder)
    torso: tuple = ((-0.0040, 0.0, 0.0540), (0.0, 0.0, 0.0))   # SONIC torso_link target in the pelvis frame:
                                                               # (p, rpy_deg), the upright neutral (waist 0)
    idle_pose: str = "none"            # "none": SONIC's own arms without a stream; "home": hold HOME (module docstring)
    home_max_lin: float = 0.2          # m/s per wrist while easing to / holding HOME (the model's own: max_lin)
    home_max_ang: float = 1.0          # rad/s per wrist while easing to / holding HOME

    @classmethod
    def from_config(cls, cfg: dict) -> "EEParams":
        unknown = set(cfg) - {f.name for f in fields(cls)}
        if unknown:
            raise KeyError(f"unknown ee parameters: {sorted(unknown)}")
        out = dict(cfg)
        if "torso" in out:
            t = out["torso"]
            out["torso"] = (tuple(t["p"]), tuple(t["rpy_deg"])) if isinstance(t, dict) else tuple(map(tuple, t))
        p = cls(**out)
        if p.timeout_action not in TIMEOUT_ACTIONS:
            raise ValueError(f"ee.timeout_action {p.timeout_action!r}: one of {TIMEOUT_ACTIONS}")
        if p.idle_pose not in IDLE_POSES:
            raise ValueError(f"ee.idle_pose {p.idle_pose!r}: one of {IDLE_POSES}")
        if not (0 < p.home_max_lin <= p.max_lin and 0 < p.home_max_ang <= p.max_ang):
            raise ValueError("ee: need 0 < home_max_lin <= max_lin and 0 < home_max_ang <= max_ang")
        if not 0 < p.fresh_s <= p.hold_s:
            raise ValueError("ee: need 0 < fresh_s <= hold_s")
        return p

    def torso_pose(self) -> np.ndarray:
        return rpy_pose(self.torso[0], np.radians(self.torso[1]))


# ---------------------------------------------------------------------------------------------------- pure maps

def target_from_wire(d: dict) -> EETarget:
    """A validated wire dict (ee_wire.decode) -> EETarget."""
    def T(p):
        return pose(quat_to_mat([p[6], p[3], p[4], p[5]]), p[:3])    # filters.quat_to_mat takes wxyz
    return EETarget(t=d["t_relay"], seq=d["seq"], command_id=d["command_id"], stamp=d["stamp"], ttl=d["ttl"],
                    left_palm=T(d["left"]), right_palm=T(d["right"]), left_hand=d["left_hand"],
                    right_hand=d["right_hand"])


def palm_to_wrist(T_palm, side: str) -> np.ndarray:
    """*_hand_palm_link pose -> *_wrist_yaw_link pose, same parent frame."""
    return np.asarray(T_palm, dtype=float) @ WRIST_IN_PALM[side]


def wrist_to_palm(T_wrist, side: str) -> np.ndarray:
    return np.asarray(T_wrist, dtype=float) @ PALM_IN_WRIST[side]


def wrist_in_pelvis(T_palm_urdf_torso, side: str, torso_target) -> np.ndarray:
    """The model's palm target (robot_runtime torso_link) -> SONIC's wrist_yaw_link target in the pelvis frame, for
    the SONIC torso_link target `torso_target` (pelvis frame). No limits."""
    return np.asarray(torso_target, dtype=float) @ URDF_TORSO_IN_SONIC_TORSO @ palm_to_wrist(T_palm_urdf_torso, side)


def palm_in_urdf_torso(T_wrist_pelvis, side: str, T_torso_pelvis) -> np.ndarray:
    """Inverse of wrist_in_pelvis for measured poses: SONIC-frame wrist and torso (pelvis frame, e.g. FK of the
    measured joints) -> the palm in robot_runtime's torso_link frame (what /ee/state reports)."""
    return SONIC_TORSO_IN_URDF_TORSO @ inv_pose(T_torso_pelvis) @ wrist_to_palm(T_wrist_pelvis, side)


def home_target(now: float) -> EETarget:
    """HOME as a command received at `now` (seq -1: not from the stream)."""
    def T(p):
        return pose(quat_to_mat([p[6], p[3], p[4], p[5]]), p[:3])
    return EETarget(t=now, seq=-1, command_id="home", stamp=now, ttl=0.0, left_palm=T(HOME_PALM["left"]),
                    right_palm=T(HOME_PALM["right"]), left_hand=np.array(HOME_HAND), right_hand=np.array(HOME_HAND))


def clip_hand(q, side: str) -> np.ndarray:
    """Dex3 targets into SONIC's deployment range (both ends, unlike SONIC's own directional clamp)."""
    return np.clip(np.asarray(q, dtype=float), DEPLOY_MIN[side], DEPLOY_MAX[side])


# ---------------------------------------------------------------------------------------------------- source

class EESource:
    """InputSource for a model's EE command stream (see the module docstring)."""

    def __init__(self, params: EEParams, arms: ArmsParams, hands_open: Hands, auto_start: bool = False):
        self.p = params
        self.arms = replace(arms, front_min_m=params.front_min_m, reach_m=params.reach_m)
        self.auto_start = auto_start
        self.torso = params.torso_pose()
        self.hands_open = hands_open
        self._started = False
        self._last: Optional[EETarget] = None
        self._fresh_since: Optional[float] = None
        self._timed_out = False
        self._was_driving = False
        self._limiters = {s: PoseRateLimiter(params.max_lin, params.max_ang, MAX_STEP_DT) for s in SIDES}
        self._hands = {s: clip_hand(getattr(hands_open, s), s) for s in SIDES}
        self._t_hands: Optional[float] = None
        self._home_armed = params.idle_pose == "home"    # HOME holds the arms between model runs (disarmed on release)

    def describe(self) -> dict:
        p = asdict(self.p)
        p["torso"] = [list(self.p.torso[0]), list(self.p.torso[1])]
        return {"kind": "ee", "auto_start": self.auto_start, "params": p,
                "arms": {k: getattr(self.arms, k) for k in ("reach_m", "front_min_m", "cross_m", "torso_radius_m",
                                                             "hand_radius_m", "z_min_m", "wrist_gap_m")}}

    @property
    def result(self) -> Optional[SourceResult]:
        return None                       # runs until the node is stopped

    def _reset_tracking(self):
        for lim in self._limiters.values():
            lim.reset()
            lim.max_lin, lim.max_ang = self.p.max_lin, self.p.max_ang
        self._hands = {s: clip_hand(getattr(self.hands_open, s), s) for s in SIDES}
        self._t_hands = None

    def _intent(self, now: float, tgt: EETarget) -> tuple[Intent, dict]:
        """The target through the frames, the workspace limits and the rate limits."""
        p, a = self.p, self.arms
        raw, goals = {}, {}
        for s in SIDES:
            local = URDF_TORSO_IN_SONIC_TORSO @ palm_to_wrist(getattr(tgt, f"{s}_palm"), s)   # SONIC torso frame
            raw[s] = self.torso @ local
            g = self.torso @ (torso_safety(local, s, a) if p.clamp_workspace else local)
            if p.clamp_workspace:
                g[2, 3] = max(g[2, 3], a.z_min_m)
            goals[s] = g
        if p.clamp_workspace:
            goals["left"], goals["right"] = separate(goals["left"], goals["right"], a.wrist_gap_m)
        out, status = {}, {}
        for s in SIDES:
            status[f"ee_clamp_mm_{s}"] = round(1e3 * float(np.linalg.norm(goals[s][:3, 3] - raw[s][:3, 3])), 1)
            pl, Rl = self._limiters[s](goals[s][:3, 3], goals[s][:3, :3], now)
            out[s] = pose(Rl, pl)
            status[f"ee_rate_mm_{s}"] = round(1e3 * float(np.linalg.norm(pl - goals[s][:3, 3])), 1)
        dt = step_dt(self._t_hands, now)
        self._t_hands = now
        clipped = False
        for s in SIDES:
            want = clip_hand(getattr(tgt, f"{s}_hand"), s)
            clipped |= bool(np.any(want != getattr(tgt, f"{s}_hand")))
            step = p.hand_rate_rad_s * dt
            self._hands[s] = self._hands[s] + np.clip(want - self._hands[s], -step, step)
        status["ee_hand_clipped"] = clipped
        intent = Intent(torso=self.torso, left_wrist=out["left"], right_wrist=out["right"],
                        hands=Hands(self._hands["left"].copy(), self._hands["right"].copy()))
        return intent, status

    def _set_rate(self, home: bool):
        lin, ang = (self.p.home_max_lin, self.p.home_max_ang) if home else (self.p.max_lin, self.p.max_ang)
        for lim in self._limiters.values():
            lim.max_lin, lim.max_ang = lin, ang

    def step(self, now: float, data: OperatorData, state: State) -> OperatorInput:
        p = self.p
        driving = state in (State.ACTIVE, State.PAUSED)
        if driving and not self._was_driving:
            self._reset_tracking()           # the supervisor blends in from where the robot is; limit from there on
        elif not driving and self._was_driving:
            self._fresh_since = None         # leaving ACTIVE/PAUSED (e.g. external DISENGAGE): require fresh dwell
            self._last = None                # discard pre-disengage target so shutdown/release stays in STANDBY
            self._home_armed = False         # HOME never leaves STANDBY by itself: shutdown lowers the arms for good
        self._was_driving = driving
        if data.ee is not None:
            self._last = data.ee
        tgt = self._last                     # the newest command ever seen: a silent stream only ages it
        age = None if tgt is None else now - tgt.t
        fresh = age is not None and age <= p.fresh_s
        if not fresh:
            self._fresh_since = None
        elif self._fresh_since is None:
            self._fresh_since = now
        events: list = []
        status = {"mode": "ee", "ee_age_ms": None if age is None else round(1e3 * age, 1),
                  "ee_seq": None if tgt is None else tgt.seq, "ee_fresh": fresh, "ee_timed_out": self._timed_out}
        live = True
        if state is State.OFF and self.auto_start and not self._started:
            self._started = True
            events.append(Event.START)
        home = p.idle_pose == "home" and self._home_armed
        if state is State.STANDBY:
            steady = self._fresh_since is not None and now - self._fresh_since >= p.engage_after_s - 1e-9
            if steady and (p.auto_engage or not self._timed_out):
                events.append(Event.ENGAGE)
                self._timed_out = False
                if p.idle_pose == "home":
                    self._home_armed = True  # a model stream engaged again: HOME is the idle pose once more
            elif home:
                events.append(Event.ENGAGE)  # SONIC is controlling: raise the arms to HOME without a stream
        status["ee_idle_pose"] = p.idle_pose
        intent = Intent()
        if driving and home:
            # HOME mode: a live stream drives (held up to hold_s, as above); otherwise ease back to HOME and wait.
            model = tgt is not None and age <= p.hold_s
            if model:
                status["ee_holding"] = not fresh
            else:
                status["ee_home"] = True
                if tgt is not None:
                    status["ee_timeout"] = True
            self._set_rate(home=not model)
            intent, st = self._intent(now, tgt if model else home_target(now))
            status.update(st)
        elif driving and tgt is not None:
            if age > p.hold_s:
                status["ee_timeout"] = True
                if p.timeout_action == "standby":
                    if state is State.ACTIVE and not self._timed_out:
                        events.append(Event.DISENGAGE)
                        self._timed_out = True
                else:
                    live = False
                    self._timed_out = True
            else:
                status["ee_holding"] = not fresh
            if state is State.PAUSED and p.timeout_action == "pause" and fresh:
                self._timed_out = False
            intent, st = self._intent(now, tgt)
            status.update(st)
        elif driving:
            live = p.timeout_action != "pause"     # ENGAGE needs a target first: only reachable by an operator
        status["ee_timed_out"] = self._timed_out
        return OperatorInput(live=live, ready=True, events=tuple(events), intent=intent, status=status)
