"""fullbody/ee_source.py, fullbody/ee_wire.py and deploy/ee_command_relay.py: frames (against robot_runtime's
g1-kinematics FK and SONIC's MJCF), limits, Dex3 clipping, the stream timing state machine and the node wiring."""
import ast
import importlib.util
import json
import math
import time
import xml.etree.ElementTree as ET
from pathlib import Path
from types import SimpleNamespace

import numpy as np
import pytest

from xr_camera_teleop.fullbody import ee_wire
from xr_camera_teleop.fullbody.arms import ArmsParams
from xr_camera_teleop.fullbody.ee_source import (PALM_IN_WRIST, URDF_TORSO_IN_SONIC_TORSO, EEParams, EESource,
                                                 clip_hand, palm_in_urdf_torso, target_from_wire, wrist_in_pelvis)
from xr_camera_teleop.fullbody.frames import pose, rotation_angle
from xr_camera_teleop.fullbody.node import EEInput, NodeCore, load_config, make_source
from xr_camera_teleop.fullbody.supervisor import Postures
from xr_camera_teleop.fullbody.types import EETarget, Event, OperatorData, State
from xr_camera_teleop.operator.filters import mat_to_quat
from xr_camera_teleop.paths import G1_URDF, ROOT
from xr_camera_teleop.sim.dex3 import DEPLOY_MAX, DEPLOY_MIN
from xr_camera_teleop.sonic.lifecycle import Phase, SonicObservation

FIXTURE = Path(__file__).parent / "fixtures" / "ee_g1_kinematics_fk.npz"
CFG = load_config()
FB = CFG["fullbody"]
HOME = {"left": [0.24524, 0.15165, 0.05123, 0.0, 0.0, 0.0, 1.0], "right": [0.24524, -0.15164, 0.05123, 0.0, 0.0, 0.0, 1.0]}
OPEN = [0.0] * 7


def T7(p):
    T = np.eye(4)
    w, x, y, z = p[6], p[3], p[4], p[5]
    from xr_camera_teleop.operator.filters import quat_to_mat
    T[:3, :3] = quat_to_mat([w, x, y, z])
    T[:3, 3] = p[:3]
    return T


def p7(T):
    w, x, y, z = mat_to_quat(np.asarray(T)[:3, :3])
    return list(np.asarray(T)[:3, 3]) + [x, y, z, w]


def target(t, seq=1, left=HOME["left"], right=HOME["right"], lh=OPEN, rh=OPEN):
    return EETarget(t=t, seq=seq, command_id=str(seq), stamp=t, ttl=0.3, left_palm=T7(left), right_palm=T7(right),
                    left_hand=lh, right_hand=rh)


def source(**over):
    p = EEParams.from_config({**FB["ee"], **over})
    return EESource(p, ArmsParams.from_config(FB["quest"]["arms"]), Postures.from_config(FB["postures"]).hands_open,
                    auto_start=True)


def urdf_joint(name):
    for j in ET.parse(G1_URDF).getroot().findall("joint"):
        if j.get("name") == name:
            o = j.find("origin")
            return np.fromstring(o.get("xyz"), sep=" "), np.fromstring(o.get("rpy", "0 0 0"), sep=" ")
    raise KeyError(name)


# ---------------------------------------------------------------------------------------------------- frames

@pytest.mark.parametrize("side", ("left", "right"))
def test_palm_offset_is_the_urdfs_fixed_palm_joint(side):
    xyz, rpy = urdf_joint(f"{side}_hand_palm_joint")
    np.testing.assert_array_equal(rpy, 0.0)
    np.testing.assert_allclose(PALM_IN_WRIST[side], pose(np.eye(3), xyz), atol=0)


def test_fixture_is_g1_kinematics_on_this_urdf():
    import hashlib
    meta = json.loads(str(np.load(FIXTURE)["meta"]))
    assert meta["urdf_sha256"] == hashlib.sha256(G1_URDF.read_bytes()).hexdigest()   # same file as g1-kinematics
    fx = np.load(FIXTURE)
    # g1-kinematics' own torso -> pelvis at waist 0 is the URDF waist chain: 0.044 m above the waist yaw axis
    np.testing.assert_allclose(fx["torso_in_pelvis"], pose(np.eye(3), [-0.0039635, 0.0, 0.044]), atol=1e-9)
    np.testing.assert_allclose(fx["palm_pelvis"], fx["torso_in_pelvis"] @ fx["palm_torso"], atol=1e-9)


def _sonic_kinematics():
    try:
        from xr_camera_teleop.tools.fullbody_metrics import G1Kinematics
        return G1Kinematics()
    except Exception as e:  # noqa: BLE001
        pytest.skip(f"SONIC MJCF / mujoco not available: {e!r}")


def test_conversion_matches_sonic_mjcf_fk():
    """g1-kinematics palm targets (robot_runtime torso_link) -> SONIC wrist targets (pelvis) equal the upstream MJCF's
    own FK of the same joints, and the measured-side inverse gives the palms back."""
    kin = _sonic_kinematics()
    fx = np.load(FIXTURE)
    torso0 = kin.links(np.zeros(29))["torso"]                      # SONIC's torso_link at waist 0
    np.testing.assert_allclose(torso0, pose(np.eye(3), [-0.0039635, 0.0, 0.054]), atol=1e-9)
    np.testing.assert_allclose(torso0 @ URDF_TORSO_IN_SONIC_TORSO, fx["torso_in_pelvis"], atol=1e-9)
    worst_p, worst_r = 0.0, 0.0
    for q14, palms in zip(fx["q14"], fx["palm_torso"]):
        q = np.zeros(29)
        q[15:] = q14                                               # MuJoCo order: arms are slots 15..28
        L = kin.links(q)
        for k, s in enumerate(("left", "right")):
            ours = wrist_in_pelvis(palms[k], s, torso0)
            worst_p = max(worst_p, float(np.linalg.norm(ours[:3, 3] - L[s][:3, 3])))
            worst_r = max(worst_r, rotation_angle(ours[:3, :3], L[s][:3, :3]))
            back = palm_in_urdf_torso(L[s], s, L["torso"])
            np.testing.assert_allclose(back, palms[k], atol=2e-6)
    assert worst_p < 2e-6 and worst_r < 1e-5, (worst_p, worst_r)


def test_configured_torso_is_the_upright_neutral():
    p = EEParams.from_config(FB["ee"])
    np.testing.assert_allclose(p.torso_pose(), Postures.from_config(FB["postures"]).neutral.torso)
    # within 0.4 mm of SONIC's waist-0 torso (the neutral posture's rounded value)
    assert np.linalg.norm(p.torso_pose()[:3, 3] - [-0.0039635, 0.0, 0.054]) < 4e-4


# ---------------------------------------------------------------------------------------------------- wire

def test_wire_roundtrip_and_validation():
    d = {"v": 1, "seq": 3, "t_relay": 10.0, "command_id": "c", "stamp": 9.9, "ttl": 0.3, "frame_id": "torso_link",
         "left": HOME["left"], "right": HOME["right"], "left_hand": OPEN, "right_hand": [0.1] * 7}
    assert ee_wire.decode(ee_wire.encode(d)) == ee_wire.validate(d)
    t = target_from_wire(ee_wire.decode(ee_wire.encode(d)))
    np.testing.assert_allclose(t.left_palm, T7(HOME["left"]), atol=1e-12)
    almost = dict(d, left=HOME["left"][:3] + [0.0, 0.0, 0.0, 1.0005])
    assert abs(ee_wire.validate(almost)["left"][6] - 1.0) < 1e-12           # renormalised
    for bad in (dict(d, frame_id="pelvis"), dict(d, left=HOME["left"][:3] + [0, 0, 0, 2.0]),
                dict(d, right_hand=[float("nan")] * 7), dict(d, left_hand=[0.0] * 6), dict(d, v=2)):
        with pytest.raises(ee_wire.EEWireError):
            ee_wire.encode(bad)


def test_wire_from_ros_message():
    def P(p):
        return SimpleNamespace(position=SimpleNamespace(x=p[0], y=p[1], z=p[2]),
                               orientation=SimpleNamespace(x=p[3], y=p[4], z=p[5], w=p[6]))
    msg = SimpleNamespace(header=SimpleNamespace(stamp=SimpleNamespace(sec=12, nanosec=500_000_000),
                                                 frame_id="torso_link"),
                          command_id="abc", valid_for=SimpleNamespace(sec=0, nanosec=300_000_000),
                          left=P(HOME["left"]), right=P(HOME["right"]), left_hand=OPEN, right_hand=[0.2] * 7)
    d = ee_wire.from_ros(msg, 7, 100.0)
    assert d["seq"] == 7 and d["stamp"] == pytest.approx(12.5) and d["ttl"] == pytest.approx(0.3)
    assert d["right_hand"] == [0.2] * 7 and d["left"] == HOME["left"]


@pytest.mark.parametrize("path", ("deploy/ee_command_relay.py", "xr_camera_teleop/fullbody/ee_wire.py"))
def test_relay_side_is_python38(path):
    ast.parse((ROOT / path).read_text(), feature_version=(3, 8))    # robot ROS 2 Foxy: Python 3.8


# ---------------------------------------------------------------------------------------------------- source

def drive(src, script, t0=0.0, dt=0.02, seconds=10.0, state_fn=None):
    """Tick the source alone with a toy state machine (OFF -> STANDBY on START, ENGAGE/DISENGAGE applied)."""
    state, t, out = State.OFF, t0, []
    while t < t0 + seconds - 1e-9:
        tgt = script(t)
        inp = src.step(t, OperatorData(ee=tgt), state)
        out.append((t, state, inp))
        for ev in inp.events:
            if ev is Event.START:
                state = State.STANDBY
            elif ev is Event.ENGAGE and state is State.STANDBY:
                state = State.ACTIVE
            elif ev is Event.DISENGAGE:
                state = State.STANDBY
        if state is State.ACTIVE and not inp.live:
            state = State.PAUSED
        elif state is State.PAUSED and inp.live:
            state = State.ACTIVE
        t += dt
    return out


def test_start_once_and_engage_after_steady_stream():
    src = source()
    out = drive(src, lambda t: target(t) if t >= 1.0 else None, seconds=3.0)
    starts = [t for t, _, i in out if Event.START in i.events]
    engages = [t for t, _, i in out if Event.ENGAGE in i.events]
    assert starts == [0.0]
    assert len(engages) == 1 and engages[0] == pytest.approx(1.5, abs=0.021)
    no_start = EESource(src.p, src.arms, src.hands_open, auto_start=False)
    assert not any(Event.START in i.events for _, _, i in drive(no_start, lambda t: target(t), seconds=1.0))


def test_active_intent_is_the_converted_target_and_hands_always_present():
    src = source()
    out = drive(src, lambda t: target(t), seconds=2.0)
    active = [(t, i) for t, s, i in out if s is State.ACTIVE]
    assert active
    torso = src.p.torso_pose()
    for t, i in active:
        for s, w in (("left", i.intent.left_wrist), ("right", i.intent.right_wrist)):
            np.testing.assert_allclose(w, wrist_in_pelvis(T7(HOME[s]), s, torso), atol=1e-9)
        assert i.intent.hands is not None and i.intent.base is None and i.intent.heading is None
        assert i.status["ee_clamp_mm_left"] == 0.0 and i.status["ee_clamp_mm_right"] == 0.0


def test_rate_limit_bounds_a_jump():
    src = source()
    far = [0.40, -0.10, 0.20] + HOME["right"][3:]
    out = drive(src, lambda t: target(t, right=HOME["right"] if t < 1.0 else far), seconds=3.0)
    active = [(t, i.intent.right_wrist) for t, s, i in out if s is State.ACTIVE]
    steps = [np.linalg.norm(b[:3, 3] - a[:3, 3]) for (_, a), (_, b) in zip(active, active[1:])]
    assert max(steps) <= src.p.max_lin * 0.02 + 1e-9
    goal = wrist_in_pelvis(T7(far), "right", src.p.torso_pose())
    assert np.linalg.norm(active[-1][1][:3, 3] - goal[:3, 3]) < 1e-6      # reached it in the end (0.25 m < 1.2 m)


def test_workspace_clamp_reports_and_bounds_reach():
    src = source()
    absurd = [1.2, -0.6, 0.9] + HOME["right"][3:]
    out = drive(src, lambda t: target(t, right=absurd), seconds=3.0)
    _, _, last = out[-1]
    assert last.status["ee_clamp_mm_right"] > 500
    sh = src.p.torso_pose() @ np.r_[np.asarray(src.arms.robot_shoulders) + [0, -src.arms.robot_shoulder_y, 0], 1.0]
    assert np.linalg.norm(last.intent.right_wrist[:3, 3] - sh[:3]) <= src.arms.reach_m + 1e-6


def test_resting_v3_arm_is_not_pushed_forward():
    """scripts/ee-start-pose.py's V3 start: the left arm hangs beside the body. The relaxed front limit keeps it."""
    left = [0.0320, 0.3325, -0.1081, -0.0529, 0.4607, 0.2158, 0.8593]
    src = source()
    out = drive(src, lambda t: target(t, left=left), seconds=2.0)
    assert out[-1][2].status["ee_clamp_mm_left"] == 0.0
    strict = source(front_min_m=0.08)
    assert drive(strict, lambda t: target(t, left=left), seconds=2.0)[-1][2].status["ee_clamp_mm_left"] > 10


def test_hands_clipped_to_sonic_deployment_limits_and_rate_limited():
    src = source()
    want = [-0.3, 0.9, -1.9, 1.25, 1.45, 1.25, 1.45]               # thumb_1 > 0.742 and thumb_2 < -1.75
    out = drive(src, lambda t: target(t, rh=want), seconds=4.0)
    active = [i for _, s, i in out if s is State.ACTIVE]
    final = active[-1].intent.hands.right
    np.testing.assert_allclose(final, clip_hand(want, "right"))
    assert final[1] == DEPLOY_MAX["right"][1] and final[2] == DEPLOY_MIN["right"][2]
    assert active[-1].status["ee_hand_clipped"]
    steps = np.abs(np.diff([i.intent.hands.right for i in active], axis=0))
    assert steps.max() <= src.p.hand_rate_rad_s * 0.02 + 1e-9
    # wrong-sign requests that SONIC's own directional clamp lets through are clipped too
    np.testing.assert_array_equal(clip_hand([0.0, 0.0, 0.5, -0.5, 0, 0, 0], "right")[2:4], [0.0, 0.0])


def test_dropout_holds_then_standby_then_reengages():
    src = source()
    gap = (3.0, 5.5)
    out = drive(src, lambda t: None if gap[0] <= t < gap[1] else target(t), seconds=9.0)
    standby_at = next(t for t, s, i in out if Event.DISENGAGE in i.events)
    assert standby_at == pytest.approx(gap[0] - 0.02 + 1.0, abs=0.025)              # last command + hold_s
    held = [i for t, s, i in out if gap[0] <= t < standby_at and s is State.ACTIVE]
    assert held and all(i.status.get("ee_holding") for i in held[13:])                 # stale after fresh_s
    last = [i for t, s, i in out if t < gap[0] and s is State.ACTIVE][-1].intent.right_wrist
    np.testing.assert_allclose(held[-1].intent.right_wrist, last, atol=1e-12)        # the same target held
    assert sum(Event.DISENGAGE in i.events for _, _, i in out) == 1
    reengage = [t for t, s, i in out if Event.ENGAGE in i.events and t > gap[1]]
    assert reengage and reengage[0] == pytest.approx(gap[1] + 0.5, abs=0.025)
    # without auto_engage it stays in STANDBY
    manual = source(auto_engage=False)
    o2 = drive(manual, lambda t: None if gap[0] <= t < gap[1] else target(t), seconds=9.0)
    assert not [t for t, s, i in o2 if Event.ENGAGE in i.events and t > gap[1]]


def test_pause_timeout_action():
    src = source(timeout_action="pause")
    out = drive(src, lambda t: None if 3.0 <= t < 5.0 else target(t), seconds=7.0)
    assert not any(Event.DISENGAGE in i.events for _, _, i in out)
    dead = [t for t, s, i in out if not i.live]
    assert dead and dead[0] == pytest.approx(3.98, abs=0.025) and dead[-1] < 5.0
    assert out[-1][1] is State.ACTIVE


# ---------------------------------------------------------------------------------------------------- node

class FakeSonic:
    def __init__(self):
        self.t_start, self.t_ctrl = None, None

    def obs(self, now, tick):
        for c in tick.life.commands if tick else ():
            if c.start and self.t_start is None:
                self.t_start = now
        if self.t_start is not None and now - self.t_start >= 0.2:
            self.t_ctrl = now
        return SonicObservation(self.t_ctrl, now)


def test_node_core_with_ee_source():
    core = NodeCore(make_source({"kind": "ee", "auto_start": True}, FB), FB)
    sonic, tick, ticks = FakeSonic(), None, []
    t = 1000.0
    for _ in range(300):
        obs = sonic.obs(t, tick)
        tick = core.step(t, OperatorData(ee=target(t - 0.01) if t >= 1001.0 else None), obs)
        ticks.append(tick)
        t += 0.02
    assert all("left_hand_joints" in tk.planner and "right_hand_joints" in tk.planner for tk in ticks)
    assert all(tk.planner["mode"] == 0 for tk in ticks)                       # IDLE: standing
    assert ticks[-1].sup.state is State.ACTIVE and ticks[-1].life.phase is Phase.RUNNING
    first_vr = next(k for k, tk in enumerate(ticks) if "vr_position" in tk.planner)
    assert ticks[first_vr].sup.state is State.ACTIVE
    assert not any(c.stop for tk in ticks for c in tk.life.commands)          # the EE source never stops SONIC
    # after the engage blend the planner's wrist VR points are the converted targets'
    from xr_camera_teleop.sonic.adapter import vr_point
    want = wrist_in_pelvis(T7(HOME["left"]), "left", core.source.p.torso_pose())
    got = np.asarray(ticks[-1].planner["vr_position"][:3])
    np.testing.assert_allclose(got, vr_point(want, "left"), atol=1e-6)


def test_external_disengage_stays_in_standby_during_release():
    """Shutdown / external DISENGAGE must not bounce back into ACTIVE on the next tick from the cached target."""
    core = NodeCore(make_source({"kind": "ee", "auto_start": True}, FB), FB)
    sonic, tick = FakeSonic(), None
    t = 1000.0
    for _ in range(150):
        obs = sonic.obs(t, tick)
        tick = core.step(t, OperatorData(ee=target(t - 0.01)), obs)
        t += 0.02
    assert tick.sup.state is State.ACTIVE
    # External DISENGAGE (like SIGINT shutdown): stop feeding new ee targets and hold STANDBY for release_s
    obs = sonic.obs(t, tick)
    tick = core.step(t, OperatorData(ee=None), obs, node_events=(Event.DISENGAGE,))
    assert tick.sup.state is State.STANDBY
    t += 0.02
    for _ in range(30):
        obs = sonic.obs(t, tick)
        tick = core.step(t, OperatorData(ee=None), obs)
        assert tick.sup.state is State.STANDBY and "vr_position" not in tick.planner
        t += 0.02


# ---------------------------------------------------------------------------------------------------- HOME idle pose

def test_home_constants_match_the_test_home_and_config_default_is_none():
    from xr_camera_teleop.fullbody.ee_source import HOME_HAND, HOME_PALM
    assert {s: list(v) for s, v in HOME_PALM.items()} == HOME and list(HOME_HAND) == OPEN
    assert EEParams.from_config(FB["ee"]).idle_pose == "none"
    with pytest.raises(ValueError):
        EEParams.from_config({**FB["ee"], "idle_pose": "up"})
    with pytest.raises(ValueError):
        EEParams.from_config({**FB["ee"], "idle_pose": "home", "home_max_lin": 1.0})


def _wrist(side, palm=None):
    return wrist_in_pelvis(T7(palm or HOME[side]), side, EEParams.from_config(FB["ee"]).torso_pose())


def test_home_engages_without_a_stream_and_holds_home():
    """1: SONIC controlling (STANDBY), no /ee/command ever: ENGAGE once and hold HOME, hands open (0 rad)."""
    src = source(idle_pose="home")
    out = drive(src, lambda t: None, seconds=3.0)
    engages = [t for t, _, i in out if Event.ENGAGE in i.events]
    assert engages == [pytest.approx(0.02)]                              # the tick after START (STANDBY)
    active = [i for t, s, i in out if s is State.ACTIVE]
    assert active and all(i.live and i.status.get("ee_home") for i in active)
    assert not any(Event.DISENGAGE in i.events for _, _, i in out)
    for s in ("left", "right"):
        np.testing.assert_allclose(active[-1].intent.__getattribute__(f"{s}_wrist"), _wrist(s), atol=1e-9)
        np.testing.assert_allclose(getattr(active[-1].intent.hands, s), clip_hand(OPEN, s), atol=1e-9)
    # the default (none) never engages without a stream
    assert not any(Event.ENGAGE in i.events for _, _, i in drive(source(), lambda t: None, seconds=3.0))


def test_home_hands_over_to_the_model_without_leaving_active():
    """2: a fresh stream takes over from HOME in ACTIVE (no DISENGAGE / re-ENGAGE), rate limited, no jump."""
    src = source(idle_pose="home")
    far = [0.30, -0.05, 0.15] + HOME["right"][3:]
    out = drive(src, lambda t: target(t, right=far) if t >= 2.0 else None, seconds=5.0)
    assert sum(Event.ENGAGE in i.events for _, _, i in out) == 1
    assert not any(Event.DISENGAGE in i.events for _, _, i in out)
    active = [(t, i) for t, s, i in out if s is State.ACTIVE]
    assert all(s is State.ACTIVE for t, s, _ in out if t >= 0.04)
    steps = [np.linalg.norm(b.intent.right_wrist[:3, 3] - a.intent.right_wrist[:3, 3])
             for (_, a), (_, b) in zip(active, active[1:])]
    assert max(steps) <= src.p.max_lin * 0.02 + 1e-9
    assert any(st > src.p.home_max_lin * 0.02 + 1e-6 for st in steps)   # the model drives at its own rate
    np.testing.assert_allclose(active[-1][1].intent.right_wrist, _wrist("right", far), atol=1e-9)
    assert not active[-1][1].status.get("ee_home")


def test_home_returns_softly_after_the_stream_stops_and_waits():
    """3: stream stops (stop_task): held for hold_s, then eased back to HOME at home_max_lin, still ACTIVE."""
    src = source(idle_pose="home")
    far = [0.30, -0.05, 0.15] + HOME["right"][3:]
    out = drive(src, lambda t: target(t, right=far) if 1.0 <= t < 3.0 else None, seconds=7.0)
    assert not any(Event.DISENGAGE in i.events for _, _, i in out)
    assert sum(Event.ENGAGE in i.events for _, _, i in out) == 1
    after = [(t, i) for t, s, i in out if t >= 3.0]
    assert all(s is State.ACTIVE for t, s, _ in out if t >= 0.04)
    held = [i for t, i in after if t < 2.98 + src.p.hold_s - 0.01]
    np.testing.assert_allclose(held[-1].intent.right_wrist, _wrist("right", far), atol=1e-9)
    homing = [i for t, i in after if i.status.get("ee_home")]
    assert homing and homing[0].status.get("ee_timeout")
    first = next(t for t, i in after if i.status.get("ee_home"))
    assert first == pytest.approx(2.98 + src.p.hold_s, abs=0.025)
    steps = [np.linalg.norm(b.intent.right_wrist[:3, 3] - a.intent.right_wrist[:3, 3])
             for a, b in zip(homing, homing[1:])]
    assert max(steps) <= src.p.home_max_lin * 0.02 + 1e-9
    np.testing.assert_allclose(out[-1][2].intent.right_wrist, _wrist("right"), atol=1e-9)


def test_home_raises_softly_through_the_node_and_shutdown_lowers_for_good():
    """1 + 4 through NodeCore: the supervisor blends SONIC's arms up to HOME; a shutdown / external DISENGAGE
    leaves STANDBY (SONIC's lowered arms) with no bounce back up; only a fresh model stream engages again."""
    from xr_camera_teleop.sonic.adapter import vr_point
    core = NodeCore(make_source({"kind": "ee", "auto_start": True, "overrides": {"idle_pose": "home"}}, FB), FB)
    sonic, tick, ticks = FakeSonic(), None, []
    t = 1000.0
    for _ in range(200):
        obs = sonic.obs(t, tick)
        tick = core.step(t, OperatorData(ee=None), obs)
        ticks.append(tick)
        t += 0.02
    assert not any(c.stop for tk in ticks for c in tk.life.commands)
    assert ticks[-1].sup.state is State.ACTIVE
    vr = [np.asarray(tk.planner["vr_position"][:3]) for tk in ticks if "vr_position" in tk.planner]
    assert len(vr) > 50
    assert max(np.linalg.norm(b - a) for a, b in zip(vr, vr[1:])) < 0.015          # blended, no jump
    np.testing.assert_allclose(vr[-1], vr_point(_wrist("left"), "left"), atol=1e-6)
    # shutdown: the node's DISENGAGE, then ee=None for release_s
    obs = sonic.obs(t, tick)
    tick = core.step(t, OperatorData(ee=None), obs, node_events=(Event.DISENGAGE,))
    assert tick.sup.state is State.STANDBY
    for _ in range(100):
        t += 0.02
        obs = sonic.obs(t, tick)
        tick = core.step(t, OperatorData(ee=None), obs)
        assert tick.sup.state is State.STANDBY and "vr_position" not in tick.planner
        assert not any(c.stop for c in tick.life.commands)
    # an external DISENGAGE without shutdown: a fresh model stream engages again (and re-arms HOME)
    for _ in range(60):
        t += 0.02
        obs = sonic.obs(t, tick)
        tick = core.step(t, OperatorData(ee=target(t - 0.01)), obs)
    assert tick.sup.state is State.ACTIVE
    for _ in range(150):
        t += 0.02
        obs = sonic.obs(t, tick)
        tick = core.step(t, OperatorData(ee=None), obs)
    assert tick.sup.state is State.ACTIVE and tick.input.status.get("ee_home")


def test_node_cli_hold_home_sets_the_idle_pose(monkeypatch):
    from xr_camera_teleop.fullbody import node
    seen = {}
    monkeypatch.setattr(node, "run", lambda source, *a, **k: seen.setdefault("p", source.p) and 0)
    for argv, want in ((["--source", "ee", "--hold-home", "--no-log"], "home"),
                       (["--source", "ee", "--ee-idle-pose", "home", "--no-log"], "home"),
                       (["--source", "ee", "--no-log"], "none")):
        seen.clear()
        node.main(argv)
        assert seen["p"].idle_pose == want
    with pytest.raises(SystemExit):
        node.main(["--source", "quest", "--hold-home", "--no-log"])


# ---------------------------------------------------------------------------------------------------- relay

def _load_relay_module():
    spec = importlib.util.spec_from_file_location("ee_command_relay", ROOT / "deploy" / "ee_command_relay.py")
    mod = importlib.util.module_from_spec(spec)
    spec.loader.exec_module(mod)
    return mod


def _ros_pose(p):
    return SimpleNamespace(position=SimpleNamespace(x=p[0], y=p[1], z=p[2]),
                           orientation=SimpleNamespace(x=p[3], y=p[4], z=p[5], w=p[6]))


def _ros_cmd(frame_id="torso_link", command_id="cmd-1", left=HOME["left"], right=HOME["right"],
             lh=OPEN, rh=OPEN, stamp_s=12.5, ttl_s=0.3):
    sec = int(stamp_s)
    nsec = int(round((stamp_s - sec) * 1e9))
    tsec = int(ttl_s)
    tnsec = int(round((ttl_s - tsec) * 1e9))
    return SimpleNamespace(
        header=SimpleNamespace(stamp=SimpleNamespace(sec=sec, nanosec=nsec), frame_id=frame_id),
        command_id=command_id,
        valid_for=SimpleNamespace(sec=tsec, nanosec=tnsec),
        left=_ros_pose(left),
        right=_ros_pose(right),
        left_hand=lh,
        right_hand=rh,
    )


def test_relay_forwards_valid_drops_invalid_and_latches_enabled_lock():
    Relay = _load_relay_module().Relay
    sent = []
    t = [100.0]
    relay = Relay(sent.append, clock=lambda: t[0])

    # Disabled ee_runtime status is normal (state publisher only)
    relay.on_status(SimpleNamespace(enabled=False))
    assert relay.status_seen == 1 and not relay.ee_runtime_enabled

    frame1 = relay.on_command(_ros_cmd(command_id="c1", rh=[0.2] * 7))
    assert frame1 is not None and len(sent) == 1
    assert relay.forwarded == 1 and relay.dropped == 0 and relay.blocked == 0
    dec = ee_wire.decode(frame1)
    assert dec["seq"] == 1 and dec["t_relay"] == 100.0 and dec["command_id"] == "c1"
    assert dec["right_hand"] == [0.2] * 7

    # Invalid messages are dropped and counted without incrementing seq
    for bad in (
        _ros_cmd(frame_id="pelvis"),
        _ros_cmd(left=HOME["left"][:3] + [0.0, 0.0, 0.0, 2.0]),
        _ros_cmd(lh=[float("nan")] * 7),
        _ros_cmd(rh=[0.0] * 6),
    ):
        assert relay.on_command(bad) is None
    assert relay.dropped == 4 and relay.forwarded == 1 and len(sent) == 1 and relay.last_error

    t[0] = 100.1
    frame2 = relay.on_command(_ros_cmd(command_id="c2"))
    assert frame2 is not None and ee_wire.decode(frame2)["seq"] == 2
    assert relay.forwarded == 2 and len(sent) == 2

    # ee_runtime motor output enabled -> single-writer lock latches permanently until relay restart
    relay.on_status(SimpleNamespace(enabled=True))
    assert relay.ee_runtime_enabled and relay.status_seen == 2
    assert relay.on_command(_ros_cmd(command_id="c3")) is None
    assert relay.blocked == 1 and relay.forwarded == 2 and len(sent) == 2
    assert "BLOCKED 1" in relay.report() and "ENABLED" in relay.report()

    # Later disabled status must NOT unlatch the safety lock
    relay.on_status(SimpleNamespace(enabled=False))
    assert relay.ee_runtime_enabled and relay.status_seen == 3
    assert relay.on_command(_ros_cmd(command_id="c4")) is None
    assert relay.blocked == 2 and len(sent) == 2


def test_relay_zmq_pubsub_roundtrip_into_ee_input():
    import zmq

    Relay = _load_relay_module().Relay
    ctx = zmq.Context.instance()
    pub = ctx.socket(zmq.PUB)
    pub.setsockopt(zmq.LINGER, 0)
    pub.setsockopt(zmq.SNDHWM, 4)
    port = pub.bind_to_random_port("tcp://127.0.0.1")
    addr = f"tcp://127.0.0.1:{port}"
    ee_in = EEInput(addr)
    try:
        clock = [200.0]
        relay = Relay(pub.send, clock=lambda: clock[0])

        # Wait for ZMQ PUB/SUB subscription handshake
        got, err = None, None
        deadline = time.time() + 2.0
        while got is None and time.time() < deadline:
            clock[0] += 0.01
            relay.on_command(_ros_cmd(command_id="warm"))
            time.sleep(0.01)
            got, err = ee_in.poll()
        assert err is None and got is not None and got.command_id == "warm"

        # Round-trip a real pose + hand command
        moved_right = [0.31, -0.18, 0.14, 0.0, 0.0, 0.0, 1.0]
        rh = [-0.2, 0.3, -0.5, 0.4, 0.5, 0.4, 0.5]
        clock[0] += 0.05
        relay.on_command(_ros_cmd(command_id="reach", right=moved_right, rh=rh))
        deadline = time.time() + 1.0
        got = None
        while got is None and time.time() < deadline:
            time.sleep(0.005)
            got, err = ee_in.poll()
        assert err is None and got is not None and got.command_id == "reach"
        assert got.seq == relay.forwarded and got.t == pytest.approx(clock[0])
        np.testing.assert_allclose(got.right_palm, T7(moved_right), atol=1e-12)
        np.testing.assert_allclose(got.right_hand, rh, atol=1e-12)

        # Invalid command is dropped before ZMQ
        assert relay.on_command(_ros_cmd(frame_id="base_link")) is None
        time.sleep(0.03)
        assert ee_in.poll() == (None, None)

        # /ee/status enabled=True stops forwarding over ZMQ
        relay.on_status(SimpleNamespace(enabled=True))
        for k in range(3):
            clock[0] += 0.02
            assert relay.on_command(_ros_cmd(command_id=f"blocked-{k}")) is None
        time.sleep(0.03)
        assert ee_in.poll() == (None, None)
        assert relay.blocked == 3

        # Restarted relay resets seq=1 with a newer timestamp: EEInput accepts it
        relay2 = Relay(pub.send, clock=lambda: clock[0])
        clock[0] += 0.5
        relay2.on_command(_ros_cmd(command_id="restarted"))
        deadline = time.time() + 1.0
        got = None
        while got is None and time.time() < deadline:
            time.sleep(0.005)
            got, err = ee_in.poll()
        assert err is None and got is not None and got.command_id == "restarted" and got.seq == 1
    finally:
        ee_in.close()
        pub.close()
