"""Stream protocol, validated reference bounds, handover and pause recovery."""
import json
from dataclasses import replace
from pathlib import Path

import numpy as np
import pytest

from xr_camera_teleop.fullbody.node import NodeCore, SonicLink, load_config, tick_record
from xr_camera_teleop.fullbody.types import (BaseCmd, Event, FullBodyCommand, Hands, Intent,
                                             Mode, OperatorData, OperatorInput, State)
from xr_camera_teleop.sonic import protocol
from xr_camera_teleop.sonic.bend import BendReference, BendStream, ISAAC_FROM_MUJOCO
from xr_camera_teleop.sonic.lifecycle import SonicObservation


def command(facing=0., walking=False):
    return FullBodyCommand(BaseCmd(Mode.WALK, velocity=(.2, 0.)) if walking else BaseCmd(), facing, None,
                           Hands(np.arange(7) / 10., -np.arange(7) / 10.))


def test_pose_wire_matches_upstream_v1_shapes_and_order():
    bend = BendStream()
    fields = bend.step(0., 1., True, True, command())
    msg = protocol.pose(**fields)
    header = json.loads(msg[4:4 + protocol.HEADER_SIZE].rstrip(b"\0"))
    assert header["v"] == 1 and header["count"] == 51
    assert {f["name"]: f["shape"] for f in header["fields"]} == {
        "joint_pos": [51, 29], "joint_vel": [51, 29], "body_quat_w": [51, 4],
        "frame_index": [51], "catch_up": [1], "left_hand_joints": [7], "right_hand_joints": [7]}
    got = protocol.unpack(msg, "pose")
    stand, _ = bend.reference.sample(0.)
    np.testing.assert_allclose(got["joint_pos"].reshape(51, 29)[0], stand[ISAAC_FROM_MUJOCO], atol=1e-7)
    np.testing.assert_allclose(got["left_hand_joints"], command().hands.left)
    assert got["frame_index"].dtype == np.dtype("<i8")
    assert not got["catch_up"][0] and "vr_position" not in got
    for invalid in (dict(joint_pos=np.zeros((51, 28))), dict(frame_index=np.zeros(51)),
                    dict(body_quat_w=np.zeros((51, 4))), dict(left_hand_joints=np.zeros(6))):
        with pytest.raises(ValueError):
            protocol.pose(**{**fields, **invalid})


def test_reference_caps_at_exact_validated_075_and_physical_limits():
    reference = BendReference()
    a, q = reference.sample([.75, 1., 100.])
    np.testing.assert_array_equal(a[0], reference.joints[30])
    np.testing.assert_array_equal(a[0], a[1])
    np.testing.assert_array_equal(a[1], a[2])
    assert np.all(a >= reference.limits[:, 0]) and np.all(a <= reference.limits[:, 1])
    np.testing.assert_allclose(np.linalg.norm(q, axis=1), 1.)


def test_stream_rate_pause_recovery_planner_resume_and_heading():
    bend = BendStream()
    previous, index = 0., -1
    for t in np.arange(0., 14., .02):
        fields = bend.step(t, 1., True, True, command(facing=1.2))
        assert bend.amount - previous <= .15 * .02 + 1e-9
        assert fields["frame_index"][0] > index
        index, previous = fields["frame_index"][0], bend.amount
    assert bend.amount > .699 and bend.streaming
    for t in np.arange(14., 30., .02):
        fields = bend.step(t, 1., False, True, command(facing=1.2, walking=True))
        assert previous - bend.amount <= .15 * .02 + 1e-9
        previous = bend.amount
        if fields is None:
            break
        planner = bend.planner_fields({"mode": 2, "movement": [1., 0., 0.], "facing": [1., 0., 0.],
                                       "vr_position": [0.] * 9})
        assert planner["mode"] == 0 and "vr_position" not in planner
    assert fields is None and not bend.streaming and bend.amount == 0.
    planner = bend.planner_fields({"movement": [np.cos(1.2), np.sin(1.2), 0.],
                                   "facing": [np.cos(1.2), np.sin(1.2), 0.]})
    np.testing.assert_allclose(planner["facing"], [1., 0., 0.], atol=1e-12)
    assert bend.step(31., 1., True, False, command()) is None
    assert bend.planner_heading_origin == 0.


def test_node_uses_source_bend_and_preserves_grasp_targets_on_wire():
    class Source:
        def step(self, now, data, state):
            return OperatorInput(live=True, ready=True, events=(Event.ENGAGE,) if now == 1. else (),
                                 intent=Intent(hands=command().hands), status={"floor_bend": 1.})
    core = NodeCore(Source(), load_config()["fullbody"])
    core.step(0., OperatorData(), SonicObservation(0., 0.))
    tick = core.step(1., OperatorData(), SonicObservation(1., 1.))
    assert tick.sup.state is State.ACTIVE and tick.motion is not None
    assert "vr_position" not in tick.planner
    sent = []
    link = object.__new__(SonicLink)
    link.send = sent.append
    link.send_tick(tick)
    assert protocol.unpack(sent[-1], "command")["planner"][0] == 0
    pose = protocol.unpack(next(msg for msg in sent if msg.startswith(b"pose")), "pose")
    np.testing.assert_allclose(pose["left_hand_joints"], command().hands.left)
    assert tick_record(tick, 0, SonicObservation(1., 1.), ())["motion"] is not None


def test_bounded_head_hold_cancels_prediction_but_timeout_recovers():
    bend = BendStream()
    for t in np.arange(0., 5., .02):
        bend.step(t, 1., True, True, command())
    amount = bend.amount
    for t in np.arange(5., 5.8, .02):
        fields = bend.step(t, 1., True, True, command(), head_hold=True)
        assert bend.amount == amount and bend.velocity == 0.
        np.testing.assert_array_equal(fields["joint_pos"][0], fields["joint_pos"][-1])
    bend.step(5.8, 1., False, True, command(), head_hold=True)
    assert bend.amount < amount and bend.velocity < 0.


def test_recovery_is_not_reversed_by_auto_resume_with_operator_still_bent():
    bend = BendStream()
    for t in np.arange(0., 12., .02):
        bend.step(t, 1., True, True, command())
    bend.step(12., 1., False, True, command())
    for t in np.arange(12.02, 28., .02):
        bend.step(t, 1., True, True, command())
    assert not bend.streaming and bend.amount == 0.
    # Staying paused after recovery must not clear the upright requirement.
    bend.step(28., 1., False, True, command())
    assert bend.step(28.02, 1., True, True, command()) is None
    planner = bend.planner_fields({"vr_position": [0.] * 9, "movement": [1., 0., 0.],
                                   "facing": [1., 0., 0.], "mode": 2})
    assert "vr_position" in planner and planner["mode"] == 0 and bend.awaiting_upright
    np.testing.assert_allclose(planner["vr_position"][-3:], [-.004,0.,.404])
    # Return upright once before another bend can begin.
    bend.step(28.04, 0., True, True, command())
    assert not bend.awaiting_upright
    assert bend.step(28.06, 1., True, True, command()) is not None


def test_actual_quest_bend_recording_replays_reference_and_wire(tmp_path):
    from xr_camera_teleop.fullbody.node import make_source, run_meta, CONFIG
    from xr_camera_teleop.fullbody.runlog import RunWriter
    from xr_camera_teleop.fullbody.settings import UiAction, UiKind
    from xr_camera_teleop.fullbody.xr_frame import to_dict, from_dict
    from xr_camera_teleop.tools import fullbody_replay
    from xr_camera_teleop.tools.xr_synth import Body, FrameBuilder, Pose, controller_pads
    cfg = load_config()
    cfg["fullbody"]["quest"]["hands"]["retarget"] = False
    core = NodeCore(make_source({"kind": "quest"}, cfg["fullbody"]), cfg["fullbody"])
    frames = FrameBuilder(Body(torso=.70))
    writer = RunWriter(tmp_path, run_meta(core.source, cfg, CONFIG))
    motion_ticks = 0
    for i in range(800):
        t, now = i * .02, 1000. + i * .02
        amount = np.clip((t - 2.) / 6., 0., 1.)
        frame = frames.frame(now, Pose(lean_pitch=np.radians(60.) * amount, drop=.35 * amount,
                                       pads=controller_pads()))
        frame = from_dict(to_dict(frame))  # live Quest transport is float32
        ui = (UiAction(UiKind.CALIBRATE, seq=1),) if i == 50 else ()
        obs = SonicObservation(now, now)
        body_q = core.bend.reference.joints[0].copy()
        tick = core.step(now, OperatorData(frame=frame, ui=ui), obs, body_q=body_q)
        writer.write("xr_frame", now, frame=to_dict(frame))
        writer.write("tick", now, **tick_record(tick, i, obs, ()))
        motion_ticks += tick.motion is not None
    writer.close()
    assert motion_ticks > 300
    assert fullbody_replay.replay(tmp_path)["passed"]


def test_recorded_live_downward_reach_activates_sonic_stream():
    """Real 2026-11-16 headset matrices, not the fixed-hip synthetic bend that hid this bug.

    The fixture keeps the calibration window and the following first reach. Only head poses/timing are retained;
    controllers are idle and finger retargeting is disabled, so this checks body detection through SONIC wire output.
    It does not run the executable or establish physical tracking/clearance.
    """
    from xr_camera_teleop.fullbody.node import make_source
    from xr_camera_teleop.fullbody.settings import UiAction, UiKind
    from xr_camera_teleop.fullbody.xr_frame import from_dict, to_dict
    from xr_camera_teleop.tools.xr_synth import FrameBuilder, Pose, controller_pads

    cfg = load_config()["fullbody"]
    cfg["quest"]["hands"]["retarget"] = False
    core = NodeCore(make_source({"kind": "quest"}, cfg), cfg)
    frames = FrameBuilder()
    ticks = []
    with np.load(Path(__file__).parent / "fixtures" / "quest_deep_downward_reach.npz") as recorded:
        for i, (t, head, age, seq) in enumerate(zip(recorded["t"], recorded["head"], recorded["head_age"],
                                                   recorded["head_seq"])):
            now = 1000. + float(t)
            frame = frames.frame(now, Pose(pads=controller_pads()))
            frame = replace(frame, head=replace(frame.head, T=head.astype(float),
                            stamp=replace(frame.head.stamp, t=now - float(age), seq=int(seq))))
            frame = from_dict(to_dict(frame))
            ui = (UiAction(UiKind.CALIBRATE, seq=1),) if i == 50 else ()
            ticks.append(core.step(now, OperatorData(frame=frame, ui=ui), SonicObservation(now, now),
                                   body_q=core.bend.reference.joints[0]))
    bends = [t for t in ticks if t.motion is not None and t.input.status["crouch"] == "bend"]
    assert bends and all(t.sup.state is State.ACTIVE for t in bends)
    assert all(t.input.status["lean_pitch_deg"] < 25. for t in bends)
    assert any(t.input.status["neck_drop_m"] > .35 and t.input.status["head_pitch_deg"] > 35. for t in bends)
    assert max(t.input.status["sonic_bend_amplitude"] for t in bends) > .02
    sent = []
    link = object.__new__(SonicLink)
    link.send = sent.append
    link.send_tick(bends[-1])
    assert protocol.unpack(sent[-1], "command")["planner"][0] == 0
    pose = protocol.unpack(next(msg for msg in sent if msg.startswith(b"pose")), "pose")
    assert pose["joint_pos"].size == 51 * 29 and "vr_position" not in pose
    assert bends[-1].input.status["floor_bend"] > 0.


def test_stop_preempts_stream_and_sends_binary_stop():
    class Source:
        events = ()
        def step(self, now, data, state):
            return OperatorInput(live=True, ready=True, events=self.events, status={"floor_bend": 1.})
    source = Source()
    core = NodeCore(source, load_config()["fullbody"])
    core.step(0., OperatorData(), SonicObservation(0., 0.))
    source.events = (Event.ENGAGE,)
    assert core.step(1., OperatorData(), SonicObservation(1., 1.)).motion is not None
    source.events = (Event.STOP,)
    tick = core.step(2., OperatorData(), SonicObservation(2., 2.))
    assert tick.motion is None and any(c.stop for c in tick.life.commands)
    assert tick.planner_mode is False
    sent = []
    link = object.__new__(SonicLink)
    link.send = sent.append
    link.send_tick(tick)
    commands = [protocol.unpack(msg, "command") for msg in sent if msg.startswith(b"command")]
    assert any(c["stop"][0] and not c["planner"][0] for c in commands)
    assert all(not msg.startswith(b"pose") for msg in sent)
    # It stays in the previous mode throughout STOPPING, including resend ticks.
    source.events = ()
    tick = core.step(2.1, OperatorData(), SonicObservation(2.1, 2.1))
    assert tick.motion is None and tick.planner_mode is False


def test_handover_starts_at_measured_body_and_blends_to_reference():
    bend = BendStream()
    stand, _ = bend.reference.sample(0.)
    stance = stand.copy()
    stance[[2, 8, 15]] += [.28, -.26, .1]
    fields = bend.step(0., 1., True, True, command(), body_q=stance)
    np.testing.assert_allclose(fields["joint_pos"][0], stance[ISAAC_FROM_MUJOCO], atol=1e-10)
    for t in np.arange(.02, 14., .02):
        fields = bend.step(t, 1., True, True, command())
    expected, _ = bend.reference.sample(bend.amount)
    np.testing.assert_allclose(fields["joint_pos"][0], expected[ISAAC_FROM_MUJOCO], atol=1e-10)


def test_arms_keep_responding_through_standing_recovery_and_planner_return():
    from xr_camera_teleop.fullbody.types import UpperBody
    from xr_camera_teleop.fullbody.frames import pose
    bend = BendStream()
    torso = pose(p=[-0.004, 0.0, 0.054])
    neutral = replace(command(), upper=UpperBody(torso, pose(p=[0.22, 0.20, 0.12]), pose(p=[0.22, -0.20, 0.12])))
    for t in np.arange(0., 12., .02):
        bend.step(t, 1., True, True, neutral)
    late_offsets = []
    for t in np.arange(12., 24., .02):
        shifted = replace(neutral, upper=UpperBody(torso, pose(p=[0.26, 0.25, 0.18]), pose(p=[0.20, -0.24, 0.16])))
        fields = bend.step(t, 0., True, True, shifted)
        if bend.streaming and bend.amount < .001:
            late_offsets.append(bend._offset.copy())
        if fields is None:
            break
    assert late_offsets and np.linalg.norm(late_offsets[-1][15:]) > .05
    assert not bend.streaming and not bend.awaiting_upright
    fields = bend.planner_fields({'vr_position': list(range(9)), 'mode': 0,
                                 'movement': [0.,0.,0.], 'facing': [1.,0.,0.]})
    assert 'vr_position' not in fields
    bend.step(t+.6, 0., True, True, shifted)
    fields = bend.planner_fields({'vr_position':list(range(9)), 'mode':0,
                                 'movement':[0.,0.,0.], 'facing':[1.,0.,0.]})
    assert fields['vr_position'] == list(range(9))


def test_crouch_bend_keeps_wrists_ego_centric_in_robot_torso_frame():
    """Operator crouches to bend the robot forward, then moves and rotates wrists:
    the robot wrists must match the same torso-frame (head-relative) pose, never frozen."""
    from xr_camera_teleop.fullbody.frames import inv_pose, rotation_exp, rotation_log
    from xr_camera_teleop.fullbody.node import make_source
    from xr_camera_teleop.fullbody.settings import UiAction, UiKind
    from xr_camera_teleop.fullbody.xr_frame import from_dict, to_dict
    from xr_camera_teleop.tools.xr_synth import FrameBuilder, Pose, controller_pads

    cfg = load_config()["fullbody"]
    cfg["quest"]["hands"]["retarget"] = False
    core = NodeCore(make_source({"kind": "quest"}, cfg), cfg)
    frames = FrameBuilder()
    # 1. Calibrate standing
    for i in range(60):
        now = 1000. + i * .02
        f = from_dict(to_dict(frames.frame(now, Pose(pads=controller_pads()))))
        ui = (UiAction(UiKind.CALIBRATE, seq=1),) if i == 40 else ()
        core.step(now, OperatorData(frame=f, ui=ui), SonicObservation(now, now), body_q=core.bend.reference.joints[0])
    # 2. Crouch vertically to bend robot deeply, then reach + rotate left wrist ~55 deg
    for i in range(60, 520):
        now = 1000. + i * .02
        drop = min(.60, (i - 60) * .004)
        f = frames.frame(now, Pose(drop=drop, pads=controller_pads()))
        if i >= 360:
            s = min(1., (i - 360) / 50.)
            ctrls = dict(f.controllers)
            Tl = ctrls["left"].T.copy()
            Tl[:3, 3] += [0.15 * s, 0.08 * s, 0.08 * s]
            Tl[:3, :3] = Tl[:3, :3] @ rotation_exp([0.95 * s, -0.4 * s, 0.3 * s])
            ctrls["left"] = replace(ctrls["left"], T=Tl)
            f = replace(f, controllers=ctrls)
        f = from_dict(to_dict(f))
        tick = core.step(now, OperatorData(frame=f), SonicObservation(now, now), body_q=core.bend.reference.joints[0])

    assert core.bend.phase == "bending" and core.bend.amount > .55
    ak = core.bend.arm_kinematics
    ref, _ = core.bend.reference.sample(core.bend.amount)
    q_cmd = ref.copy()
    q_cmd[15:] = core.bend._arm_q
    T_torso_ref = ak.fk(q_cmd, "torso_link")
    T_lw_in_robot_torso = inv_pose(T_torso_ref) @ ak.fk(q_cmd, "left_wrist_yaw_link")
    T_lw_desired_in_torso = inv_pose(tick.sup.cmd.upper.torso) @ tick.sup.cmd.upper.left
    pos_err = np.linalg.norm(T_lw_in_robot_torso[:3, 3] - T_lw_desired_in_torso[:3, 3])
    rot_err = np.linalg.norm(rotation_log(T_lw_in_robot_torso[:3, :3] @ T_lw_desired_in_torso[:3, :3].T))
    assert pos_err < .025, f"bent left wrist pos_err={pos_err:.4f} m"
    assert rot_err < .12, f"bent left wrist rot_err={rot_err:.4f} rad"

