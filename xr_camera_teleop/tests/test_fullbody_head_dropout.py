"""Head-only glitches must not disable fresh upper-body input or replay stale base/bend motion."""
import math
from copy import deepcopy
from dataclasses import replace

import numpy as np
import pytest

from xr_camera_teleop.fullbody.hands import FingerTargets
from xr_camera_teleop.fullbody.node import NodeCore, load_config
from xr_camera_teleop.fullbody.quest_source import QuestParams, QuestSource
from xr_camera_teleop.fullbody.settings import KNOBS, OperatorSettings, UiAction, UiKind
from xr_camera_teleop.fullbody.types import Event, Mode, OperatorData, State
from xr_camera_teleop.fullbody.xr_frame import Head
from xr_camera_teleop.tools.quest_offline import StandInSonic
from xr_camera_teleop.tools.xr_synth import FrameBuilder, Pose, controller_pads, rest_hand

CFG = load_config()["fullbody"]
DT = 0.02


class Rig:
    def __init__(self):
        self.fb, self.sonic, self.tick, self.i = FrameBuilder(), StandInSonic(), None, 0
        p = QuestParams.from_config(CFG["quest"])
        fingers = FingerTargets(p.hands, lambda side, points: np.full(7, 0.5))
        self.core = NodeCore(QuestSource(p, fingers), CFG)
        for i in range(250):
            self.step(ui=(UiAction(UiKind.CALIBRATE),) if i == 60 else ())
        assert self.tick.sup.state is State.ACTIVE

    def step(self, p=None, head=None, controllers=None, ui=(), node_events=()):
        self.i += 1
        now = self.i * DT
        f = self.fb.frame(now, p or Pose(pads=controller_pads()))
        if head is not None:
            f = replace(f, head=head)
        if controllers is not None:
            f = replace(f, controllers=controllers)
        self.tick = self.core.step(now, OperatorData(frame=f, ui=ui), self.sonic.obs(now, self.tick), node_events)
        return self.tick


@pytest.fixture
def rig():
    return Rig()


def test_constructor_yaml_and_restart_defaults_lock_heading():
    defaults = OperatorSettings()
    assert defaults.heading_lock and OperatorSettings.from_dict({}).heading_lock
    assert OperatorSettings.from_dict(CFG["operator_settings"]) == defaults
    p = QuestParams.from_config(CFG["quest"])
    assert (p.head_timeout_s, p.head_reference_timeout_s, p.controller_timeout_s, p.hand_timeout_s) == (
        QuestParams().head_timeout_s, QuestParams().head_reference_timeout_s,
        QuestParams().controller_timeout_s, QuestParams().hand_timeout_s)
    cfg = deepcopy(CFG)
    cfg.pop("operator_settings")
    assert NodeCore(QuestSource(), cfg).settings.heading_lock
    assert all(knob.label.isascii() for knob in KNOBS.values())


@pytest.mark.parametrize("opt_in", [False, True])
def test_head_turning_requires_opt_in_and_setting_survives_ticks(rig, opt_in):
    if opt_in:
        rig.step(ui=(UiAction(UiKind.SET, "heading_lock", False),))
    start = rig.tick.sup.cmd.facing
    for i in range(200):
        tk = rig.step(Pose(pads=controller_pads(), head_yaw=math.pi / 2))
    assert tk.input.status["heading_lock"] is (not opt_in)
    assert tk.data.settings.heading_lock is (not opt_in)
    if opt_in:
        assert tk.sup.cmd.facing - start > math.radians(80)
    else:
        assert tk.sup.cmd.facing == start
    # Settings live in this NodeCore/run, never in a persistent browser preference or on disk.
    assert NodeCore(QuestSource(), CFG).settings.heading_lock


def test_panel_can_reassert_same_lock_value_after_controller_chord(rig):
    rig.step(Pose(pads={"right": controller_pads(a=True, b=True)["right"]}))
    rig.step()
    assert rig.core.settings.heading_lock and not rig.tick.input.status["heading_lock"]
    tk = rig.step(ui=(UiAction(UiKind.SET, "heading_lock", True),))
    assert tk.input.status["heading_lock"]
    # A simultaneous chord cannot undo the panel's explicit choice.
    tk = rig.step(Pose(pads={"right": controller_pads(a=True, b=True)["right"]}),
                  ui=(UiAction(UiKind.SET, "heading_lock", True),))
    assert tk.input.status["heading_lock"]


@pytest.mark.parametrize("invalid", [False, True])
def test_fresh_controller_arms_and_grasp_work_during_head_glitch(rig, invalid):
    head = rig.tick.data.frame.head
    if invalid:
        head = replace(head, stamp=replace(head.stamp, valid=False))
    for i in range(40):
        # Move wrists independently while the head remains held; fresh sticks must not move the unsafe base.
        tk = rig.step(Pose(pads=controller_pads(trigger=True, stick=(0.0, 1.0)), x=0.20), head=head)
        assert tk.input.live and tk.sup.state is State.ACTIVE
        if invalid or i > 10:
            assert tk.input.status["head_hold"] and not tk.input.status["head_fresh"]
            assert tk.sup.cmd.base.mode is Mode.IDLE
            assert tk.input.intent.heading is None
            np.testing.assert_array_equal(tk.input.intent.torso, rig.core.source._post.torso)
    assert tk.input.status["hand_right"] == "controller"
    assert np.linalg.norm(tk.sup.cmd.upper.right - rig.core.supervisor.postures.neutral.right) > .01
    hp = rig.core.source.p.hands       # trigger held: the pose opposite the idle one (trigger_opens: open)
    np.testing.assert_allclose(tk.sup.cmd.hands.right, (hp.rest_of if hp.trigger_opens else hp.closed_of)("right"))
    held_wrist = tk.sup.cmd.upper.right.copy()
    for i in range(8):
        tk = rig.step(Pose(pads=controller_pads(), x=-.15), head=head)
    assert np.linalg.norm(tk.sup.cmd.upper.right - held_wrist) > .005
    assert tk.sup.state is State.ACTIVE


def test_fresh_tracked_hands_continue_during_invalid_head(rig):
    p = Pose(hands={s: rest_hand(s) for s in ("left", "right")})
    for _ in range(60):
        rig.step(p)
    head = replace(rig.tick.data.frame.head, stamp=replace(rig.tick.data.frame.head.stamp, valid=False))
    before = rig.tick.sup.cmd.upper.left.copy()
    p = replace(p, hands={s: rest_hand(s, fwd=.45, down=.15) for s in ("left", "right")})
    for _ in range(35):
        tk = rig.step(p, head=head)
        assert tk.sup.state is State.ACTIVE and tk.input.status["head_hold"]
    assert tk.input.status["hand_left"] == "tracked"
    assert np.linalg.norm(tk.sup.cmd.upper.left - before) > .02
    np.testing.assert_allclose(tk.sup.cmd.hands.left, .5)


def test_other_source_publications_cannot_keep_head_alive_indefinitely(rig):
    head = rig.tick.data.frame.head
    for _ in range(55):
        tk = rig.step(Pose(pads=controller_pads(trigger=True)), head=head)
    assert not tk.input.live and tk.sup.state is State.PAUSED
    assert tk.sup.cmd.base.mode is Mode.IDLE
    for _ in range(5):
        assert rig.step().sup.state is State.PAUSED
    for _ in range(10):
        tk = rig.step()
    assert tk.sup.state is State.ACTIVE


@pytest.mark.parametrize("kind", ["disconnect", "never_seen", "invalid_without_other"])
def test_disconnect_or_no_head_evidence_is_not_live(rig, kind):
    head = rig.tick.data.frame.head
    if kind == "never_seen":
        head = Head()
    if kind == "invalid_without_other":
        head = replace(head, stamp=replace(head.stamp, valid=False))
    p = Pose(connected=kind != "disconnect")
    tk = rig.step(p, head=head)
    assert not tk.input.live and tk.sup.state is State.PAUSED
    assert tk.sup.cmd.base.mode is Mode.IDLE
    assert tk.input.intent.left_wrist is None


def test_stale_controller_releases_stick_buttons_and_grasp_during_head_hold(rig):
    for _ in range(30):
        rig.step(Pose(pads=controller_pads(trigger=True, stick=(0.0, 1.0))))
    old = rig.tick.data.frame
    assert rig.tick.sup.cmd.base.speed > 0
    for _ in range(40):
        tk = rig.step(head=old.head, controllers=old.controllers)
    assert tk.sup.state is State.ACTIVE
    assert tk.sup.cmd.base.mode is Mode.IDLE
    assert tk.input.status["hand_right"] == "hold"
    assert not tk.input.events
    hp = rig.core.source.p.hands       # a stale grasp returns to the idle pose (trigger_opens: the fist)
    np.testing.assert_allclose(tk.sup.cmd.hands.right, (hp.closed_of if hp.trigger_opens else hp.rest_of)("right"))
    # A full stream freeze still reaches the hard one-second cutoff.
    for _ in range(15):
        tk = rig.step(head=old.head, controllers=old.controllers)
    assert tk.sup.state is State.PAUSED and not tk.input.live


@pytest.mark.parametrize("pause", ["panel", "node", "chord"])
def test_explicit_pause_during_head_glitch_never_auto_resumes(rig, pause):
    old = rig.tick.data.frame.head
    for _ in range(15):
        rig.step(head=old)
    ui = (UiAction(UiKind.PAUSE),) if pause == "panel" else ()
    events = (Event.PAUSE,) if pause == "node" else ()
    p = Pose(pads=controller_pads(a=True, b=True)) if pause == "chord" else None
    for i in range(30):
        rig.step(p, head=old, ui=ui if i == 0 else (), node_events=events if i == 0 else ())
    assert rig.tick.sup.state is State.PAUSED
    for _ in range(40):
        tk = rig.step()
    assert tk.sup.state is State.PAUSED and not rig.core.supervisor.resumes_by_itself


def test_head_hold_freezes_bend_ramp_and_squat_height(rig):
    p = Pose(pads=controller_pads(), lean_pitch=math.radians(40), drop=.5)
    for _ in range(70):
        rig.step(p)
    assert rig.tick.input.status["crouch"] == "bend"
    head = replace(rig.tick.data.frame.head, stamp=replace(rig.tick.data.frame.head.stamp, valid=False))
    before = rig.tick
    for _ in range(35):
        tk = rig.step(p, head=head)
        assert tk.sup.state is State.ACTIVE
        assert tk.sup.cmd.base == before.sup.cmd.base
        assert tk.input.status["floor_bend"] == before.input.status["floor_bend"]
        np.testing.assert_array_equal(tk.input.intent.torso, before.input.intent.torso)
    tk = rig.step(p)
    assert tk.input.status["floor_bend"] == before.input.status["floor_bend"]  # no gap integration
    np.testing.assert_array_equal(tk.input.intent.torso, before.input.intent.torso)


def test_missing_head_time_does_not_complete_pending_turn_or_crouch(rig):
    rig.step(ui=(UiAction(UiKind.SET, "heading_lock", False),))
    p = Pose(pads=controller_pads(), head_yaw=math.pi / 2, drop=.3)
    # Both head-driven dwell timers have just started.
    rig.step(p)
    head = replace(rig.tick.data.frame.head, stamp=replace(rig.tick.data.frame.head.stamp, valid=False))
    for _ in range(35):
        rig.step(p, head=head)
    tk = rig.step(p)
    assert tk.input.status["crouch"] == "stand"
    assert not tk.input.status["body_turning"] and tk.sup.cmd.facing == 0
    for _ in range(25):
        tk = rig.step(p)
    assert tk.input.status["crouch"] == "bend"


def test_head_reacquisition_drops_pending_step_walk(rig):
    rig.step(ui=(UiAction(UiKind.SET, "step_walk", True),))
    p = Pose(hands={s: rest_hand(s) for s in ("left", "right")})
    for _ in range(70):
        rig.step(p)
    for i in range(25):
        rig.step(replace(p, x=i * .02))
    assert rig.tick.sup.cmd.base.speed > 0
    head = replace(rig.tick.data.frame.head, stamp=replace(rig.tick.data.frame.head.stamp, valid=False))
    for _ in range(30):
        tk = rig.step(replace(p, x=.6), head=head)
        assert tk.sup.cmd.base.mode is Mode.IDLE
    for _ in range(40):
        tk = rig.step(replace(p, x=.6))
        assert tk.sup.cmd.base.mode is Mode.IDLE


def test_panel_pause_cancels_pending_calibration_engage(rig):
    source = rig.core.source
    source._engage_until = rig.tick.t + 5
    tk = rig.step(ui=(UiAction(UiKind.PAUSE),))
    assert tk.input.events == (Event.PAUSE,)
    assert tk.sup.state is State.PAUSED
    for _ in range(15):
        assert rig.step().sup.state is State.PAUSED


def test_stop_during_head_hold_still_reaches_lifecycle(rig):
    head = rig.tick.data.frame.head
    for _ in range(15):
        rig.step(head=head)
    tk = rig.step(head=head, ui=(UiAction(UiKind.STOP),))
    assert Event.STOP in tk.input.events
    assert any(command.stop for command in tk.life.commands)
    assert rig.core.source._engage_until is None
    assert tk.sup.cmd.base.mode is Mode.IDLE


def test_recenter_preserves_reference_without_interrupting_live_controls(rig):
    head = rig.tick.data.frame.head
    rig.fb.epoch += 1
    tk = rig.step(head=head)
    assert tk.input.ready and tk.sup.state is State.ACTIVE
    for _ in range(30):
        tk = rig.step()
    assert tk.input.ready and tk.sup.state is State.ACTIVE
    assert not rig.core.supervisor.resumes_by_itself


def test_assembler_delivery_and_other_snapshots_never_refresh_head_sample(rig):
    from xr_camera_teleop.operator.quest.assembler import XRFrameAssembler
    from xr_camera_teleop.tests.test_quest_assembler import Quest

    asm = XRFrameAssembler()
    asm.connect(99)
    q = Quest(asm)
    initial = q.head(100, x=.1)
    assert q.head(100.4, x=.1) is None  # duplicate delivery does not prove another XR frame
    f = q.ctrl(100.6, right_pos=[.2, 1, -.3])
    assert f.head.stamp == initial.head.stamp
    source = rig.core.source
    assert source.live(100.604, OperatorData(frame=f))
    assert not source._head_fresh(100.604, f)
    # New pose, late delivery: freshness uses mapped client time, never arrival/publication time.
    f = q.head(100.04, delay=.8, x=.11)
    assert f.head.stamp.t == pytest.approx(100.044)
    assert not source._head_fresh(100.84, f)
    f = q.ctrl(101.2, right_pos=[.21, 1, -.3])
    assert f.controllers["right"].stamp.fresh(101.204, .15)
    assert not source.live(101.204, OperatorData(frame=f))
