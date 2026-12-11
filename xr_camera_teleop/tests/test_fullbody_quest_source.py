"""fullbody/quest_source.py inside the real NodeCore with a stand-in SONIC, driven by the synthetic operator
(tools/xr_synth.py): calibration + engage, gestures, panel actions, WALK / HANDS, crouch, lock, recenter, replay."""
import math
from dataclasses import replace

import numpy as np
import pytest

from xr_camera_teleop.fullbody.hands import FingerTargets, HandsParams
from xr_camera_teleop.fullbody.node import NodeCore, load_config
from xr_camera_teleop.fullbody.quest_source import QuestParams, QuestSource
from xr_camera_teleop.fullbody.settings import UiAction, UiKind
from xr_camera_teleop.fullbody.types import Event, Mode, OperatorData, State, WALKING
from xr_camera_teleop.tools.quest_offline import StandInSonic
from xr_camera_teleop.tools.xr_synth import (FrameBuilder, Pad, Script, controller_pads, intro, rest_hand,
                                             sample_times)
from xr_camera_teleop.fullbody.xr_frame import SIDES

CFG = load_config()["fullbody"]
DT = 0.02


class FakeRetarget:
    def __call__(self, side, points):
        return np.full(7, 0.5)


def make_core():
    p = QuestParams.from_config(CFG["quest"])
    return NodeCore(QuestSource(p, FingerTargets(p.hands, FakeRetarget())), CFG)


def run(sc: Script, core=None, ui=None, settings_at=None, seed=0):
    """Tick the node over a script's frames. ui: {time: [UiAction]}; returns (core, ticks)."""
    core = core or make_core()
    fb, times = FrameBuilder(), sample_times(sc.duration, seed)
    sonic, tick, ticks, k, frame = StandInSonic(), None, [], 0, None
    ui = dict(ui or {})
    for i in range(int(sc.duration / DT)):
        now = i * DT
        while k < len(times) and times[k] <= now:
            p = sc.at(float(times[k]))
            if not p.stall:
                frame = fb.frame(float(times[k]), p)
            k += 1
        acts = tuple(a for t in [t for t in ui if t <= now] for a in ui.pop(t))
        tick = core.step(now, OperatorData(frame=frame, ui=acts), sonic.obs(now, tick))
        ticks.append(tick)
    return core, ticks


def first(ticks, pred):
    return next((k for k, tk in enumerate(ticks) if pred(tk)), None)


def test_hold_a_calibrates_starts_and_engages():
    sc = intro(Script()).hold(2.0, "after")
    core, ticks = run(sc)
    ev = [(k * DT, e) for k, tk in enumerate(ticks) for e in tk.input.events]
    assert [e for _, e in ev] == [Event.START, Event.ENGAGE]
    assert ev[0][0] == pytest.approx(2.0 + 1.0, abs=0.1)                      # A pressed at 2 s, held 1 s
    assert ticks[-1].sup.state is State.ACTIVE and ticks[-1].input.ready
    st = ticks[int(2.5 / DT)].input.status
    assert st["mode"] == "walk" and 0.4 < st["calibrating"] < 0.6           # hold progress for the HUD
    assert ticks[-1].input.status["hand_left"] == "controller" and "calibrating" not in ticks[-1].input.status
    assert all(isinstance(v, (str, bool, int, float)) for v in ticks[-1].input.status.values())


def test_short_press_pauses_and_resumes_and_stop_combo_freezes():
    sc = intro(Script()).press(0.2, "pause", a=True).hold(1.0).press(0.2, "resume", a=True).hold(1.0)
    sc.press(1.0, "stop", a=True, b=True).hold(1.0)
    _, ticks = run(sc)
    ev = [e for tk in ticks for e in tk.input.events]
    assert ev == [Event.START, Event.ENGAGE, Event.PAUSE, Event.RESUME, Event.PAUSE]   # the combo freezes, SONIC runs
    assert ticks[-1].sup.state is State.PAUSED


def test_panel_actions_map_to_events_and_calibrate_engages():
    sc = Script().hold(8.0, "stand", pads=controller_pads())
    ui = {1.0: [UiAction(UiKind.START, seq=1)], 2.5: [UiAction(UiKind.CALIBRATE, seq=2)],
          5.0: [UiAction(UiKind.SET, key="lean_gain", value=0.5, seq=3), UiAction(UiKind.PAUSE, seq=4)],
          6.0: [UiAction(UiKind.RESUME, seq=5)], 7.0: [UiAction(UiKind.STOP, seq=6)]}
    _, ticks = run(sc, ui=ui)
    ev = [(round(k * DT, 2), e) for k, tk in enumerate(ticks) for e in tk.input.events]
    assert [e for _, e in ev] == [Event.START, Event.ENGAGE, Event.PAUSE, Event.RESUME, Event.STOP]
    assert 2.5 <= ev[1][0] < 3.0                                             # calibrated on the last second
    assert ticks[int(5.5 / DT)].data.settings.lean_gain == 0.5               # SET is the node's


def test_take_control_while_active_and_recenter_preserves_reference():
    sc = intro(Script()).ramp(1.0, "turn", body_yaw=math.radians(60)).hold(2.0).press(1.3, "recal", a=True).hold(2.0)
    core, ticks = run(sc)
    ev = [e for tk in ticks for e in tk.input.events]
    assert ev == [Event.START, Event.ENGAGE, Event.PAUSE, Event.ENGAGE]
    facing = [tk.sup.cmd.facing for tk in ticks]
    k = first(ticks, lambda tk: tk.input.events == (Event.PAUSE, Event.ENGAGE))
    assert facing[-1] == pytest.approx(facing[k - 1], abs=1e-9)              # re-anchored: no turn
    # recenter: a new epoch invalidates the calibration -> not ready -> PAUSED
    fb_core = core
    sc2 = Script().hold(1.0, "same", pads=controller_pads())
    fb = FrameBuilder(epoch=1)
    sonic = StandInSonic()
    sonic.t_start, sonic.t_ctrl = 0.0, 0.0
    tick = fb_core.step(100.0, OperatorData(frame=fb.frame(100.0, sc2.at(0.0))), sonic.obs(100.0, None))
    assert tick.input.ready and tick.sup.state is State.ACTIVE


def test_walk_mode_walks_with_the_controller_arms_hands_mode_tracks_and_stands():
    sc = intro(Script()).stick(2.0, 0.0, 1.0, "walk")
    sc.to_hands({s: rest_hand(s) for s in SIDES}).hold(3.0, "hands")
    _, ticks = run(sc)
    k_walk = int((sc.segments[3].t0 + 1.5) / DT)
    tk = ticks[k_walk]
    assert tk.sup.cmd.base.mode in WALKING and tk.sup.cmd.base.velocity[0] > 0.35
    assert tk.input.status["hand_left"] == "controller" == tk.input.status["hand_right"]
    end = ticks[-1]
    assert end.input.status["mode"] == "hands" and end.sup.cmd.base.mode is Mode.IDLE
    assert end.input.status["hand_left"] == "tracked" == end.input.status["hand_right"]
    assert np.allclose(end.sup.cmd.hands.left, 0.5)                          # fingers from the retarget
    assert end.sup.state is State.ACTIVE                                     # the switch stall auto-resumed


def test_glance_moves_neither_heading_nor_hands():
    hands = {s: rest_hand(s) for s in SIDES}
    sc = intro(Script()).to_hands(hands).hold(3.0, "still")
    sc.add("glance", 4.0, lambda t, s: replace(s, head_yaw=math.radians(15) * math.sin(2 * math.pi * 0.5 * t)))
    _, ticks = run(sc)
    k = int(sc.segments[-2].t1 / DT)
    still = ticks[k - 1].sup.cmd
    for tk in ticks[k:]:
        assert tk.sup.cmd.facing == still.facing
        assert np.allclose(tk.sup.cmd.upper.left, still.upper.left, atol=2e-3)


def test_crouch_squats_and_locks_heading():
    sc = intro(Script()).hold(1.0).ramp(1.0, "crouch", drop=0.3).hold(2.0, "squat")
    _, ticks = run(sc)
    end = ticks[-1]
    assert end.motion is not None and end.sup.cmd.base.mode is Mode.IDLE
    assert end.input.status["crouch"] == "bend" and end.input.status["heading_lock"] is True


def test_heading_lock_last_writer_wins():
    # The lock is on by default: one controller's A+B chord toggles it, independently of B's pinch.
    sc = intro(Script()).hold(1.0)
    for _ in range(2):
        sc.hold(0.2, "A+B", pads={"left": Pad(), "right": Pad(a=True, b=True)})
        sc.hold(0.5, pads=controller_pads())
    sc.ramp(2.0, "turn", body_yaw=math.radians(90)).hold(2.0)
    core, ticks = run(sc)
    assert ticks[-1].input.status["heading_lock"] is True
    turn = next(s for s in sc.segments if s.name == "turn")
    assert ticks[-1].sup.cmd.facing == pytest.approx(ticks[int(turn.t0 / DT)].sup.cmd.facing)


def test_same_input_same_output():
    sc = intro(Script()).stick(1.0, 0.3, 0.8).to_hands({s: rest_hand(s) for s in SIDES}).hold(1.0)
    _, a = run(sc)
    _, b = run(sc)
    for x, y in zip(a, b):
        assert x.planner.keys() == y.planner.keys()
        assert all(np.array_equal(np.asarray(x.planner[k]), np.asarray(y.planner[k])) for k in x.planner)
        assert x.input.status == y.input.status


def test_step_walk_on_hands_mode_steps_walk_the_robot_and_leans_do_not():
    hands = {s: rest_hand(s) for s in SIDES}
    sc = intro(Script()).to_hands(hands).hold(2.0, "still")
    sc.ramp(1.0, "lean", lean_pitch=math.radians(25)).hold(2.5, "leaning").ramp(1.0, "back", lean_pitch=0.0)
    sc.hold(1.5, "upright")
    t_lean = (sc.segments[-5].t0, sc.segments[-1].t1)
    sc.ramp(0.8, "step", x=0.3).hold(3.0, "stepped")
    on = UiAction(UiKind.SET, "step_walk", True, t=0.0, seq=99)
    core, ticks = run(sc, ui={0.5: [on]})
    lean = ticks[int(t_lean[0] / DT):int(t_lean[1] / DT)]
    assert all(tk.sup.cmd.base.mode is Mode.IDLE for tk in lean)
    assert all(tk.input.status["steps"] == 0 for tk in lean)
    walk = [tk for tk in ticks[int(t_lean[1] / DT):] if tk.sup.cmd.base.mode in WALKING]
    assert walk and all(tk.sup.cmd.base.velocity[0] > 0.3 and abs(tk.sup.cmd.base.velocity[1]) < 0.05 for tk in walk)
    assert ticks[-1].input.status["steps"] == 1 and ticks[-1].sup.cmd.base.mode is Mode.IDLE
    assert ticks[-1].input.status["lean_pitch_deg"] == pytest.approx(0.0, abs=1.0)    # the step is not a lean


def test_hands_mode_by_default_never_walks_but_leans_and_crouches():
    """HANDS mode gives no xy targets (user decision 2026-11-13): the operator's own steps move nothing, a lean
    still bends the torso and a crouch still squats."""
    hands = {s: rest_hand(s) for s in SIDES}
    sc = intro(Script()).to_hands(hands).hold(2.0, "still").ramp(0.8, "step", x=0.3).hold(3.0, "stepped")
    sc.ramp(1.0, "lean", lean_pitch=math.radians(20)).hold(2.0, "leaning")
    sc.ramp(1.0, "up", lean_pitch=0.0).ramp(1.0, "crouch", drop=0.25).hold(2.0, "crouched")
    _, ticks = run(sc)
    seg = {x.name: x for x in sc.segments}
    assert not any(tk.sup.cmd.base.mode in WALKING for tk in ticks[int(seg["still"].t0 / DT):])
    assert ticks[int(seg["leaning"].t1 / DT) - 1].input.status["lean_pitch_deg"] > 15.0
    assert ticks[int(seg["crouched"].t1 / DT) - 1].motion is not None
    ticks = ticks[:int(seg["stepped"].t1 / DT)]
    st = ticks[-1].input.status
    assert st["steps"] == 0 and abs(st["lean_pitch_deg"]) < 3.0                # the stance still follows: no lean


def test_right_stick_turns_left_stick_walks_one_controller_walks():
    sc = intro(Script()).hold(1.0, "still")
    sc.hold(2.0, "turn right", pads={"left": Pad(), "right": Pad(stick=(1.0, 0.0))})
    sc.hold(1.0, "stop", pads=controller_pads())
    sc.hold(2.0, "walk left stick", pads={"left": Pad(stick=(0.0, 1.0)), "right": Pad()})
    sc.hold(1.0, "stop 2", pads=controller_pads())
    sc.hold(2.0, "one controller", pads={"right": Pad(stick=(0.0, 1.0))})
    _, ticks = run(sc)
    seg = {s.name: s for s in sc.segments}
    at = lambda t: ticks[int(t / DT)]
    turned = math.degrees(at(seg["stop"].t1).sup.cmd.facing - at(seg["turn right"].t0).sup.cmd.facing)
    assert -125.0 < turned < -100.0                                     # 60 deg/s for 2 s, to the right
    assert all(at(t).sup.cmd.base.mode is Mode.IDLE for t in np.arange(seg["turn right"].t0, seg["stop"].t1, 0.1))
    for name in ("walk left stick", "one controller"):
        tk = at(seg[name].t0 + 1.5)
        assert tk.sup.cmd.base.mode in WALKING and tk.sup.cmd.base.velocity[0] > 0.35
    assert at(seg["walk left stick"].t1).sup.cmd.facing == at(seg["walk left stick"].t0).sup.cmd.facing


def test_a_trigger_held_closes_that_hand_and_released_opens_it():
    """With the controllers the arms follow them; a trigger held moves that side's Dex3 hand between its idle pose and
    the opposite one, its release returns it (the trigger has no other job). hands.trigger_opens (the deployed
    default) inverts it: the idle hand is the fist and the trigger opens it. With the controller arms knob off the
    arms park and the trigger still drives the hand."""
    P = QuestParams.from_config(CFG["quest"]).hands
    idle, pressed = ((P.closed_of, P.rest_of) if P.trigger_opens else (P.rest_of, P.closed_of))
    sc = intro(Script()).hold(1.0, "held")
    sc.add("right trigger", 1.5, lambda t, s: replace(s, pads={**s.pads, "right": replace(s.pads["right"], trigger=True)}))
    sc.add("released", 1.5, lambda t, s: replace(s, pads={**s.pads, "right": replace(s.pads["right"], trigger=False)}))
    _, ticks = run(sc)
    seg = {x.name: x for x in sc.segments}
    at = lambda name: ticks[int(seg[name].t1 / DT) - 1]
    assert at("held").input.status["hand_right"] == "controller"
    assert np.allclose(at("held").sup.cmd.hands.right, idle("right"), atol=1e-6)
    assert np.allclose(at("right trigger").sup.cmd.hands.right, pressed("right"), atol=1e-6)
    assert np.allclose(at("right trigger").sup.cmd.hands.left, idle("left"), atol=1e-6)    # the other hand stays
    assert np.allclose(at("released").sup.cmd.hands.right, idle("right"), atol=1e-6)
    off = UiAction(UiKind.SET, "controller_arms", False, t=0.0, seq=98)
    _, ticks = run(sc, ui={0.5: [off]})
    at = lambda name: ticks[int(seg[name].t1 / DT) - 1]
    assert at("right trigger").input.status["hand_right"] == "parked"
    assert np.allclose(at("right trigger").sup.cmd.hands.right, pressed("right"), atol=1e-6)


def test_a_failed_recalibration_takes_over_with_the_calibration_in_place():
    """Panel "Kalibre et ve devral" while paused, the operator looking down: calibration is rejected, but the robot
    is engaged with the calibration it has instead of staying PAUSED (2026-11-13 session)."""
    sc = intro(Script()).hold(2.0, "active")
    sc.press(0.3, "pause (A short)", a=True).hold(1.0, "paused")
    sc.add("look down", 8.0, lambda t, s: replace(s, head_pitch=math.radians(40)))
    cal = UiAction(UiKind.CALIBRATE, t=0.0, seq=97)
    core, ticks = run(sc, ui={sc.segments[-1].t0 + 0.5: [cal]})
    seg = {x.name: x for x in sc.segments}
    assert ticks[int(seg["paused"].t1 / DT) - 1].sup.state.value == "paused"
    assert "calibration_error" not in ticks[int((seg["look down"].t0 + 2.0) / DT)].input.status
    assert ticks[-1].sup.state.value == "active"


def test_all_grasps_and_release_through_quest_source_do_not_pause_or_change_heading():
    from xr_camera_teleop.fullbody.hands import controller_target
    from xr_camera_teleop.tools.dex3_grasps import MODES
    sc = intro(Script()).hold(1.0)
    for name, c in MODES.items():
        sc.hold(1.5, name, pads={s: Pad(trigger=bool(c.trigger), squeeze=bool(c.squeeze), b=c.b) for s in SIDES})
    sc.hold(1.5, "released", pads=controller_pads())
    _, ticks = run(sc)
    assert [e for tk in ticks for e in tk.input.events] == [Event.START, Event.ENGAGE]
    for segment in sc.segments:
        if segment.name not in MODES and segment.name != "released":
            continue
        tk = ticks[int(segment.t1 / DT) - 1]
        control = MODES.get(segment.name, MODES["open"])
        for side in SIDES:
            np.testing.assert_allclose(getattr(tk.sup.cmd.hands, side), controller_target(
                QuestParams.from_config(CFG["quest"]).hands, side, control), atol=1e-6)
        assert tk.sup.state is State.ACTIVE and tk.input.status["heading_lock"] is True


def test_automatic_reference_accepts_downward_gaze_without_starting_robot():
    sc = Script().hold(1.0, pads=controller_pads(), head_pitch=math.radians(55))
    core, ticks = run(sc)
    assert ticks[-1].input.ready
    assert not any(t.input.events for t in ticks)
    assert all(t.sup.state is State.OFF for t in ticks)
    assert 'calibration_error' not in ticks[-1].input.status


def test_missing_frame_preserves_reference_and_fresh_reacquisition():
    core, ticks = run(intro(Script()).hold(1.0))
    cal = core.source.cal
    src = core.source
    missing = src.step(20., OperatorData(frame=None), State.ACTIVE)
    assert missing.ready and not missing.live and src.cal is cal
    fb = FrameBuilder()
    frame = fb.frame(20.02, Script().hold(1., pads=controller_pads()).at(0.))
    recovered = src.step(20.02, OperatorData(frame=frame), State.PAUSED)
    assert recovered.ready and recovered.live and src.cal is cal


def test_take_control_recalibrates_current_pose_and_keeps_fingers():
    sc = intro(Script()).ramp(1., 'lower', drop=.45).hold(3., 'low')
    sc.hold(2., 'closed', pads=controller_pads(trigger=True))
    sc.hold(2., 'open', pads=controller_pads())
    core, ticks = run(sc, ui={sc.segments[-2].t0: [UiAction(UiKind.CALIBRATE, seq=99)]})
    low = [t for t in ticks if t.t >= sc.segments[-2].t0]
    assert all(t.input.ready for t in low)
    assert core.source.cal.h0 < 1.4
    assert low[-1].input.status['crouch'] == 'stand'
    assert core.source.cal.t > sc.segments[-2].t0 - .1
    closed = ticks[int((sc.segments[-2].t1-.1)/DT)]
    assert np.linalg.norm(closed.sup.cmd.hands.left-ticks[-1].sup.cmd.hands.left) > .5


def test_recenter_transforms_reference_without_losing_bend_or_hand_control():
    from xr_camera_teleop.fullbody.frames import pose, rot_z
    sc = intro(Script()).ramp(1., 'lower', drop=.4).hold(3.)
    core, ticks = run(sc)
    src = core.source
    before = ticks[-1]
    frame = before.data.frame
    transform = pose(rot_z(.8), [1., -.3, 0.])
    frame = replace(frame, epoch=frame.epoch+1, seq=frame.seq+1,
                    head=replace(frame.head, T=transform @ frame.head.T),
                    controllers={s: replace(c, T=transform @ c.T) for s,c in frame.controllers.items()})
    result = src.step(before.t+.001, OperatorData(frame=frame), State.ACTIVE)
    assert result.ready and result.live
    assert result.status['crouch'] == 'bend'
    assert result.status['neck_drop_m'] == pytest.approx(before.input.status['neck_drop_m'], abs=.002)
    assert result.status['hand_left'] == result.status['hand_right'] == 'controller'


def test_headset_on_desk_does_not_become_standing_reference():
    sc = Script().hold(2., 'desk', drop=.65, pads={})
    sc.hold(.01, pads=controller_pads()).ramp(1., 'put on', drop=0.).hold(1., 'wearing')
    sc.press(1.3, 'take control', a=True).hold(2.)
    sc.ramp(1., 'crouch', drop=.4).hold(4.)
    core, ticks = run(sc)
    assert not any(t.input.ready for t in ticks if t.t < 2.)
    assert core.source.cal.h0 > 1.5
    assert ticks[-1].motion is not None and ticks[-1].input.status['crouch'] == 'bend'


def test_low_initial_reference_learns_rise_then_allows_crouch():
    sc = Script().hold(1., 'initially low', drop=.65, pads=controller_pads())
    sc.ramp(1., 'rise', drop=0.).hold(1., 'natural standing')
    sc.press(1.3, 'take control', a=True).hold(2.)
    sc.ramp(1., 'crouch', drop=.4).hold(4.)
    core, ticks = run(sc)
    assert ticks[40].input.ready
    assert core.source.cal.h0 > 1.5
    assert ticks[-1].motion is not None and ticks[-1].input.status['neck_drop_m'] > .35


def test_headset_only_after_putting_controllers_down_cannot_keep_bending():
    sc = intro(Script()).hold(1.)
    sc.hold(2., 'headset on desk', pads={}, hands={}, drop=.7)
    sc.hold(2., 'reacquired', pads=controller_pads(), drop=0.)
    core,ticks=run(sc)
    lost_end=ticks[int((sc.segments[-2].t1-.1)/DT)]
    assert lost_end.input.ready and not lost_end.input.live
    assert lost_end.sup.state is State.PAUSED
    assert not lost_end.input.status['controls_available']
    assert ticks[-1].input.ready and ticks[-1].input.live
    assert ticks[-1].sup.state is State.ACTIVE
