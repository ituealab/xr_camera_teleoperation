"""Controller pinches against actual SONIC Dex3 FK and collision meshes, including physical hand mirroring."""
from itertools import product

import numpy as np
import pytest

from xr_camera_teleop.fullbody.hands import FingerTargets, HandsParams, controller_target
from xr_camera_teleop.fullbody.arms import HandMode
from xr_camera_teleop.fullbody.settings import OperatorSettings
from xr_camera_teleop.fullbody.xr_frame import Controller, Hand, SIDES
from xr_camera_teleop.tools.dex3_grasps import (MODES, build_model, fingertips, joint_ids, load_params,
                                               measure, set_hand, thumb_finger_clearance,
                                               reachable_limits, index_gap_lower_bound_mm, validate_pinches)
from xr_camera_teleop.sim.dex3 import deployment_target

mujoco = pytest.importorskip("mujoco")


@pytest.fixture(scope="module")
def model():
    from xr_camera_teleop.sim.scene_builder import load_config
    from xr_camera_teleop.sonic import assets
    if not (assets.load().source_root / load_config()["base_scene"]).is_file():
        pytest.skip("SONIC checkout not present")
    return build_model()


@pytest.mark.parametrize("side,finger", product(SIDES, ("index", "middle")))
def test_pinch_fingertips_both_approach_and_the_other_finger_obeys_trigger(model, side, finger):
    from dataclasses import replace
    p, data = replace(load_params(), trigger_opens=False), mujoco.MjData(model)
    opened = measure(model, data, side, p.rest_of(side))
    c = Controller(squeeze=1) if finger == "index" else Controller(b=True)
    pinched = measure(model, data, side, controller_target(p, side, c))
    other = "middle" if finger == "index" else "index"
    gap = 29.23935 if finger == "index" else 4.0
    assert pinched["tip_gaps_mm"][finger] == pytest.approx(gap, abs=0.01)
    assert pinched["tip_gaps_mm"][finger] < opened["tip_gaps_mm"][finger] * 0.2
    np.testing.assert_allclose(pinched["clamp_delta_rad"], 0, atol=1e-12)
    assert pinched["tip_gaps_mm"][other] > 65
    assert pinched["thumb_finger_clearance_mm"] > 0.4
    assert pinched["nonadjacent_hand_clearance_mm"] > 0.4
    for moving, min_motion in (("thumb", 0.075), (finger, 0.08)):
        assert np.linalg.norm(np.array(pinched["tips_m"][moving]) - opened["tips_m"][moving]) > min_motion
    np.testing.assert_allclose(pinched["tips_m"][other], opened["tips_m"][other])
    # Thumb cannot reach positive z at the index's x under the current clamp.
    assert pinched["tips_m"]["thumb"][2] < 0
    closed = measure(model, data, side, p.closed_of(side))
    from dataclasses import replace
    mixed = measure(model, data, side, controller_target(p, side, replace(c, trigger=1)))
    assert mixed["tip_gaps_mm"][finger] == pytest.approx(gap, abs=0.01)
    assert mixed["nonadjacent_hand_clearance_mm"] > 0.4
    np.testing.assert_allclose(mixed["tips_m"][other], closed["tips_m"][other])


@pytest.mark.parametrize("mode", MODES)
def test_all_modes_obey_joint_ranges_and_physical_left_right_symmetry(model, mode):
    p, data = load_params(), mujoco.MjData(model)
    tips = {}
    for side in SIDES:
        q = deployment_target(side, controller_target(p, side, MODES[mode]))
        limits = reachable_limits(model, side)
        assert np.all(q >= limits[:, 0]) and np.all(q <= limits[:, 1])
        set_hand(model, data, side, q)
        tips[side] = fingertips(model, data, side)
    for finger in ("thumb", "index", "middle"):
        np.testing.assert_allclose(tips["right"][finger], tips["left"][finger] * [1, -1, 1], atol=1e-3)


@pytest.mark.parametrize("side", SIDES)
def test_every_mode_transition_is_free_of_thumb_finger_penetration(model, side):
    """Use the actual per-joint slew limiter, including pinch swaps and releasing one part of a chord."""
    p = load_params()
    data = mujoco.MjData(model)
    worst = 1
    for start, end in product(MODES.values(), repeat=2):
        ft = FingerTargets(HandsParams(retarget=False, rest=p.rest, closed=p.closed, trigger_opens=p.trigger_opens,
                                      index_pinch=p.index_pinch, middle_pinch=p.middle_pinch))
        for tick in range(70):
            ft.step(tick * 0.02, {s: Hand() for s in SIDES},
                    {s: HandMode.CONTROLLER for s in SIDES}, OperatorSettings(), {side: start})
        effective = deployment_target(side, controller_target(p, side, start))
        for tick in range(70, 140):
            out = ft.step(tick * 0.02, {s: Hand() for s in SIDES},
                          {s: HandMode.CONTROLLER for s in SIDES}, OperatorSettings(), {side: end})
            # Ideal state feedback at the previous command; include SONIC's delta clamp as well.
            effective = deployment_target(side, getattr(out, side), current=effective)
            set_hand(model, data, side, effective)
            worst = min(worst, thumb_finger_clearance(model, data, side))
        np.testing.assert_allclose(getattr(out, side), controller_target(p, side, end), atol=1e-9)
        np.testing.assert_allclose(effective, deployment_target(side, controller_target(p, side, end)), atol=1e-9)
    assert worst > -0.0005, worst


def test_ik_reproduces_pinch_targets_independently_for_each_physical_hand(model):
    pytest.importorskip("scipy")
    from xr_camera_teleop.tools.dex3_grasps import fit_pinches
    fitted = fit_pinches(model, load_params())
    for side in SIDES:
        for finger in ("index", "middle"):
            info = fitted[side][finger]
            assert info["tip_gaps_mm"][finger] == pytest.approx(29.23935 if finger == "index" else 4, abs=1e-5)
            assert info["fingertip_pinch_passed"] == (finger == "middle")
            np.testing.assert_allclose(info["q"], load_params().pinch_of(side, finger), atol=2e-6)


def test_interrupted_transitions_and_analog_trigger_remain_clear(model):
    from dataclasses import replace
    p = replace(load_params(), retarget=False)
    ft, data, rng = FingerTargets(p), mujoco.MjData(model), np.random.default_rng(7)
    controls = list(MODES.values())
    effective = {s: deployment_target(s, p.rest_of(s)) for s in SIDES}
    worst = 1
    for tick in range(1500):
        if tick % 9 == 0:
            c = replace(controls[rng.integers(len(controls))], trigger=float(rng.uniform()))
        out = ft.step(tick * 0.02, {s: Hand() for s in SIDES},
                      {s: HandMode.CONTROLLER for s in SIDES}, OperatorSettings(), {s: c for s in SIDES})
        for side in SIDES:
            effective[side] = deployment_target(side, getattr(out, side), current=effective[side])
            set_hand(model, data, side, effective[side])
            worst = min(worst, thumb_finger_clearance(model, data, side))
    assert worst > -0.0005, worst


@pytest.mark.parametrize("side", SIDES)
def test_former_unreachable_pinch_is_measured_after_actual_deployment_clamp(model, side):
    p, data = load_params(), mujoco.MjData(model)
    old = np.array([-1.491700, 0.648875, 0.777253, 0, 0, -0.431054, -1.569015])
    if side == "right":
        old[1:] *= -1
    info = measure(model, data, side, old)
    assert info["q"][0] == -1.05
    assert info["clamp_delta_rad"][0] == pytest.approx(0.4417)
    assert info["tip_gaps_mm"]["index"] == pytest.approx(32.26893, abs=1e-4)
    improved = measure(model, data, side, p.pinch_of(side, "index"))
    assert improved["tip_gaps_mm"]["index"] < info["tip_gaps_mm"]["index"] - 3


@pytest.mark.parametrize("side", SIDES)
def test_index_geometry_rules_out_four_mm_pinch_independent_of_solver(model, side):
    lower_bound = index_gap_lower_bound_mm(model, side)
    assert lower_bound > 16  # an impossibility bound, not a claim the numerical 29.24 mm is a proven optimum
    limits, rng, data = reachable_limits(model, side), np.random.default_rng(3), mujoco.MjData(model)
    for _ in range(100):
        info = measure(model, data, side, rng.uniform(limits[:, 0], limits[:, 1]))
        assert info["tip_gaps_mm"]["index"] >= lower_bound


def test_acceptance_does_not_confuse_reachable_commands_with_a_successful_index_pinch(model):
    report = validate_pinches(model, load_params())
    assert report["passed"] is False
    for side in SIDES:
        assert all(info["target_survives_clamp"] for info in report["hands"][side].values())
        assert report["hands"][side]["index"]["fingertip_pinch_passed"] is False
        assert report["hands"][side]["middle"]["fingertip_pinch_passed"] is True
