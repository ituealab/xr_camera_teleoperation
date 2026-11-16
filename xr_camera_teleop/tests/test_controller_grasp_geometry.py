"""Controller pinches against actual SONIC Dex3 FK and collision meshes, including physical hand mirroring."""
from itertools import product

import numpy as np
import pytest

from xr_camera_teleop.fullbody.hands import FingerTargets, HandsParams, controller_target
from xr_camera_teleop.fullbody.arms import HandMode
from xr_camera_teleop.fullbody.settings import OperatorSettings
from xr_camera_teleop.fullbody.xr_frame import Controller, Hand, SIDES
from xr_camera_teleop.tools.dex3_grasps import (MODES, build_model, fingertips, joint_ids, load_params,
                                               measure, set_hand, thumb_finger_clearance)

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
    p, data = load_params(), mujoco.MjData(model)
    opened = measure(model, data, side, p.rest_of(side))
    c = Controller(squeeze=1) if finger == "index" else Controller(b=True)
    pinched = measure(model, data, side, controller_target(p, side, c))
    other = "middle" if finger == "index" else "index"
    assert pinched["tip_gaps_mm"][finger] == pytest.approx(4.0, abs=0.1)
    assert pinched["tip_gaps_mm"][finger] < opened["tip_gaps_mm"][finger] * 0.03
    assert pinched["tip_gaps_mm"][other] > 65
    assert pinched["thumb_finger_clearance_mm"] > 0.4
    for moving, min_motion in (("thumb", 0.12), (finger, 0.08)):
        assert np.linalg.norm(np.array(pinched["tips_m"][moving]) - opened["tips_m"][moving]) > min_motion
    np.testing.assert_allclose(pinched["tips_m"][other], opened["tips_m"][other])
    # Orientation comes from geometry: physical index is at wrist z>0, physical middle at z<0.
    assert np.sign(pinched["tips_m"]["thumb"][2]) == (1 if finger == "index" else -1)
    closed = measure(model, data, side, p.closed_of(side))
    from dataclasses import replace
    mixed = measure(model, data, side, controller_target(p, side, replace(c, trigger=1)))
    assert mixed["tip_gaps_mm"][finger] == pytest.approx(4.0, abs=0.1)
    np.testing.assert_allclose(mixed["tips_m"][other], closed["tips_m"][other])


@pytest.mark.parametrize("mode", MODES)
def test_all_modes_obey_joint_ranges_and_physical_left_right_symmetry(model, mode):
    p, data = load_params(), mujoco.MjData(model)
    tips = {}
    for side in SIDES:
        q = controller_target(p, side, MODES[mode])
        limits = model.jnt_range[joint_ids(model, side)]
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
        ft = FingerTargets(HandsParams(retarget=False, rest=p.rest, closed=p.closed,
                                      index_pinch=p.index_pinch, middle_pinch=p.middle_pinch))
        for tick in range(70):
            ft.step(tick * 0.02, {s: Hand() for s in SIDES},
                    {s: HandMode.CONTROLLER for s in SIDES}, OperatorSettings(), {side: start})
        for tick in range(70, 140):
            out = ft.step(tick * 0.02, {s: Hand() for s in SIDES},
                          {s: HandMode.CONTROLLER for s in SIDES}, OperatorSettings(), {side: end})
            set_hand(model, data, side, getattr(out, side))
            worst = min(worst, thumb_finger_clearance(model, data, side))
        np.testing.assert_allclose(getattr(out, side), controller_target(p, side, end), atol=1e-9)
    assert worst > -0.0005, worst


def test_ik_reproduces_pinch_targets_independently_for_each_physical_hand(model):
    pytest.importorskip("scipy")
    from xr_camera_teleop.tools.dex3_grasps import fit_pinches
    fitted = fit_pinches(model, load_params())
    for side in SIDES:
        for finger in ("index", "middle"):
            info = fitted[side][finger]
            assert info["tip_gaps_mm"][finger] == pytest.approx(4, abs=1e-5)
            np.testing.assert_allclose(info["q"], load_params().pinch_of(side, finger), atol=2e-6)


def test_interrupted_transitions_and_analog_trigger_remain_clear(model):
    from dataclasses import replace
    p = replace(load_params(), retarget=False)
    ft, data, rng = FingerTargets(p), mujoco.MjData(model), np.random.default_rng(7)
    controls = list(MODES.values())
    worst = 1
    for tick in range(1500):
        if tick % 9 == 0:
            c = replace(controls[rng.integers(len(controls))], trigger=float(rng.uniform()))
        out = ft.step(tick * 0.02, {s: Hand() for s in SIDES},
                      {s: HandMode.CONTROLLER for s in SIDES}, OperatorSettings(), {s: c for s in SIDES})
        for side in SIDES:
            set_hand(model, data, side, getattr(out, side))
            worst = min(worst, thumb_finger_clearance(model, data, side))
    assert worst > -0.0005, worst
