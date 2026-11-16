"""Actual independent MuJoCo dynamics; geometric reach alone must not pass this test."""
import numpy as np
import pytest

mujoco = pytest.importorskip("mujoco")
pytest.importorskip("osqp")
from xr_camera_teleop.sim.floor_reach import Geometry, TorqueController, interpolate, reference_table
from xr_camera_teleop.sim import scene_builder
from xr_camera_teleop.sonic import assets


@pytest.fixture(scope="module")
def reference(tmp_path_factory):
    root = assets.load().source_root
    if not (root / scene_builder.load_config()["base_scene"]).is_file():
        pytest.skip("local SONIC G1 model is absent")
    scene = scene_builder.write_scene("flat", root, out_dir=tmp_path_factory.mktemp("floor-scene"))
    model = mujoco.MjModel.from_xml_path(str(scene))
    model.opt.timestep = .002
    return model, reference_table(model)


def test_reference_checks_real_hand_geometry_limits_and_collisions(reference):
    m, table = reference
    d, g = mujoco.MjData(m), Geometry(m)
    joints = np.arange(1, m.njnt)
    for q in table:
        d.qpos[:] = q
        mujoco.mj_forward(m, d)
        angles = q[m.jnt_qposadr[joints]]
        assert np.all(angles >= m.jnt_range[joints, 0] - 1e-8)
        assert np.all(angles <= m.jnt_range[joints, 1] + 1e-8)
        assert g.unwanted_penetration(d) < .003
        assert g.support_margin(d) > .02
    assert 0. <= g.clearance(d) < .015


def test_free_base_torque_driven_bend_hold_and_return(reference):
    m, table = reference
    d, g = mujoco.MjData(m), Geometry(m)
    d.qpos[:] = table[0]  # initialization only: never pose a state inside the dynamics loop
    mujoco.mj_forward(m, d)
    controller = TorqueController(m, d)
    feet0 = d.xpos[g.feet].copy()
    hold = []
    for k in range(12000):
        t = k * m.opt.timestep
        a = (0. if t < 1 else .5 - .5 * np.cos(np.pi * min(1., (t - 1) / 8)) if t < 9
             else 1. if t < 14 else .5 + .5 * np.cos(np.pi * min(1., (t - 14) / 8)))
        if k % 5 == 0:
            controller.step(interpolate(table, a), touch=a > .995)
        mujoco.mj_step(m, d)
        if k % 50:
            continue
        mujoco.mj_forward(m, d)
        assert np.all(np.isfinite(d.qpos)) and d.qpos[2] > .2
        assert not np.any(d.xfrc_applied) and not np.any(d.qfrc_applied)
        assert np.max(np.linalg.norm(d.xpos[g.feet] - feet0, axis=1)) < .01
        assert g.support_margin(d) > .015
        assert g.unwanted_penetration(d) < .003
        if 11 < t < 14:
            hold.append([g.clearance(d, side) for side in ("left", "right")])
    assert np.max(np.median(hold, axis=0)) < .015
    assert d.qpos[2] > .70 and np.linalg.norm(d.qvel[:3]) < .05
    assert controller.max_torque_fraction <= 1.001
