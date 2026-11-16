"""Generate the small SONIC joint-reference asset; no controller or deployment writes.

    data/sonic-sim-venv/bin/python -m xr_camera_teleop.tools.generate_sonic_bend

--reference accepts the original collision-aware reference.npy for exact provenance.
Without it the same deterministic kinematic solver regenerates the 41 reference rows.
Only the first 75% is used at runtime; this asset contains no torque commands.
"""
from __future__ import annotations

import argparse
import hashlib
import tempfile
from pathlib import Path

import numpy as np

from xr_camera_teleop.paths import ASSETS
from xr_camera_teleop.sonic.telemetry import G1_BODY_JOINTS


def generate(output, reference=None):
    import mujoco
    from xr_camera_teleop.sim import scene_builder
    from xr_camera_teleop.sim.floor_reach import reference_table
    from xr_camera_teleop.sonic import assets
    manifest = assets.load()
    with tempfile.TemporaryDirectory(prefix="sonic-bend-reference-") as private:
        scene = scene_builder.write_scene("flat", manifest.source_root, out_dir=Path(private))
        model = mujoco.MjModel.from_xml_path(str(scene))
        table = np.load(reference) if reference else reference_table(model)
        joints = [model.joint(name).id for name in G1_BODY_JOINTS]
        qa, va = model.jnt_qposadr[joints], model.jnt_dofadr[joints]
        data = mujoco.MjData(model)
        jacobians = []
        for row in table:
            data.qpos[:] = row
            mujoco.mj_forward(model, data)
            local = []
            pelvis_R = data.body("pelvis").xmat.reshape(3, 3)
            for side, arm in (("left", slice(15, 22)), ("right", slice(22, 29))):
                jacp, jacr = np.zeros((3, model.nv)), np.zeros((3, model.nv))
                mujoco.mj_jacBody(model, data, jacp, jacr, model.body(side + "_wrist_yaw_link").id)
                local.append(pelvis_R.T @ jacp[:, va[arm]])
            jacobians.append(local)
        output.parent.mkdir(parents=True, exist_ok=True)
        np.savez_compressed(output, joints=table[:, qa], root_quat=table[:, 3:7],
                            arm_jacobian=jacobians, joint_limits=model.jnt_range[joints],
                            joint_names=G1_BODY_JOINTS, source_commit=manifest.source_commit,
                            reference_sha256=hashlib.sha256(table.astype("<f8").tobytes()).hexdigest(),
                            max_amplitude=.75)
    print(f"{output}: {output.stat().st_size} bytes")


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--reference", type=Path)
    parser.add_argument("--out", type=Path, default=ASSETS / "sonic" / "floor_bend_v1.npz")
    args = parser.parse_args()
    generate(args.out, args.reference)


if __name__ == "__main__":
    main()
