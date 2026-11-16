"""Offscreen Dex3 controller grasp gallery and repeatable MuJoCo fingertip IK.

    MUJOCO_GL=egl data/sonic-sim-venv/bin/python -m xr_camera_teleop.tools.dex3_grasps
    data/sonic-sim-venv/bin/python -m xr_camera_teleop.tools.dex3_grasps --fit

Uses a private MjModel/MjData, never DDS, sockets, a viewer, or the running simulator.
PNG pairs show both physical hands. metrics.json records motor targets, wrist-local tips,
tip distances and collision-mesh clearance. Colors: thumb orange, index blue, middle green.
"""
from __future__ import annotations

import argparse
import json
import os
from pathlib import Path

import numpy as np

from xr_camera_teleop.fullbody.hands import HandsParams, controller_target
from xr_camera_teleop.fullbody.xr_frame import Controller, SIDES
from xr_camera_teleop.paths import CONFIGS, DATA

JOINTS = ("thumb_0", "thumb_1", "thumb_2", "middle_0", "middle_1", "index_0", "index_1")
MODES = {
    "open": Controller(),
    "full_close": Controller(trigger=1.0),
    "index_pinch": Controller(squeeze=1.0),
    "middle_pinch": Controller(b=True),
    "full_close_index": Controller(trigger=1.0, squeeze=1.0),
    "full_close_middle": Controller(trigger=1.0, b=True),
    "both_pinches": Controller(squeeze=1.0, b=True),
    "full_close_both_pinches": Controller(trigger=1.0, squeeze=1.0, b=True),
}
COLORS = {"thumb": (0.95, 0.57, 0.17, 1), "index": (0.24, 0.64, 0.94, 1),
          "middle": (0.29, 0.79, 0.52, 1)}


def load_params(path=CONFIGS / "fullbody.yaml") -> HandsParams:
    import yaml
    return HandsParams.from_config(yaml.safe_load(Path(path).read_text())["quest"]["hands"])


def build_model():
    """The same upstream G1/Dex3 geometry and hardware zero as the live scene; no scene files written."""
    import mujoco
    from xr_camera_teleop.sim.scene_builder import build_spec, load_config
    from xr_camera_teleop.sonic import assets

    spec = build_spec(load_config(), "flat", assets.load().source_root)
    spec.visual.global_.offwidth, spec.visual.global_.offheight = 720, 640
    for side in SIDES:
        sign = -1 if side == "left" else 1
        eye = np.array([0.16, sign * 0.36, 0.12])
        back = eye - [0.12, sign * 0.03, 0.0]
        back /= np.linalg.norm(back)
        right = np.cross([1, 0, 0], back)
        right /= np.linalg.norm(right)
        rotation = np.column_stack((right, np.cross(back, right), back))
        quat = np.empty(4)
        mujoco.mju_mat2Quat(quat, rotation.ravel())
        spec.body(f"{side}_wrist_yaw_link").add_camera(
            name=f"grasp_{side}", pos=eye, quat=quat, fovy=38)
    return spec.compile()


def joint_ids(model, side):
    return np.array([model.joint(f"{side}_hand_{j}_joint").id for j in JOINTS])


def set_hand(model, data, side, q):
    import mujoco
    data.qpos[model.jnt_qposadr[joint_ids(model, side)]] = q
    mujoco.mj_forward(model, data)


def fingertips(model, data, side):
    """URDF tip frames: thumb ±50 mm along y; other distal tips +50 mm along x, in wrist_yaw frame."""
    wrist = data.body(f"{side}_wrist_yaw_link")
    out = {}
    for finger, link, offset in (("thumb", "thumb_2", [0, -0.05 if side == "left" else 0.05, 0]),
                                  ("index", "index_1", [0.05, 0, 0]),
                                  ("middle", "middle_1", [0.05, 0, 0])):
        b = data.body(f"{side}_hand_{link}_link")
        tip = b.xpos + b.xmat.reshape(3, 3) @ offset
        out[finger] = wrist.xmat.reshape(3, 3).T @ (tip - wrist.xpos)
    return out


def thumb_finger_clearance(model, data, side):
    """Explicit mesh distances: upstream contact exclusions otherwise hide hand self-collisions."""
    import mujoco
    groups = {f: [] for f in COLORS}
    for g in range(model.ngeom):
        name = model.body(model.geom_bodyid[g]).name
        if model.geom_contype[g] or model.geom_conaffinity[g]:
            for f in groups:
                if name.startswith(f"{side}_hand_{f}_"):
                    groups[f].append(g)
    return min(mujoco.mj_geomDistance(model, data, a, b, 0.3, None)
               for a in groups["thumb"] for f in ("index", "middle") for b in groups[f])


def measure(model, data, side, q):
    set_hand(model, data, side, q)
    tips = fingertips(model, data, side)
    return {"q": np.asarray(q).tolist(), "tips_m": {k: v.tolist() for k, v in tips.items()},
            "tip_gaps_mm": {f: float(np.linalg.norm(tips["thumb"] - tips[f]) * 1000)
                            for f in ("index", "middle")},
            "thumb_finger_clearance_mm": float(thumb_finger_clearance(model, data, side) * 1000)}


def fit_pinches(model, params):
    """Solve both hands independently, inside their actual joint ranges; no mirroring assumed by the solver."""
    import mujoco
    from scipy.optimize import least_squares

    out = {}
    for side in SIDES:
        out[side] = {}
        data = mujoco.MjData(model)
        ids = joint_ids(model, side)
        for finger in ("index", "middle"):
            selected = [0, 1, 2, 5, 6] if finger == "index" else [0, 1, 2, 3, 4]
            tip = np.array([0.140, -0.060 if side == "left" else 0.060,
                            0.0285 if finger == "index" else -0.0285])
            thumb_tip = tip - [0.004, 0, 0]
            q = params.rest_of(side).copy()

            def residual(x):
                q[selected] = x
                set_hand(model, data, side, q)
                p = fingertips(model, data, side)
                return np.r_[p["thumb"] - thumb_tip, p[finger] - tip] * 100

            limits = model.jnt_range[ids[selected]]
            solved = least_squares(residual, params.pinch_of(side, finger)[selected],
                                   bounds=(limits[:, 0] + 1e-6, limits[:, 1] - 1e-6),
                                   ftol=1e-12, xtol=1e-12, gtol=1e-12)
            if not solved.success or np.linalg.norm(residual(solved.x)) > 1e-5:
                raise RuntimeError(f"{side} {finger} IK failed: {solved.message}")
            q[selected] = solved.x
            out[side][finger] = measure(model, data, side, q)
    return out


def render_gallery(model, params, out_dir):
    import mujoco
    from PIL import Image, ImageDraw, ImageFont

    data = mujoco.MjData(model)
    out_dir.mkdir(parents=True, exist_ok=True)
    try:
        font = ImageFont.truetype("DejaVuSans.ttf", 20)
        small = ImageFont.truetype("DejaVuSans.ttf", 16)
    except OSError:
        font = small = ImageFont.load_default()
    metrics = {}
    option = mujoco.MjvOption()
    option.geomgroup[:] = [1, 0, 0, 0, 0, 0]
    option.sitegroup[:] = 0
    with mujoco.Renderer(model, width=720, height=640) as renderer:
        for mode, controller in MODES.items():
            canvas = Image.new("RGB", (1440, 732), "#19212c")
            draw = ImageDraw.Draw(canvas)
            draw.text((22, 12), mode.replace("_", " "), font=font, fill="white")
            metrics[mode] = {}
            for column, side in enumerate(SIDES):
                q = controller_target(params, side, controller)
                info = metrics[mode][side] = measure(model, data, side, q)
                # Only this hand's visual meshes. Hide the rest of the independent full-robot instance.
                for g in range(model.ngeom):
                    name = model.body(model.geom_bodyid[g]).name
                    visible = name == f"{side}_wrist_yaw_link" or name.startswith(f"{side}_hand_")
                    visual = not (model.geom_contype[g] or model.geom_conaffinity[g])
                    model.geom_group[g] = 0 if visible and visual else 5
                    for finger, color in COLORS.items():
                        if name.startswith(f"{side}_hand_{finger}_"):
                            model.geom_rgba[g] = color
                renderer.update_scene(data, camera=f"grasp_{side}", scene_option=option)
                canvas.paste(Image.fromarray(renderer.render()), (column * 720, 50))
                gaps = info["tip_gaps_mm"]
                text = f"{side.upper()}  |  thumb-index {gaps['index']:.1f} mm  |  thumb-middle {gaps['middle']:.1f} mm"
                draw.text((column * 720 + 20, 702), text, font=small, fill="white")
            path = out_dir / f"{mode}.png"
            canvas.save(path)
            print(path.resolve())
    (out_dir / "metrics.json").write_text(json.dumps(metrics, indent=2) + "\n")
    return metrics


def main(argv=None):
    parser = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    parser.add_argument("--out-dir", type=Path, default=DATA / "sim" / "dex3-grasps")
    parser.add_argument("--config", type=Path, default=CONFIGS / "fullbody.yaml")
    parser.add_argument("--fit", action="store_true", help="print independently solved pinch IK and metrics; no render")
    args = parser.parse_args(argv)
    os.environ.setdefault("MUJOCO_GL", "egl")  # before importing MuJoCo, no window or display connection
    model, params = build_model(), load_params(args.config)
    if args.fit:
        print(json.dumps(fit_pinches(model, params), indent=2))
    else:
        render_gallery(model, params, args.out_dir)
    return 0


if __name__ == "__main__":
    raise SystemExit(main())
