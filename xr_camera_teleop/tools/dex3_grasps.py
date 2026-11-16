"""Offscreen Dex3 controller grasp gallery and repeatable MuJoCo fingertip IK.

    MUJOCO_GL=egl data/sonic-sim-venv/bin/python -m xr_camera_teleop.tools.dex3_grasps
    data/sonic-sim-venv/bin/python -m xr_camera_teleop.tools.dex3_grasps --fit

Uses a private MjModel/MjData, never DDS, sockets, a viewer, or the running simulator.
PNG pairs show clamp-aware kinematics for both physical hands, never live evidence.
metrics.json records requested/effective targets, wrist-local tips, tip distances and
collision-mesh clearance. Colors: thumb orange, index blue, middle green.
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
from xr_camera_teleop.sim.dex3 import DEPLOY_MIN, DEPLOY_MAX, deployment_target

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


def reachable_limits(model, side, max_close_ratio=1.0):
    """Intersection, in hardware units; never expand the model's physical ranges to match software."""
    ratio = float(np.clip(max_close_ratio, 0.2, 1.0))
    limits = model.jnt_range[joint_ids(model, side)].copy()
    limits[:, 0] = np.maximum(limits[:, 0], np.asarray(DEPLOY_MIN[side]) * ratio)
    limits[:, 1] = np.minimum(limits[:, 1], np.asarray(DEPLOY_MAX[side]) * ratio)
    if np.any(limits[:, 0] >= limits[:, 1]):
        raise ValueError("model and deployment joint ranges do not overlap")
    return limits


def index_gap_lower_bound_mm(model, side, max_close_ratio=1.0):
    """Conservative geometric impossibility bound, independent of a numerical IK optimum.

    Each thumb tip lies in its opposition plane through the thumb base. The index
    tip stays at z=28.5 mm and x >= base_x + proximal_length*cos(max_bend) - 50 mm.
    Distance to any such thumb plane is a lower bound on tip distance. The positive
    concave expression dx*sin(theta)+z*cos(theta) has its minimum at an endpoint.
    Only applicable to this pinned planar Dex3 geometry; reject changed geometry.
    """
    limits = reachable_limits(model, side, max_close_ratio)
    ids = joint_ids(model, side)
    thumb = model.body(f"{side}_hand_thumb_0_link").pos
    index = model.body(f"{side}_hand_index_0_link").pos
    distal = model.body(f"{side}_hand_index_1_link").pos
    theta = limits[0] - model.qpos0[model.jnt_qposadr[ids[0]]]
    bodies = [model.body(f"{side}_hand_{j}_link") for j in JOINTS[:3] + JOINTS[5:]]
    if (not np.allclose(model.jnt_axis[ids[[0, 1, 2, 5, 6]]],
                        [[0, 1, 0], [0, 0, 1], [0, 0, 1], [0, 0, 1], [0, 0, 1]])
            or not np.allclose(model.qpos0[model.jnt_qposadr[ids[1:]]], 0)
            or not all(np.allclose(b.quat, [1, 0, 0, 0]) for b in bodies)
            or not all(np.isclose(b.pos[2], 0) for b in bodies[:3])
            or not np.allclose(distal[1:], 0) or not np.isclose(thumb[2], 0)
            or not (0 <= theta[0] < theta[1] < np.pi / 2)
            or not np.all(np.abs(limits[5]) <= np.pi / 2)):
        raise ValueError("index separation bound requires the pinned planar Dex3 geometry")
    min_x = index[0] + distal[0] * np.min(np.cos(limits[5])) - 0.05
    dx, z = min_x - thumb[0], index[2]
    if dx <= 0 or z <= 0:
        raise ValueError("index separation bound requires index tips ahead of the thumb base")
    return float(np.min(dx * np.sin(theta) + z * np.cos(theta)) * 1000)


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


def hand_self_clearance(model, data, side):
    """Include palm, thumb self-collision, and finger/finger distances; exclude directly joined bodies."""
    import mujoco
    from itertools import combinations

    geoms = [g for g in range(model.ngeom)
             if (model.body(model.geom_bodyid[g]).name.startswith(f"{side}_hand_")
                 or model.body(model.geom_bodyid[g]).name == f"{side}_wrist_yaw_link")
             and (model.geom_contype[g] or model.geom_conaffinity[g])]
    distances = []
    for a, b in combinations(geoms, 2):
        ba, bb = model.geom_bodyid[[a, b]]
        if ba == bb or model.body_parentid[ba] == bb or model.body_parentid[bb] == ba:
            continue
        distances.append(mujoco.mj_geomDistance(model, data, a, b, 0.3, None))
    return min(distances)


def measure(model, data, side, q, max_close_ratio=1.0):
    requested = np.asarray(q, dtype=float)
    q = deployment_target(side, requested, max_close_ratio)
    limits = model.jnt_range[joint_ids(model, side)]
    if np.any(q < limits[:, 0]) or np.any(q > limits[:, 1]):
        raise ValueError(f"{side}: effective deployment target is outside the geometry's joint ranges")
    set_hand(model, data, side, q)
    tips = fingertips(model, data, side)
    return {"requested_q": requested.tolist(), "q": q.tolist(),
            "clamp_delta_rad": (q - requested).tolist(),
            "evidence": "steady deployment-clamped kinematics; not measured motion or object contact",
            "tips_m": {k: v.tolist() for k, v in tips.items()},
            "tip_gaps_mm": {f: float(np.linalg.norm(tips["thumb"] - tips[f]) * 1000)
                            for f in ("index", "middle")},
            "nonadjacent_hand_clearance_mm": float(hand_self_clearance(model, data, side) * 1000),
            "thumb_finger_clearance_mm": float(thumb_finger_clearance(model, data, side) * 1000)}


def fit_pinches(model, params, max_close_ratio=1.0):
    """Independent hand solves within model AND deployment limits; expose unreachable pinches."""
    import mujoco
    from scipy.optimize import least_squares

    out = {}
    for side in SIDES:
        out[side] = {}
        data = mujoco.MjData(model)
        limits = reachable_limits(model, side, max_close_ratio)
        for finger in ("index", "middle"):
            selected = [0, 1, 2, 5, 6] if finger == "index" else [0, 1, 2, 3, 4]
            tip = np.array([0.140, -0.060 if side == "left" else 0.060,
                            0.0285 if finger == "index" else -0.0285])
            thumb_tip = tip - [0.004, 0, 0]
            q = deployment_target(side, params.rest_of(side), max_close_ratio)

            def residual(x):
                q[selected] = x
                set_hand(model, data, side, q)
                p = fingertips(model, data, side)
                if finger == "index":
                    # Its lateral target is unreachable: minimize actual separation instead.
                    return (p["thumb"] - p[finger]) * 100
                return np.r_[p["thumb"] - thumb_tip, p[finger] - tip] * 100

            bounds = limits[selected]
            # Start from the same former target for reproducibility, independent of stored new targets.
            seed = np.array([-1.491700 if finger == "index" else -0.708300,
                             0.648875, 0.777253, -0.431054, -1.569015])
            if side == "right":
                seed[1:] *= -1
            solved = least_squares(residual, np.clip(seed, bounds[:, 0] + 1e-8, bounds[:, 1] - 1e-8),
                                   bounds=(bounds[:, 0], bounds[:, 1]), max_nfev=1000,
                                   ftol=1e-13, xtol=1e-13, gtol=1e-13)
            if not solved.success:
                raise RuntimeError(f"{side} {finger} IK failed: {solved.message}")
            q[selected] = solved.x
            info = out[side][finger] = measure(model, data, side, q, max_close_ratio)
            info["fingertip_pinch_passed"] = info["tip_gaps_mm"][finger] <= 4.1
            info["index_gap_lower_bound_mm"] = index_gap_lower_bound_mm(model, side, max_close_ratio)
            if finger == "middle" and (np.linalg.norm(residual(solved.x)) > 1e-5
                                        or not info["fingertip_pinch_passed"]):
                raise RuntimeError(f"{side} middle target is unreachable at this close ratio")
            if info["nonadjacent_hand_clearance_mm"] < 0:
                raise RuntimeError(f"{side} {finger} IK intersects the collision meshes")
    return out


def validate_pinches(model, params, max_close_ratio=1.0):
    """Acceptance of stored targets, deliberately false while index fingertip contact is unreachable."""
    import mujoco
    from xr_camera_teleop.sonic import assets

    manifest = assets.load()
    binary = manifest.assets["deploy_binary"]
    report = {
        "evidence": "private steady clamp-aware FK; no DDS, dynamics, hardware or object pickup",
        "deploy_binary": str(binary.path),
        "deploy_binary_sha256": assets.sha256_file(binary.path) if binary.path.is_file() else None,
        "max_close_ratio": float(np.clip(max_close_ratio, 0.2, 1.0)),
        "hands": {},
    }
    data = mujoco.MjData(model)
    for side in SIDES:
        report["hands"][side] = {}
        for finger in ("index", "middle"):
            q = params.pinch_of(side, finger)
            info = measure(model, data, side, q, max_close_ratio)
            info["index_gap_lower_bound_mm"] = index_gap_lower_bound_mm(model, side, max_close_ratio)
            info["target_survives_clamp"] = bool(np.allclose(q, info["q"], rtol=0, atol=1e-9))
            info["fingertip_pinch_passed"] = bool(info["tip_gaps_mm"][finger] <= 4.1
                                                and info["nonadjacent_hand_clearance_mm"] >= 0
                                                and info["target_survives_clamp"])
            report["hands"][side][finger] = info
    report["passed"] = all(info["fingertip_pinch_passed"] for hand in report["hands"].values()
                           for info in hand.values())
    return report


def render_gallery(model, params, out_dir, max_close_ratio=1.0):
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
            draw.text((22, 12), mode.replace("_", " ") + " | deployment-clamped kinematics (not live)",
                      font=font, fill="white")
            metrics[mode] = {}
            for column, side in enumerate(SIDES):
                q = controller_target(params, side, controller)
                info = metrics[mode][side] = measure(model, data, side, q, max_close_ratio)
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
    metrics["validation"] = validate_pinches(model, params, max_close_ratio)
    (out_dir / "metrics.json").write_text(json.dumps(metrics, indent=2) + "\n")
    return metrics


def main(argv=None):
    parser = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    parser.add_argument("--out-dir", type=Path, default=DATA / "sim" / "dex3-grasps")
    parser.add_argument("--config", type=Path, default=CONFIGS / "fullbody.yaml")
    action = parser.add_mutually_exclusive_group()
    action.add_argument("--fit", action="store_true", help="print independently solved pinch IK and metrics; no render")
    action.add_argument("--check", action="store_true", help="print stored-target acceptance; exit 1 if either pinch fails")
    parser.add_argument("--max-close-ratio", type=float, default=1.0,
                        help="SONIC close ratio (default 1.0); smaller values may make a pinch unreachable")
    args = parser.parse_args(argv)
    os.environ.setdefault("MUJOCO_GL", "egl")  # before importing MuJoCo, no window or display connection
    model, params = build_model(), load_params(args.config)
    if args.check:
        report = validate_pinches(model, params, args.max_close_ratio)
        print(json.dumps(report, indent=2))
        return 0 if report["passed"] else 1
    if args.fit:
        print(json.dumps(fit_pinches(model, params, args.max_close_ratio), indent=2))
    else:
        render_gallery(model, params, args.out_dir, args.max_close_ratio)
    return 0


if __name__ == "__main__":
    raise SystemExit(main())
