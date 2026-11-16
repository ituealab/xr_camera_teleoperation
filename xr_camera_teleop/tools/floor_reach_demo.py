"""Isolated offscreen G1 floor reach: real dynamics, no live process connections.

    MUJOCO_GL=egl data/sonic-sim-venv/bin/python -m xr_camera_teleop.tools.floor_reach_demo
    ... --backend sonic --reference data/floor-reach/demo/reference.npy

Default: synthetic tracked head -> Posture.floor_bend -> collision-aware whole-body
reference -> inverse dynamics -> joint motor torques -> mj_step. `sonic` replaces
inverse dynamics with the pinned SONIC encoder/decoder, using the identical reference.
This is a simulation demo, not a live Quest node or a grasping demonstration.
"""
from __future__ import annotations

import argparse
import json
import os
from pathlib import Path

import numpy as np


def operator_requests(duration=36.):
    from dataclasses import replace
    from xr_camera_teleop.fullbody.hands import FingerTargets
    from xr_camera_teleop.fullbody.node import NodeCore, load_config
    from xr_camera_teleop.fullbody.quest_source import QuestParams, QuestSource
    from xr_camera_teleop.fullbody.settings import UiAction, UiKind
    from xr_camera_teleop.fullbody.types import OperatorData, State
    from xr_camera_teleop.tools.quest_offline import StandInSonic
    from xr_camera_teleop.tools.xr_synth import Body, Pose, FrameBuilder, controller_pads
    cfg = load_config()["fullbody"]
    params = QuestParams.from_config(cfg["quest"])
    # Controllers drive the source's real arm path. Finger retargeting is outside
    # this posture demo; keep open hands without loading the neural retargeter.
    params = replace(params, hands=replace(params.hands, retarget=False))
    source = QuestSource(params, FingerTargets(params.hands))
    core = NodeCore(source, cfg)
    frames = FrameBuilder(Body(neck_in_head=params.posture.neck_in_head, torso=.70))
    sonic, tick = StandInSonic(), None
    times = np.arange(0., duration + .02, .02)
    requests, states = [], []
    for t in times:
        if t < 2:
            a = 0.
        elif t < 10:
            a = .5 - .5 * np.cos(np.pi * (t - 2) / 8)
        elif t < 20:
            a = 1.
        elif t < 28:
            a = .5 + .5 * np.cos(np.pi * (t - 20) / 8)
        else:
            a = 0.
        frame = frames.frame(t, Pose(lean_pitch=np.radians(60) * a, drop=.35 * a, pads=controller_pads()))
        ui = ((UiAction(UiKind.START, seq=1),) if abs(t - .2) < 1e-8 else
              (UiAction(UiKind.CALIBRATE, seq=2),) if abs(t - 1.) < 1e-8 else ())
        tick = core.step(t, OperatorData(frame=frame, ui=ui), sonic.obs(t, tick))
        requests.append(source.posture.floor_bend if tick.sup.state is State.ACTIVE else 0.)
        states.append(tick.input.status.get("crouch", "stand"))
    return times, np.array(requests), states


def render(model, data, path, title):
    import mujoco
    from PIL import Image, ImageDraw
    renderer = mujoco.Renderer(model, height=720, width=960)
    try:
        camera = mujoco.MjvCamera()
        camera.lookat[:] = [data.qpos[0] + .05, data.qpos[1], .53]
        camera.distance, camera.azimuth, camera.elevation = 1.9, 125., -12.
        renderer.update_scene(data, camera=camera)
        im = Image.fromarray(renderer.render())
        draw = ImageDraw.Draw(im)
        draw.rectangle((0, 0, 960, 42), fill=(15, 24, 36))
        draw.text((15, 14), title, fill="white")
        im.save(path)
    finally:
        renderer.close()


def render_video(model, trajectory, path):
    """Render saved dynamic states; this never substitutes for running physics."""
    import subprocess
    import mujoco
    data = mujoco.MjData(model)
    renderer = mujoco.Renderer(model, height=540, width=720)
    camera = mujoco.MjvCamera()
    camera.lookat[:] = [data.qpos[0] + .05, data.qpos[1], .53]
    camera.distance, camera.azimuth, camera.elevation = 1.9, 125., -12.
    # Records are at 50 Hz; every second state yields a 25 fps replay.
    try:
        with subprocess.Popen(["ffmpeg", "-hide_banner", "-loglevel", "error", "-y",
                               "-f", "rawvideo", "-pix_fmt", "rgb24", "-s", "720x540",
                               "-r", "25", "-i", "-", "-an", "-c:v", "libx264",
                               "-pix_fmt", "yuv420p", str(path)], stdin=subprocess.PIPE) as encoder:
            for q in trajectory[::2]:
                data.qpos[:] = q
                mujoco.mj_forward(model, data)
                camera.lookat[:2] = data.qpos[:2] + [.05, 0.]
                renderer.update_scene(data, camera=camera)
                encoder.stdin.write(renderer.render().tobytes())
            encoder.stdin.close()
            if encoder.wait() != 0:
                raise RuntimeError("ffmpeg failed to render the dynamic trajectory")
    finally:
        renderer.close()


def run(args):
    os.environ.setdefault("MUJOCO_GL", "egl")
    import mujoco
    from xr_camera_teleop.sim import scene_builder
    from xr_camera_teleop.sim.floor_reach import Geometry, TorqueController, interpolate, reference_table
    from xr_camera_teleop.sonic import assets
    out = args.out.resolve()
    out.mkdir(parents=True, exist_ok=True)
    manifest = assets.load()
    # Explicit private output: never overwrite live scene/runtime discovery files.
    scene = scene_builder.write_scene("flat", manifest.source_root, out_dir=out / "scene")
    model = mujoco.MjModel.from_xml_path(str(scene))
    model.opt.timestep = .002
    data = mujoco.MjData(model)
    geo = Geometry(model)
    print("Solving collision-aware reference...", flush=True)
    table = np.load(args.reference) if args.reference else reference_table(model)
    if table.ndim != 2 or table.shape[1] != model.nq or len(table) < 2 or not np.all(np.isfinite(table)):
        raise ValueError("reference must contain finite qpos rows for this model")
    if args.reference is None or args.reference.resolve() != out / "reference.npy":
        np.save(out / "reference.npy", table)
    kinematic = []
    for q in table:
        data.qpos[:] = q
        mujoco.mj_forward(model, data)
        kinematic.append(dict(clearance_m=geo.clearance(data), support_margin_m=geo.support_margin(data),
                              unwanted_penetration_m=geo.unwanted_penetration(data)))
    render(model, data, out / "kinematic.png", "KINEMATIC reference only - no stability claim")
    times, amounts, states = operator_requests()
    amounts *= args.bend_scale
    def reference(t):
        return interpolate(table, float(np.interp(t, times, amounts)))
    data.qpos[:] = reference(0.)  # Only initialization; no further qpos writes in the dynamics loop.
    data.qvel[:] = 0.
    mujoco.mj_forward(model, data)
    if args.backend == "sonic":
        from xr_camera_teleop.sonic.offline_policy import OfflinePolicy
        controller = OfflinePolicy(model, manifest)
    else:
        controller = TorqueController(model, data)
    print(f"Running {times[-1]:g}s free-base dynamics with {args.backend}; no ports or external forces.", flush=True)
    records, qpos, qvel, ctrl = [], [], [], []
    best_clearance, best_q = float("inf"), None
    initial_feet = data.xpos[geo.feet].copy()
    max_drift = max_penetration = max_joint_violation = max_residual = 0.
    steps = round(times[-1] / model.opt.timestep)
    for k in range(steps):
        t = k * model.opt.timestep
        amount = float(np.interp(t, times, amounts))
        if args.backend == "sonic":
            if k % 10 == 0:
                controller.infer(data, reference, t)
            controller.torque(data)
        elif k % 5 == 0:
            q = reference(t)
            v, vn = np.zeros(model.nv), np.zeros(model.nv)
            mujoco.mj_differentiatePos(model, v, .001, q, reference(t + .001))
            mujoco.mj_differentiatePos(model, vn, .001, reference(t + .001), reference(t + .002))
            controller.step(q, v, (vn - v) / .001, touch=amount > .995)
            max_residual = max(max_residual, controller.last_residual)
        mujoco.mj_step(model, data)
        if k % 10:
            continue
        # mj_step's derived geometry precedes its integration; recompute before measurement.
        mujoco.mj_forward(model, data)
        clearance = [geo.clearance(data, s) for s in ("left", "right")]
        foot_loads = [0., 0.]
        hand_load = 0.
        nonfoot_contact = 0
        for contact_index, c in enumerate(data.contact):
            bodies = [int(model.geom_bodyid[g]) for g in (c.geom1, c.geom2)]
            if geo.floor in (c.geom1, c.geom2):
                force = np.zeros(6)
                mujoco.mj_contactForce(model, data, contact_index, force)
                for i, b in enumerate(geo.feet):
                    if b in bodies:
                        foot_loads[i] += abs(float(force[0]))
                if any("_hand_" in model.body(b).name for b in bodies):
                    hand_load += abs(float(force[0]))
                elif not any(b in geo.feet for b in bodies):
                    nonfoot_contact += 1
        drift = float(np.max(np.linalg.norm(data.xpos[geo.feet] - initial_feet, axis=1)))
        max_drift = max(max_drift, drift)
        max_penetration = max(max_penetration, geo.unwanted_penetration(data))
        joints = np.arange(1, model.njnt)
        values = data.qpos[model.jnt_qposadr[joints]]
        violation = np.maximum(model.jnt_range[joints, 0] - values, values - model.jnt_range[joints, 1])
        max_joint_violation = max(max_joint_violation, float(np.max(violation)))
        margin = geo.support_margin(data)
        torso = data.body("torso_link").xmat.reshape(3, 3)
        torso_pitch = float(np.degrees(np.arctan2(torso[0, 2], torso[2, 2])))
        records.append([t, amount, *clearance, margin, *foot_loads, hand_load, nonfoot_contact,
                        data.qpos[2], torso_pitch, np.linalg.norm(data.qvel[:3])])
        qpos.append(data.qpos.copy())
        qvel.append(data.qvel.copy())
        ctrl.append(data.ctrl.copy())
        if amount > .99 * args.bend_scale and max(clearance) < best_clearance:
            best_clearance, best_q = max(clearance), data.qpos.copy()
        if not np.all(np.isfinite(data.qpos)) or data.qpos[2] < .2:
            raise RuntimeError(f"simulation fell/diverged at {t:g}s")
    a = np.asarray(records)
    held = a[(a[:, 0] >= 14.) & (a[:, 0] < 19.)]
    final = a[a[:, 0] > times[-1] - 1.]
    metrics = dict(backend=args.backend, pipeline="synthetic XR -> QuestSource/NodeCore -> Posture.floor_bend -> joint reference -> "
                   + ("SONIC G1 encoder/decoder" if args.backend == "sonic" else "inverse dynamics QP")
                   + " -> motor torques -> MuJoCo",
                   physics_dt_s=model.opt.timestep, duration_s=float(data.time), root_forces=False,
                   sockets=False, kinematic=kinematic,
                   hold_clearance_min_m=held[:, 2:4].min(axis=0).tolist(),
                   hold_clearance_median_m=np.median(held[:, 2:4], axis=0).tolist(),
                   hold_clearance_p95_m=np.quantile(held[:, 2:4], .95, axis=0).tolist(),
                   hold_support_margin_min_m=float(held[:, 4].min()),
                   hold_foot_normal_force_min_N=held[:, 5:7].min(axis=0).tolist(),
                   hold_hand_normal_force_max_N=float(held[:, 7].max()),
                   nonfoot_nonhand_floor_contacts_max=int(a[:, 8].max()),
                   hold_pelvis_height_m=float(np.median(held[:, 9])),
                   hold_torso_pitch_deg=float(np.median(held[:, 10])),
                   bend_scale=args.bend_scale,
                   hold_base_speed_max_m_s=float(held[:, 11].max()),
                   foot_drift_max_m=max_drift, unwanted_penetration_max_m=max_penetration,
                   joint_limit_violation_max_rad=max_joint_violation,
                   final_pelvis_height_m=float(np.median(final[:, 9])),
                   final_base_speed_max_m_s=float(final[:, 11].max()),
                   qp_residual_max=max_residual,
                   torque_limit_fraction_max=getattr(controller, "max_torque_fraction", None))
    # Keep strict floor-touch acceptance separate from a useful near-floor approach.
    metrics["near_floor_passed"] = bool(
        max(metrics["hold_clearance_p95_m"]) <= .15
        and metrics["hold_support_margin_min_m"] > .015
        and min(metrics["hold_foot_normal_force_min_N"]) > 20.
        and metrics["hold_base_speed_max_m_s"] < .05
        and max_drift < .10 and max_joint_violation < .01 and max_penetration < .003
        and metrics["nonfoot_nonhand_floor_contacts_max"] == 0
        and metrics["final_pelvis_height_m"] > .70
        and metrics["final_base_speed_max_m_s"] < .05)
    metrics["passed"] = bool(max(metrics["hold_clearance_median_m"]) < .015
                              and metrics["hold_support_margin_min_m"] > .015
                              and min(metrics["hold_foot_normal_force_min_N"]) > 20.
                              and max_joint_violation < .01 and max_penetration < .003
                              and metrics["nonfoot_nonhand_floor_contacts_max"] == 0
                              and metrics["final_pelvis_height_m"] > .70
                              and metrics["final_base_speed_max_m_s"] < .05)
    np.savez_compressed(out / "trajectory.npz", records=a, qpos=qpos, qvel=qvel, ctrl=ctrl,
                        operator_time=times, operator_bend=amounts, operator_state=states)
    # These renders are of states captured AFTER stepping the dynamics.
    data.qpos[:] = best_q if best_q is not None else qpos[-1]
    mujoco.mj_forward(model, data)
    render(model, data, out / "dynamic-reach.png", f"DYNAMIC {args.backend}: actual simulated floor reach")
    data.qpos[:] = qpos[-1]
    mujoco.mj_forward(model, data)
    render(model, data, out / "dynamic-return.png", f"DYNAMIC {args.backend}: returned to standing")
    if args.video:
        render_video(model, qpos, out / "dynamic-cycle.mp4")
    (out / "metrics.json").write_text(json.dumps(metrics, indent=2) + "\n")
    summary = {k: v for k, v in metrics.items() if k != "kinematic"}
    print(json.dumps(summary, indent=2), flush=True)
    print(f"Evidence: {out}", flush=True)
    return 0 if metrics["near_floor_passed" if args.acceptance == "near-floor" else "passed"] else 1


def main(argv=None):
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--backend", choices=("wbc", "sonic"), default="wbc")
    parser.add_argument("--out", type=Path, default=Path("data/floor-reach/demo"))
    parser.add_argument("--reference", type=Path, help="reuse a generated reference.npy")
    parser.add_argument("--acceptance", choices=("floor-touch", "near-floor"), default="floor-touch",
                        help="near-floor requires <=15 cm p95 clearance and a quiet supported hold")
    parser.add_argument("--bend-scale", type=float, default=1., help="fraction of the floor-reaching reference, 0..1")
    parser.add_argument("--video", action="store_true", help="also render saved dynamic states as MP4 (needs ffmpeg)")
    args = parser.parse_args(argv)
    if not 0. <= args.bend_scale <= 1.:
        parser.error("--bend-scale must be in [0, 1]")
    return run(args)


if __name__ == "__main__":
    raise SystemExit(main())
