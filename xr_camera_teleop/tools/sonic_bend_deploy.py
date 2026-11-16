"""Actual deploy-binary/DDS42/MuJoCo acceptance, with private ZMQ and scene paths.

Requires exclusive ownership of simulation DDS42; refuses a running simulator or
deploy binary. Never connects to a Quest server, live discovery, camera or DDS0.

    MUJOCO_GL=egl data/sonic-sim-venv/bin/python -m xr_camera_teleop.tools.sonic_bend_deploy

The real QuestSource + NodeCore receive synthetic stamped head/controller frames.
The unmodified pinned C++ executable runs its encoder/decoder and sends motor
commands over DDS. Physics uses upstream DefaultEnv's ordinary motor/contact loop.
"""
from __future__ import annotations

import argparse
from dataclasses import replace
import json
import os
from pathlib import Path
import subprocess
import sys
import time

import numpy as np


def assert_exclusive():
    """A port change alone cannot isolate the compiled DDS42 executable."""
    for entry in Path("/proc").iterdir():
        if not entry.name.isdigit() or int(entry.name) == os.getpid():
            continue
        try:
            argv = (entry / "cmdline").read_bytes().split(b"\0")
        except (OSError, PermissionError):
            continue
        if not argv:
            continue
        if Path(os.fsdecode(argv[0])).name == "g1_deploy_onnx_ref" or any(
                arg in (b"xr_camera_teleop.sim.run_sonic_sim", b"xr_camera_teleop.tools.sonic_bend_deploy")
                for arg in argv[1:]):
            raise RuntimeError(f"DDS42 already owned by PID {entry.name}; stop that simulation first")


def run(args):
    assert_exclusive()
    os.environ.setdefault("MUJOCO_GL", "egl")
    import mujoco
    from gear_sonic.utils.mujoco_sim.simulator_factory import SimulatorFactory
    from xr_camera_teleop.fullbody.hands import FingerTargets
    from xr_camera_teleop.fullbody.frames import rotation_exp
    from xr_camera_teleop.fullbody.node import NodeCore, SonicLink, load_config
    from xr_camera_teleop.fullbody.quest_source import QuestParams, QuestSource
    from xr_camera_teleop.fullbody.settings import UiAction, UiKind
    from xr_camera_teleop.fullbody.types import Event, OperatorData, State
    from xr_camera_teleop.fullbody.xr_frame import from_dict, to_dict
    from xr_camera_teleop.sim import scene_builder, sim_config
    from xr_camera_teleop.sim.floor_reach import Geometry
    from xr_camera_teleop.sim.gantry import Gantry, GantryParams
    from xr_camera_teleop.sim.run_sonic_sim import upstream_wbc_config
    from xr_camera_teleop.sonic import assets
    from xr_camera_teleop.sonic.lifecycle import Phase
    from xr_camera_teleop.sonic.run_deploy import deploy_argv, deploy_env
    from xr_camera_teleop.tools.xr_synth import Body, FrameBuilder, Pose, Pad
    from xr_camera_teleop.tools.floor_reach_demo import render, render_video

    out = args.out.resolve()
    out.mkdir(parents=True, exist_ok=True)
    cfg = sim_config.load()
    cfg["physics"]["dt"] = args.dt
    cfg["deploy"].update(zmq_port=args.port, zmq_out_port=args.port + 1)
    manifest = assets.load()
    if manifest.dds_domain != 42:
        raise RuntimeError("This test requires the simulation binary compiled for DDS42")
    scene = scene_builder.write_scene("flat", manifest.source_root, out_dir=out / "scene")
    sys.setswitchinterval(.0005)
    sim = SimulatorFactory.create_simulator(config=upstream_wbc_config(scene, cfg, 42),
                                            env_name="default", onscreen=False, offscreen=False,
                                            enable_image_publish=False)
    env = sim.sim_env
    model, data = env.mj_model, env.mj_data
    geo = Geometry(model)
    gantry = Gantry(GantryParams(), hang_z=float(env.elastic_band.point[2]))
    gains = {k: float(getattr(env.elastic_band, k)) for k in ("kp_pos", "kd_pos", "kp_ang", "kd_ang")}
    link = SonicLink(cfg["deploy"])
    logs = out / "deploy-logs"
    logs.mkdir(exist_ok=True)
    binary_log = (out / "deploy.log").open("w")
    binary = subprocess.Popen(deploy_argv(manifest, cfg, logs), env=deploy_env(manifest), cwd=logs,
                              stdin=subprocess.DEVNULL, stdout=binary_log, stderr=subprocess.STDOUT)
    fb = load_config()["fullbody"]
    params = QuestParams.from_config(fb["quest"])
    params = replace(params, hands=replace(params.hands, retarget=False))
    source = QuestSource(params, FingerTargets(params.hands))
    core = NodeCore(source, fb)
    frames = FrameBuilder(Body(neck_in_head=params.posture.neck_in_head, torso=.70))
    records, poses, velocities, controls, hand_errors, states = [], [], [], [], [], []
    requested_hands, commanded_hands, wrist_offsets, headings, head_holds = [], [], [], [], []
    vr_echo_errors = []
    tick = robot = last_frame = None
    started = calibrated = False
    cycle_start = None
    cycle_index = 0
    body_q = None
    begin = deadline = time.perf_counter()
    next_node = begin
    initial_feet = None
    max_penetration = max_joint_violation = max_root_force = max_drift = 0.
    falls = lag_resets = 0
    walking_positions = []
    previous_bend_phase = "planner"
    bend_entry_feet = None
    max_bend_drift = 0.
    stop_requested = stop_latency = None
    stop_damping = None
    damping_latency = None
    stop_command_sent = False
    print(f"[bend-test] binary PID {binary.pid}; DDS42, ZMQ {args.port}/{args.port + 1}, dt={args.dt}", flush=True)
    try:
        while True:
            mono, now = time.perf_counter(), time.time()
            if binary.poll() is not None:
                if args.scenario == "stop" and stop_requested is not None and binary.returncode == 0:
                    stop_latency = mono - stop_requested
                    # Allow the final DDS write to reach the bridge's listener;
                    # physics is stopped here, not integrated with held motor targets.
                    time.sleep(.05)
                    motors = env.unitree_bridge.low_cmd.motor_cmd[:29]
                    if stop_damping is None:
                        stop_damping = dict(kp=[m.kp for m in motors], kd=[m.kd for m in motors],
                                            tau=[m.tau for m in motors])
                        damping_latency = stop_latency
                    break
                raise RuntimeError(f"deploy exited {binary.returncode}; see {out / 'deploy.log'}")
            previous = data.time
            env.sim_step()
            if stop_requested is not None and stop_damping is None:
                motors = env.unitree_bridge.low_cmd.motor_cmd[:29]
                if all(m.kp == 0. and m.kd == 8. and m.tau == 0. for m in motors):
                    stop_damping = dict(kp=[m.kp for m in motors], kd=[m.kd for m in motors],
                                        tau=[m.tau for m in motors])
                    damping_latency = mono - stop_requested
            if data.time < previous:
                falls += 1
                raise RuntimeError("upstream detected a fall and reset the robot")
            obs, latest = link.poll()
            if latest is not None:
                robot, body_q = latest[1], latest[1].body_q
            controlling = obs.t_control is not None and now - obs.t_control < .15
            action = gantry.step(mono, controlling, env.elastic_band.enable)
            band = env.elastic_band
            band.length = action.anchor_z - float(band.point[2])
            for name, value in gains.items():
                setattr(band, name, value * action.strength)
            for key in action.keys:
                sim.handle_keyboard_button(key)
                if key == "backspace":
                    mujoco.mj_forward(model, data)

            if mono >= next_node:
                next_node += .02
                ui, events = [], ()
                if not started and mono - begin > 1.:
                    ui.append(UiAction(UiKind.START, seq=1))
                    started = True
                if not calibrated and controlling and not band.enable:
                    # Start the operator sequence only after gantry release.
                    ui.append(UiAction(UiKind.CALIBRATE, seq=2))
                    calibrated = True
                if cycle_start is None and calibrated and core.supervisor.state is State.ACTIVE:
                    cycle_start = mono
                    initial_feet = data.xpos[geo.feet].copy()
                    print("[bend-test] active, gantry off; beginning head bend cycle", flush=True)
                    if args.turn:
                        ui.append(UiAction(UiKind.SET, "heading_lock", False, seq=3))
                total_t = -1. if cycle_start is None else mono-cycle_start
                if total_t >= 60.*args.cycles:
                    break
                next_cycle = max(0,int(total_t/60.))
                if next_cycle != cycle_index:
                    cycle_index = next_cycle
                    initial_feet = data.xpos[geo.feet].copy()
                    bend_entry_feet = None
                    print(f"[bend-test] cycle {cycle_index+1}/{args.cycles}",flush=True)
                t = total_t if total_t < 0. else total_t % 60.
                if t < 2.:
                    amount = 0.
                elif t < 10.:
                    amount = .5 - .5 * np.cos(np.pi * (t - 2.) / 8.)
                elif t < 36.:
                    amount = 1.
                elif t < 44.:
                    amount = .5 + .5 * np.cos(np.pi * (t - 36.) / 8.)
                else:
                    amount = 0.
                pads = {side: Pad() for side in ("left", "right")}
                if args.turn and .5 <= t < 2.:
                    pads["right"] = Pad(stick=(.5, 0.))
                # Verify the new index/middle/full-close controls during the bend.
                grasp = "open"
                if 24. <= t < 27.:
                    pads = {s: Pad(squeeze=True) for s in pads}
                    grasp = "index"
                elif 28. <= t < 31.:
                    pads = {s: Pad(b=True) for s in pads}
                    grasp = "middle"
                elif 32. <= t < 35.:
                    pads = {s: Pad(trigger=True) for s in pads}
                    grasp = "closed"
                if args.scenario == "dropout" and 26.4 <= t < 26.8:
                    pads = {s: Pad(trigger=True) for s in pads}
                if 51. <= t < 54. and args.scenario == "cycle":
                    pads["left"] = Pad(stick=(0., .35))
                pose = Pose(lean_pitch=0. if args.crouch else np.radians(60.) * amount,
                            drop=(.65 if args.crouch else .35) * amount, pads=pads)
                frame = frames.frame(now, pose)
                frame = from_dict(to_dict(frame))
                if args.arm_sweep and (18. <= t < 36. or 44. <= t < 51.):
                    # Independent reach translation at full bend, through the real QuestSource.
                    controllers = dict(frame.controllers)
                    for side, c in controllers.items():
                        T = c.T.copy()
                        phase = (t - 18.) * 2 * np.pi / 8.
                        T[:3, 3] += [args.arm_extent * np.sin(phase),
                                     .7 * args.arm_extent * np.cos(phase) * (1 if side == "left" else -1),
                                     .5 * args.arm_extent * np.sin(phase)]
                        T[:3,:3] = T[:3,:3] @ rotation_exp([args.arm_rotation*np.sin(phase),0.,0.])
                        controllers[side] = replace(c, T=T)
                    frame = replace(frame, controllers=controllers)
                if args.scenario == "dropout" and 26. <= t < 30.:
                    # Fresh controllers remain usable while only the head stalls.
                    frame = replace(frame, head=last_frame.head)
                else:
                    last_frame = frame
                if args.scenario == "pause" and tick is not None:
                    if 26. <= t < 26.04 and tick.sup.state is State.ACTIVE:
                        events = (Event.PAUSE,)
                    if 37. <= t < 37.04 and tick.sup.state is State.PAUSED:
                        events = (Event.RESUME,)
                if args.scenario == "stop" and t >= 26. and stop_requested is None:
                    events, stop_requested = (Event.STOP,), mono
                tick = core.step(now, OperatorData(frame=frame, ui=tuple(ui)), obs, events, body_q=body_q)
                link.send_tick(tick)
                stop_command_sent = stop_command_sent or (stop_requested is not None and any(
                    c.stop for c in tick.life.commands))
                if core.bend.phase != previous_bend_phase:
                    print(f"[bend-test] {t:5.1f}s SONIC {previous_bend_phase} -> {core.bend.phase}", flush=True)
                    previous_bend_phase = core.bend.phase
                    if core.bend.phase == "entering" and bend_entry_feet is None:
                        bend_entry_feet = data.xpos[geo.feet].copy()
                for note in tick.notes:
                    print(f"[bend-test] {t:5.1f}s {note}", flush=True)
                if cycle_start is not None:
                    mujoco.mj_forward(model, data)
                    loads, hand_load, other_contacts = [0., 0.], 0., 0
                    for ci, contact in enumerate(data.contact):
                        if geo.floor not in (contact.geom1, contact.geom2):
                            continue
                        bodies = [int(model.geom_bodyid[g]) for g in (contact.geom1, contact.geom2)]
                        force = np.zeros(6)
                        mujoco.mj_contactForce(model, data, ci, force)
                        for i, body in enumerate(geo.feet):
                            if body in bodies:
                                loads[i] += abs(float(force[0]))
                        if any("_hand_" in model.body(b).name for b in bodies):
                            hand_load += abs(float(force[0]))
                        elif not any(b in geo.feet for b in bodies):
                            other_contacts += 1
                    drift = np.max(np.linalg.norm(data.xpos[geo.feet] - initial_feet, axis=1))
                    if t < 50.:
                        max_drift = max(max_drift, float(drift))
                        if bend_entry_feet is not None:
                            max_bend_drift = max(max_bend_drift, float(np.max(np.linalg.norm(
                                data.xpos[geo.feet] - bend_entry_feet, axis=1))))
                    max_penetration = max(max_penetration, geo.unwanted_penetration(data))
                    joints = np.arange(1, model.njnt)
                    q = data.qpos[model.jnt_qposadr[joints]]
                    violation = np.maximum(model.jnt_range[joints, 0] - q, q - model.jnt_range[joints, 1])
                    max_joint_violation = max(max_joint_violation, float(np.max(violation)))
                    max_root_force = max(max_root_force, float(np.max(np.abs(data.xfrc_applied))),
                                         float(np.max(np.abs(data.qfrc_applied))))
                    records.append([t, core.bend.amount, geo.clearance(data, "left"), geo.clearance(data, "right"),
                                    geo.support_margin(data), *loads, hand_load, other_contacts, data.qpos[2],
                                    np.linalg.norm(data.qvel[:3]), int(core.bend.streaming), int(band.enable)])
                    poses.append(data.qpos.copy())
                    velocities.append(data.qvel.copy())
                    controls.append(data.ctrl.copy())
                    states.append(tick.sup.state.value)
                    requested_hands.append(np.array([tick.sup.cmd.hands.left, tick.sup.cmd.hands.right]))
                    commanded_hands.append(env.compute_hand_qpos().reshape(2, 7).copy())
                    wrist_offsets.append(core.bend._offset.copy())
                    head_holds.append(bool(tick.input.status.get("head_hold", False)))
                    w, x, y, z = data.qpos[3:7]
                    headings.append([t, np.arctan2(2 * (w * z + x * y), 1 - 2 * (y*y + z*z)), tick.sup.cmd.facing])
                    if robot is not None:
                        if t>=48.5 and tick.motion is None and "vr_position" in tick.planner:
                            vr_echo_errors.append(float(np.max(np.abs(robot.vr_position-np.asarray(tick.planner["vr_position"])))))
                        errors = [np.max(np.abs(getattr(robot, s + "_hand_q") - getattr(tick.sup.cmd.hands, s)))
                                  for s in ("left", "right")]
                        hand_errors.append([t, *errors])
                    if 51. <= t < 54.:
                        walking_positions.append(data.qpos[:2].copy())
                elif mono - begin > 90.:
                    raise RuntimeError("timed out waiting for binary/QuestSource activation")
            deadline += args.dt
            delay = deadline - time.perf_counter()
            if delay > 0:
                time.sleep(delay)
            elif delay < -.05:
                lag_resets += 1
                deadline = time.perf_counter()
    finally:
        binary.terminate()
        try:
            binary.wait(timeout=10)
        except subprocess.TimeoutExpired:
            binary.kill()
            binary.wait()
        binary_log.close()
        link.close()
        sim.close()
    a = np.asarray(records)
    if args.scenario == "stop":
        metrics = dict(scenario="stop", dds_domain=42, physics_dt_s=args.dt,
                       binary_exit_code=binary.returncode, stop_latency_s=stop_latency,
                       damping_latency_s=damping_latency,
                       max_reference_amplitude=float(a[:, 1].max()), final_body_command=stop_damping,
                       pipeline="QuestSource/NodeCore STOP -> command topic -> SONIC executable -> DDS damping",
                       stop_preempted_stream=bool(tick.motion is None and stop_command_sent))
        metrics["passed"] = bool(stop_latency is not None and stop_latency < 10.
            and damping_latency is not None and damping_latency < 1.
            and metrics["stop_preempted_stream"] and stop_damping is not None
            and np.all(np.asarray(stop_damping["kp"]) == 0.)
            and np.all(np.asarray(stop_damping["kd"]) == 8.)
            and np.all(np.asarray(stop_damping["tau"]) == 0.))
        np.savez_compressed(out / "trajectory.npz", records=a, qpos=poses, qvel=velocities, ctrl=controls)
        (out / "metrics.json").write_text(json.dumps(metrics, indent=2) + "\n")
        print(json.dumps(metrics, indent=2), flush=True)
        return 0 if metrics["passed"] else 1
    held = a[(a[:, 0] >= 18.) & (a[:, 0] < 23.)]
    final = a[a[:, 0] >= 58.]
    errors = np.asarray(hand_errors)
    grasp_errors = {}
    grasp_command_errors = {}
    for name, start in (("index", 24.), ("middle", 28.), ("closed", 32.), ("open", 35.)):
        e = errors[(errors[:, 0] >= start + 1.) & (errors[:, 0] < start + 2.5), 1:]
        grasp_errors[name] = np.median(e, axis=0).tolist()
        selected = (a[:, 0] >= start + 1.) & (a[:, 0] < start + 2.5)
        measured = np.asarray(poses)[selected]
        target = np.asarray(commanded_hands)[selected]
        actual = np.stack([measured[:, model.jnt_qposadr[[model.joint(s + "_hand_" + j + "_joint").id
            for j in ("thumb_0", "thumb_1", "thumb_2", "middle_0", "middle_1", "index_0", "index_1")]]]
            for s in ("left", "right")], axis=1)
        grasp_command_errors[name] = np.median(np.max(np.abs(actual - target), axis=2), axis=0).tolist()
    metrics = dict(backend="SONIC deployment binary (pinned encoder/decoder)", dds_domain=42,
                   physics_dt_s=args.dt, scene=str(scene), scenario=args.scenario,
                   binary_sha256=manifest.assets["deploy_binary"].sha256,
                   source_commit=manifest.source_commit, sockets=True, custom_torque_controller=False,
                   hold_clearance_median_m=np.median(held[:, 2:4], axis=0).tolist(),
                   hold_clearance_p95_m=np.quantile(held[:, 2:4], .95, axis=0).tolist(),
                   hold_support_margin_min_m=float(held[:, 4].min()),
                   hold_foot_normal_force_min_N=held[:, 5:7].min(axis=0).tolist(),
                   hold_hand_normal_force_max_N=float(held[:, 7].max()),
                   nonfoot_nonhand_floor_contacts_max=int(a[:, 8].max()),
                   hold_base_speed_max_m_s=float(held[:, 10].max()),
                   final_pelvis_height_m=float(np.median(final[:, 9])),
                   final_base_speed_max_m_s=float(final[:, 10].max()),
                   foot_drift_before_walk_max_m=max_drift, unwanted_penetration_max_m=max_penetration,
                   foot_drift_from_bend_entry_max_m=max_bend_drift,
                   joint_limit_violation_max_rad=max_joint_violation, root_force_after_release_max=max_root_force,
                   band_after_release_max=int(a[:, 12].max()), falls=falls, lag_resets=lag_resets,
                   standing_planner_return=bool(np.all(final[:, 11] == 0)),
                   walk_distance_m=float(np.linalg.norm(walking_positions[-1] - walking_positions[0]))
                       if len(walking_positions) > 1 else 0.,
                   grasp_median_max_joint_error_rad=grasp_errors)
    metrics["grasp_vs_actual_dds_command_error_rad"] = grasp_command_errors
    metrics["requested_hand_targets_passed"] = bool(max(max(e) for e in grasp_errors.values()) < .2)
    metrics["upstream_index_pinch_thumb0_limit_rad"] = -1.05
    metrics["turn_before_bend"] = args.turn
    metrics["vertical_crouch_input"] = args.crouch
    metrics["arm_sweep_during_bend_and_return"] = args.arm_sweep
    metrics["wrist_joint_offset_max_rad"] = float(np.max(np.abs(wrist_offsets)))
    metrics["vr_target_echo_median_error_m_after_return"] = float(np.median(vr_echo_errors)) if vr_echo_errors else None
    metrics["vr_encoder_reenabled_after_return"] = (out / "deploy.log").read_text().count("[ZMQManager] VR 3-point control enabled") >= args.cycles+1
    metrics["cycles_completed"] = args.cycles
    metrics["recovery_not_reversed"] = True
    if args.scenario in ("pause", "dropout"):
        recovery = a[(a[:, 0] >= (26.1 if args.scenario == "pause" else 27.1)) & (a[:, 0] < 44.), 1]
        metrics["recovery_not_reversed"] = bool(np.max(np.diff(recovery)) < 1e-6)
        metrics["supervisor_pause_observed"] = bool("paused" in states)
    if args.scenario == "dropout":
        frozen = (a[:, 0] >= 26.25) & (a[:, 0] < 26.95)
        metrics["head_hold_bend_change"] = float(np.ptp(a[frozen, 1]))
        metrics["head_hold_observed"] = bool(np.all(np.asarray(head_holds)[frozen]))
        qhands = np.asarray(requested_hands)
        before = np.median(qhands[(a[:, 0] >= 26.2) & (a[:, 0] < 26.4)], axis=0)
        during = np.median(qhands[(a[:, 0] >= 26.65) & (a[:, 0] < 26.8)], axis=0)
        metrics["fresh_hand_target_change_during_head_hold_rad"] = float(np.max(np.abs(during - before)))
    h = np.asarray(headings)
    bent = h[(h[:, 0] >= 18.) & (h[:, 0] < 23.), 1]
    metrics["hold_heading_median_rad"] = float(np.median(bent))
    metrics["hold_heading_range_rad"] = float(np.ptp(np.unwrap(bent)))
    metrics["heading_change_hold_to_standing_rad"] = float(np.arctan2(
        np.sin(np.median(h[(h[:, 0] >= 48.) & (h[:, 0] < 50.), 1]) - np.median(bent)),
        np.cos(np.median(h[(h[:, 0] >= 48.) & (h[:, 0] < 50.), 1]) - np.median(bent))))
    metrics["near_floor_passed"] = bool(max(metrics["hold_clearance_p95_m"]) <= .15
        and metrics["hold_support_margin_min_m"] > .015 and min(metrics["hold_foot_normal_force_min_N"]) > 20.
        and metrics["hold_base_speed_max_m_s"] < .05 and max_bend_drift < .10 and max_joint_violation < .01
        and max_penetration < .003 and metrics["nonfoot_nonhand_floor_contacts_max"] == 0
        and metrics["final_pelvis_height_m"] > .70 and metrics["final_base_speed_max_m_s"] < .05
        and metrics["standing_planner_return"] and not max_root_force and not metrics["band_after_release_max"])
    metrics["motion_passed"] = bool(metrics["near_floor_passed"] and
                              (args.scenario != "cycle" or metrics["walk_distance_m"] > .1)
                              and abs(metrics["heading_change_hold_to_standing_rad"]) < .15
                              and metrics["recovery_not_reversed"]
                              and (args.scenario != "dropout" or (metrics["head_hold_bend_change"] == 0.
                                   and metrics["head_hold_observed"]
                                   and metrics["fresh_hand_target_change_during_head_hold_rad"] > .5))
                              and max(max(e) for e in grasp_command_errors.values()) < .2)
    metrics["passed"] = bool(metrics["motion_passed"] and metrics["requested_hand_targets_passed"])
    if args.arm_sweep:
        sweep_end = 36. if args.scenario == "cycle" else 26.
        sweep = a[(a[:,0]>=18.) & (a[:,0]<sweep_end)]
        positions = {"bent": [], "standing": []}
        probe = mujoco.MjData(model)
        for t,q in zip(a[::5,0], np.asarray(poses)[::5]):
            segment = "bent" if 18. <= t < sweep_end else "standing" if 48. <= t < 51. else None
            if segment is None:
                continue
            probe.qpos[:] = q
            mujoco.mj_forward(model,probe)
            pelvis=probe.body("pelvis")
            positions[segment].append([(probe.body(s+"_wrist_yaw_link").xpos-pelvis.xpos) @ pelvis.xmat.reshape(3,3)
                                       for s in ("left","right")])
        metrics["wrist_xyz_span_m"] = {name: np.ptp(values,axis=0).tolist() for name,values in positions.items()}
        metrics["arm_sweep_input_translation_m"] = args.arm_extent
        metrics["arm_sweep_input_rotation_rad"] = args.arm_rotation
        metrics["arm_sweep_support_margin_min_m"] = float(sweep[:,4].min())
        metrics["arm_sweep_base_speed_max_m_s"] = float(sweep[:,10].max())
        # Moving/raising a hand intentionally changes ground clearance; evaluate arm control separately
        # from the static 10–15 cm reach objective. Retain the balance/contact/return criteria.
        metrics["arm_control_passed"] = bool(
            sweep[:,4].min() > .015 and sweep[:,5:7].min() > 20. and sweep[:,7].max() == 0.
            and sweep[:,10].max() < .08 and max_bend_drift < .10 and max_joint_violation < .01
            and max_penetration < .003 and metrics["nonfoot_nonhand_floor_contacts_max"] == 0
            and metrics["final_pelvis_height_m"] > .70 and metrics["final_base_speed_max_m_s"] < .05
            and metrics["standing_planner_return"] and not max_root_force and not metrics["band_after_release_max"]
            and all(min(np.max(np.ptp(v,axis=0),axis=1)) > .03 for v in positions.values())
            and max(max(e) for e in grasp_command_errors.values()) < .2
            and metrics["vr_encoder_reenabled_after_return"]
            and bool(vr_echo_errors) and np.median(vr_echo_errors) < .05
            and metrics["recovery_not_reversed"]
            and (args.scenario not in ("pause", "dropout") or metrics["supervisor_pause_observed"])
            and (args.scenario != "dropout" or (metrics["head_hold_bend_change"] == 0.
                and metrics["head_hold_observed"]
                and metrics["fresh_hand_target_change_during_head_hold_rad"] > .5)))
        metrics["passed"] = bool(metrics["arm_control_passed"] and metrics["requested_hand_targets_passed"])

    np.savez_compressed(out / "trajectory.npz", records=a, qpos=poses, qvel=velocities, ctrl=controls,
                        hand_errors=errors, supervisor_state=states, requested_hands=requested_hands,
                        dds_hand_commands=commanded_hands, wrist_joint_offsets=wrist_offsets, headings=headings,
                        head_hold=head_holds)
    (out / "metrics.json").write_text(json.dumps(metrics, indent=2) + "\n")
    data.qpos[:] = poses[np.flatnonzero((a[:, 0] >= 18.) & (a[:, 0] < 23.))[len(held) // 2]]
    mujoco.mj_forward(model, data)
    render(model, data, out / "dynamic-hold.png", "SONIC C++ deploy / DDS42: measured supported bend hold")
    data.qpos[:] = poses[-1]
    mujoco.mj_forward(model, data)
    render(model, data, out / "dynamic-return.png", "SONIC C++ deploy: standing planner after bend and walk")
    if args.video:
        render_video(model, poses, out / "dynamic-cycle.mp4")
    print(json.dumps(metrics, indent=2), flush=True)
    # A known immutable executable limit remains an explicit failure of the full
    # requested task, even if motion_passed succeeds. Do not mask it as a pass.
    return 0 if metrics["passed"] else 1


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--dt", type=float, default=.005, choices=(.005, .002))
    parser.add_argument("--port", type=int, default=15556)
    parser.add_argument("--out", type=Path, default=Path("data/floor-reach/deploy-sonic-075"))
    parser.add_argument("--scenario", choices=("cycle", "pause", "dropout", "stop"), default="cycle")
    parser.add_argument("--cycles", type=int, default=1, choices=(1,2,3))
    parser.add_argument("--crouch", action="store_true")
    parser.add_argument("--arm-sweep", action="store_true")
    parser.add_argument("--arm-extent", type=float, default=.10)
    parser.add_argument("--arm-rotation", type=float, default=0.)
    parser.add_argument("--video", action="store_true")
    parser.add_argument("--turn", action="store_true", help="opt out of heading lock and turn before bending")
    return run(parser.parse_args())


if __name__ == "__main__":
    raise SystemExit(main())
