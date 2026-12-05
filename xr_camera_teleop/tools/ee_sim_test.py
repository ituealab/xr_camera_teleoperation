#!/usr/bin/env python
"""The EE source against the SONIC MuJoCo sim: play a model-like /ee/command trajectory, measure what SONIC did.
Sim venv (DDS odometry, MuJoCo FK).

    deploy/xr_fullbody_sim.sh start --no-quest --no-cameras --no-viewer
    data/sonic-sim-venv/bin/python -m xr_camera_teleop.tools.ee_sim_test [--trajectory sim_check]

One run: a new data/fullbody-runs/<time>, the node started with `--source ee --ee-start` (data/xr-env), the sim's base
pose recorded into odom.msgpack, tools/ee_play.py's trajectory published on the relay wire once SONIC controls and
the robot has settled off the gantry; afterwards the node is stopped with SIGINT (it disengages and leaves SONIC
standing), SONIC is sent `stop` (the sim's gantry catches the robot, run_deploy --respawn relaunches SONIC).

Measured per trajectory segment (ee_metrics.json in the run directory):
  vr        tools/fullbody_metrics.vr_tracking: the wrist / torso VR points SONIC was sent vs FK of the measured
            joints (upstream MJCF), at the policy's best lag
  palm      the model's own target (robot_runtime torso_link palm, before any limit) vs the measured palm in that
            frame (what /ee/state would report): position cm, rotation deg, at the same lag
  hands     Dex3 commanded (planner message) vs measured, the last 0.5 s of each segment
  states    supervisor states seen
and over the run: balance (pelvis height, up-axis, base drift: odometry), the node's tick period and overruns, the
command age at the node, the dropout timeout (last command -> STANDBY) and the time to re-engage.
"""
from __future__ import annotations

import argparse
import json
import math
import os
import signal
import subprocess
import sys
import threading
import time
from pathlib import Path

import numpy as np

from xr_camera_teleop.fullbody.ee_source import SIDES, palm_in_urdf_torso
from xr_camera_teleop.fullbody.frames import rotation_angle
from xr_camera_teleop.fullbody.runlog import new_run_dir, read_meta, read_records
from xr_camera_teleop.operator.filters import quat_to_mat
from xr_camera_teleop.paths import ROOT
from xr_camera_teleop.sim import sim_config
from xr_camera_teleop.tools import ee_play, fullbody_metrics
from xr_camera_teleop.tools.fullbody_metrics import ODOM_FILE, up_z
from xr_camera_teleop.tools.fullbody_sim_test import NODE_PYTHON, Odometry, Telemetry, send_stop, wait_sonic_ready

PLAY_FILE = "ee_play.json"


def _stats(x, scale=1.0, nd=2) -> dict:
    x = np.asarray(x, dtype=float) * scale
    if x.size == 0:
        return {}
    return {"median": round(float(np.median(x)), nd), "p95": round(float(np.percentile(x, 95)), nd),
            "max": round(float(x.max()), nd), "n": int(x.size)}


def wire_pose(p) -> np.ndarray:
    T = np.eye(4)
    T[:3, :3] = quat_to_mat([p[6], p[3], p[4], p[5]])
    T[:3, 3] = p[:3]
    return T


def load_extra(run_dir: Path) -> dict:
    cmds, ticks = [], []
    for r in read_records(run_dir):
        if r["k"] == "ee_command":
            c = r["command"]
            cmds.append((r["t"], c["t_relay"], {s: wire_pose(c[s]) for s in SIDES}))
        elif r["k"] == "tick":
            pl = r["planner"]
            ticks.append({"t": r["t"], "state": r["state"], "phase": r["phase"], "notes": r["notes"],
                          "status": r["input"]["status"],
                          "hands": {s: np.frombuffer(pl[f"{s}_hand_joints"], dtype="<f4").astype(float)
                                    for s in SIDES}})
    return {"cmds": cmds, "ticks": ticks}


def palm_tracking(run: dict, extra: dict, kin, t0: float, t1: float, lag: float) -> dict | None:
    cmds = extra["cmds"]
    if not cmds:
        return None
    tc = np.array([c[0] for c in cmds])
    pos, rot = {s: [] for s in SIDES}, {s: [] for s in SIDES}
    for t, st in run["robots"]:
        if not t0 <= t < t1:
            continue
        k = np.searchsorted(tc, t - lag, side="right") - 1
        if k < 0 or (t - lag) - tc[k] > 0.1:
            continue                                   # no fresh command in force (dropout)
        L = kin.links(st.body_q)
        for s in SIDES:
            meas = palm_in_urdf_torso(L[s], s, L["torso"])
            want = cmds[k][2][s]
            pos[s].append(np.linalg.norm(meas[:3, 3] - want[:3, 3]))
            rot[s].append(math.degrees(rotation_angle(meas[:3, :3], want[:3, :3])))
    if not pos["left"]:
        return None
    return {s: {"pos_cm": _stats(pos[s], 100.0), "rot_deg": _stats(rot[s], 1.0, 1)} for s in SIDES}


def hand_tracking(run: dict, extra: dict, t0: float, t1: float) -> dict | None:
    ticks = [tk for tk in extra["ticks"] if t1 - 0.5 <= tk["t"] < t1]
    robots = [(t, st) for t, st in run["robots"] if t1 - 0.5 <= t < t1]
    if not ticks or not robots:
        return None
    out = {}
    for s in SIDES:
        cmd = np.mean([tk["hands"][s] for tk in ticks], axis=0)
        meas = np.mean([getattr(st, f"{s}_hand_q") for _, st in robots], axis=0)
        out[s] = {"cmd": cmd.round(3).tolist(), "meas": meas.round(3).tolist(),
                  "max_abs_err_rad": round(float(np.abs(meas - cmd).max()), 3)}
    return out


def analyze(run_dir: Path, kin=None) -> dict:
    run = fullbody_metrics.load(run_dir)
    extra = load_extra(run_dir)
    play = json.loads((run_dir / PLAY_FILE).read_text())
    meta = read_meta(run_dir)
    kin = kin or fullbody_metrics.G1Kinematics()
    out = {"run": str(run_dir), "node": {k: meta.get(k) for k in ("ticks", "overruns", "result")}, "segments": []}
    T0 = play["t0"]
    for name, a, b in play["segments"]:
        t0, t1 = T0 + a, T0 + b
        seg = {"name": name, "t0": round(a, 2), "t1": round(b, 2),
               "states": sorted({tk["state"] for tk in extra["ticks"] if t0 <= tk["t"] < t1})}
        vr = fullbody_metrics.vr_tracking(run, kin, t0, t1)
        lag = 0.0
        if vr is not None:
            lag = vr["best_lag_s"]
            b_ = vr["best_lag"]
            seg["vr"] = {"lag_s": lag, **{w: {"pos_cm": _stats([b_[w]["pos_m"]["median"]], 100.0)["median"],
                                              "pos_p95_cm": round(100 * b_[w]["pos_m"]["p95"], 2),
                                              "rot_deg": round(b_[w]["rot_deg"]["median"], 1)}
                                          for w in ("left", "right", "torso")}}
        palm = palm_tracking(run, extra, kin, t0, t1, lag)
        if palm is not None:
            seg["palm"] = palm
        hands = hand_tracking(run, extra, t0, t1)
        if hands is not None:
            seg["hands"] = hands
        clip = [tk["status"].get("ee_hand_clipped") for tk in extra["ticks"] if t0 <= tk["t"] < t1]
        seg["hand_clipped_ticks"] = int(sum(bool(c) for c in clip))
        seg["clamp_mm_max"] = {s: max([tk["status"].get(f"ee_clamp_mm_{s}") or 0.0 for tk in extra["ticks"]
                                       if t0 <= tk["t"] < t1] or [0.0]) for s in SIDES}
        out["segments"].append(seg)

    # timing of the node loop and of the command stream
    tt = np.array([tk["t"] for tk in extra["ticks"]])
    out["tick_period_ms"] = _stats(np.diff(tt), 1e3)
    ages = [tk["status"].get("ee_age_ms") for tk in extra["ticks"] if tk["status"].get("ee_fresh")]
    out["command_age_at_tick_ms"] = _stats([a for a in ages if a is not None])
    out["relay_to_node_ms"] = _stats([c[0] - c[1] for c in extra["cmds"]], 1e3)

    # dropout: last command before the dropout -> STANDBY; resume start -> ACTIVE again
    seg_t = {n: (T0 + a, T0 + b) for n, a, b in play["segments"]}
    if "dropout" in seg_t:
        d0, d1 = seg_t["dropout"]
        last_cmd = max((c[1] for c in extra["cmds"] if c[1] < d0 + 0.05), default=None)
        to_standby = next((tk["t"] for tk in extra["ticks"] if tk["t"] > d0 and tk["state"] == "standby"), None)
        r0 = seg_t.get("resume", (d1, d1))[0]
        to_active = next((tk["t"] for tk in extra["ticks"] if tk["t"] > r0 and tk["state"] == "active"), None)
        held = [tk["state"] for tk in extra["ticks"] if last_cmd is not None and last_cmd < tk["t"] < (to_standby or 0)]
        out["dropout"] = {"last_command_to_standby_s": None if to_standby is None or last_cmd is None
                          else round(to_standby - last_cmd, 3),
                          "held_active_ticks": int(sum(s == "active" for s in held)),
                          "resume_to_active_s": None if to_active is None else round(to_active - r0, 3)}

    # balance over the played trajectory (the gantry let go before it started)
    od = [(t, p, q) for t, p, q in run["odom"] if T0 <= t <= T0 + play["segments"][-1][2]]
    if od:
        z = np.array([p[2] for _, p, _ in od])
        uz = np.array([up_z(q) for _, _, q in od])
        out["balance"] = {"pelvis_z_min": round(float(z.min()), 3), "pelvis_z_median": round(float(np.median(z)), 3),
                          "up_z_min": round(float(uz.min()), 4),
                          "tilt_max_deg": round(math.degrees(math.acos(min(1.0, float(uz.min())))), 2),
                          "base_drift_cm": round(100 * float(np.linalg.norm(od[-1][1][:2] - od[0][1][:2])), 1),
                          "fell": bool(z.min() < 0.6 or uz.min() < 0.8)}
    notes = [(round(tk["t"] - T0, 2), n) for tk in extra["ticks"] for n in tk["notes"]]
    out["notes"] = notes
    return out


def print_report(rep: dict):
    print(f"run {rep['run']}  node {rep['node']}")
    for s in rep["segments"]:
        line = f"  {s['name']:12s} {','.join(s['states']):16s}"
        if "palm" in s:
            p = s["palm"]
            line += (f" palm L/R {p['left']['pos_cm']['median']:.1f}/{p['right']['pos_cm']['median']:.1f} cm"
                     f" (p95 {p['left']['pos_cm']['p95']:.1f}/{p['right']['pos_cm']['p95']:.1f})"
                     f" rot {p['left']['rot_deg']['median']:.1f}/{p['right']['rot_deg']['median']:.1f} deg")
        if "vr" in s:
            line += f" | VR wrist L/R {s['vr']['left']['pos_cm']:.1f}/{s['vr']['right']['pos_cm']:.1f} cm @{s['vr']['lag_s']:.2f} s"
        if "hands" in s:
            line += f" | hand err L/R {s['hands']['left']['max_abs_err_rad']:.2f}/{s['hands']['right']['max_abs_err_rad']:.2f}"
        if s["hand_clipped_ticks"]:
            line += f" clipped {s['hand_clipped_ticks']}"
        if max(s["clamp_mm_max"].values()) > 0.5:
            line += f" clamp {s['clamp_mm_max']}"
        print(line)
    for k in ("balance", "tick_period_ms", "command_age_at_tick_ms", "relay_to_node_ms", "dropout"):
        if k in rep:
            print(f"  {k}: {rep[k]}")


def run_once(a, odo: Odometry, tel: Telemetry, cfg: dict) -> Path | None:
    deploy = cfg["deploy"]
    if not wait_sonic_ready(tel, deploy):
        print("[ee] SONIC binary not waiting for start (is the sim stack up?)", flush=True)
        return None
    run_dir = new_run_dir()
    odo.record_into(run_dir / ODOM_FILE)
    tr = ee_play.TRAJECTORIES[a.trajectory]()
    player = ee_play.Player(a.addr)
    cmd = [str(a.node_python), "-u", "-m", "xr_camera_teleop.fullbody.node", "--source", "ee", "--ee-start",
           "--run-dir", str(run_dir), "--ee-addr", a.addr]
    print(f"[ee] {run_dir}: {' '.join(cmd)}", flush=True)
    with open(run_dir / "node.log", "w") as log:
        proc = subprocess.Popen(cmd, cwd=ROOT, stdout=log, stderr=subprocess.STDOUT)
    try:
        # the robot comes off the gantry under SONIC; publish the first pose meanwhile (engage happens on it)
        first = tr.segments[0].sample(0.0)
        t_end = time.time() + 60.0
        while tel.latest(timeout_ms=50) is None and time.time() < t_end:
            player.publish(first)
        if time.time() >= t_end:
            print("[ee] SONIC never took control", flush=True)
            return run_dir
        t_settle = time.time() + a.settle
        while time.time() < t_settle:
            player.publish(first)
            time.sleep(1.0 / a.rate)
        print(f"[ee] SONIC controlling; playing {a.trajectory} ({tr.duration:.1f} s)", flush=True)
        ee_play.play(tr, player, a.rate, run_dir / PLAY_FILE)
    finally:
        player.close()
        if proc.poll() is None:
            os.kill(proc.pid, signal.SIGINT)
        try:
            proc.wait(timeout=30)
        except subprocess.TimeoutExpired:
            proc.kill()
        odo.record_into(None)
        send_stop(int(deploy["zmq_port"]))
    return run_dir


def main(argv=None) -> int:
    from xr_camera_teleop.fullbody import ee_wire
    from xr_camera_teleop.sonic import assets

    ap = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    ap.add_argument("--trajectory", choices=sorted(ee_play.TRAJECTORIES), default="sim_check")
    ap.add_argument("--addr", default=ee_wire.DEFAULT_ADDR)
    ap.add_argument("--rate", type=float, default=30.0)
    ap.add_argument("--settle", type=float, default=5.0, help="s after SONIC takes control before playing")
    ap.add_argument("--repeat", type=int, default=1)
    ap.add_argument("--node-python", type=Path, default=NODE_PYTHON)
    ap.add_argument("--config", type=Path, default=sim_config.SIM_CONFIG)
    ap.add_argument("--analyze", type=Path, metavar="RUN_DIR", help="only (re)compute the metrics of a run")
    a = ap.parse_args(argv)
    kin = fullbody_metrics.G1Kinematics()
    if a.analyze:
        runs = [a.analyze]
    else:
        cfg = sim_config.load(a.config)
        odo = Odometry(assets.load().dds_domain, cfg["dds"]["interface"])
        tel = Telemetry(cfg["deploy"]["zmq_host"], int(cfg["deploy"]["zmq_out_port"]))
        runs = [r for r in (run_once(a, odo, tel, cfg) for _ in range(a.repeat)) if r is not None]
    ok = bool(runs)
    for run_dir in runs:
        if not (run_dir / PLAY_FILE).exists():
            ok = False
            continue
        rep = analyze(run_dir, kin)
        (run_dir / "ee_metrics.json").write_text(json.dumps(rep, indent=1, default=float))
        print_report(rep)
        ok &= not rep.get("balance", {}).get("fell", True)
    return 0 if ok else 1


if __name__ == "__main__":
    sys.exit(main())
