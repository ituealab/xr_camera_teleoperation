#!/usr/bin/env python
"""fullbody_node: the headless 50 Hz loop between the operator and SONIC (PLAN §3, §4, §6, §8).

    data/xr-env/bin/python -m xr_camera_teleop.fullbody.node --source script --scenario square
    data/xr-env/bin/python -m xr_camera_teleop.fullbody.node --source quest
    data/xr-env/bin/python -m xr_camera_teleop.fullbody.node --source quest --xr-replay data/fullbody-runs/<time>
    data/xr-env/bin/python -m xr_camera_teleop.fullbody.node --source ee [--ee-start]   (a model's /ee/command stream,
        fullbody/ee_source.py; deploy/ee_command_relay.py feeds it on the robot, tools/ee_play.py in the sim)

One tick (`NodeCore.step`, pure):

    OperatorData ─► settings ─► InputSource.step ─► OperatorInput ─┬─ START/STOP ─► sonic/lifecycle ─► commands
     (xr_frame,     (SET, MARK   (quest | script)   (live, ready,   │                    │ phase
      panel          applied)                        events, intent)└──────────► Supervisor ─► FullBodyCommand
      actions)                                                                              ─► sonic/adapter ─► planner

Operator settings (fullbody/settings.py) are the node's: they start from configs/fullbody.yaml `operator_settings`,
each panel SET changes one with `OperatorSettings.with_value`, and the source sees the values in effect in
`OperatorData.settings` together with this tick's other panel actions in `OperatorData.ui`. MARK actions (trial
brackets) stay in the node: they are logged, never passed on.

Around it (`run`, the only I/O): SONIC's ZMQ ends (PUB bound on deploy.zmq_port, telemetry SUB on zmq_out_port),
the xr_frame input (Quest source only: the Quest server's SUB, or with --xr-replay the xr_frame records of a
recorded run played back in real time, times shifted to now; the node exits when the recording ends), the headset
panel link (fullbody/operator_link.py: panel actions SUB on node.ui_addr, node status PUB on node.status_addr; not
with --xr-replay), the run log, absolute 20 ms deadlines. A planner message goes out on every
tick in every state, so SONIC never sees its 1 s planner timeout while the node runs.

Run log (fullbody/runlog.py, data/fullbody-runs/<time>/): per tick a `tick` record (inputs that are not the source's
own: telemetry receive times, node-injected events, the panel actions received; outputs: the settings in effect,
supervisor state, lifecycle phase, the planner fields exactly as sent, command messages, transition notes), an
`xr_frame` record whenever a new frame was used, and
a `robot` record per new telemetry sample (joints, IMU, hands, the VR targets SONIC saw). meta.json holds the
source description and the effective configs, so tools/fullbody_replay.py can rebuild the node and re-derive every
tick.

Exit: a finished script (its result is the exit code), or SIGINT/SIGTERM. If SONIC is being stopped the node keeps
ticking until it has stopped; otherwise it disengages to STANDBY (IDLE, VR off, hands open) for node.release_s and
leaves SONIC standing. The node never stops SONIC implicitly: STOP is an operator (or script) request. A killed node
leaves SONIC running on its own: 1 s later SONIC's planner timeout puts the legs in IDLE (docs/quest-sonic/P2_node.md).
"""
from __future__ import annotations

import argparse
import hashlib
import signal
import sys
import time
from dataclasses import dataclass, replace
from pathlib import Path
from typing import Optional

import numpy as np
import yaml

from xr_camera_teleop.fullbody import ee_wire
from xr_camera_teleop.fullbody.arms import ArmsParams
from xr_camera_teleop.fullbody.ee_source import EEParams, EESource, target_from_wire
from xr_camera_teleop.fullbody.operator_link import ActionInbox, LinkError, NodeStatus, action_to_dict
from xr_camera_teleop.fullbody.quest_source import QuestParams, QuestSource
from xr_camera_teleop.fullbody.runlog import RunWriter, new_run_dir
from xr_camera_teleop.fullbody.scripted import SCENARIOS, ScriptSource
from xr_camera_teleop.fullbody.settings import OperatorSettings, UiKind
from xr_camera_teleop.fullbody.supervisor import Postures, Supervisor, SupervisorParams, SupervisorStep
from xr_camera_teleop.fullbody.types import Event, InputSource, OperatorData, OperatorInput, State
from xr_camera_teleop.fullbody.xr_frame import SOURCES as XR_SOURCES
from xr_camera_teleop.fullbody.xr_frame import source as xr_source
from xr_camera_teleop.fullbody.xr_frame import to_dict as xr_frame_to_dict
from xr_camera_teleop.paths import CONFIGS
from xr_camera_teleop.sonic import protocol
from xr_camera_teleop.sonic.adapter import planner_fields
from xr_camera_teleop.sonic.bend import BendStream, REFERENCE
from xr_camera_teleop.sonic.lifecycle import Lifecycle, LifecycleParams, LifecycleStep, Phase, SonicObservation

CONFIG = CONFIGS / "fullbody.yaml"


# ---------------------------------------------------------------------------------------------------- config

def load_config(path: Path | str = CONFIG, sonic_config: Path | str | None = None) -> dict:
    """{"fullbody": configs/fullbody.yaml, "sonic_deploy": the deploy section of the SONIC config it names}.

    `sonic_config` overrides fullbody.yaml's `sonic_config` (a path, or a file name in the config's directory): the
    robot runs the same node with configs/sonic_robot.yaml.
    """
    path = Path(path)
    fb = yaml.safe_load(path.read_text())
    sc = Path(sonic_config if sonic_config is not None else fb["sonic_config"])
    if not sc.is_absolute() and not sc.exists():
        sc = path.parent / sc
    sonic_cfg = yaml.safe_load(sc.read_text())
    return {"fullbody": fb, "sonic_deploy": sonic_cfg["deploy"], "sonic_config": str(sc)}


def make_source(desc: dict, fullbody_cfg: dict) -> InputSource:
    """An InputSource from its description (CLI or a run's meta.json)."""
    if desc["kind"] == "script":
        return ScriptSource(desc["scenario"], Postures.from_config(fullbody_cfg["postures"]),
                            stop_at_end=desc.get("stop_at_end", True),
                            start_timeout_s=desc.get("start_timeout_s", 90.0))
    if desc["kind"] == "quest":
        return QuestSource(QuestParams.from_config(fullbody_cfg["quest"]))
    if desc["kind"] == "ee":
        params = EEParams.from_config({**fullbody_cfg.get("ee", {}), **desc.get("overrides", {})})
        return EESource(params, ArmsParams.from_config(fullbody_cfg["quest"]["arms"]),
                        Postures.from_config(fullbody_cfg["postures"]).hands_open,
                        auto_start=desc.get("auto_start", False))
    raise ValueError(f"unknown source kind {desc['kind']!r}")


# ---------------------------------------------------------------------------------------------------- pure core

@dataclass(frozen=True)
class Tick:
    t: float
    received: tuple                     # panel actions received this tick (UiAction), as delivered
    data: OperatorData                  # what the source saw: frame, settings in effect, panel actions for it
    input: OperatorInput
    life: LifecycleStep
    sup: SupervisorStep
    planner: dict                       # protocol.planner() keyword arguments
    panel_notes: tuple = ()
    motion: Optional[dict] = None        # SONIC v1 pose, or no pose; planner_mode selects the binary mode
    reference_body_q: Optional[np.ndarray] = None
    planner_mode: bool = True

    @property
    def notes(self) -> tuple:
        return self.panel_notes + self.life.notes + self.sup.notes


class NodeCore:
    """Settings -> source -> lifecycle + supervisor -> adapter, one tick at a time. Deterministic given its inputs."""

    def __init__(self, source: InputSource, fullbody_cfg: dict):
        self.source = source
        self.lifecycle = Lifecycle(LifecycleParams.from_config(fullbody_cfg["lifecycle"]))
        self.supervisor = Supervisor(Postures.from_config(fullbody_cfg["postures"]),
                                     SupervisorParams.from_config(fullbody_cfg["supervisor"]))
        self.settings = OperatorSettings.from_dict(fullbody_cfg.get("operator_settings"))
        self.segment = False                # a trial bracket (MARK start) is open
        self.marks = 0
        self.bend = BendStream()
        self._planner_mode = True

    def _apply_panel(self, actions: tuple) -> tuple[tuple, tuple]:
        """SET and MARK are the node's; the rest goes to the source. Returns (actions for the source, notes)."""
        passed, notes = [], []
        for a in actions:
            if a.kind is UiKind.SET:
                try:
                    self.settings = self.settings.with_value(a.key, a.value)
                except (KeyError, TypeError, ValueError) as e:
                    notes.append(f"panel: setting refused ({e})")
                    continue
                notes.append(f"panel: {a.key} = {getattr(self.settings, a.key)!r}")
                passed.append(a)
            elif a.kind is UiKind.MARK:
                self.marks += 1
                self.segment = a.value == "start"
                notes.append(f"panel: segment {a.value} (mark {self.marks})")
            else:
                notes.append(f"panel: {a.kind.value}")
                passed.append(a)
        return tuple(passed), tuple(notes)

    def step(self, now: float, data: OperatorData, obs: SonicObservation, node_events: tuple = (),
             body_q=None) -> Tick:
        """`data` is what the operator side delivered: the latest frame and the panel actions received since the
        previous tick (`data.ui`; its `settings` are not read, the node owns them)."""
        ui, panel_notes = self._apply_panel(tuple(data.ui))
        seen = OperatorData(frame=data.frame, settings=self.settings, ui=ui, ee=data.ee)
        inp = self.source.step(now, seen, self.supervisor.state)
        if node_events:
            inp = replace(inp, events=tuple(inp.events) + tuple(node_events))
        life = self.lifecycle.step(now, obs, start=Event.START in inp.events, stop=Event.STOP in inp.events)
        sup = self.supervisor.step(now, inp, life.phase is Phase.RUNNING)
        bend_phase = self.bend.phase
        motion = self.bend.step(now, inp.status.get("floor_bend", 0.),
                                sup.state is State.ACTIVE and inp.live and inp.ready,
                                life.phase is Phase.RUNNING, sup.cmd, body_q,
                                head_hold=bool(inp.status.get("head_hold", False)))
        fields = self.bend.planner_fields(planner_fields(sup.cmd))
        # STOP must keep the selected binary mode. Switching STREAMED -> PLANNER
        # at the same time triggers upstream's blocking planner initialization
        # before shutdown, delaying its damping-only motor command by >5 seconds.
        if life.phase is not Phase.STOPPING:
            self._planner_mode = motion is None
        if self.bend.phase != bend_phase:
            panel_notes += (f"SONIC bend: {bend_phase} -> {self.bend.phase}",)
        if motion is not None:
            inp = replace(inp, status={**inp.status, "sonic_bend": self.bend.phase,
                                       "sonic_bend_amplitude": round(self.bend.amount, 4)})
        elif self.bend.restoring_arms:
            inp = replace(inp, status={**inp.status, "sonic_bend": "restoring_arms"})
        elif self.bend.awaiting_upright:
            inp = replace(inp, status={**inp.status, "sonic_bend": "upright_required"})
        return Tick(now, tuple(data.ui), seen, inp, life, sup, fields, panel_notes, motion, body_q,
                    self._planner_mode)


def encode_planner(fields: dict) -> dict:
    """Planner fields as they go on the wire (int mode, little-endian float32 bytes), for logs and comparison."""
    return {k: (int(v) if k == "mode" else np.asarray(v, dtype="<f4").reshape(-1).tobytes()) for k, v in fields.items()}


def tick_record(tick: Tick, i: int, obs: SonicObservation, node_events: tuple) -> dict:
    """Payload of a run-log `tick` record."""
    return {"i": i, "obs": {"t_control": obs.t_control, "t_present": obs.t_present},
            "node_events": [e.value for e in node_events],
            "ui": [action_to_dict(a) for a in tick.received],
            "settings": tick.data.settings.to_dict(),
            "input": {"live": tick.input.live, "ready": tick.input.ready,
                      "events": [e.value for e in tick.input.events], "status": dict(tick.input.status)},
            "state": tick.sup.state.value, "phase": tick.life.phase.value, "sonic": tick.life.sonic,
            "planner": encode_planner(tick.planner),
            "planner_mode": tick.planner_mode,
            "commands": [{"start": c.start, "stop": c.stop} for c in tick.life.commands],
            "notes": list(tick.notes),
            # The entire future window repeats every tick. Hash its exact wire
            # bytes for replay instead of logging >2 GB/hour of redundant frames.
            "motion": None if tick.motion is None else {
                "sha256": hashlib.sha256(protocol.pose(**tick.motion)).hexdigest(),
                "first_frame": int(tick.motion["frame_index"][0]),
                "last_frame": int(tick.motion["frame_index"][-1])},
            "reference_body_q": None if tick.reference_body_q is None else
                np.asarray(tick.reference_body_q, dtype="<f8").tobytes()}


# ---------------------------------------------------------------------------------------------------- I/O

class SonicLink:
    """SONIC's zmq_manager input (we bind the PUB, SONIC connects) and its telemetry (SUB)."""

    def __init__(self, deploy: dict):
        import zmq

        from xr_camera_teleop.sonic import telemetry

        self._zmq, self._tel = zmq, telemetry
        ctx = zmq.Context.instance()
        self.pub = ctx.socket(zmq.PUB)
        self.pub.setsockopt(zmq.LINGER, 0)
        self.pub.setsockopt(zmq.SNDHWM, 10)
        self.pub.bind(f"tcp://*:{int(deploy['zmq_port'])}")
        self.sub = ctx.socket(zmq.SUB)
        self.sub.setsockopt(zmq.LINGER, 0)
        for t in telemetry.TOPICS:
            self.sub.setsockopt(zmq.SUBSCRIBE, t)
        self.sub.connect(f"tcp://{deploy['zmq_host']}:{int(deploy['zmq_out_port'])}")
        self.t_control: Optional[float] = None
        self.t_present: Optional[float] = None

    def poll(self):
        """Drain telemetry. Returns (SonicObservation, latest (receive time, RobotState) or None)."""
        last_debug, t_debug = None, None
        while True:
            try:
                msg = self.sub.recv(self._zmq.NOBLOCK)
            except self._zmq.Again:
                break
            now = time.time()
            self.t_present = now
            if msg.startswith(self._tel.DEBUG_TOPIC):
                self.t_control, last_debug, t_debug = now, msg, now
        robot = None
        if last_debug is not None:
            try:
                robot = (t_debug, self._tel.decode_debug(last_debug))
            except (ValueError, KeyError, TypeError) as e:
                print(f"[node] bad g1_debug message: {e!r}", flush=True)
        return SonicObservation(self.t_control, self.t_present), robot

    def send(self, msg: bytes):
        self.pub.send(msg)

    def send_tick(self, tick: Tick):
        """Refresh all inputs before selecting the binary's mode. Never send torque."""
        self.send(protocol.planner(**tick.planner))
        if tick.motion is not None:
            self.send(protocol.pose(**tick.motion))
        # Repeating the desired mode makes a missed PUB packet recoverable.
        self.send(protocol.command(planner=tick.planner_mode))
        for c in tick.life.commands:
            self.send(protocol.command(start=c.start, stop=c.stop, planner=tick.planner_mode))

    def close(self):
        self.pub.close()
        self.sub.close()


class XRFrameInput:
    """Latest xr_frame from the Quest server (SUB, conflated: each message is a full snapshot)."""

    def __init__(self, addr: str):
        import zmq

        from xr_camera_teleop.fullbody import xr_frame

        self._zmq, self._xf = zmq, xr_frame
        self.sub = zmq.Context.instance().socket(zmq.SUB)
        self.sub.setsockopt(zmq.CONFLATE, 1)
        self.sub.setsockopt(zmq.LINGER, 0)
        self.sub.setsockopt(zmq.SUBSCRIBE, b"")
        self.sub.connect(addr)
        self.frame = None

    def poll(self):
        """(new frame or None, decode error or None)."""
        try:
            raw = self.sub.recv(self._zmq.NOBLOCK)
        except self._zmq.Again:
            return None, None
        try:
            self.frame = self._xf.decode(raw)
            return self.frame, None
        except self._xf.XRFrameError as e:
            return None, str(e)

    def close(self):
        self.sub.close()


class RecordedXRFrames:
    """xr_frame records of a run directory, played back in real time from the first poll (same interface as
    XRFrameInput). Frame times are shifted by (start - first record time), so sample ages are as recorded."""

    def __init__(self, run_dir: Path):
        from xr_camera_teleop.fullbody import xr_frame
        from xr_camera_teleop.fullbody.runlog import read_records

        self._xf = xr_frame
        self.records = [(r["t"], r["frame"]) for r in read_records(run_dir) if r["k"] == "xr_frame"]
        if not self.records:
            raise ValueError(f"{run_dir}: no xr_frame records")
        self.frame, self._k, self._offset = None, 0, None

    @property
    def finished(self) -> bool:
        return self._k >= len(self.records)

    def poll(self):
        now = time.time()
        if self._offset is None:
            self._offset = now - self.records[0][0]
        latest = None
        while self._k < len(self.records) and self.records[self._k][0] + self._offset <= now:
            latest = self.records[self._k][1]
            self._k += 1
        if latest is None:
            return None, None
        self.frame = self._xf.shifted(self._xf.from_dict(latest), self._offset)
        return self.frame, None

    def close(self):
        pass


class EEInput:
    """Latest robot_runtime /ee/command from deploy/ee_command_relay.py (SUB, conflated; fullbody/ee_wire.py)."""

    def __init__(self, addr: str):
        import zmq

        self._zmq = zmq
        self.sub = zmq.Context.instance().socket(zmq.SUB)
        self.sub.setsockopt(zmq.CONFLATE, 1)
        self.sub.setsockopt(zmq.LINGER, 0)
        self.sub.setsockopt(zmq.SUBSCRIBE, b"")
        self.sub.connect(addr)
        self.target = None
        self.wire: Optional[dict] = None

    def poll(self):
        """(new EETarget or None, decode error or None)."""
        try:
            raw = self.sub.recv(self._zmq.NOBLOCK)
        except self._zmq.Again:
            return None, None
        try:
            wire = ee_wire.decode(raw)
            target = target_from_wire(wire)
        except (ee_wire.EEWireError, ValueError) as e:
            return None, str(e)
        if self.target is not None and target.seq <= self.target.seq and target.t <= self.target.t:
            return None, None                      # a relay restart begins at seq 1 with a newer time: accepted
        self.target, self.wire = target, wire
        return target, None

    def close(self):
        self.sub.close()


class PanelLink:
    """The headset panel's end in the node (fullbody/operator_link.py): panel actions in (SUB, connect to the Quest
    server's PUB), node status out (PUB, bound)."""

    def __init__(self, ui_addr: str, status_addr: str, max_age_s: float):
        import zmq

        self._zmq = zmq
        ctx = zmq.Context.instance()
        self.sub = ctx.socket(zmq.SUB)
        self.sub.setsockopt(zmq.LINGER, 0)
        self.sub.setsockopt(zmq.SUBSCRIBE, b"")
        self.sub.connect(ui_addr)
        self.pub = ctx.socket(zmq.PUB)
        self.pub.setsockopt(zmq.LINGER, 0)
        self.pub.setsockopt(zmq.SNDHWM, 4)
        self.pub.bind(status_addr)
        self.inbox = ActionInbox(max_age_s)

    def poll(self, now: float) -> tuple[tuple, list]:
        """(new panel actions in order, errors)."""
        actions, errors = [], []
        while True:
            try:
                raw = self.sub.recv(self._zmq.NOBLOCK)
            except self._zmq.Again:
                break
            try:
                actions += self.inbox.accept(raw, now)
            except LinkError as e:
                errors.append(str(e))
        return tuple(actions), errors

    def publish(self, status: NodeStatus):
        try:
            self.pub.send(status.encode(), self._zmq.NOBLOCK)
        except self._zmq.Again:
            pass

    def close(self):
        self.sub.close()
        self.pub.close()


def node_status(core: NodeCore, tick: Tick, now: float, i: int, rate_hz: float, overruns: int, data: OperatorData,
                obs: SonicObservation, run_dir: Optional[Path], last_ui_seq: int, notes) -> NodeStatus:
    ages = {}
    f = data.frame
    for k in XR_SOURCES:
        st = xr_source(f, k).stamp if f is not None else None
        ages[k] = round(1e3 * (now - st.t), 1) if st is not None and st.valid and st.seq > 0 else None
    ages["telemetry"] = round(1e3 * (now - obs.t_present), 1) if obs.t_present is not None else None
    return NodeStatus(t=now, tick=i, state=tick.sup.state.value, resumes_by_itself=core.supervisor.resumes_by_itself,
                      phase=tick.life.phase.value, sonic=tick.life.sonic, live=tick.input.live,
                      ready=tick.input.ready, operator=dict(tick.input.status), settings=core.settings.to_dict(),
                      rate_hz=round(rate_hz, 2), overruns=overruns, ages_ms=ages,
                      run=run_dir.name if run_dir else None, segment=core.segment, marks=core.marks,
                      last_ui_seq=last_ui_seq, notes=list(notes))


def run_meta(source: InputSource, cfg: dict, config_path: Path) -> dict:
    from xr_camera_teleop.sonic import assets

    meta = {"writer": "fullbody/node.py", "source": source.describe(), "config": cfg,
            "config_sha256": hashlib.sha256(Path(config_path).read_bytes()).hexdigest(),
            "sonic_bend": {"reference": REFERENCE.name,
                           "reference_sha256": hashlib.sha256(REFERENCE.read_bytes()).hexdigest(),
                           "max_amplitude": .70, "transport": "pose-v1", "wrist_translation_limit_m": .22}}
    try:
        manifest = assets.for_deploy(cfg["sonic_deploy"])
        m = assets.load(manifest)
        meta["sonic_assets"] = {"manifest": manifest.name,
                                "manifest_sha256": hashlib.sha256(manifest.read_bytes()).hexdigest(),
                                "source_commit": m.source_commit, "dds_domain": m.dds_domain}
    except Exception as e:  # noqa: BLE001  (the manifest is informative here, never a reason not to run)
        meta["sonic_assets"] = {"error": repr(e)}
    return meta


def run(source: InputSource, cfg: dict, run_dir: Optional[Path], config_path: Path = CONFIG,
        xr_replay: Optional[Path] = None) -> int:
    fb = cfg["fullbody"]
    node_cfg = fb["node"]
    core = NodeCore(source, fb)
    link = SonicLink(cfg["sonic_deploy"])
    xr = None
    if isinstance(source, QuestSource):
        xr = RecordedXRFrames(xr_replay) if xr_replay else XRFrameInput(node_cfg["xr_frame_addr"])
    ee = EEInput(source.p.addr) if isinstance(source, EESource) else None
    panel = None if xr_replay else PanelLink(node_cfg["ui_addr"], node_cfg["status_addr"],
                                              float(node_cfg["ui_max_age_s"]))
    meta = run_meta(source, cfg, config_path)
    if xr_replay:
        meta["xr_replay"] = str(xr_replay)
    writer = RunWriter(run_dir, meta) if run_dir else None
    period = 1.0 / float(node_cfg["rate_hz"])
    status_period = 1.0 / float(node_cfg["status_hz"])

    signals = {"n": 0}

    def on_signal(*_):
        signals["n"] += 1
    for sig in (signal.SIGINT, signal.SIGTERM):
        signal.signal(sig, on_signal)

    print(f"[node] source {source.describe()['kind']}, SONIC :{cfg['sonic_deploy']['zmq_port']} "
          f"(telemetry :{cfg['sonic_deploy']['zmq_out_port']}), {1 / period:g} Hz, "
          f"log {run_dir if run_dir else 'off'}", flush=True)
    i, overruns, last_status, frame_seq = 0, 0, time.time(), None
    shutdown_at, release_until = None, None
    late_max = 0.0
    last_panel, panel_ticks, recent_notes = time.time(), 0, []
    next_t = time.perf_counter()
    body_q = None
    try:
        while True:
            now = time.time()
            obs, robot = link.poll()
            if robot is not None:
                body_q = robot[1].body_q
            frame = None
            if xr is not None:
                _, err = xr.poll()
                if err is not None and writer:
                    writer.write("xr_frame_error", now, error=err)
                if xr.frame is not None and xr.frame.seq != frame_seq:
                    frame_seq = xr.frame.seq
                    if writer:
                        writer.write("xr_frame", now, frame=xr_frame_to_dict(xr.frame))
                frame = xr.frame
            actions = ()
            if panel is not None:
                actions, errors = panel.poll(now)
                for err in errors:
                    print(f"[node] bad panel message: {err}", flush=True)
                    if writer:
                        writer.write("ui_error", now, error=err)
            if ee is not None and shutdown_at is None:
                new, err = ee.poll()
                if err is not None:
                    print(f"[node] bad EE command: {err}", flush=True)
                    if writer:
                        writer.write("ee_error", now, error=err)
                if new is not None and writer:
                    writer.write("ee_command", now, command=ee.wire)
            data = OperatorData(frame=frame, ui=actions,
                                ee=None if (ee is None or shutdown_at is not None) else ee.target)
            if robot is not None and writer:
                writer.write("robot", robot[0], state=robot[1].to_dict())

            node_events: tuple = ()
            replay_done = isinstance(xr, RecordedXRFrames) and xr.finished
            if shutdown_at is None and (signals["n"] or source.result is not None or replay_done):
                shutdown_at = now
                release_until = now + float(node_cfg["release_s"])
            if shutdown_at is not None and core.lifecycle.phase is not Phase.STOPPING \
                    and core.supervisor.state in (State.ACTIVE, State.PAUSED):
                node_events = (Event.DISENGAGE,)

            tick = core.step(now, data, obs, node_events, body_q=body_q)
            link.send_tick(tick)
            if writer:
                writer.write("tick", now, **tick_record(tick, i, obs, node_events))
            for note in tick.notes:
                print(f"[node] {time.strftime('%H:%M:%S')} {note}", flush=True)
                recent_notes = (recent_notes + [f"{time.strftime('%H:%M:%S')} {note}"])[-5:]
            i += 1
            panel_ticks += 1
            if panel is not None and now - last_panel >= status_period:
                panel.publish(node_status(core, tick, now, i, panel_ticks / (now - last_panel), overruns, data, obs,
                                          run_dir, panel.inbox.last_seq, recent_notes))
                last_panel, panel_ticks = now, 0

            if now - last_status >= float(node_cfg["status_period_s"]):
                last_status = now
                posture_status = tick.input.status
                print(f"[node] {tick.sup.state.value:8s} lifecycle {tick.life.phase.value:8s} SONIC {tick.life.sonic}"
                      f"  live {tick.input.live} ready {tick.input.ready}  ticks {i} overruns {overruns}"
                      f" (max late {1e3 * late_max:.1f} ms)"
                      f"  posture {posture_status.get('crouch', '-')}"
                      f" reach {posture_status.get('floor_bend', 0.)}"
                      f" bend {core.bend.phase}/{core.bend.amount:.3f}"
                      f" neck_drop_m {posture_status.get('neck_drop_m', '-')}"
                      f" lean_deg {posture_status.get('lean_pitch_deg', '-')}"
                      f" gaze_deg {posture_status.get('head_pitch_deg', '-')}", flush=True)
                late_max = 0.0
                if writer:
                    writer.flush()

            if shutdown_at is not None:
                stopping = core.lifecycle.phase is Phase.STOPPING
                if signals["n"] > 1 or (not stopping and now >= release_until and not core.bend.streaming):
                    break

            next_t += period
            delay = next_t - time.perf_counter()
            if delay > 0:
                time.sleep(delay)
            else:
                overruns += 1
                late_max = max(late_max, -delay)
                if -delay > 5 * period:
                    next_t = time.perf_counter()        # far behind: resynchronise instead of bursting
    finally:
        result = source.result
        if writer:
            writer.write_meta(ticks=i, overruns=overruns, t_end=time.time(),
                              result=None if result is None else {"ok": result.ok, "reason": result.reason})
            writer.close()
        link.close()
        if xr is not None:
            xr.close()
        if ee is not None:
            ee.close()
        if panel is not None:
            panel.close()
    if result is not None:
        print(f"[node] {'OK' if result.ok else 'FAILED'}: {result.reason}", flush=True)
        return 0 if result.ok else 1
    return 0


def main(argv=None) -> int:
    ap = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    ap.add_argument("--source", choices=["script", "quest", "ee"], required=True)
    ap.add_argument("--ee-start", action="store_true",
                    help="ee source: send SONIC `start` once (SONIC takes control and the robot stands); without it "
                         "the node waits for SONIC to be controlling already")
    ap.add_argument("--ee-addr", metavar="ZMQ", help="ee source: the relay's PUB address (default: fullbody.yaml ee.addr)")
    ap.add_argument("--ee-idle-pose", choices=["none", "home"],
                    help="ee source: the arms without a model stream (default: fullbody.yaml ee.idle_pose). home: raise "
                         "them to HOME once SONIC controls, return there after each model run; the node's stop lowers them")
    ap.add_argument("--hold-home", dest="ee_idle_pose", action="store_const", const="home",
                    help="ee source: same as --ee-idle-pose home")
    ap.add_argument("--scenario", choices=[*SCENARIOS, "all"], help="script source: what to play")
    ap.add_argument("--keep-running", action="store_true",
                    help="script source: do not STOP SONIC at the end (leave the robot standing)")
    ap.add_argument("--xr-replay", type=Path, metavar="RUN_DIR",
                    help="quest source: play the xr_frame records of a recorded run instead of the Quest server")
    ap.add_argument("--config", type=Path, default=CONFIG)
    ap.add_argument("--sonic-config", type=Path, metavar="YAML",
                    help="SONIC deploy config instead of fullbody.yaml's sonic_config (PC2: sonic_robot.yaml)")
    ap.add_argument("--no-finger-retarget", action="store_true",
                    help="tracked hands hold the open pose (no dex-retargeting); controller triggers still close the "
                         "hands (PC2: the retarget takes 11-20 ms per hand there, more than the 50 Hz budget)")
    ap.add_argument("--run-dir", type=Path, help="run directory (default: a new data/fullbody-runs/<time>)")
    ap.add_argument("--no-log", action="store_true")
    a = ap.parse_args(argv)
    if a.source == "script" and not a.scenario:
        ap.error("--source script needs --scenario")
    if a.xr_replay and a.source != "quest":
        ap.error("--xr-replay belongs to --source quest")
    if (a.ee_start or a.ee_addr or a.ee_idle_pose) and a.source != "ee":
        ap.error("--ee-start / --ee-addr / --ee-idle-pose / --hold-home belong to --source ee")
    cfg = load_config(a.config, a.sonic_config)
    if a.no_finger_retarget:
        cfg["fullbody"]["quest"]["hands"]["retarget"] = False
    if a.source == "script":
        desc = {"kind": "script", "scenario": a.scenario, "stop_at_end": not a.keep_running}
    elif a.source == "ee":
        overrides = {"addr": a.ee_addr} if a.ee_addr else {}
        if a.ee_idle_pose:
            overrides["idle_pose"] = a.ee_idle_pose
        desc = {"kind": "ee", "auto_start": a.ee_start, "overrides": overrides}
    else:
        desc = {"kind": "quest"}
    source = make_source(desc, cfg["fullbody"])
    run_dir = None if a.no_log else (a.run_dir or new_run_dir())
    return run(source, cfg, run_dir, a.config, a.xr_replay)


if __name__ == "__main__":
    sys.exit(main())
