## Current Quest behavior (2026-11-16)

A stationary head/neck drop over 12 cm for 0.25 s requests the forward SONIC bend,
including a vertical crouch with a level gaze. No planner squat is emitted during entry.
Depth controls amplitude, still capped at the same 75% reference. Rise below 7 cm
releases the bend. Walking and the crouch-enable setting retain their gates.

The tracking reference is acquired automatically from 0.15 s / 5 valid samples
with fresh hand/controller tracking (never from an unattended headset on a desk);
looking down is accepted. A/X hold and **Take control** engage using the existing
reference, including while crouched. Missing frames never erase it. Session/recenter
changes transform the reference using the last and new head poses rather than
requiring another calibration. Actual tracking loss still pauses motion. Reconnects
cannot reveal unobserved body motion; automatic rebasing maintains the previous drop.
A settled higher neck position (over 8 cm above the reference) updates the reference
automatically while standing. A crouch never lowers the stored reference. This fixes
the observed desk-height startup that left the operator 67 cm above their baseline.

The streamed wrist translation envelope is now 80 mm per arm, with joint offsets
limited to 0.25 rad each / 0.4 rad norm, slewed at 0.4 rad/s. Wrist orientations still
follow the reference; this is bounded reach adjustment, not unrestricted arm tracking.
Finger commands remain independent.

Reproduce the vertical-crouch and independent arm sweep with the real DDS42 binary:

```bash
MUJOCO_GL=egl data/sonic-sim-venv/bin/python -m xr_camera_teleop.tools.sonic_bend_deploy \
  --crouch --arm-sweep --out data/floor-reach/crouch-arms
```

The actual binary run in `data/floor-reach/crouch-arms/metrics.json` passed the
vertical-crouch/arm-sweep/standing/walking checks at 5 ms physics: median hand
clearance 13.28/13.54 cm, minimum support margin 3.59 cm, no falls, no hand support,
standing return and 0.89 m walking. Joint offsets reached the 0.25 rad bound.
These checks confirm command tracking, not fingertip contact: the previously
documented index-pinch geometry limitation remains.

The earlier sections below describe the original validation envelope (15 mm wrists).

# Live head bend through SONIC

`fullbody.node --source quest` now maps the real QuestSource's `floor_bend` request
to the existing SONIC executable's **version-1 streamed motion**. The normal
launcher needs no alternate backend switch. All body control remains SONIC's
pinned encoder/decoder and ordinary motor output. No inverse-dynamics controller,
custom whole-body torque backend, root wrench, or simulator qpos assignment is
part of this live path.

`sonic/bend.py` uses the collision-aware reference from `FLOOR_REACH.md`, capped
at the validated **75% amplitude**. `assets/sonic/floor_bend_v1.npz` is a 13 KB
repository-managed reference, independent of ignored `data/` run artifacts.
Runtime needs numpy, not MuJoCo, scipy, ONNX Runtime or a new robot-side controller.

## Live reach detection and regression (2026-11-16)

The morning runtime's `data/fullbody-runs/20261116-153453/` identified a source
detection failure, before SONIC transport. Its metadata confirms the merged
`4c2c489` code, `floor_bend_v1.npz`, the 0.75 amplitude cap, and the default Quest
configuration. The running simulation uses DDS42. The node selected planner
SQUAT and emitted zero streamed poses. During the first reach the measured neck
dropped approximately **36 cm**, the headset looked down **41 degrees**, but
forward neck displacement implied only **13 degrees** of lean. The old gate
required **25 degrees** of translation-derived lean, so that real reach could
never request streaming. The fixed-hip synthetic 60-degree bend tests missed it.

The reach gate now accepts either translation-derived forward lean or downward
head pitch above `floor_enter_pitch_deg` (default 25 degrees), together with an
independent neck drop above `floor_enter_drop_m` (25 cm), idle legs for
`stick_idle_s` (0.5 s), enabled crouching, and `floor_hold_s` (0.4 s) of sustained
reach. The torso lean estimate still uses the neck pivot; nodding does not bend
the standing robot. Upright vertical squats retain the planner. A deep squat
while looking down meets the reach gesture: head tracking alone cannot determine
the operator's hip angle. Once bending, the existing rise threshold, source and
stream rate limits, pause/head-loss recovery, and 75% reference cap still apply.

`tests/fixtures/quest_deep_downward_reach.npz` retains 2,623 actual head records
as observed at node ticks 21928–24550, including the calibration window and first
reach (about 52.4 seconds). It stores float32 head matrices, original head sample
sequence numbers and ages, and relative node times; it omits hands, controllers
and panel content. The regression feeds those head samples at the recorded tick
times through the real QuestSource, NodeCore and SONIC encoder, with idle
controllers, a calibration action and fresh stand-in SONIC telemetry. It checks
ACTIVE streaming despite inferred lean below 25 degrees, positive bend
amplitude, `planner=false`, a 51-by-29 joint reference, and absence of VR targets.
The fixed replay emits 303 streamed ticks, entering at relative time 46.4 s with
35.83 cm neck drop, 40.9-degree gaze and 13.0-degree inferred lean. Inferred lean
remains at or below 19.1 degrees during BEND; peak stream amplitude is 0.195
during this short reach and return.
This proves recorded-input detection and wire activation, **not physical policy
tracking or new clearance measurements**.

Source status and run logs now include `neck_drop_m` and `head_pitch_deg`, alongside
`lean_pitch_deg`, `floor_bend`, `sonic_bend` and `sonic_bend_amplitude`. The periodic
console line also reports the posture, request, stream phase/amplitude and reach
measurements, so source rejection can be distinguished from a transport problem.

Deployment needs a node restart to load Python changes and a fresh upright Quest
calibration. The parent coordinates that restart with the finger and Quest UI
changes; this investigation leaves all runtime processes running. After restart,
verify a live downward reach produces a `planner -> entering -> bending` note,
`planner_mode=false` and non-null `motion` in the new run, then inspect actual
robot motion/telemetry and upright recovery. The physical acceptance measurements
below remain evidence for the existing reference, not a post-fix live test.

## Transport and transitions

The node refreshes `command {planner:false}` and `pose` on its existing publisher.
The pose header is version 1, with `joint_pos`/`joint_vel` shaped `[51,29]` in
**IsaacLab order**, `body_quat_w [51,4]` in wxyz, consecutive int64 `frame_index`,
and `catch_up=false`. Its one-second future window serves SONIC's ten-frame,
step-five reference encoder. Both seven-joint Dex3 targets appear in every pose.
VR fields are absent during streaming, preserving the validated joint reference.

The handover blends measured body joints into the reference's standing endpoint
over 1.5 seconds. Reference amplitude changes at at most 0.15/s with bounded
acceleration. Recovery reaches
standing, settles for two seconds, then restores
`planner=true`. Walking stays blocked during that recovery. The binary recaptures
actual robot heading on each mode switch; subsequent planner vectors are rebased
to the new stance, so returning to planner mode does not replay the old turn.

Only ACTIVE, live, ready input can request a bend. During the bounded
`head_hold`, amplitude and all predicted future bend frames freeze; independently
fresh hands can still move. A full head timeout, pause or disengage latches a
standing recovery. Auto-resume while the operator is still bent cannot reverse
that recovery: return upright once before requesting another bend. Until the operator
rises, the recovered planner holds standing with VR off, avoiding reintroducing
old bent torso/low-wrist targets against the standing legs. Finger controls remain
independent. Explicit STOP preempts streaming and sends SONIC's normal stop
command while retaining the current binary mode. Changing to planner mode during
STOP triggers an upstream planner initialization wait before damping; the node
therefore keeps `planner=false` throughout STOPPING when stopping from a bend.
Graceful node shutdown
waits for the standing recovery before exiting; allow roughly 12 seconds from
the deepest bend. A second termination signal retains the immediate-exit escape.

Tracked wrists retain a small translation adjustment around the tested reach:
15 mm per side, damped through reference Jacobians, at most 0.05 rad per joint
and 0.08 rad per arm. Torso, leg reference and wrist orientations remain those of
the validated bend. This is a bounded reaching posture, not arbitrary low-wrist
or wrist-orientation tracking. Finger targets remain independent and unchanged.

## Reproduce on sol_ozellik

The acceptance tool refuses an already-running simulation or deploy executable,
because different ZMQ ports cannot isolate the executable's compiled DDS domain.
Stop the user-facing simulation first. It uses **DDS42 only**, private ports
15556/15557, a private flat scene, and no live-runtime discovery file, cameras,
Quest receiver or viewer. It terminates only its own child executable.

```bash
MUJOCO_GL=egl data/sonic-sim-venv/bin/python -u \
  -m xr_camera_teleop.tools.sonic_bend_deploy \
  --out data/floor-reach/deploy-sonic-075

# Turn before bending, then verify planner walking resumes in that stance:
MUJOCO_GL=egl data/sonic-sim-venv/bin/python -u \
  -m xr_camera_teleop.tools.sonic_bend_deploy --turn \
  --out data/floor-reach/deploy-sonic-075-turn

# Repeat independently for a 4-second head dropout or explicit operator pause:
MUJOCO_GL=egl data/sonic-sim-venv/bin/python -u \
  -m xr_camera_teleop.tools.sonic_bend_deploy --scenario dropout \
  --out data/floor-reach/deploy-sonic-075-dropout
MUJOCO_GL=egl data/sonic-sim-venv/bin/python -u \
  -m xr_camera_teleop.tools.sonic_bend_deploy --scenario pause \
  --out data/floor-reach/deploy-sonic-075-pause

# Verify explicit STOP from the held bend reaches normal DDS damping:
MUJOCO_GL=egl data/sonic-sim-venv/bin/python -u \
  -m xr_camera_teleop.tools.sonic_bend_deploy --scenario stop \
  --out data/floor-reach/deploy-sonic-live-stop
```

Default physics timestep is the live **0.005 s**, not the offline demo's 0.002 s.
`--dt .002` is available for comparison. Each run records actual integrated qpos,
qvel, controls, contact metrics, requested/DDS finger targets, wrist offsets and
headings in `trajectory.npz`, plus executable logs and dynamic hold/return PNGs.
`--video` renders those saved dynamic states after the physical run.

The exact user-facing commands remain:

```bash
data/sonic-sim-venv/bin/python -m xr_camera_teleop.sim.run_sonic_sim
data/sonic-sim-venv/bin/python -m xr_camera_teleop.sonic.run_deploy --respawn
data/xr-env/bin/python -m xr_camera_teleop.fullbody.node --source quest
```

The parent owns final network/Quest setup and the user-facing launch. Do not run
the acceptance tool beside those DDS42 processes. On actual hardware the node
uses the existing robot deploy configuration and protocol; these measurements
establish simulation behavior only, not hardware readiness or object pickup.

## Measured deployment evidence and hand limitation

The final default-path binary run at 5 ms is
`data/floor-reach/deploy-sonic-live-cycle/metrics.json`: median hand clearance
**12.69 / 13.41 cm**, p95 **12.95 / 13.68 cm**, minimum foot loads **161.2 / 178.1 N**,
minimum COM support margin **3.60 cm**, maximum hold speed **0.00943 m/s**.
There were no falls, other body-floor contacts, hand support forces, gantry forces
after release or timing backlog resets. Foot displacement from bend entry before
the walking test was **3.75 cm**. It returned to a **0.783 m** standing pelvis and
walked **0.899 m** after the planner handover. Both `near_floor_passed` and
`motion_passed` are true. The separate first binary run reproduced **13.21 /
13.68 cm** median clearance and **0.872 m** resumed walking.

The final independent runs use `data/floor-reach/deploy-sonic-live-<case>/`:

| Case | Median hand clearance L/R | Maximum foot drift from bend entry | Body acceptance |
| --- | --- | --- | --- |
| cycle | 12.69 / 13.41 cm | 3.75 cm | passed, planner walking resumed |
| dropout | 12.55 / 13.22 cm | 4.17 cm | passed, standing recovery |
| pause | 13.16 / 13.50 cm | 4.29 cm | passed, standing recovery |

During the four-second head dropout, the bounded head-hold interval changed bend
amplitude by exactly **0**, while independently fresh finger targets changed by
**1.349 rad**. After the one-second head timeout, standing recovery completed and
was not reversed by auto-resume. The explicit pause trial likewise remained at
zero bend after resume until the operator returned upright. Every run had zero
falls and a settled planner standing return. Overall `passed` remains false for
the existing executable's index-pinch limit described below.

The independent explicit-STOP run is
`data/floor-reach/deploy-sonic-live-stop-confirm/metrics.json`: from the held
75% bend, the actual DDS command reached **kp=0, kd=8, feedforward torque=0** on
all 29 body motors in **0.050 s**. The executable exited normally in **0.570 s**,
with no planner-mode switch or initialization timeout. This STOP-specific test
passed. STOP is the existing damping shutdown; pause/disengage performs the
standing recovery.

The turned-stance test opts out of the default heading lock. The run in
`data/floor-reach/deploy-sonic-075-turn-confirm/metrics.json` held about
**12.76 / 12.18 cm**, p95 **13.08 / 13.71 cm**, returned within **0.0025 rad**
of its held heading, and resumed walking **0.845 m**. Its maximum displacement
from bend entry was **12.73 cm**, exceeding the 10 cm full-cycle foot-drift
criterion: `near_floor_passed=false` and `motion_passed=false` for that case.
The held bend remained supported; the extra balancing step occurred during the
standing return. Turning in place changes the feet's stance, and this learned
tracker cannot promise a fixed-foot return from every such stance. The live path
retains the validated reference. Total displacement including the deliberate pre-bend turn is
reported separately from drift measured at bend entry.

The following measurements describe the **former index target** used in these saved binary runs.
The current clamp-aware replacement and its remaining geometric limitation are documented in
[Dex3 controller grasps](DEX3_GRASPS.md#geometry-and-motion). It requests −1.05 rad and is reproducible by
the software clamp, but still leaves a **29.24 mm** tip gap on both hands; middle remains **4.00 mm**.
This has been validated with private kinematics only, without restarting the live deployment. The archived
binary runs below have not been rerun, and passing requested-target tracking would not prove fingertip contact.

The existing executable hard-clamps **Dex3 thumb_0 >= -1.05 rad** in
`include/dex3_hands.hpp`, despite the hardware-zero convention's wider range.
The new index-pinch target requests **-1.4917 rad**, so exact index pinch cannot
be reproduced by this immutable executable. The target is retained on the wire;
measured thumb error is about **0.44 rad**. Middle pinch, full close and release
track within about **0.07 rad**. In the turned run, actual hands track the
executable's clamped DDS targets within **0.071 rad** for all four controls.

Clearance depends on the finger pose: the final default run measured about
**12.8 / 13.5 cm** during the clamped index command and **14.8 / 14.8 cm**
during middle pinch. Full close retracts the fingertips and raises the lowest
hand geometry to **17.6 / 19.0 cm** while both feet remain loaded. The 10–15 cm
acceptance describes the open-hand approach; this run does not establish a
closed-fist grasp at that height or successful object pickup.

The tool deliberately keeps `requested_hand_targets_passed=false` and overall
`passed=false`/exit 1 for that limitation. `motion_passed` and
`near_floor_passed` report the independent body acceptance. It does not silently
change the new grasp poses or bypass SONIC with competing hand DDS publishers.
The former index request has since been replaced as described above. A close index pinch still requires
verified physical limits/zeros and a justified deployment change; the current work does not change the binary.

The binary also has no streamed-motion sender-death watchdog: a hard-killed node
leaves its last finite reference window, then holds its endpoint. Head freshness
and graceful pause/shutdown are handled by the live node; hard-kill recovery must
remain an explicit operator action with this executable.

## Regenerate and test

```bash
# Re-solve the same collision-aware kinematic reference from immutable upstream MJCF:
MUJOCO_GL=egl data/sonic-sim-venv/bin/python \
  -m xr_camera_teleop.tools.generate_sonic_bend

# Or extract the exact reference used in the validated 75% policy experiment:
data/sonic-sim-venv/bin/python -m xr_camera_teleop.tools.generate_sonic_bend \
  --reference data/floor-reach/demo/reference.npy

data/xr-env/bin/python -m pytest -q \
  xr_camera_teleop/tests/test_sonic_bend.py \
  xr_camera_teleop/tests/test_sonic_protocol.py \
  xr_camera_teleop/tests/test_fullbody_node.py \
  xr_camera_teleop/tests/test_fullbody_head_dropout.py \
  xr_camera_teleop/tests/test_fullbody_quest_source.py \
  xr_camera_teleop/tests/test_fullbody_supervisor.py \
  xr_camera_teleop/tests/test_fullbody_posture.py \
  xr_camera_teleop/tests/test_fullbody_arms.py \
  xr_camera_teleop/tests/test_sonic_adapter.py \
  xr_camera_teleop/tests/test_sonic_assets.py
```

The asset records source commit, joint names, limits and reference SHA-256. A
fresh solve reproduced every stored array exactly in the pinned environment.
The related node/source/posture/arm/protocol/reference/asset suite passed 131 tests.
The generator solves kinematics only. It never installs or invokes the independent
inverse-dynamics torque controller. Replay now records and checks SHA-256 of the
exact stream wire bytes, frame indices and the measured-joint handover seed as
well as planner messages, avoiding redundant one-second windows in every log tick.
