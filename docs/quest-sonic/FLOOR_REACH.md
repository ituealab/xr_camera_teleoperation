# Forward floor reach: reference experiments and SONIC follow-up

**Live integration update:** [LIVE_BEND.md](LIVE_BEND.md) documents the default
SONIC-only streamed-motion path, actual deployment-binary/DDS42/MuJoCo evidence
at the live 5 ms timestep, and the existing executable's index-pinch limitation.
The older full-depth and custom-controller experiments below remain historical
context; no custom torque controller is selected by the live node.

The independent MuJoCo demo bends forward through the hips, keeps both feet on the ground,
brings both Dex3 hands to within millimetres of the floor, holds, and returns to standing.
It uses constrained inverse dynamics and actual motor torques. It is **not a successful SONIC
planner floor reach**, and is not enabled as the live robot's torque controller.

## Run it

From `/home/aksoy-msi/code/xr_camera_teleoperation` on `sol_ozellik`:

```bash
/home/aksoy-msi/.local/bin/uv pip install \
  --python data/sonic-sim-venv/bin/python -r envs/floor-reach.requirements.txt

MUJOCO_GL=egl data/sonic-sim-venv/bin/python \
  -m xr_camera_teleop.tools.floor_reach_demo --video

# Same reference through the real pinned SONIC encoder/decoder, in-process:
MUJOCO_GL=egl data/sonic-sim-venv/bin/python \
  -m xr_camera_teleop.tools.floor_reach_demo --backend sonic \
  --reference data/floor-reach/demo/reference.npy \
  --out data/floor-reach/sonic-comparison
```

The WBC run exits 0 when its physical acceptance criteria pass. The SONIC comparison exits 1
when those same criteria fail, even if the robot subsequently recovers to standing.
The simulation setup already supplies MuJoCo 3.15.0, numpy 1.26.4, scipy 1.15.2 and PyYAML
(`envs/sonic-sim.freeze.txt`). The extra requirements are isolated to the simulation environment.

No DDS domain, ZMQ endpoint, live Quest receiver, shared-memory snapshot, viewer, gantry,
or live-runtime discovery file is opened. Scene files go into the run's private `scene/` directory.
No existing process needs to stop. The physics timestep is 2 ms; the QP updates at 100 Hz.

## What the tested pipeline actually includes

`floor_reach_demo.operator_requests` builds stamped synthetic XR frames, runs calibration/start
through the actual `QuestSource` and `NodeCore`, and takes the active source's `floor_bend`
request. SONIC lifecycle **telemetry** is a stand-in in this offline mapping stage; the physics
and either torque controller are real. Controller arm mapping also runs in the node, but this
particular whole-body demo owns a predefined symmetric reaching path, rather than consuming
arbitrary tracked wrist or finger targets.

The scalar request selects a collision-aware whole-body reference. The reference solver
constrains flat feet, centre-of-mass projection, actual hand collision distance to the plane,
and self collision. It reads joint ranges from the local upstream G1 MJCF and intersects
its optimization bounds with those ranges. It does not increase the waist or arm limits.
It uses the scene builder's existing hardware convention for Dex3 thumb zero.

The WBC backend solves floating-base inverse dynamics with joint torque bounds, a friction
pyramid, and conservative foot wrench limits. Only `data.ctrl` joint motor torques are applied.
The free root receives no commanded force, and no qpos is assigned during the dynamics loop.
MuJoCo computes the actual contacts independently. Near the end of the bend, a small vertical
task tracks each hand's lowest physical collision point to the floor. Both feet must remain
loaded; hand support is measured separately.

PNG rendering happens **after** the physics run, from saved simulated states. Rendering the
kinematic reference is explicitly labelled `KINEMATIC`; it never counts as dynamic success.
`trajectory.npz` stores time, qpos, qvel, motor commands, source bend/state and measured contact
metrics so the run can be independently examined.

## Operator mapping changes

`posture.py` no longer automatically enters KNEEL. A sustained stationary forward bend
(lean over 25 degrees, neck drop over 0.25 m, held 0.4 s) enters BEND. `floor_bend` is a
rate-limited 0..1 request, at most 0.20/s. Deep vertical squats remain squats. Stick input,
disabling crouch, or rising triggers recovery, with walking blocked until recovery completes.
Neck-pivot compensation still rejects nods and glances. Waist commands are clipped to the
actual MJCF limit of **0.52 rad**, even when an old config requests 30 or 90 degrees.

`arms.py` keeps the normal 0.36 m shoulder-to-wrist reach and 0.7 operator scale during BEND.
Only the pelvis-frame wrist-height floor relaxes to -0.45 m. The previous kneel behavior
requested 0.70 m reach from a roughly 0.37 m arm; removing this cannot itself create hip
motion. Old `kneel_*` config keys and explicit KNEEL protocol support remain readable for
compatibility, but are not selected by the new forward-bend detector.

`quest_source.py` changes only posture integration: BEND enables the floor height bound and
status includes `floor_bend`. Hands, gestures, and controller behavior belong to the other work.

**Live fallback:** `PostureOut.legs` still supplies a SONIC SQUAT height for BEND. The existing
live `NodeCore -> planner` transport has no custom hip/pelvis torque backend. Publishing
`floor_bend` status does not silently install one. The independent controller is intentionally
not wired to real hardware, and running the usual live SONIC launcher does not reproduce the
WBC demo. A live backend selection and controller handover remain implementation work.

## Measured evidence

2026-11-16, local upstream SONIC source pinned at
`a0732b642c0333077e127a2f56ab0014c196bca4`, default flat G1 + Dex3 scene, free base,
36.02 simulated seconds including five-second measurement hold and return.
Clearance is the **actual hand collision geometry** distance, not wrist height or a cosmetic
hand point. COM margin is a quasi-static diagnostic; dynamic evidence additionally includes
foot loading, slip, collision, actual integration and successful return.

The exact machine-readable results are in:

- `/home/aksoy-msi/code/xr_camera_teleoperation/data/floor-reach/demo/metrics.json`
- `/home/aksoy-msi/code/xr_camera_teleoperation/data/floor-reach/demo/trajectory.npz`
- `/home/aksoy-msi/code/xr_camera_teleoperation/data/floor-reach/sonic-comparison/metrics.json`

The WBC run's median hand clearance is approximately 1.3 mm per side, minimum projected COM
support margin approximately 49 mm, and maximum foot displacement approximately 1 mm.
Each foot carries at least approximately 177 N during the measured hold; the hands carry
zero floor-support force. Torso pitch is approximately 88 degrees; the robot returns to
approximately 0.785 m pelvis height with negligible final base velocity. Exact values may
shift slightly with the numerical solver/environment; `metrics.json` is authoritative.
The acceptance threshold is 15 mm median clearance, 15 mm support margin, positive foot loads,
no non-hand/non-foot floor contact, less than 3 mm unwanted penetration and 0.01 rad joint
limit error, and a settled standing return. MuJoCo joints/contacts are compliant: tiny measured
limit excursions are reported rather than erased from qpos.

The collision-free **kinematic** endpoint has 6.45 mm hand clearance and a 52.6 mm COM margin.
Those figures alone would not establish that a controller can reach or hold it.

The same collision-aware reference through the pinned SONIC G1 encoder/decoder fails the
physical acceptance criteria. In the comparison run the feet lose load, the robot travels
substantially, and the hands do not reliably stay at the floor. Earlier uncorrected reference
experiments held a bend, but included geometric interpenetration and therefore were rejected
as evidence of a feasible reference. SONIC's learned tracker is not an exact joint servo;
kinematic reachability does not establish its dynamic capability for this motion.
The comparison bypasses the C++ deployment/DDS transport and the locomotion planner; it
makes no claim to exhaust every possible SONIC reference or policy retraining strategy.

The optional `--video` flag uses ffmpeg to replay the saved dynamic states into
`/home/aksoy-msi/code/xr_camera_teleoperation/data/floor-reach/demo/dynamic-cycle.mp4`.
It does not run a different physics experiment.

PNG evidence at absolute paths:

- Dynamic reach: `/home/aksoy-msi/code/xr_camera_teleoperation/data/floor-reach/demo/dynamic-reach.png`
- Dynamic standing return: `/home/aksoy-msi/code/xr_camera_teleoperation/data/floor-reach/demo/dynamic-return.png`
- Kinematic reference: `/home/aksoy-msi/code/xr_camera_teleoperation/data/floor-reach/demo/kinematic.png`
- SONIC comparison: `/home/aksoy-msi/code/xr_camera_teleoperation/data/floor-reach/sonic-comparison/dynamic-reach.png`

## Reference video and limits of the demonstration

The supplied Reddit MP4 downloaded successfully to `data/floor-reach/reference.mp4` (20.83 s).
Frames at 3, 7 and 14 seconds are saved alongside it. At 7 seconds the robot visibly bends
forward at the hips with flexed knees while manipulating a box near its feet. Later it steps
onto the platform. The video does not identify its controller, demonstrate bare-floor finger
contact, or establish that this SONIC checkpoint can reproduce the behavior.

The new demo is a predefined, symmetric, open-hand floor reach on the flat simulator floor.
It does not grasp/lift the sphere, carry a box, track arbitrary asymmetric low wrists, recover
from large pushes, switch safely between walking and WBC torque control, or validate real
G1 hardware. Model torque limits are enforced, but gearbox/thermal/latency uncertainty and
hardware safety are not characterized. A passing run is evidence for this MuJoCo controller
and scenario only.

## Regression commands

```bash
MUJOCO_GL=egl data/sonic-sim-venv/bin/python -m pytest -q \
  xr_camera_teleop/tests/test_floor_reach_dynamics.py \
  xr_camera_teleop/tests/test_fullbody_posture.py \
  xr_camera_teleop/tests/test_fullbody_arms.py \
  xr_camera_teleop/tests/test_fullbody_park_pose.py \
  xr_camera_teleop/tests/test_sonic_adapter.py

data/xr-env/bin/python -m pytest -q \
  xr_camera_teleop/tests/test_fullbody_quest_source.py \
  xr_camera_teleop/tests/test_fullbody_node.py \
  xr_camera_teleop/tests/test_fullbody_supervisor.py \
  xr_camera_teleop/tests/test_sonic_protocol.py
```

The dynamics regression integrates a full bend/hold/return with a free base, checks actual
hand geometry, joint limits, self collision, support and foot drift, and checks that no
external root/generalized forces were applied. Mapping regressions cover nod rejection,
stationary entry/exit, no automatic kneel, walking lockout, waist limits and physical arm reach.

Validation on 2026-11-16: 58 simulation/posture/arm/adapter tests and 36 node/source/protocol
tests passed (94 total). The WBC demo passed; the SONIC comparison failed the shared
physical acceptance criteria as reported above.

## Follow-up: SONIC can hold a shallower, 13 cm approach

The full-depth failure above must **not** be interpreted as evidence that SONIC cannot
bend forward usefully. The user's revised target is 10–15 cm above the floor, rather
than physical floor touch. On 2026-11-16 the parent agent tested the same reference at
65%, 75%, 80% and 90% amplitude using only the pinned SONIC encoder/decoder and its
normal PD motor output; the inverse-dynamics controller was not used.

| Reference amplitude | Left/right median clearance | Minimum foot loads L/R | Maximum hold base speed | Maximum full-cycle foot displacement |
| --- | --- | --- | --- | --- |
| 65% | 17.3 / 18.0 cm | 186 / 166 N | 0.0021 m/s | 4.8 cm |
| 75% | **12.8 / 13.5 cm** | **171 / 179 N** | **0.0010 m/s** | **5.0 cm** |
| 80% | 11.3 / 11.2 cm | 101 / 153 N | 0.1405 m/s | 8.6 cm |
| 90% | 11.1 / 10.5 cm | 0 / 0 N | 0.8428 m/s | 20.7 cm |

The 75% run holds for five measured seconds (14–19 s) with 12.95 / 13.66 cm
95th-percentile hand clearances, positive foot loading, a minimum projected COM margin
of 3.92 cm, no hand support, no other body-floor contact, and a successful standing
return. Torso pitch is about 76 degrees. Foot displacement during that hold reaches
1.33 cm relative to its first frame; feet are not perfectly fixed. Full-cycle maximum
unwanted penetration is 0.57 mm and joint-limit excursion 0.00115 rad.

Reproduce the useful near-floor test, retaining the original strict floor-touch test:

```bash
MUJOCO_GL=egl data/sonic-sim-venv/bin/python \
  -m xr_camera_teleop.tools.floor_reach_demo --backend sonic \
  --reference data/floor-reach/demo/reference.npy --bend-scale 0.75 \
  --acceptance near-floor --out data/floor-reach/sonic-075-confirm
```

`--acceptance near-floor` requires both hands' p95 clearance <= 15 cm, positive
foot loads, COM margin > 15 mm, hold base speed < 5 cm/s, full-cycle foot displacement
< 10 cm, the existing penetration/joint/contact limits, and settled standing return.
The separate `passed` field still describes the original 15 mm floor-touch criterion;
`near_floor_passed` describes this explicitly different task. A passing approach does
not establish object pickup, robustness to perturbations, or hardware readiness.

Evidence: `data/floor-reach/sonic-075/sonic-hold-17s.png` is an actual simulated hold
state at 17 seconds, not the lowest transient frame; `sonic-cycle.mp4` replays the
entire dynamics. The live custom-WBC integration task was cancelled. These results
remain an in-process SONIC policy experiment; deployment-binary reference streaming,
Quest integration and independently tracked grasping during the bend still need
validation before this can be offered as a live robot feature.
