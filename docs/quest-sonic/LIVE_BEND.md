## Independent arms and explicit recalibration (current)

**Take control / A-X hold recalibrates the current pose and engages.** No prescribed
forward gaze is required. Existing references survive missing frames; automatic
startup waits for actual hands/controllers. Recalibration resets the mapping filters
while retaining the current wrist outputs and blending toward the new mapping.

The forward-bend body reference remains entirely SONIC-controlled. During streaming,
each arm now has its own positional **and rotational** numpy IK, using the repository
G1 URDF. Controller deltas are measured in the operator torso frame, so changing the
body bend does not consume the arm movement range. Only the 14 arm joints are changed;
the reference legs/waist/root remain unchanged. There is no added motor publisher or
torque backend. Wrist adjustments continue during standing recovery. Their workspace tapers to
25% near standing while the knees extend, then ordinary VR tracking resumes. Once standing, the body re-entry latch no longer
suppresses fresh arm tracking; it holds a neutral torso and standing wrist height floor.

Requested wrist deltas are capped at 22 cm / 1 rad. Actual reachable movement is more
restricted: shoulder offsets 0.15 rad, elbow 0.2, wrist axes 0.35, per-arm norm 0.4,
and offset slew 0.15 rad/s. Joint limits, conservative wrist/fingertip floor clearance,
torso capsules and wrist separation constrain the result. These are explicit bounded
reference adjustments, not proof of arbitrary whole-body manipulation or object pickup.
The body-frame URDF wrist FK differs from the pinned simulator by at most 4.8 mm in
the checked standing/mid/deep reference samples; floor guards retain centimetre margins.

Standing up releases the source bend request immediately; SONIC retains its existing
physical recovery speed and settling. This removes an extra source-side return ramp.
The UI reports recovery rather than implying a calibration failure.

### Planner handover bug and verification

Upstream `ZMQManager::HandlePlannerInput` changes encoder mode only on a VR flag
edge, and that handler does not run during streaming. Returning directly with VR
already true can therefore leave `planner_motion` in joint-only mode 0: packets
continue arriving, yet the arms ignore their targets. This was reproduced in the
actual executable logs. The node now emits 0.5 s of planner messages without VR on
return, then restores VR with a 1.5 s blend from measured joint FK to current wrist
and torso targets. Acceptance checks the second `VR 3-point control enabled` event
and policy-target telemetry, not merely incidental wrist motion from balancing.

## Crouching, calibration and tracking loss

A stationary neck drop over 12 cm for 0.25 s requests a forward bend even with
level gaze. Rising below 7 cm releases it. Walking and the crouch setting retain
their gates. The live reference is capped at **70%** to preserve balance during
arm use; the stored asset supports 75%, which earlier runs used.

Automatic reference acquisition requires recent head samples and actual tracked
hands/controllers; an unattended headset cannot establish the reference.
Take control recalibrates the current pose, including height. Missing frames keep
that reference; session/recenter changes rebase it. A settled higher stance updates
the standing reference automatically. No forward-gaze ritual is required.

A short head outage freezes body references while fresh arms/fingers remain usable.
Head loss beyond one second, or absence of all controllers/hands beyond one second,
pauses control without erasing calibration. Pause/timeout requests a bounded standing
recovery. Recovery cannot reverse until the operator has risen. Once the robot is
standing, fresh arms work even if the body re-entry latch is still waiting.
Explicit STOP preempts the stream and uses SONIC DDS damping. Graceful shutdown
allows up to 20 seconds for recovery; a hard process kill cannot provide that recovery.

## Transport

The existing publisher sends version-1 pose windows shaped [51,29] in IsaacLab
joint order with body quaternions and both Dex3 targets. VR planner fields are
suppressed during streaming. Entry blends measured joints over 1.5 seconds;
reference depth changes at up to 0.15/s, slowing toward 0.08/s near the standing
endpoint, then settles upright for two seconds.
Planner heading is rebased at handover. SONIC remains the sole motor owner.
The live node requires numpy and the repository URDF/reference assets, not MuJoCo.

## Verification

Stop the user-facing simulation before these exclusive DDS42 tests. They use the
pinned deployment executable and actual MuJoCo dynamics at 5 ms; no Quest or DDS0
connection is made. The tool refuses another simulator/deployment process.

```bash
MUJOCO_GL=egl data/sonic-sim-venv/bin/python -m xr_camera_teleop.tools.sonic_bend_deploy \
  --cycles 2 --crouch --arm-sweep --arm-extent .25 --arm-rotation .6 \
  --out data/floor-reach/final-repeat
# Repeat with --cycles 1 --scenario dropout, pause, or stop.
```

Reports separate arm-control acceptance, strict 15 cm ground reach, and requested
finger-target acceptance. The existing index-pinch clamp mismatch remains unresolved;
a passing arm scenario and joint-target tracking do not establish fingertip contact
or object pickup. The tool’s `passed` flag refers to its selected motion scenario. Historical 75% results
must not be interpreted as results for this 70% live configuration.

Actual Quest comfort and physical-robot behavior require the powered devices.

## Verified results (2026-11-16, current implementation)

- `data/floor-reach/final-repeat-bounded-return`: two cycles in the same SONIC
  process, independent arm sweeps while bent and after returning, followed by
  walking. Arm-control and joint-target checks pass. No falls or timing resets;
  maximum foot displacement 3.66 cm, minimum bent support margin 2.89 cm,
  maximum bent speed 0.0455 m/s. VR encoder re-enabled after both returns.
  Median hand clearance 15.80 / 16.04 cm; the strict 15 cm reach check does not pass.
- `data/floor-reach/final-dropout-bounded-return`: arm-control and joint-target
  checks pass, head hold freezes the bend while fresh fingers change, timeout
  recovers upright, then arm tracking returns. No falls or timing resets.
- `data/floor-reach/final-pause-bounded-return`: arm-control, pause/resume and
  recovery checks pass, with maximum foot displacement 4.53 cm and no falls or
  timing resets. Overall `passed` is false: index joint tracking error 0.225 rad
  exceeds the 0.2 rad threshold. This is retained as a failure, not hidden by the
  passing arm/body checks. Index fingertip contact is still not established.
- `data/floor-reach/final-stop`: STOP during the full bend reached DDS damping in
  0.145 s; stream preemption passed. The subsequent recovery-only changes do not
  alter this full-depth STOP path.

Earlier `final-repeat` and `final-repeat-smooth` runs failed the foot-displacement
criterion (16.1 / 14.3 cm). The final nonzero recovery arm-workspace taper removed
that failure in the tested run. This is simulation evidence, not a guarantee for
unrestricted motions or physical hardware. Quest and robot were powered off.
