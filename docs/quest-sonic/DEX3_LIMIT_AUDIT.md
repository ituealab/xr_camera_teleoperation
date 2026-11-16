# Dex3 thumb zero and physical-limit audit

Investigated on 2026-11-16, continuing the two-pinch goal after `d082353`.
**The mechanism in the model can form both pinches. The current deployment cannot reproduce the index
target in the locally inferred coordinate convention. A physical-limit correction is blocked by conflicting
manufacturer and local zero evidence.** No binary was built or replaced, no DDS was initialized, and the
running node/UI/simulator and hardware were left alone. The SONIC body and hand publishing paths are unchanged.

## What −1.4917 actually means

Let `u` be the manufacturer URDF joint angle and `h` the locally taught DDS angle.
The existing simulator assumes `u = h + 1.10` for thumb_0 on both hands. This offset was fitted to the
poses in `robot/thumb_shaping.py`; it is not supplied by Unitree's SDK or URDF.

For the former index target `h = −1.491700`, the assumed conversion gives `u = −0.391700`.
That is inside the manufacturer URDF's `[-1.04719755, +1.04719755]` by **0.65549755 rad** at the lower end.
The converted model range in local coordinates is therefore `[-2.14719755, −0.05280245]`.
The upstream simulation MJCF rounds the URDF limits to `±1.0472`; our shifted simulation range is
`[-2.1472, −0.0528]`. This rounding is only 0.00000245 rad.

But **−1.491700 is outside the manufacturer SDK example's direct DDS range `[-1.05, +1.05]` by 0.441700 rad**.
There is no 1.10 rad conversion in the example's command or state path. Subtracting 1.10 from the SDK bounds
would assume the very mapping that needs verification. It would also change its upper bound, not just permit
more negative angles. Keeping `+1.05` while applying the local offset would admit `u = +2.15`, beyond the URDF.

Thus the answer is conditional: **inside the URDF after the repo's inferred conversion; outside the SDK's
published raw command example; not established as a safe physical command for these particular hands**.
Neither an example's limits nor the URDF alone is firmware hard-stop documentation.

## Source evidence and why the limits conflict

The external SONIC tree is clean at `a0732b642c0333077e127a2f56ab0014c196bca4`.
Paths below are relative to that tree unless explicitly named as repo paths.

- `gear_sonic_deploy/src/g1/g1_deploy_onnx_ref/include/dex3_hands.hpp:460–463` defines thumb_0 as `±1.05`
  for both hands. Its comment says the limits were taken from the Unitree test example. `writeOnce()` at
  lines 136/174 uses them directly before the state-relative 0.25 rad delta clamp. This is an executable
  software restriction, not a separate physical model.
- `gear_sonic_deploy/thirdparty/unitree_sdk2/example/g1/dex3/g1_dex3_example.cpp:25–29` calls its arrays
  “URDF Limits” and uses the same values. Lines 128–132 calculate a value from these bounds and assign
  `msg.motor_cmd()[i].q(q)` directly. Lines 215–218 read the state directly and normalize it for display;
  that display normalization is not a radians zero conversion.
- The [current Unitree SDK example](https://github.com/unitreerobotics/unitree_sdk2/blob/master/example/g1/dex3/g1_dex3_example.cpp)
  fetched during this audit is **byte-identical** to the vendored example, SHA-256
  `0b639a74a0b3cf638ee921ee57a1c1056c2bedb76426612d97eab21e245cbb66`.
  Therefore this is not evidence of an offset fix missing only from SONIC.
- The [manufacturer G1 URDF](https://github.com/unitreerobotics/unitree_ros/blob/master/robots/g1_description/g1_29dof_with_hand.urdf)
  fetched during this audit has `±1.04719755` on **both** thumb_0 joints (lines 819–825 and 1222–1228), with
  axis `(0,1,0)` and origin rpy `(0,0,0)`. Full-file SHA-256:
  `553bf05fe09513d374d2133421ef3e122b41aba1a6a4781477c3926d88406fd7`.
- The [manufacturer hand URDF](https://github.com/unitreerobotics/xr_teleoperate/blob/main/assets/unitree_hand/unitree_dex3_left.urdf)
  at lines 35–40 is byte-identical to this repo's left-hand URDF, SHA-256
  `569e4d8ca55b1b76e51cd41df3cd6f655c5475a3e02e908f673f999759c51bd0`.
  The actual SONIC simulation model, `gear_sonic/data/robot_model/model_data/g1/g1_29dof_with_hand.xml`,
  also has `±1.0472` and no thumb_0 reference offset before `apply_hardware_zero()`.
- The [manufacturer controller](https://github.com/unitreerobotics/xr_teleoperate/blob/main/teleop/robot_control/robot_hand_unitree.py)
  fetched during this audit, SHA-256 `4ee8bd44e9512fb29f20113728e1cf3eebd077652b8540e62f8fd11943cfc034`,
  reorders retargeted joints at lines 195–196, then writes them directly at lines 126–131. It supplies no
  thumb_0 zero conversion there either.
- Repo `robot/thumb_shaping.py:21–32` records lowstate-derived open angles `−1.148/−1.077` and manually taught
  limp-hand poses including index `−1.99`, middle `−0.37`, and fist `−1.13`. These are meaningful local
  observations. `bca2704` inferred the 1.10 rad offset by matching their geometry to the model. They do not
  establish per-hand mechanical travel bounds, powered tracking through that range, or a manufacturer
  calibration/firmware variant that explains the SDK discrepancy. The human-hand capture JSONL contains
  WebXR landmark positions, not a synchronized encoder-versus-link-angle calibration.

The `±1.05` versus `±1.04719755` discrepancy is a small approximation in the example. The **1.10 rad zero
discrepancy is a different issue**, introduced by the local pose-based interpretation. There are also other
approximate/example values (for instance right thumb_1 upper `0.742` versus URDF `0.72431163`), so these
arrays should not be promoted to certified mechanism specifications.

## Private kinematic reproduction

Run from the repo root; this creates only private MuJoCo models/data and a JSON file:

```bash
data/sonic-sim-venv/bin/python -m xr_camera_teleop.tools.dex3_limit_audit \
  --output data/sim/dex3-limit-audit.json
# Expected exit 1: physical_limit_correction_supported=false.
```

The [recorded report](evidence/dex3-limit-audit.json) includes source and binary hashes. The executable remains
SHA-256 `d194e7fec2b3393c3a9954abf119493da2c8b9372655ab8fbec8effabb014ddf`; the manifest's DDS domain is **42**.
The audit fails if the source is dirty/not pinned, if the executable hash differs, or if the SDK, SONIC and
Python clamp tables disagree. It does not launch that executable or a publisher.

With the locally shifted model, the former index pose has a **4.000019 mm** tip gap on each hand before
deployment clipping, with **0.615687 / 0.603620 mm** nonadjacent mesh clearance (left/right), and every
joint inside the shifted model range. Applying the existing binary's clamp changes the gap to **32.268927 mm**.
The current bounded replacement remains **29.239355 mm**. Its analytical lower bound is **16.186784 mm**,
so further optimization inside this same coordinate/clamp intersection cannot produce the desired 4 mm gap.

There is a second consistent mathematical interpretation: use the unshifted manufacturer model and add 1.10
to thumb_0 **commands** for the former local poses. Index then commands `−0.391700` and middle `+0.391700`.
Both survive the SDK/SONIC clamp and yield **4.000019 mm** gaps in private FK. This demonstrates that the
manufacturer mechanism's kinematics do not inherently prevent either pairing. It does **not** establish that
those command angles mean the same geometry on our locally taught hands. Removing the simulator's offset
or adding it to live commands without resolving that conflict could simply reproduce the wrong physical pose.

All of these are empty-hand FK results. They establish neither powered tracking nor physical contact,
grasp force, pickup, or successful live pinches. Current stored-target acceptance remains false.

Verification in this investigation:

```bash
data/xr-env/bin/python -m pytest -q \
  xr_camera_teleop/tests/test_dex3_limit_audit.py \
  xr_camera_teleop/tests/test_dex3_deployment_limits.py \
  xr_camera_teleop/tests/test_sim_dex3.py \
  xr_camera_teleop/tests/test_controller_grasp_geometry.py
# 37 passed in 4.76s; checks diagnostic consistency, not functioning physical pinches.
```

## Concrete dependency before a source/binary correction

Obtain, for **each installed hand**, its model/revision, firmware and zero/calibration identity, and a
manufacturer-supported mapping and safe travel interval for DDS thumb_0. The mapping must reconcile
`q_urdf = sign*q_dds + offset` with independent thumb-base link orientation at at least two known poses
with the flexion joints fixed. Record timestamped encoder angles and measured geometry; the left and right
hands must be measured separately. This is a calibration task, not an instruction to force either hand to
a stop or issue commands beyond the SDK example. No hardware operation was performed in this investigation.

- If the local `+1.10` mapping is confirmed **and** supported DDS bounds include `−1.4917`, an isolated
  source patch can correct thumb_0 bounds and its close-ratio neutral. Scaling raw bounds toward zero is
  inappropriate for a shifted coordinate: zero may even lie outside the translated physical interval.
  Clamp about the calibrated neutral, then retain the existing state-relative delta limiter. Check the
  `open()`, `close()` and startup command conventions as well; changing only `MIN_LIMITS_*[0]` is incomplete.
- If manufacturer zero is confirmed instead, correct the local conversion/model and convert the stored
  targets consistently. Widening SONIC's thumb range would be unnecessary and unjustified.

Only after that evidence selects the correct branch should a separate reproducible deployment binary be
built, pinned in an opt-in simulation manifest, and checked on **DDS42** with SONIC as the single hand/body
command publisher. Preserve the original binary. Validate both final targets, staged transitions, close-ratio
settings and releases through the actual C++ clamp; subsequently measure private dynamics and isolated
deployment tracking. FK or regression tests alone are insufficient acceptance for functioning pinches.

No deployment patch/config claiming physical safety is prepared here because that prerequisite is unresolved.
The remaining dependency is the calibration and supported DDS travel interval above, not optimizer tuning,
more regression tests, a different button mapping, or a competing hand publisher.
