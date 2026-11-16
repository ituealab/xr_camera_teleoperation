# Dex3 controller grasps

Each controller operates its own physical robot hand. The user's two "left/right index" fingers are called
`index` and `middle` in the Dex3 model. Looking into the **left palm**, index is on the left and middle on the
right; looking into the **right palm**, index is on the right and middle on the left. The gallery colors index
blue, middle green, and thumb orange, so the model names are unambiguous.

| Held control, on either controller | Grasp |
|---|---|
| None | Open |
| Trigger | Full close, with the existing analog strength |
| Side grip | Closest reachable thumb/index approach (29.24 mm tip gap); middle stays open |
| B (right) / Y (left) | Thumb and middle approach each other; index stays open |
| Trigger + side grip | Index approach, middle follows trigger and stays closed at full trigger |
| Trigger + B/Y | Middle pinch, index follows trigger and stays closed at full trigger |
| Side grip + B/Y | Middle pinch: B/Y has fixed priority |
| Trigger + side grip + B/Y | Middle pinch, index follows trigger |

Release a pinch to return to the current trigger target; release the trigger to open the unselected finger.
Release every grasp control to open the whole hand. Pinches are held buttons, with side grip accepting its
pressed flag or an analog value of at least 0.5. There are no grasp latches. `fingers=false` opens the hand;
controller grasps also work with `hands.retarget=false` or `controller_arms=false`.

## Other controller actions

| Control | Action |
|---|---|
| A/X held 1 second | Calibrate and engage |
| A/X short press | Pause / resume |
| A+B on the right, or X+Y on the left | Toggle heading lock once; consumes A/X until release |
| A+B+X+Y held 0.5 seconds, both controllers fresh | Freeze / pause, leaving SONIC running |
| Left thumbstick click | Open / close menu |
| Right thumbstick short click | Toggle centered robot camera (default) / fully visible corner camera over Quest passthrough |
| Right thumbstick held 0.6 seconds | Open / close menu, including with only a right controller; release does not also switch camera view |

B/Y is a pinch only while its same-side A/X is up. A heading or freeze chord cannot become a pause or calibration
when its buttons are released in either order. The previous two-grips-plus-trigger freeze was removed: every
combination of trigger, grip and B/Y on both controllers is now safe to use for grasping. The panel's red PAUSE
still freezes immediately. The SONIC terminal's `o` remains the actual emergency stop.

The complete English headset button map, camera layouts, and passthrough entry requirements are in
[Quest operator interface](QUEST_UI.md). Heading lock starts ON: looking around does not turn the robot;
turning it OFF opts into head turning.

## Geometry and motion

The follow-up [thumb zero and physical-limit audit](DEX3_LIMIT_AUDIT.md) distinguishes the locally inferred
1.10 rad model offset from Unitree's direct DDS example. The former −1.4917 index target is inside the URDF
**after that assumed conversion**, but outside the SDK's direct `±1.05` command range. Hardware safety of a
limit-changing correction remains unverified; the audit records the exact calibration dependency and private
FK under both coordinate interpretations. It does not establish working live index contact.

The seven motor targets are `thumb_0, thumb_1, thumb_2, middle_0, middle_1, index_0, index_1`. Inspecting the physical
left/right joints shows the same thumb opposition sign (`thumb_0`, hinge axis +y), with the other six signs
mirrored. `sim/dex3.py` supplies the locally inferred thumb zero offset of −1.10 radians. Using URDF thumb
angles without that correction disagrees with the geometry inferred from the locally taught poses; the audit
above explains why this does not establish the SDK's physical zero.

The upstream SONIC G1/Dex3 model is used for independent left/right MuJoCo IK. Solves intersect its hardware-zero
joint ranges with the **actual deployment clamp** from `include/dex3_hands.hpp`, including `thumb_0 >= -1.05`.
The model's wider thumb range is retained: changing software limits does not verify physical limits or zeros.
The tool applies the executable's directional close-ratio clamp before every measurement and gallery image.
Its default close ratio is **1.0**; reducing SONIC's ratio can make even the middle target unreachable.

Middle pinch retains a selected tip target of `(0.140, -0.060, -0.0285)` metres in the left wrist frame;
the right mirrors y. The thumb reaches 4 mm behind it. Both tips move, about 140 mm and 99 mm from open.
The final **4.00 mm tip separation** has **0.60 / 0.62 mm** collision-surface clearance (left/right).
The URDF tip offsets are 50 mm along distal thumb −y/+y and 50 mm along distal finger +x.

**Index fingertip contact remains unavailable with this binary and zero convention.** The old target requested
`thumb_0=-1.4917`: its advertised 4 mm gap became **32.27 mm** after the actual binary clamp. The replacement
is a bounded least-squares minimum of actual tip separation: **29.24 mm** on both hands, with **13.36 / 13.53 mm**
mesh clearance. All seven requested pinch targets now survive the clamp. This is an index approach for a wider
opening, not a successful small-object pinch. It has not been tested with objects. Middle pinch remains the
available close fingertip pairing. No button-to-finger swap hides the missing index opposition.
Nonadjacent palm/thumb/finger mesh pairs are also checked: the index pose's minimum clearance is **6.03 mm**
on each hand. Directly joined bodies are excluded from that additional check.

The limitation is geometric, independent of optimizer convergence. Index tips remain at wrist z=+28.5 mm;
their minimum x is at least 69.24 mm. The thumb's opposition axis is at x=67 mm. Allowed model/deployment
opposition angles are 0.05 through 1.0472 rad, so distance to any thumb flexion plane is at least **16.19 mm**:
`min_theta((69.24-67)*sin(theta) + 28.5*cos(theta))`. This conservative bound rules out 4 mm;
29.24 mm is the best numerical result found, not a certified global optimum. The two physical hands give the
same bound and tip gap, although their collision meshes differ slightly.

These are empty-hand kinematics, not measured deployment motion, physical contact, grasp force, or pickup.
The pinned binary's SHA-256 was checked as
`d194e7fec2b3393c3a9954abf119493da2c8b9372655ab8fbec8effabb014ddf`.
The source's clamp tables are regression-checked; no new binary/DDS trial or physical zero calibration was run.

A straight interpolation from fist to pinch intersects the finger meshes. Grasp changes therefore retract the
thumb's flexion, align its opposition and the finger joints, and then flex the thumb toward the selected finger.
Each stage follows a straight path with a shared per-joint speed limit (8 rad/s by default). Changing buttons
during a transition restarts from the current output. The unselected finger follows the trigger rather than
opening as part of the thumb retraction. The full-close pose and open pose retain their previous targets;
their `thumb_0=-1.10` is shown at the binary's effective −1.05 (a 0.05 rad clamp).

## Repeatable offscreen validation

From the repository root:

```bash
# Private MjModel/MjData only; no DDS, Quest connection, viewer, or live simulation changes.
MUJOCO_GL=egl data/sonic-sim-venv/bin/python -m xr_camera_teleop.tools.dex3_grasps

# Re-solve the two pinches independently on both physical hands (requires scipy).
data/sonic-sim-venv/bin/python -m xr_camera_teleop.tools.dex3_grasps --fit

# Stored-target acceptance, without rendering. Intentionally exits 1: index cannot meet 4.1 mm.
data/sonic-sim-venv/bin/python -m xr_camera_teleop.tools.dex3_grasps --check

# Geometry, controller release/chords, symmetry, gestures, integration, and menu access.
MUJOCO_GL=egl data/xr-env/bin/python -m pytest -q \
  xr_camera_teleop/tests/test_controller_grasp_geometry.py \
  xr_camera_teleop/tests/test_dex3_deployment_limits.py \
  xr_camera_teleop/tests/test_sim_dex3.py \
  xr_camera_teleop/tests/test_fullbody_hands.py \
  xr_camera_teleop/tests/test_fullbody_gestures.py \
  xr_camera_teleop/tests/test_fullbody_quest_source.py \
  xr_camera_teleop/tests/test_quest_ui.py
```

`--out-dir` changes the gallery directory; `--config` reads different hand parameters. `--max-close-ratio`
matches the executable's setting (default 1.0). The default output is
`data/sim/dex3-grasps/`, with both physical hands in each PNG:

- `open.png`
- `full_close.png`
- `index_pinch.png`
- `middle_pinch.png`
- `full_close_index.png`
- `full_close_middle.png`
- `both_pinches.png`
- `full_close_both_pinches.png`

`metrics.json` contains requested and clamped joint targets, clamp deltas, wrist-local tip positions, fingertip
distances, mesh clearances and explicit acceptance. `--check` requires both hands' index and middle gaps to be
at most 4.1 mm, nonpenetrating meshes, and no request clipping. Thus middle passes, index fails and overall
`passed=false`, even though the new index commands are reachable. Passing regression tests verifies this
limitation is reported correctly; it does not establish successful index contact.
Tests check all 64 two-hand grasp-button chords for safety conflicts, all 64 transitions on each hand for thumb
penetration after deployment clamping, interrupted transitions with analog triggers, release behavior, joint ranges
and geometric symmetry. They also preserve the former clipped-target failure and the analytical separation bound.
Mesh distances are queried explicitly because upstream collision exclusions can hide hand self-intersections.
