# Dex3 controller grasps

Each controller operates its own physical robot hand. The user's two "left/right index" fingers are called
`index` and `middle` in the Dex3 model. Looking into the **left palm**, index is on the left and middle on the
right; looking into the **right palm**, index is on the right and middle on the left. The gallery colors index
blue, middle green, and thumb orange, so the model names are unambiguous.

| Held control, on either controller | Grasp |
|---|---|
| None | Open |
| Trigger | Full close, with the existing analog strength |
| Side grip | Thumb and index approach each other; middle stays open |
| B (right) / Y (left) | Thumb and middle approach each other; index stays open |
| Trigger + side grip | Index pinch, middle follows trigger and stays closed at full trigger |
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

The seven motor targets are `thumb_0, thumb_1, thumb_2, middle_0, middle_1, index_0, index_1`. Inspecting the physical
left/right joints shows the same thumb opposition sign (`thumb_0`, hinge axis +y), with the other six signs
mirrored. `sim/dex3.py` supplies the existing hardware thumb zero offset of −1.10 radians. Using URDF thumb
angles without that correction would send the thumb toward the wrong finger.

The upstream SONIC G1/Dex3 model is used for independent left/right MuJoCo IK. The selected fingertip target is
`(0.140, -0.060, ±0.0285)` metres in the left wrist frame; the right mirrors y. Index uses +z, middle −z.
The thumb reaches 4 mm behind that target. The URDF tip offsets are 50 mm along distal thumb −y/+y and 50 mm
along distal finger +x. Both thumb and selected finger move: approximately 139 mm and 99 mm respectively from
open. Each final pinch has a **4 mm tip-frame separation**, with about **0.6 mm collision-surface clearance**.
These are empty-hand kinematic targets, not a claim of measured hardware contact or grasp force.

A straight interpolation from fist to pinch intersects the finger meshes. Grasp changes therefore retract the
thumb's flexion, align its opposition and the finger joints, and then flex the thumb toward the selected finger.
Each stage follows a straight path with a shared per-joint speed limit (8 rad/s by default). Changing buttons
during a transition restarts from the current output. The unselected finger follows the trigger rather than
opening as part of the thumb retraction. The full-close pose and open pose retain their previous targets.

## Repeatable offscreen validation

From the repository root:

```bash
# Private MjModel/MjData only; no DDS, Quest connection, viewer, or live simulation changes.
MUJOCO_GL=egl data/sonic-sim-venv/bin/python -m xr_camera_teleop.tools.dex3_grasps

# Re-solve the two pinches independently on both physical hands (requires scipy).
data/sonic-sim-venv/bin/python -m xr_camera_teleop.tools.dex3_grasps --fit

# Geometry, controller release/chords, symmetry, gestures, integration, and menu access.
MUJOCO_GL=egl data/xr-env/bin/python -m pytest -q \
  xr_camera_teleop/tests/test_controller_grasp_geometry.py \
  xr_camera_teleop/tests/test_fullbody_hands.py \
  xr_camera_teleop/tests/test_fullbody_gestures.py \
  xr_camera_teleop/tests/test_fullbody_quest_source.py \
  xr_camera_teleop/tests/test_quest_ui.py
```

`--out-dir` changes the gallery directory; `--config` reads different hand parameters. The default output is
`data/sim/dex3-grasps/`, with both physical hands in each PNG:

- `open.png`
- `full_close.png`
- `index_pinch.png`
- `middle_pinch.png`
- `full_close_index.png`
- `full_close_middle.png`
- `both_pinches.png`
- `full_close_both_pinches.png`

`metrics.json` contains joint targets, wrist-local tip positions, fingertip distances and mesh clearances.
Tests check all 64 two-hand grasp-button chords for safety conflicts, all 64 transitions on each hand for thumb
penetration, interrupted transitions with analog triggers, release behavior, joint ranges and geometric symmetry.
Mesh distances are queried explicitly because upstream collision exclusions can hide hand self-intersections.
