**Current Take control behavior:** selecting it or holding A/X recalibrates the
current pose, then engages. No forward-looking pose is required. Missing frames do
not erase the reference. During standing recovery the status explains the limited
arm workspace; fresh arms remain enabled after the body returns upright.

Current startup: the reference is acquired automatically; no upright/forward-gaze
calibration ritual is required. Hold A/X for one second or select **Take control**.
This recalibrates the current pose and height, then engages.
Head lowering requests the forward SONIC bend. Brief missing frames keep the reference.

# Quest operator interface

The headset interface is entirely English. The **Controls** tab shows the complete controller map. The panel
keeps the existing world-locked layout and immediate red **PAUSE** button.

## Enter with passthrough

With USB ADB reverse configured by `deploy/quest_adb.sh`, open **https://localhost:8012** in Quest Browser.
The desktop and Quest do not need to share Wi-Fi. Choose the browser's **Pass-through** button to enter an
`immersive-ar` session. If you enter **Virtual Reality**, switching camera layouts cannot turn that opaque
session into passthrough; leave it and enter with **Pass-through**.

The app clears the scene background to transparent. Quest's compositor supplies the real room behind the robot
camera and panel. The app does not access, capture, or transmit Quest passthrough camera pixels.

## Camera views

| View | What you see |
|---|---|
| **Centered** (default, `ego`) | The original centered camera window: 0.45 m tall at 1 m (about 25° vertically). |
| **Corner** | Readable head-locked camera at the lower right, fully inside both eyes' visible area, with the room visible around it in passthrough. |
| **Immersive** (optional) | Large robot camera view covering the headset viewport. Image aspect is preserved; viewport edges can crop the image. |
| **Off** | Robot camera hidden; room and operator UI remain visible in passthrough. |

**Short-click the right stick** to switch Centered ↔ Corner. A click changes the view on release and does not
pause the robot. From Immersive or Off, the first click selects Corner; the next selects Centered. The View page
also offers every mode with the existing 0.6 s hold-to-confirm interaction.

Corner camera height is 0.28 m at a 1 m plane distance (about 16° vertically), with a preferred offset of 0.40 m
right and 0.24 m down. Before each draw, the client intersects both eye frusta with the image plane, reserving 9%
of each viewport at every edge. It pulls the corner inward to fit; unusually narrow FOVs or wide images can also
reduce its size. The entire post-convergence image stays visible without stretching or extra image cropping.
Centered uses the same containment guard and retains its original size on normal Quest projections.

Placement uses the runtime's true viewer pose in the camera rig's world frame. Three.js's combined stereo
camera is a shifted culling viewpoint and must not be used as the head anchor. The fit accounts for asymmetric
FOVs, eye separation, eye orientation, and near/far clipping. Both stereo planes share the same placement and
scale, while each eye retains its own image on its own render layer; mono feeds appear in both eyes. Optional
Immersive still expands to cover the eye viewports. Existing stereo convergence and frame flow control remain
active. The camera is removed after the existing 0.5 s stale timeout; a frozen picture is never left looking live.

The Quest server defaults to Centered (`ego`). Launchers must omit `--view` or pass `--view ego` to use this
default; an explicit `--view immersive` still selects the optional large view. Launcher overrides are integrated
separately from the operator UI changes. The historical `xr_frame_record.sh` benchmark keeps its centered test window.
HTTP tools can use `/view?mode=immersive|corner|ego|none`; `/state` reports the selected mode.

## Controller map

Each controller operates its corresponding robot hand. B/A are on the right controller; Y/X are on the left.

| Control | Action |
|---|---|
| Left stick | Move; with only one controller, that controller's stick moves the robot. |
| Right stick left/right | Turn with two controllers. One-controller operation has no stick turning. |
| Trigger | Analog full close. |
| Side grip | Thumb–index pinch; other finger stays open unless the trigger is held. |
| B / Y | Thumb–middle pinch while same-side A / X is released. |
| Trigger + grip | Thumb–index pinch; other finger follows the trigger. |
| Trigger + B / Y | Thumb–middle pinch; other finger follows the trigger. |
| Grip + B / Y, with or without trigger | Middle pinch wins; the other finger follows the trigger. |
| Release all grasp controls | Open the hand. Pinches are held actions, without latches. |
| A / X short tap | Pause / resume. |
| A / X hold 1 s | Calibrate and engage. |
| A+B on the right / X+Y on the left | Toggle Heading lock once. The chord consumes A/X until release. |
| A+B+X+Y hold 0.5 s, both controllers tracked | Pause; SONIC stays running. |
| Left stick click | Open / close menu immediately. |
| Right stick short click | Switch Centered / Corner on release. |
| Right stick hold 0.6 s | Open / close menu once; works with a single right controller. Release does not also switch the view. |
| Controller ray + trigger / hand ray + index pinch | Select menu items. Robot/view changes require 0.6 s hold; tabs, close and red PAUSE act immediately. |

The hand-menu gesture is unchanged: hold the open left palm facing you, then tap it with your right index
fingertip. Merely turning a palm toward yourself does not open the menu.

## Heading, tracking, and calibration feedback

**Heading lock ON** means looking around does not turn the robot. **OFF** explicitly enables head turning.
It starts ON. Right-stick turning remains available with the lock ON or OFF. The Motion page explains both values;
the Robot page and status strip show the effective lock state.

During a bounded head-pose hold with fresh upper-body input, the strip says **Head pose held · arm inputs
continue** in a neutral tone. This feedback does not open the menu or pause the robot. The node continues to own
the hold timeout and safety behavior. When input is no longer live, **Tracking unavailable** appears. System shows
the reported head age. Calibration progress and errors appear as English pose guidance, including retry and
previous-calibration-kept cases; unknown or legacy diagnostics receive a plain English fallback at the UI boundary.

## Panel safety and validation

Opening the panel pauses an active robot and keeps it paused while the panel is open. Closing resumes only a pause
owned by the panel. Selecting red **PAUSE** makes the pause the operator's, so closing the panel leaves it paused.
Calibration engages and closes the panel without an extra Resume request. Red PAUSE sends a request even if node
status is unavailable; it cannot guarantee delivery while disconnected. It does not stop SONIC. The SONIC terminal's
`o` remains the actual emergency stop.

Focused checks, without touching live services or opening a browser:

```bash
data/quest-env/bin/python -m pytest -q \
  xr_camera_teleop/tests/test_quest_ui.py \
  xr_camera_teleop/tests/test_quest_views.py \
  xr_camera_teleop/tests/test_quest_convert.py \
  xr_camera_teleop/tests/test_quest_vuer_app.py
```

These verify English UI states, calibration messages, neutral head-hold feedback, heading copy, controller
shortcut timing, one-controller menu access, stale/lost inputs, stereo layouts, same-frame mode changes, stale
camera removal, transparent scene clearing, true viewer anchoring with transformed camera rigs, full image
containment in both asymmetric/canted eye frusta, portrait/wide images, and optional immersive coverage. They do
not replace checking headset comfort, stereo fusion, or the room compositor on a physical Quest. After applying
this code, reopen the page at the next
safe service update so it receives the updated injected client components. No live service is restarted by these tests.
