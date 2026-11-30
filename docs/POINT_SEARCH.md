# Point & Search

The software stages are pointing direction capture, bounded camera search,
candidate selection and confirmed-object centering. Candidates must be fully
visible before selection, and each frame is processed once for motion. Grasp localization,
approach planning, collision checking and three-finger gripper commands are
pending. An aligned image does not establish a reachable or stable grasp.

## Integrated MuJoCo test

1. Reopen the updated Dock app and select Point & Search.
2. Choose Start single-camera tabletop simulation. MuJoCo is installed in the
   existing isolated camera runtime on the configured Mac. Other installations
   can use Install camera support in Mirror and Install MuJoCo tabletop support.
3. Leave Scripted point at Right and detection at Color targets. Wait half a
   second for the pointing direction to become ready.
4. Choose Use pointing direction and search. The blue target starts fully
   outside the initial camera view and becomes visible during the sweep.
5. Choose the blue target from the candidate list and confirm to center it.
   The controller stops after it remains centered for half a second.
6. Stop camera ends the simulator and restores the previous camera mount values.

There is one rendered wrist RGB camera. The controller receives RGB-derived
bounding boxes and joint positions. It never receives object positions, depth
images or simulator segmentation labels. Color targets uses explicit RGB color
masks for colored test shapes. The scripted pointing option supplies labeled
landmarks to the same pointing decoder as the real camera.

This validates the control workflow and field-of-view behavior. Real human-hand
recognition and general-object recognition need separate image tests. The Object
model option runs the actual EfficientDet detector on the rendered RGB. Simple
geometric shapes can be missed or misclassified. Initial testing classified part
of the schematic robot as a person; person detections are excluded from candidates.
The successful blue-target scenario uses RGB color detection.

The simulator allows up to two seconds of frame latency and freezes on repeated
frames. The real-camera path uses a 350 ms freshness limit.

The MJCF robot matches the app's manufacturer-derived 2022 320 joint origins,
axes and software limits. The simulator uses imposed joint poses, schematic
link shapes and dynamic free objects contacting the table. Robot motor torque,
link inertia and self-collision are not validated. These tests do not establish
safe operation near a person or a successful grasp.

Export MuJoCo scene writes a standalone XML file. It can be opened by MuJoCo or
imported into tools that support MJCF. MuJoCoCAD import itself has not been tested.

## Real wrist-camera setup

Stop the simulator, start the physical wrist camera, and check its mount angles
and offsets in Mirror. Install object recognition once and restart the camera.
The model runs locally and is excluded from GitHub. It recognizes a limited
COCO category set; candidates include small tabletop classes such as cups,
bottles, fruit, books and remotes. An object label does not determine graspability.

Extend the index finger, curl the other fingers and point visibly to one side
for at least half a second. Press Use pointing direction and search to save that
direction. The image-plane finger direction supplies a broad search sector,
not a measured 3D ray to the intended object. Camera/robot pose transforms keep
the saved search bearing in the robot's base frame when the hand leaves view.

With robot output off, only the schematic arm moves. The physical scene remains
fixed, so previously invisible objects enter view only when the real camera moves.
For a physical search, connect/read the actual arm, check the workspace
acknowledgment, enable robot output and confirm the movement prompt. Search
uses all six joints, a nominal 25° camera turn, ±30° per-joint excursion from the
starting pose, 2°/s targets and small single-joint commands. It stops on a stable
candidate set, the end of the sweep, a 45-second timeout, stale frames, missing
feedback or explicit Stop. Continue after a candidate by selecting it and
confirming a separate centering movement. Reacknowledge the workspace first.

Selected-object association uses category and bounding-box overlap. Loss or
ambiguity stops centering. It is not a persistent object-identity guarantee.
No gripper command is issued in this stage. Physical camera recognition,
mount calibration, actual robot response and Raspberry Pi deployment remain
unverified.

## Verification

The normal unit suite includes stable/fresh pointing, fixed direction, bounded
sweep, candidate gating, selection and loss handling, wrong-side rejection,
fake-serial search without a visible hand, and blocking simulated input from
physical control.

Run `tests/smoke_tabletop.py` with the isolated camera runtime and `PYTHONPATH=.`.
It checks that the scene has one camera, compares camera poses to app kinematics
at multiple joint poses, verifies that blue is initially invisible, then runs
RGB detection through search, confirmation and centering. The desktop workflow
has also been exercised through the actual UI entry points and simulator worker.

References

- https://mujoco.readthedocs.io/en/stable/programming/visualization.html
- https://mujoco.readthedocs.io/en/stable/XMLreference.html
- https://developers.google.com/edge/mediapipe/solutions/vision/object_detector?tab=Python
- https://storage.googleapis.com/mediapipe-models/object_detector/efficientdet_lite0/float32/1/efficientdet_lite0.tflite
