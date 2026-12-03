# Campus robot simulation

This repository runs the campus robot's Jazzy perception stack against Isaac Sim on an x86-64 NVIDIA workstation. It includes autonomous cone driving, manual driving, moving-camera and stationary RGB-D tests, and a surveyed 2D lidar scene.

[Repository setup and releases](../robot_runtime/docs/repository-setup-and-releases.md) ([GitHub copy](https://github.com/pbeuchat43/robot_runtime/blob/dev/docs/repository-setup-and-releases.md)) · [Repository guidance](AGENTS.md) · [Verification](docs/verification.md) · [Third-party notices](NOTICE.md)

## Photo-based campus Slash

![Campus Slash with an exposed plywood deck, a front RPLIDAR and a rear camera mast](docs/slash-campus.png)

Open the photographed truck with the OAK-D Pro fitted. The lidar marks the front of the truck. The rear mast carries the camera above the open chassis and instrument deck. [Fitted truck in Isaac Sim](models/slash_campus_oak.usda) · [Coloured STEP assembly in CAD](models/slash_campus.step) · [Camera mount close-up](docs/slash-campus-camera-mount.png)

The base origin is on the ground halfway between the axles. Coordinates below are in millimetres, with +X forward, +Y left and +Z up. The owner confirmed the 320 mm wheelbase and measured approximately 290 mm across the outsides of the tires. Each tire is about 45 mm wide and 105 mm in diameter. These dimensions give a 245 mm wheel-center track and a 52.5 mm axle height at nominal ride height. Both sensor centers are assumed to lie on the vehicle centerline.

The fitted STEP assembly measures 533 × 290 × 361 mm in OpenCascade. Each wheel assembly measures 105 × 45 × 105 mm and touches the ground plane.

| Datum | Location from the owner's measurements | XYZ in the model |
| --- | --- | --- |
| RPLIDAR C1 measurement center | 40 mm ahead of the front axle, 140 mm above ground, level | (+200, 0, 140) |
| Midpoint between stereo lenses | 80 mm ahead of the rear axle, 340 mm above ground, looking forward and 20° down | (−80, 0, 340) |
| Vertical camera pan axis | Measured on the car, 55 mm behind the neutral stereo midpoint | X = −135, Y = 0 |

The C1 housing follows the manufacturer's 55.6 × 55.6 × 41.3 mm envelope, with the scan plane 29.8 mm above its base. The C1 test uses the scan frame `/Robot/lidar_link`. [SLAMTEC C1 mechanical drawing, figure 4-1](https://wiki.slamtec.com/download/attachments/83066883/SLAMTEC_rplidar_datasheet_C1_v1.0_en.pdf)

The goBILDA ServoBlock sits between the mast cheeks. Its vertical 8 mm shaft carries a Sonic Hub and round-end steel L-bracket. The upright leg holds the 6 mm MDF adapter and the two black camera spacers. The Jetson board center is modeled 75 mm forward of the chassis midpoint and 127 mm above ground, with the fan near 150 mm. The model omits cable runs. [Mount dimensions and sources](models/cameras/README.md#housing-and-mount)

### Swap the camera

In Isaac Sim, select `/Robot/front_camera_mount` in the Stage panel. Under **Properties → Variants → cameraModel**, choose `d455`, `oak-d-pro-ff`, `oak-d-pro-ff-97` or `zed-2i`. In the supplied driving scenes the same mount is under `/World/Robot`. Each choice loads the housing, RGB and rectified stereo cameras, and the unit's IMU frame together. The fitted truck opens with `oak-d-pro-ff`. The base vehicle used by the driving scenes opens with the historical `generic` camera. [Base vehicle](models/slash_campus.usda) · [Camera models, calibrations and validation](models/cameras/README.md)

![Four camera housings rendered on the earlier mast during the camera comparison](docs/camera-models.jpg)

For a cone perception run or a closed-loop bend with stereo-inertial odometry, pass the same selection to the launcher. Run from `robot_sim` after workstation setup.

```bash
./perception/run.sh cones --camera-model oak-d-pro-ff-97 --fps 4
./autonomy/run.py --course bend --camera-model zed-2i --odometry vio
```

To regenerate the fitted assembly, use a Python environment with `usd-core` and `cadquery-ocp-novtk`. The STEP export uses the original Luxonis enclosure solids from the workstation CAD cache. The housing inventory gives the download URL and checksum. [Housing inventory](models/cameras/housing-cad.json)

```bash
python models/build_slash_campus.py
python models/export_step.py models/slash_campus_oak.usda --oak-enclosure .local/camera-cad/DM9098Pro_enclosure.stp -o models/slash_campus.step
python -m unittest discover -s models
```

### Run the measured-car camera route

```bash
./perception/run.sh campus
```

This runs the measured Slash past a 300 mm stop sign centered at world XYZ (3.20, 0, 0.20) m. It requests 30 Hz for 600 real-time captures, using the pinned detector, one RTX subframe, and the camera repository's large-frame shared-memory profile. The 30 Hz test requires a detector result for every published capture. Empty detections count as delivered results. The target is fully visible through the approach and turn. The camera's downward tilt brings the front of the car into the bottom of the image. [Replayable USD scene](scenarios/campus_stop_sign_pass.usda)

Each run writes `verification.json` with frame identity, measured cadence, age, and rendered-depth comparisons. A second ROS process looks up `world → front_camera_optical` at each positive detection's acquisition stamp and checks the resulting world point to within 1 µm of the verifier's reconstruction. It writes `live-tf.json` in the same run directory.

On the RTX 4090 on 26 November 2026, two runs each delivered 600/600 results at a measured camera publication rate of 29.44 Hz. Both returned 428 verified stop signs and 172 empty results. In the repeat, the capture-to-detector-completion age was 45.3 ms at p95 and 88.0 ms maximum against a 500 ms limit. The maximum optical-Z difference from the same frame's rendered ROI median was 0.50 mm. The largest plane-normal error was 2.31 mm against a 20 mm tolerance. The independent TF subscriber reproduced all 428 world points.

### Blue practice cones

The cone stands 80 mm high, with a 12 mm flat tip, a 70 mm body diameter at the base and an 85 mm circular flange. The hollow underside, 1.3 mm flange thickness, three mounting holes and blue plastic finish are estimates from the photo. The STEP and USD share one CAD profile. [Isaac cone asset](models/blue_cone.usda) · [STEP solid](models/blue_cone.step) · [CAD generator](models/build_blue_cone.py)

The course has 17 blue cones on each side of a gentle left bend. The two rows follow arcs 1.20 m apart, measured between their centerlines. Each side has its own starting point and 0.47–0.53 m spacing along the arc. The Slash drives the centerline at 0.55 m/s for eight seconds. The original runs below used the generic 640 × 480 camera at the measured mount height and pitch. [Replayable course](scenarios/blue_cone_track.usda) · [Cone positions and trajectory](perception/cone_track.py)

Run from the workstation checkout after detector setup.

```bash
./setup/build_engine.sh cones
./perception/run.sh cones
```

The builder obtains the ONNX from the source and Git revision in the deployment manifest, verifies its SHA-256 against the cone descriptor and builds a local TensorRT engine. For offline setup, set `CONE_ONNX` to the path of a copy of the pinned ONNX. The run uses the existing detector's blue and yellow classes and the default 0.50 score threshold. Every cone placed on this course is blue. [Detector descriptor](../rgbd_object_detector/models/cones.json)

![Cone model and actual detector boxes from frame 120 of the first drive](docs/blue-cones.png)

Two RTX 4090 runs on 26 November 2026 returned detections on both boundaries in every frame. Each row counts a cone once per camera frame in which it qualifies, so a single physical cone can contribute multiple observations.

| Result | First drive | Repeat |
| --- | ---: | ---: |
| Matched camera frames | 240/240 | 240/240 |
| Measured capture rate | 29.53 Hz | 29.65 Hz |
| Eligible cones correctly classified | 3,641/3,685 (98.81%) | 3,639/3,685 (98.75%) |
| Eligible cones missed | 44 | 46 |
| Detections without a surveyed match | 16 | 19 |
| Additional matches on clipped or small cones | 521 | 523 |
| Correct eligible detections with valid cone-surface depth | 3,640/3,641 | 3,638/3,639 |

The verifier scores cones whose full outline is in frame and at least 8 × 10 pixels, with at least eight sampled middle-body pixels and at least 60% agreeing with the surveyed surface depth within 12 mm. It matches boxes one-to-one at an intersection-over-union of at least 0.25. In the repeat, it found 178/178 eligible appearances under 1.5 m, 1,478/1,485 from 1.5 to under 3 m, and 1,983/2,022 from 3 m onward. A single yellow prediction scored 0.503 and had no surveyed match.

For valid depth outputs, the largest difference from the exact frame's rendered optical-Z median was 0.50 mm across both runs against a 10 mm tolerance. The one eligible blue detection missing depth in the repeat was 5.43 m from the camera, beyond the configured 5 m optical-Z window for its central pixels. Reports retain the capture IDs, per-cone matches and misses, depth validity and three lossless source images in the run directory. [Scoring implementation](perception/cone_verifier.py)

The same TensorRT engine returned no detections on the owner's close-up phone photo at the default threshold. The strongest blue score was 0.168 with the full portrait scaled proportionally to 810 × 1080, and 0.008 with a centered 960 × 720 landscape crop. The phone image and these synthetic drives sample different viewpoints, lighting and cone sizes in the image. On-car accuracy still needs real mounted-camera frames.

### Drive the cone course autonomously

The simulated Slash takes a speed, front-wheel steering angle and camera-pan target from each usable capture. The Isaac adapter matches spatial detections from the pinned Jazzy detector to exposures, runs the stereo motion estimator and passes cone observations, motion and IMU samples to the installed Python policy. World-fixed floor texture supplies visual features.

For a fresh workspace, clone the [public cone policy](https://github.com/pbeuchat43/cone_policy) beside this checkout. After the workstation detector setup, run

```bash
./setup/install_policy.sh
./setup/build_engine.sh cones
./autonomy/install_odometry.sh
./autonomy/run.py
./autonomy/run.py --frames 520 --initial-y-m -0.12 --initial-yaw-deg 4
```

The installer builds the pinned Git revision from the sibling `cone_policy` checkout as a wheel and selects it for the launcher, ROS worker and Isaac runtimes. Pass `../cone_policy` explicitly to test working-tree changes, or pass a prebuilt wheel. The development revision used for this integration is in [cone_policy.commit](cone_policy.commit). [Package and input contract](../cone_policy/README.md)

The bare launcher runs 225 captures of the bend, starting 140 mm left of center. The second drive starts 120 mm right of center with a 4° heading offset. Each run writes a replayable `drive.usda`, source camera images, `frames.jsonl` and `verification.json` to the printed directory. With Matplotlib and NumPy installed, `python autonomy/plot_drive.py RUN_DIRECTORY drive.png` plots a recorded drive.

Select the estimator mode with `--odometry off|vo|vio` and its implementation with `--odometry-backend desktop-reference|isaac-ros`. The bare launcher uses `desktop-reference`. For a supervised Isaac ROS run, supply a workstation build of the instrumented v4.6 wrapper and `visual_odometry`. The default prefix is `.local/odometry/ros`. An external prefix must provide `setup.bash` and `manifest.json`. Build the matching camera and odometry message types into the controller environment with `./setup/install_detector.sh`.

The D455 recordings cover forward driving, a stationary pan sweep and gravity initialization after tracking loss. They support keeping the desktop reference as Isaac's default. [Workstation build](../visual_odometry/docs/installation.md) · [Matched-input comparison](docs/odometry-replay.md)

```bash
./autonomy/run.py --odometry vio --odometry-backend isaac-ros
```

`--candidate-odometry` permits a development revision of `visual_odometry` and records its commit, tracked diff digest and untracked source digests in `odometry-source.json`. Other component pins are checked normally. For ROS runs, `odometry-config.json` and `odometry-build.json` record the effective configuration and backend identity. Both implementations receive the rendered rectified pair and the same sensor intervals. The ROS adapter publishes a `StereoCapture` alongside the image and camera-info topics, reports camera health, and uses the atomic odometry estimate associated with that pair. Its exposure clock follows simulation time. Host-monotonic acquisition and receipt times measure freshness. Camera-body poses are converted to chassis increments using the estimated mount at both exposures. [Camera publisher](autonomy/imu_publisher.py) · [ROS consumer](autonomy/ros_odometry.py)

#### Autonomous launcher baseline

| Setting | Value with no flags |
|---|---|
| Perception and motion | D455 stereo and aligned RGB-D, 30 simulated captures/s, screened stereo-inertial odometry |
| Wheel control | Fixed 1.0 m preferred rear-axle lookahead and 1.0 m/s cruise ceiling. A shorter supported path or tight turn can reduce speed. |
| One-sided path offset | Half the remembered two-sided width. Until a width is measured, the offset is 0.60 m. |
| Camera pan | Pursuit-preview with its own 1.0 m radius. After 0.5 s without a supported path, search up to two full left–right cycles at ±60°, holding 1 s at each extreme. |
| Vehicle and command timing | Limited bicycle plant, 320 mm wheelbase, zero imposed capture-to-command delay |
| Restart and continuation | A manual restart begins with an empty set of cone estimates and no remembered width, including on the same course. Automatic pickup/reposition recovery and bounded continuation of the previous path are both off. |

The no-argument D455 bend run on 1 December 2026 passed all 14 verifier checks. It matched 225/225 detector results, issued 224 positive drive commands and traveled 7.235 m. Minimum body clearance was 0.276 m to a cone and 0.315 m to the marked boundary. Captures were 30 Hz in simulation time and averaged 17.96 Hz in workstation wall time. Run ID `autonomy-20261130T235633Z-s6e5ap1h` used parameter SHA-256 prefix `30304ffc95c0`.

The no-argument launcher uses the fixed-controller mode selections from the J08 shuttle study. That drive cleared the east U-turn and stopped on the shared trunk. The regular held-out placement completed the full round trip. On the physical car, the pan shaft measures 55 mm aft of the neutral stereo midpoint (chassis X = −135 mm). The current model uses this measurement. These studies predated the measurement and placed the shaft at the midpoint (X = −80 mm). [Mount dimensions](models/cameras/README.md#housing-and-mount) · [Per-drive provenance and outcomes](docs/path-continuation-study/native-results.json)

For source comparisons, the planner at the defaults change has SHA-256 prefix `849e4af6f66c`. The J08 baseline recording used planner `28867ed51280` and TOML `545d0e692916`. The later disabled seed-6104 baseline used planner `849e4af6f66c` and TOML `7204e0212a5b`. Each run’s `setup.json` records its source hashes, profile hash and resolved settings. [Study launcher](autonomy/run_preferred_lookahead.py) · [Shuttle evidence](docs/path-continuation-study/README.md)

To select the profile immediately before the defaults change, run `CONE_POLICY_PARAMETERS=autonomy/profiles/pre-study-defaults.toml ./autonomy/run.py` from this checkout. It uses generic stereo VO, 12 Hz, 0.5 m/s, a fixed 0.60 m offset and the ideal plant, and retains the updated −135 mm shaft location. [Former bare profile](autonomy/profiles/pre-study-defaults.toml) · [Current grouped parameters](../cone_policy/src/cone_policy/policy_parameters.toml)

The autonomous runner defaults to zero simulated capture-to-command delay. Add `--command-delay-ms 50` to hold each steering and speed target until 50 ms after its source capture. At 30 Hz this changes the active target halfway between the next two captures. [Paired lap results, timing evidence and reproduction commands](docs/command-latency.md)

1. NVIDIA cuVSLAM estimates metric motion from synchronized grayscale left and right images. It masks the hood, timestamps every estimate with its stereo capture, and expresses motion in the preceding vehicle frame, accounting for camera tilt and offset. The default VIO mode fuses the simulated camera IMU and screens each native increment against the last issued speed, integrated gyro yaw and fresh cone observations before moving remembered cones. The pinned ROS launch's deployment installer and package lock target ARM64 Jetson. The desktop-reference backend uses NVIDIA's x86-64 Python binding and its existing Isaac Sim libraries. [VO implementation](autonomy/odometry.py) · [NVIDIA desktop release](https://github.com/NVIDIA-ISAAC/cuVSLAM/releases/tag/v17.0.1)
2. The existing TensorRT detector takes RGB and optical-Z depth on the selected color grid. For the generic trials this was the left-eye image. The controller checks capture and engine identity, uses valid blue detections close to the floor and converts their spatial positions into the vehicle frame. For close detections whose centre lies within 25 mm of floor height, the controller checks the surrounding aligned depth. If a locally measured ground plane continues through every pixel of the box within 12 mm, it discards that observation. Missing depth or a protruding surface preserves the candidate. Each cone has a 2D Kalman filter. VO translates and rotates the filters and propagates a motion-dependent uncertainty estimate. Association is one-to-one, with a 300 mm limit and a squared Mahalanobis limit of 9.21 (99% for two coordinates). [Capture and control loop](autonomy/drive.py)
3. The planner triangulates the estimated cone positions and searches paths through neighboring triangles, joining the midpoints of plausible cross-track edges. It scores forward progress, gate width, bends and continuity with the previous path within a 4 m planning horizon. A shared row of blue cones can bound either of two passages. Pure pursuit defaults to a preferred 1.0 m rear-axle lookahead and a 1.0 m/s cruise ceiling. Both modes can target the end of a shorter credible path and reduce speed in proportion to the available radius. The target's curvature also limits speed. Missing or stale inputs and loss of a supported path give a stop command. [Cone estimation, planning and steering](../cone_policy/src/cone_policy/policy.py)

For evaluation, the verifier compares each issued command with the selected cone midpoints and the observed rear-axle displacement. It uses the withheld course survey and Isaac pose to measure centerline deviation, minimum clearance between the full vehicle envelope and the cone flanges, and VO drift. Fixed simulation steps and measured host capture cadence are recorded separately. [Drive evaluation](autonomy/evaluate.py)

![Driven and estimated trajectories with the matching camera frame, filtered cones, selected gates and pursuit target](docs/closed-loop-drive.png)

The historical RTX 4090 runs below used the generic 640 × 480 camera with a 65 mm stereo baseline, stereo-only VO, 0.5 m/s cruise and the ideal plant. Both passed the independent command, motion and clearance checks on 26 November 2026.

| Measured result | Start 140 mm left | Start 120 mm right, heading +4° |
| --- | ---: | ---: |
| Distance driven | 6.17 m | 7.10 m |
| Matched detector captures | 150/150 | 520/520 |
| Valid stereo motion estimates after initialization | 149/149 | 519/519 |
| Actual capture rate / requested rate | 11.85 / 12 Hz | 27.94 / 30 Hz |
| RMS distance from the surveyed centerline | 52.8 mm | 27.0 mm |
| Minimum sampled body-to-cone clearance | 276 mm | 295 mm |
| Final VO position error | 26.5 mm | 35.7 mm |

On the longer run, 5,273 confirmed filter updates matched 29 surveyed cones within the 150 mm evaluation radius. The median cone-position error was 17.9 mm. Each of those physical cones retained one local cone ID, and no ID switched between cones. One cone acquired a second ID during the shorter run. The longer drive paused for four simulation steps when no supported path reached the lookahead, resumed, and then remained stopped for the final 89 steps near the end of the markings. The 12 Hz run ended at its capture limit while still driving. These drives exercised a single open bend on a textured floor.

### Drive the S-bend and the closed circuit

Both courses use the measured blue cones and a 1.20 m track measured between the boundary centerlines. Each side gets its own random seed, initial position and sequence of distances along its own boundary. Gaps range from 0.50 to 1.00 m, including the last-to-first gap around the circuit. This lets cones line up by chance. The saved USD scenes can also be opened directly. [S-bend](scenarios/blue_cone_s_bend.usda) · [Closed circuit](scenarios/blue_cone_circuit.usda) · [Survey and placement generator](autonomy/courses.py)

| Course | Geometry | Left / right cones |
| --- | --- | ---: |
| S-bend | 14.69 m open course. A 55° left bend at 2.35 m radius leads into a 92° right bend at 3.20 m radius and an exit straight. | 21 / 20 |
| Circuit | 31.20 m closed lap combining straights, left-right chicanes and 90° corners. Bend radii range from 2.10 to 3.55 m. | 37 / 47 |

From the configured workstation checkout, run

```bash
./autonomy/run.py --course s-bend --record-camera
./autonomy/run.py --course circuit --record-camera
```

Both commands start on the centerline with the autonomous launcher baseline above. The controller receives the camera feeds, odometry and detector outputs. Only the renderer and post-run verifier see the course selection. For the S-bend, the verifier checks signed steering and yaw through both turns and passage of a gate one metre into the exit straight. For a full lap, it checks forward progress through seven ordered sector gates and a forward crossing of the start line. It also checks vehicle clearance and reconstructs each command from the logged cone estimates.

The classroom handover course uses paired blue cones where the marked edge changes sides. Drive its paired layout with `./autonomy/run.py --course classroom-handover`. Select `--cone-layout authored` for the original unpaired challenge, which uses the same course geometry and starting pose. [Course setup and scoring](docs/classroom-handover.md)

When the camera sees a single row, the controller fits a short quadratic through neighbouring cone estimates and offsets the fitted boundary along its normals. A stationary restart can acquire a row on either side once at least three cones have repeated recent observations. The car's starting position and heading determine which side it can join. During a drive the controller carries side assignments between observations, checks candidate segments against cone estimates, and returns to the Delaunay midpoint path when both rows supply enough fresh evidence. An extended one-row section can sustain motion while the camera continues to support the fit. [Controller](../cone_policy/src/cone_policy/policy.py) · [Independent command checks](autonomy/verify_policy.py)

The default one-sided offset is half the last estimated track width. Select `--offset-mode fixed` for a constant 0.60 m offset. At supported two-sided gates the controller measures the perpendicular spacing, takes the median over fresh gate pairs, and smooths successive estimates with a 0.40 s time constant. It holds this estimate through the one-sided section. Restarting a drive clears the estimate and restores the 0.60 m starting offset. [Matched S-bend scenes and evaluation](scenarios/course_designs/long_irregular/README.md)

The split-and-rejoin experiment gives the car a choice of two 1 m lanes separated by identical blue cones. Run `./autonomy/run.py --course split-rejoin-regular --start-station-m 20 --initial-y-m 0.15 --offset-mode remembered --camera-model d455 --odometry vio --plant limited --fps 30 --speed-m-per-s 1 --frames 1020` to start 15 cm left of centre, two metres before the divider. Add `--mirror-course` for the reflected layout. [Rendered results for the current policy](scenarios/course_designs/long_irregular/README.md#rendered-drive-results-for-the-unified-policy)

The matched S-bend, split and double-turnaround courses accept `j05`, `j08` and `j12` suffixes for ±5, ±8 and ±12 cm routine cone-placement scatter. For example, `--course split-rejoin-j08` selects the ±8 cm split. The `gap3`, `gap4` and `gap6` suffixes hold the scatter at ±8 cm and increase one missing interval. New double-turnaround drives use `smooth-outer`, with 14 blue cones at approximately 0.28 m spacing on each outer semicircle and the usual isolated omissions elsewhere. Other courses default to `missing`. Select `--cone-layout missing` for a double-turnaround with its original sparse arcs and isolated omissions, or `--cone-layout authored` for the earlier authored layout. [Turn markings and comparison](docs/uturn-lookahead.md) [Missing cone placement and matched tests](scenarios/course_designs/long_irregular/README.md#driving-with-isolated-missing-cones) · [Stress settings](scenarios/course_designs/long_irregular/stress_series/README.md)

The run directories contain a USD replay, the verification report and the actual observation and command log. With `--record-camera`, the run also saves up to six images per simulated second. To make a video with the observed vehicle trajectory beside the corresponding camera images, run `python3 autonomy/course_video.py RUN_DIRECTORY drive.mp4` with Pillow installed.

![S-bend and circuit with the recorded vehicle trajectories, stereo estimates and finish lines](docs/course-trials.png)

| Historical RTX 4090 runs at 0.5 m/s and 12 Hz on 26 November 2026 | S-bend | Circuit |
| --- | ---: | ---: |
| First passage of the exit gate or lap line | 22.29 s | 65.62 s |
| RMS centerline error over the recorded run | 25.4 mm | 32.7 mm |
| Closest sampled body-to-cone clearance | 347 mm | 330 mm |
| Exact source frames with detector results | 413/413 | 849/849 |
| Valid stereo motion estimates after initialization | 412/412 | 848/848 |
| Steering commands from two rows / one row | 246 / 75 | 507 / 297 |
| Final VO position error over the recorded run | 50 mm | 167 mm |

The S-bend drive passed the exit gate and then stopped on the exit straight. On the circuit the car crossed the lap line 14 mm left of center, then continued into a second lap until the recording ended. Before the crossing it paused three times when the cone evidence was insufficient, for 3.67 simulated seconds in total. The times above are simulation times. [Watch the S-bend](docs/s-bend-drive.mp4) · [Watch the lap](docs/circuit-drive.mp4)

### Drive locally with a gamepad

Run `./manual/run.py` to drive the Slash on the expanded circuit. The window opens on the D455’s 1280 × 720 camera. Under **Driving controls and settings → Cameras**, choose the D455, either OAK-D Pro FF or the ZED 2i and click **Start new run**. Press **F11** for fullscreen or use **1–5** to select the camera, raw cones, filtered cones, track map or external viewpoint. Pan the onboard rig, drive in reverse, select a circuit or generate a seeded loop. The **Autonomous** button gives the installed cone policy control. Its gate graph, chosen path and pursuit target can also be inspected while driving manually. [Controls, policy overlays and demo](manual/README.md)

### Four calibrated cameras at 30 Hz and the technical circuit

The D455, both OAKs and ZED 2i each returned 375/375 exact detector results and 374/374 VIO updates on the 0.5 m/s bend. With 30 Hz requested, measured host capture rates were 22.09–22.55 Hz. All four completed the original 31.20 m circuit with the adaptive controller. The 83.21 m `technical` circuit exposes cone-pairing failures on adjacent folds. On the 145.62 m `technical-scaled` circuit all four cameras completed a clean lap in 86.27–88.47 simulated seconds. Both layouts retain the 1.20 m lane and independently spaced blue cones. [Camera comparison, course geometry and run instructions](docs/camera-course-comparison.md) · [Tight circuit USD](scenarios/blue_cone_technical.usda) · [Expanded circuit USD](scenarios/blue_cone_technical_scaled.usda)

### Compare fixed and adaptive speed on the circuit

Run the full experiment on the configured Isaac workstation with

```bash
python3 autonomy/speed_sweep.py
```

Each drive starts from rest, runs the RTX cone detector and stereo VO on new rendered frames, and uses 12 control steps per simulated second. Fixed targets increase by 0.5 m/s with a 1 m lookahead. The sweep repeats the first target that produces a measured departure, runs twice with adaptive control at that ceiling, then repeats the highest fixed target that completed a lap. A car parked on the course counts as an incomplete lap. Each drive prints the directory containing its settings, source hashes, capture log, replay and verification report.

The `limited` bicycle model allows 2.5 m/s² acceleration, 3.0 m/s² braking and 3 rad/s steering slew. Its lateral acceleration limit of 3.2 m/s² bounds how tightly the car can turn at a given speed. These are provisional simulation parameters. Select `--plant ideal` for the instantaneous steering and speed response used in the original perception trials. [Vehicle model](autonomy/plant.py)

Adaptive control estimates rear-axle speed (v) from odometry and sets the preferred pursuit distance to `clamp(0.75 + 0.38 v, 0.75, 1.60)` metres. It estimates curvature from the next 3 m of the cone-derived path, takes the greater magnitude of that estimate and the curvature needed to reach the pursuit target, and limits speed to `sqrt(1.0 / |curvature|)` m/s. A second limit reserves 0.55 m at the end of the supported path and allows for braking at 1.6 m/s². The commanded speed can rise by at most 1.5 m/s² relative to the VO estimate. Missing fresh detector input, loss of valid VO or an unsupported path commands a stop. [Control rule](../cone_policy/src/cone_policy/policy.py) · [Independent checks](autonomy/verify_policy.py)

The current controller’s matched comparison covers isolated U-turns, single and double rows, forks, larger gaps and full-course drives. [Preferred lookahead study](docs/preferred-lookahead-study/README.md)

Nine RTX 4090 runs with the earlier controller on 26 November 2026 gave the following first-lap results. The verifier reconstructed the motion at intervals under 5 ms, checked it against the rendered poses, and bounded the movement of the 560 × 290 mm body envelope between samples. Clearances below are conservative lower bounds from the envelope to the 85 mm cone flanges.

| Control | Target or ceiling | Lap time from rest | Minimum cone clearance |
| --- | ---: | --- | --- |
| Fixed | 0.5 m/s | 63.35 s | 327 mm |
| Fixed | 1.0 m/s | 31.85 s | 320 mm |
| Fixed | 1.5 m/s | 21.57 s | 315 mm |
| Fixed | 2.0 m/s | 19.15 s, 19.30 s | 83 mm, 84 mm |
| Fixed | 2.5 m/s | Both left the lane in the first 90° left turn | Contact on both runs |
| Adaptive | 2.5 m/s | 21.76 s, 22.00 s | 301 mm, 301 mm |

At fixed 2.5 m/s the first flange contacts occurred 9.05 m and 8.39 m around the circuit. The body crossed the lane edge at 4.39 s and 4.26 s respectively. On the first run the planner lost a supported corridor while the detector and VO continued delivering valid inputs. It requested zero speed and steering, and the braking car made contact at 1.28 m/s. The second run contacted the adjacent cone while using the outer row to steer. Adaptive control averaged 1.42 and 1.41 m/s over the two laps and reached 2.12 and 2.13 m/s. Its selected lookahead ranged from 0.75 to 1.60 m across the two runs. The 2.0 m/s fixed setting was quicker on this layout. [Per-run measurements and local run IDs](docs/speed-trials.csv) · [Adaptive lap video at simulation speed](docs/adaptive-circuit.mp4)

![First fixed-speed cone contact and adaptive lap, with measured speed and pursuit lookahead plotted against station](docs/speed-trials.png)

To compare the same speed settings with the current controller on the original generic-camera geometry, run

```bash
./autonomy/run.py --course circuit --camera-model generic --odometry vo --fps 12 --plant limited --speed-m-per-s 2.5
./autonomy/run.py --course circuit --camera-model generic --odometry vo --fps 12 --plant limited --speed-m-per-s 2.5 --adaptive --record-camera
python3 autonomy/course_video.py ADAPTIVE_RUN_DIRECTORY lap.mp4 --first-event --speedup 1
```

### Compare stereo VO, stereo VIO and driving without odometry

These commands repeat the nine speed and lookahead settings from the original circuit experiment. Each run starts from rest on the same independently marked 31.20 m circuit and uses the limited bicycle model at 12 control steps per simulated second.

```bash
python3 autonomy/speed_sweep.py --odometry vio --match-reference
python3 autonomy/speed_sweep.py --odometry off --match-reference
./autonomy/run.py --course circuit --camera-model generic --fps 12 --plant limited --odometry vio --speed-m-per-s 2.5 --adaptive
```

**Camera IMU.** In the original generic trials a six-axis sensor sits at the midpoint of the stereo pair. Its forward/left/up axes follow the camera housing's measured 20° downward pitch. At each native tick it measures the housing's angular velocity and specific force, including acceleration and turning at the camera's offset from the rear axle, and gravity. The vehicle moves on a plane. The sensor model adds per-axis white noise, random initial bias and a bias random walk. The profile uses 240 Hz and a fixed noise seed for this comparison. A one-second stationary sample batch precedes the first image. [Model](autonomy/imu.py) · [Default calibration profile](autonomy/imu_profile.json)

For a physical camera variant the launcher uses its factory IMU transform and stream rates. To refine the stochastic model or mount corrections, pass `--imu-profile /path/to/camera.json` with VIO. The JSON can override individual defaults. Translation is in metres in the camera housing frame and roll/pitch/yaw in degrees. Gyro and accelerometer noise densities use rad/s/√Hz and m/s²/√Hz. Initial bias standard deviations use rad/s and m/s². Bias random-walk coefficients use those same output units per √s. Record the camera's actual rate, camera-to-IMU transform and stationary gyro/accelerometer samples to replace the provisional values. Each VIO log includes the extrinsic, time-stamped raw readings and the number registered with the tracker.

**Estimator and clocks.** The workstation uses the native cuVSLAM 17.0.1 `Multisensor` tracker with rectified grayscale stereo and one calibrated IMU. It registers each IMU batch before the corresponding stereo exposure. The estimator uses a shared simulation clock for both sensors. The RGB-D detector retains its host-monotonic freshness contract. For ROS consumers, the simulator publishes `sensor_msgs/Imu` on `<namespace>/camera/imu/combined`, with orientation unavailable, followed by the rectified mono8 images and calibration on `<namespace>/camera/stereo/{left,right}/{image,camera_info}`. All five streams use the same fixed offset from native sensor time to the first ROS camera stamp. This preserves sample intervals when rendering takes longer than a simulation step. The IMU is delivered in capture-sized batches. Static transforms locate the right eye and IMU relative to the left eye. The logs distinguish visual support and availability of native gravity during startup. [VIO backend](autonomy/odometry.py) · [ROS publisher](autonomy/imu_publisher.py)

**Motion screening.** With `--odometry vio`, the current controller defaults to `--vio-motion screened`. It withholds native travel on the first exposure after cuVSLAM reports gravity. On other exposures it checks a backward estimate against a forward prediction and fresh, unambiguous cone matches. A supported replacement uses the previous command, cones and gyro. The second consecutive credible native estimate resumes native travel. If mandatory recovery is unsupported, the controller latches a stop. Use `--vio-motion screened-legacy` for the preceding filter, `--vio-motion raw` for native increments, and `--record-stereo` to retain the input pairs. [Implementation](../cone_policy/src/cone_policy/motion_filter.py) · [Gravity handoff and measurements](scenarios/course_designs/long_irregular/README.md#gravity-initialization-and-reverse-motion-handling) · [Closed-loop comparison on gapped courses](scenarios/course_designs/long_irregular/README.md#closed-loop-drives-with-the-gravity-handoff-check)

Experimental `--auto-recover` uses calibrated depth, stereo VIO, the IMU and fresh cone detections to restart a stopped simulator vehicle after external repositioning. The study includes ground slides, airborne holds and near-floor holds. [Recovery conditions, test results and reproduction](docs/reposition-recovery.md)

The cone-driving controller reads its fixed thresholds, costs, gains and mode defaults from one [grouped parameter file](../cone_policy/src/cone_policy/policy_parameters.toml). The [tuning guide](docs/cone-policy-tutorial.md#parameters) explains the groups, per-run overrides and recorded settings.

**Camera pointing.** Select the rule for normal driving with `--pan-rule`. The default is `pursuit-preview`. Select `fixed` to face forward while driving. `preview` aims 2 m along the selected path, `coverage` aims toward estimated cone positions, and `hybrid` balances both. `pursuit-preview` uses an independent 1.0 m rear-axle radius on the wheel planner’s selected path. Change `pan.pursuit_preview_radius_m` to tune it, or set it to zero to follow the wheel target through adaptive lookahead. The camera shifts its target toward the inside of the bend within the local lane width and uses the last accepted chassis motion to predict the bearing at the next exposure. With odometry off, it aims at the shifted target in the current frame. [Independent camera preview and one-sided courses](docs/camera-preview-study/README.md)

All five rules share a search after 0.5 s without a fresh supported path. The camera turns to +60° (left), holds for 1 s after its estimated arrival, then does the same at −60° (right). By default it makes two left–right cycles and parks at center. A fresh supported path immediately restores normal pointing and resets the cycle count. Configure `search_delay_s`, `search_hold_s` and `search_cycles` in the `[pan]` table. Set `search_cycles = 0` with `--pan-rule fixed` for an entirely stationary camera. [Pan parameters](../cone_policy/src/cone_policy/policy_parameters.toml) · [Actuator model and matched driving trials](docs/camera-pan.md)

**Odometry off.** The detector, cone association, Delaunay planner, pure pursuit, actuator limits and stale-frame stop still run. The controller receives no camera-motion estimate, IMU, wheel odometry or simulator pose. Unobserved cone coordinates stay fixed in the vehicle frame. The adaptive controller uses the last issued speed for its lookahead, acceleration ramp and distance budget. [Policy](../cone_policy/src/cone_policy/policy.py) · [Independent verification](autonomy/evaluate.py)

On 26 November 2026 the RTX 4090 ran nine new VIO trials and nine with odometry disabled. The comparison uses the nine saved stereo-only runs on the same course. Each matrix has one fixed run at 0.5, 1.0 and 1.5 m/s, two at 2.0 m/s, two at 2.5 m/s and two adaptive runs with a 2.5 m/s ceiling. The verifier scores the first lap, cone-flange contact, a lane exit or a stop with no supported path. The same 560 × 290 mm body envelope and 5 ms maximum clearance-check interval apply to all modes.

| Matched circuit result | Stereo VO | Stereo VIO | Odometry off |
| --- | ---: | ---: | ---: |
| Clean laps | 7/9 | 9/9 | 0/9 |
| Fixed 2.5 m/s | Two cone contacts | 12.95 s, 12.96 s | One on-course stop, one departure |
| Adaptive 2.5 m/s ceiling | 21.76 s, 22.00 s | 21.72 s, 20.78 s | Both stopped at 6.33 m |
| Adaptive endpoint position error against Isaac | 0.251 m, 0.678 m | 0.029 m, 0.050 m | No estimate |

In the off runs, seven cars stopped on course and two reached a cone or crossed the boundary. The detector matched all 3,583 scored captures. In each adaptive off run, 66 local cone IDs became associated with more than one surveyed cone during the recording; both adaptive VO and both adaptive VIO runs had zero such IDs. The figure shows the measured vehicle poses. [27 per-run records](docs/odometry-trials.csv)

![Circuit progress and events in all 27 matched runs, with the first adaptive trajectory for each mode](docs/odometry-comparison.png)

These are end-to-end estimator comparisons. The VIO and VO configurations also differ in native prediction and sensor-clock handling. A separate native replay isolated the IMU contribution by feeding identical stereo images to the same VIO tracker while perturbing only the IMU. All three trackers returned 129 valid motion estimates. VIO starts from rest in each circuit trial. Its first native gravity estimate arrived between 3.75 and 19.83 simulated seconds in the matched runs. [Repeatable native replay test](autonomy/test_inertial_odometry.py)

**Extended VIO sweep.** Fixed 3.0 m/s completed both laps in 11.21 s and 11.20 s, with 51–52 mm of clearance to the nearest cone flange. At fixed 3.5 m/s, the body crossed the lane boundary at 8.27 m and 8.25 m. At the same 3.5 m/s ceiling, adaptive VIO completed both laps in 21.07 s and 21.05 s, peaked at 2.26 and 2.37 m/s, and kept at least 296 mm from every cone. These limits use the provisional vehicle dynamics and a single cone layout. [Six extended trials](docs/vio-speed-extension.csv)

Across the full recordings of the nine matched VIO runs, cuVSLAM registered 73,640 IMU measurements. A separate drive exercised a custom XYZ offset, roll/pitch/yaw and gyro noise density. An independent ROS subscriber received 360 IMU samples, checked stereo and calibration at seven common exposure stamps, and measured successive IMU intervals of 4,166,666 or 4,166,667 ns.

### Run the C1 wall-and-post survey

```bash
./lidar/run.sh --scans 60
```

The stationary Slash scans the nearest collidable surface along each of 500 rays with Isaac Sim's PhysX scene-query API. The beam origin is the measured `lidar_link` mount. Parts of the car crossing the scan plane can return hits, including the Jetson assembly behind the scanner. The test uses an ideal 0.05–12 m range window, one horizontal plane, and a nominal 10 Hz clockwise sweep. This models geometry and nominal timing. Optical reflectivity, intensity, sensor noise and motion distortion on a moving vehicle are outside this test. [C1 specifications](https://www.slamtec.com/en/c1/spec) · [Survey scene](scenarios/campus_c1_survey.usda)

The Jazzy bridge publishes `sensor_msgs/msg/LaserScan` on `/scan` in the isolated ROS domain printed in the run report. The header identifies the first ray. Array indices follow firing order from +π with a −0.72° angular increment and a nominal +0.2 ms time increment. Angles use +X forward and +Y left. A separate subscriber checks every scan stamp, range array and `world → base_link → lidar_link` transform. It also checks clear sectors for positive infinity, the wall and post interior ranges within 20 mm, and post-center bearings within 1.08°. Each run saves the scene, timing and ROS evidence under `.local/runs/lidar-*/`.

On 26 November 2026 the subscriber received 60/60 scans at 9.96 Hz, covering 30,000 samples. The wall directly ahead measured 2.000 m. The left and right post centers appeared at +24.12° and −26.28° versus surveyed bearings of +24.44° and −26.57°. The largest interior post range error was 0.17 mm. The pinned `robot_runtime` scan projection also mapped the recorded forward wall return to (2.20, 0, 0.14) m in `base_link`.

![Measured-model camera detection during the turn and a ROS lidar scan overlaid on the stationary survey](docs/campus-sensors.png)

## Original robot model and moving-camera route

![Three-quarter Isaac render of the short-course robot with front camera, roof lidar and rear Jetson enclosure](docs/slash.png)

Open the [STEP assembly](models/slash.step) in a CAD viewer or the [USD robot model](models/slash.usda) in Isaac Sim. The [animated USD scene](scenarios/stop_sign_pass.usda) plays the approach, turn and pass. Keep the checkout's directory structure so the scene can resolve the robot asset. The overview camera is `/World/Overview`. The on-board camera is `/World/Robot/front_camera_mount/front_camera_optical/Camera`.

The 20-second replay shows the same route from both cameras, with the overview on the left and the robot's view on the right. [Watch the replay](docs/stop-sign-pass.mp4)

The model represents a 1/10 Slash-style short-course truck. Its geometry and sensor locations are nominal. The base origin is on the ground at the footprint center, with +X forward, +Y left and +Z up. The source generator uses metres. The STEP exporter reads the same USD asset and writes millimetres, including analytical solids for primitive parts and surface panels for the bodywork. OpenCascade read back a valid assembly measuring 500.0 × 300.4 × 220.5 mm. [USD generator](models/build_slash.py) · [CAD export](models/export_step.py)

| Item | Nominal geometry |
| --- | --- |
| Vehicle | 0.500 m long, about 0.300 m wide, 0.320 m wheelbase, 0.050 m wheel radius |
| RGB-D camera | Optical center 0.120 m forward and 0.180 m above the base origin, looking forward. Rectified 640 × 480 pinhole with 580 px focal length. |
| 2D lidar | Visual representation of a horizontal scanner. Frame origin 0.015 m aft and 0.205 m above the base origin. |
| Jetson Orin | Representative electronics enclosure with cooling fins on the rear deck. |

The deployment example supplies the chassis dimensions and camera mount. The lidar and Jetson placements are assumptions. The route drives the base kinematically. The active sensor is the mounted RGB-D camera. [Deployment geometry](../robot_deployment/robot_models/example-car.yaml)

After workstation setup, start the test from this checkout.

```bash
./perception/run.sh route
```

At 4 Hz the robot approaches for 24 captures, follows a left-hand arc for 24, and passes the fixed sign for 32. The heading changes by 18°. The sign face is centered at world XYZ (3.20, 0.00, 0.58) m. The adapter sends the capture-stamped `world → base_link → front_camera_mount → front_camera_optical` transforms on the run's namespaced TF topics. The test uses the pinned detector, the host monotonic clock and the same 500 ms freshness limit as the stationary regression.

The emitted `verification.json` pairs detector results with their source frames, reconstructs each stop-sign point in world coordinates and records its error, frame age and sequence gaps. Each point must lie inside the sign and within **20 mm of its plane**. Fully visible signs must also land within **100 mm of the sign center**. A bounding box clipped by the image edge shifts the detector's sampling ray, so the verifier reports center displacement separately for partial views. The final pass requires an empty detector result after the sign has left the camera view. Each run also saves a replayable USD scene and RGB samples from the approach and turn.

### Run the route at a nominal 30 Hz

Run from the `robot_sim` checkout. The wrapper loads the pinned camera repository's same-host Fast DDS shared-memory profile for the adapter and detector.

```bash
../rgbd_camera/tools/with_local_frames.sh ./perception/run.sh route --fps 30 --rt-subframes 1
```

This samples the same 20-second trajectory at 600 poses and renders an RGB and optical-Z pair at each pose. `--rt-subframes` controls how many RTX subframes contribute to each capture. Both the capture rate and the subframe count default to 4. Each run saves the requested settings in `setup.log` and the time spent rendering and sending the images in `renderer.log`.

In `verification.json`, `route.coverage.all` reports capture, ROS publication and observed detector result rates using the first and last host-monotonic timestamp for each event. It also reports interval and latency percentiles. `route.detector_status` records how many frames the detector received, processed, replaced or rejected. The geometry verdict permits missing results. Check the rates and missing-result count separately when evaluating real-time delivery.

On 26 November 2026 the RTX 4090 ran these tests with the same 640 × 480 camera, TensorRT engine and 500 ms detector freshness limit. Each row covers 600 published frames. The result rate includes empty detections.

| Fast DDS transport | RTX subframes | Camera publish Hz | Observed result Hz | Results received | Capture to detector completion, p95 |
| --- | ---: | ---: | ---: | ---: | ---: |
| Original launcher defaults | 4 | 29.49 | 20.38 | 414/600 | 41.1 ms |
| Large-frame shared memory | 4 | 29.12 | 29.13 | 600/600 | 45.2 ms |
| Large-frame shared memory | 1 | 29.70 | 29.72 | 600/600 | 42.4 ms |
| Large-frame shared memory, repeat | 1 | 29.48 | 29.50 | 600/600 | 43.1 ms |

The detector received and processed 414 inputs with the original transport. With shared memory it received and processed all 600 in each run. Each one-subframe run returned 447 verified stop-sign results and 153 empty results, including seven empty results as the sign left the image. Peak error normal to the sign was 1.56 mm or less. The camera targeted a 33.33 ms period. On the repeat, acquisition intervals reached 86.4 ms and ROS publication intervals reached 108.2 ms.

### Moving-route verification on the RTX 4090, 25 November 2026

Two independent runs passed. In the repeat run the camera delivered 80 captures over a 19.76 s first-to-last span (4.00 Hz). The table counts a missing result when the verifier received no detector output for a published capture. An empty result confirms the detector processed that capture.

| Phase | Published | Stop-sign result | Empty result | Missing result |
| --- | ---: | ---: | ---: | ---: |
| Approach | 24 | 12 | 0 | 12 |
| Turn | 24 | 21 | 0 | 3 |
| Pass | 32 | 12 | 19 | 1 |
| Total | 80 | 45 | 19 | 16 |

The peak error normal to the sign face was **0.96 mm** across all 45 detections. Peak center errors were **16.74 mm** with the sign fully visible and **353.14 mm** with a clipped box. Median detector completion age was **32.2 ms**, maximum **50.6 ms**, and the longest interval of missing results spanned six successive captures. A separate ROS client looked up all 45 detection timestamps in tf2 and reproduced the recorded world coordinates to within 1 µm. The original stationary depth-transition test also passed.

## Workstation setup

Place this checkout beside `robot_deployment`, `robot_runtime`, `rgbd_camera`, `rgbd_object_detector`, and `visual_odometry`. [deployment.commit](deployment.commit) selects the deployment revision. Its committed `sources.json` supplies the component revisions and model identity. Run these commands from this checkout.

```bash
./setup/verify_sources.py
./setup/install_isaac.sh
./setup/check_isaac.sh
./setup/install_detector.sh
./setup/export_model.sh
./setup/build_engine.sh
```

The setup targets Ubuntu 24.04 x86-64 with Python 3.12, Git, wget, unzip, and an RTX 4090 with a working NVIDIA driver. Downloads, build outputs, model weights and engines live in the ignored `.local/` directory. Run the GPU steps in a host session with access to the GPU. The initial stock scene load needs access to NVIDIA's asset service. Kit also maintains its own user caches. Set `ISAAC_SIM_ROOT` to select an existing 6.2 installation for the checks and perception run.

The workstation uses a local RoboStack Jazzy environment, a source build of the selected ROS interfaces and detector, CUDA 13.2 and TensorRT 10.16.1.11 for x86-64. The engine builder verifies the ONNX hash and records the GPU, architecture, runtime versions and engine hash in `.local/models/coco.engine.json`. The upstream detector repository provides the COCO descriptor, exporter and model licensing notices. [NVIDIA 6.2 download](https://docs.isaacsim.omniverse.nvidia.com/6.2.0/installation/download.html) · [Compatibility Checker and Test Kit](https://docs.isaacsim.omniverse.nvidia.com/6.2.0/installation/install_workstation.html) · [Detector model profiles](../rgbd_object_detector/docs/model-profiles.md) · [Model notices](../rgbd_object_detector/NOTICE.md)

## Run the perception test

```bash
./perception/run.sh
```

The launcher prints a new directory under `.local/runs/` containing process logs, the overall verdict and frame-level evidence. It starts the existing detector, the Jazzy camera adapter and headless Isaac Sim. The ROS processes use local discovery and per-run topics. Isaac and ROS use separate Python environments and exchange each completed capture over a private Unix socket.

The renderer holds the sign at 2.0 m and 2.5 m for four captures each, at up to 4 Hz wall time. Kit renders RGB and distance to the image plane from one render product. The adapter publishes these as one `rgbd_camera_interfaces/Frame` with packed BGR8, little-endian 16-bit millimetres, zero for invalid depth, and matching rectified intrinsics. Both processes share the same Linux boot. A monotonic sample immediately before rendering starts the capture's age, and one fixed epoch offset maps the acquisition time to the ROS headers. A new renderer session creates a new capture generation. The detector runs with `use_sim_time=false` and its default 500 ms age limit.

Success requires verified COCO `stop sign` detections on consecutive source frames across a change in distance. For each accepted result the verifier matches the complete capture reference, depth identity, calibration, acquisition header and model/engine identities. It independently computes median depth in the detector's central ROI from that capture, checks that the sign face covers a majority of the ROI, and compares the reported optical Z to the original float depth and known plane within **0.01 m**. The evidence covers a synthetic surface on one host. Each report includes the frame metadata, source pixel hashes, detector scores, ages, measured depths, and a lossless source RGB image for each distance.

## Observed on the workstation, 25 November 2026

Isaac Sim 6.2.0 passed the Compatibility Checker and the headless Test Kit app on driver 595.99.02. The stock Simple Room composed 60 meshes and ran for ten Kit updates. Kit reported IOMMU enabled and the CPU governor set to powersave. The unattended launch uses the Isaac base application's startup-dialog setting and logs both warnings.

Two separate perception runs passed the consecutive-frame check with new capture generations. The first crossed from 2.0 to 2.5 m on frames 12–13. In the repeat run the adapter published 21 frames and received 11 detector results before reaching the acceptance condition. Sampling is best effort.

| Repeat run frame | Known face Z | Rendered median Z | Detector Z | COCO score | Age at completion |
| ---: | ---: | ---: | ---: | ---: | ---: |
| 20 | 2.000 m | 2.000 m | 2.000 m | 0.958 | 24.9 ms |
| 21 | 2.500 m | 2.500 m | 2.500 m | 0.967 | 34.5 ms |

Both runs used the locally built FP16 engine with FP32 fallback, SHA-256 `25237e981052135c185afb2b681f6ea3670ccbba298ef165f005efdfa04e2385`. A rebuild can produce a different engine hash. Each run checks its actual engine against the runtime manifest.
