# D455 stationary motion and forward VO delivery

These workstation experiments investigate two results from the [paired D455 replay](odometry-replay.md). The stationary trial tests chassis displacement while a camera mounted on a servo rotates. The forward trial follows each stereo pair through the ROS graph to find where valid motion was lost. Estimator inputs come from the recorded sensors. Simulator poses serve as an independent scoring reference.

## What the camera and odometry repositories provide

A camera provider turns a device session into calibrated, timestamped stereo images, capture identities, camera status and aligned IMU samples. On the car, `rgbd_camera` implements the OAK-D and RealSense providers. On the workstation, Isaac Sim renders the eyes and generates the housing IMU from the selected camera model. [Physical providers](../../rgbd_camera/rgbd_camera/src/providers.cpp) · [Isaac camera models](../models/cameras/README.md)

An odometry backend consumes those measurements and estimates motion. `visual_odometry` maintains the integration code, configuration, capture and tracking checks, and output interface for NVIDIA's Isaac ROS visual SLAM wrapper. It also maintains the desktop cuVSLAM binding adapter used as the Isaac reference. NVIDIA supplies the native estimator in each case. VO uses stereo, VIO adds the IMU, and `off` skips estimation. The deployment repository selects supported physical camera settings and mounting calibration. For example, the ROS launch uses `camera_backend` to select raw OAK or rectified RealSense stereo input. Isaac's `--odometry-backend` selects the implementation that estimates motion. [Odometry interface](../../visual_odometry/docs/interface.md) · [ROS launch configuration](../../visual_odometry/visual_odometry/launch/odometry.launch.py) · [Physical deployment presets](../../robot_deployment/config/cameras.json)

| Camera | Physical robot | Isaac Sim |
|---|---|---|
| RealSense D455 | Live common ROS VO/VIO path. Physical stationary VIO workload trials. | Calibrated model. First camera compared on identical source data with both the desktop and ROS implementations. |
| OAK-D | Live common ROS VO/VIO path. Physical stationary VIO workload trials. OAK-specific stereo and exposure settings. | Two calibrated OAK-D Pro variants with recorded desktop VIO bend results. |
| ZED 2i | Physical SDK recordings and workstation replay exist. A live ZED provider for the common deployment is planned. | Calibrated ZED model with a recorded desktop VIO bend result. |

Physical workload trials establish that the software ran with each tested sensor. The model trials measure simulated motion. [Physical test conditions](../../robot_deployment/docs/evidence/2026-11-15-vio-release-qualification/README.md) · [ZED characterization](../models/cameras/zed-2i/characterization.json) · [Camera provider roadmap](../../rgbd_camera/docs/adapter-qualification.md)

## Stationary chassis, swept and locked mount

The archived chassis stayed at world position (0, 30) m for 160 exposures at 30 Hz, with zero yaw. The original authored floor ends at y = 22 m, and the aggregate used for visual texture ends at y = 10 m. The camera therefore looked mostly into empty space. Both estimators excluded the lower 140 rows of each 640 × 480 eye. [Course floor](../scenarios/blue_cone_track.usda) · [Aggregate and render loop](../autonomy/render_drive.py)

We sampled the left optical camera prim from the saved USD stage at each exposure. Its origin agreed with the command-derived camera mount within 0.31 nm and its rotation within 0.00000024°. Passing those USD poses through the actual desktop and ROS camera-to-chassis conversions yielded 159 consecutive chassis increments in each, with a maximum false planar step below 1 nm. This exercises the frame direction, rotating lever arm, and timing of both exposure transforms.

| Off-course stationary VIO replay | Valid increments out of 159 | Largest false chassis step | Largest displacement from a continuous segment's start |
|---|---:|---:|---:|
| Desktop, ±60° sweep | 111 | 1.149 m | 4.64 m |
| ROS, ±60° sweep | 120 | 7.023 m | 11.24 m |
| Desktop, pan locked at 0° | 159 | 0.010 m | 0.020 m |
| ROS, pan locked at 0° | 159 | 1.983 m | 3.895 m |

The locked control used the same scene, pose, calibration, exposure cadence and IMU profile. The housing IMU correctly tracks a stationary camera in the locked render. The original sweep first moved at capture 17. Desktop first exceeded a 1 cm step there and 10 cm at capture 18. ROS exceeded 10 cm at capture 2 and 1 m at capture 3, while both chassis and camera were still. A valid tracking result on this view could carry a large pose error.

A separate replay retained the 6-DoF camera poses before converting them to chassis motion. At captures 2 and 3, ROS estimated camera translations of 0.158 m and 4.072 m against zero true translation. From capture 16 to 17, the simulated optical centre translated 3.17 mm and rotated 2.5°. Desktop's camera translation error on that interval was 93.4 mm, and ROS's was 1.403 m. The error is already present in the estimated camera pose. [Per-exposure pose and transform evidence](odometry-sweep-investigation.json)

The independent image check detected corners and tested left-to-right matches with a reverse check, vertical consistency and minimum disparity, all inside the retained crop. For the original sweep, 127 of 160 captures yielded zero matches with at least four pixels of disparity. The locked run had zero such matches on every capture. The first 160 exposures of the forward drive had a median of 213 per capture, with a minimum of 156. These counts describe image content using OpenCV 4.10, independent of either native tracker. [Image measurements](odometry-stereo-support.json) · [Feature counter and thresholds](../autonomy/inspect_stereo_support.py)

![Recorded left-eye images at capture 17 in the original scene, with a plain floor, and with aggregate on the same floor. The orange line marks the bottom of the retained image.](odometry-sweep-scenes.png)

All three images show the first moving exposure at the same camera pose. The estimators used the area above the orange line.

We rendered the original command sequence three more times. The chassis and camera trajectories, 1,260 IMU readings, all 160 exposure timestamps and calibration matched in all three. The middle condition added a plain floor under the parked vehicle. The final condition added the course's small aggregate stones to that same floor. Each backend received identical stereo bytes within a condition. Rendering the original scene again changed pixel intensities by a mean of 0.37 on the 0–255 scale. Absolute failure magnitudes varied between runs.

| Re-rendered ±60° sweep | Valid increments, desktop / ROS | Maximum false step, desktop / ROS |
|---|---:|---:|
| Original scene | 109 / 121 | 4.354 m / 12.828 m |
| Added plain floor | 145 / 159 | 0.813 m / 43.928 m |
| Same floor with aggregate | 159 / 159 | 1.54 mm / 0.89 mm |

The plain floor let ROS report motion throughout the sweep, including a 43.9 m false step. With visible aggregate both implementations stayed within 5 mm of their initial chassis position over the full sweep. This comparison isolates the effect of usable scene texture for this trajectory. Both implementations can report tracking success in a view that gives too little stereo evidence to estimate translation reliably. [Three-scene results, identities and input hashes](odometry-sweep-texture.json) · [Render controls](../autonomy/render_sweep_texture_ablation.py)

## Forward drive, stereo-only ROS delivery

The archived replay produced 746 valid increments from 1,020 stereo acquisitions. Its recorded invocation applied the same-host large-frame DDS profile to the estimator and omitted that setup for the publisher. The historical report did not save the publisher’s inherited DDS environment. The normal Isaac launcher applies the large-frame profile to both. Each mono image is 307,200 bytes, and the camera sends both eyes consecutively for the same exposure. [Camera publisher](../autonomy/imu_publisher.py) · [Normal launcher](../autonomy/run.py) · [Same-host transport profile](../../rgbd_camera/tools/fastdds_local_frames.xml)

The first exposure timed out. Capture 2 anchored a pose and capture 3 supplied the first increment. Captures 15 and 16 then timed out, 17 established a new anchor and 18 resumed consecutive motion. The 159 timeouts after startup form 103 gaps. Every gap length matches the acquisition-time jump logged by the native wrapper at the next processed frame. All 87 anchor-only outputs followed a timeout. Twelve further acquisitions reported an association gap and 15 returned the health reason `fresh_upstream_success_unqualified`. The original recording retained no per-eye callback trace, so it cannot identify the missing eye for each historical timeout.

On a fresh trace, all 2,040 source images were handed to the publisher and all 1,020 capture identities arrived. With the publisher explicitly set to its default transport and the estimator on the large-frame profile, the wrapper received 960 left images and 1,020 right images. All 960 complete pairs synchronized and produced successful native poses and capture-associated estimates. Each of the 60 missing left images corresponded to a timeout without any native pair. For the 960 successful pairs the adapter published within 48.3 ms of acquisition, against a 400 ms consumer deadline. Five additional estimate messages were published by the deadline, but by the time the consumer checked them the public health state had advanced to a later association epoch. In the first such sequence, capture 2 lost its left image, 3 and 4 had older association epochs, 5 lost its left image, 6 anchored and 7 resumed motion. The gaps, epoch checks and reanchoring reduced usable chassis increments to 912. The loss rate varied on repeated runs, and even hashing an eye's pixels between writes changed it. For the final comparisons we hashed the images after publishing both eyes.

With the large-frame profile on both processes, the wrapper received all 1,020 pairs, tracking succeeded on all of them and the consumer obtained all 1,019 possible increments. The ordinary installed wrapper reproduced the same result with tracing disabled. Against the desktop replay, median planar disagreement was 0.83 mm and the maximum was 15.93 mm over those 1,019 intervals. The original VO availability result describes loss in the replay transport and the resulting consumer behavior. It is unsuitable as a measure of native feature-tracking performance on this drive.

A shorter control isolated the size of the publisher's shared-memory segment. Both trials forced shared-memory transport, kept the same 65,500-byte message limit and estimator configuration, and used the same first 160 acquisitions. A 512 KiB segment yielded 141 of 159 increments and ten timeouts. A 128 MiB segment yielded all 159. These two operating points establish sensitivity to sender buffer size for this stereo workload. [Delivery evidence, timings and configuration](odometry-vo-delivery-investigation.json) · [Transport trials](../autonomy/run_vo_delivery_trials.sh)

## Reproducing the controls

From the configured simulator checkout, use the baseline recordings under `.local/runs`. The sweep is `autonomy-20261201T030429Z-97k4fy38`, the locked control is `autonomy-20261201T053425Z-7yapvit5`, and the forward drive is `autonomy-20261128T160028Z-b1cwbss6`.

- To record another locked control, copy the sweep's `policy_parameters.toml` and set `[pan].search_cycles` to zero. Set `CONE_POLICY_PARAMETERS` to that copy, run the original stationary recording command with `--pan-rule fixed`, and verify the chassis pose across the resulting frame log. The parked off-course fixture intentionally misses the driving progress gate. [Original recording command](odometry-replay.md)
- To repeat the pose substitution, use the `analyze` command of the sweep diagnostic with the two run directories and their replay reports. Add `--probes` to include the 6-DoF samples collected by its `capture` command. The CPU analysis requires NumPy, SciPy and OpenUSD. [Pose diagnostic](../autonomy/investigate_stationary_sweep.py)
- To render the three scene controls, run `.local/isaac-sim-6.2.0/python.sh autonomy/render_sweep_texture_ablation.py ORIGINAL NEW_DIRECTORY ARM` once per arm, using `original`, `floor` or `floor-stones`. Replay each directory with both estimators in VIO mode. For the forward control, run the paired replay in VO mode with the documented same-host environment. [Replay commands](odometry-replay.md)

For the forward delivery measurements, set `build` to the preserved `--work` directory from the workstation installer for the selected ROS prefix. The probe recompiles one translation unit with that build's flags and exposes it through a separate component prefix. The example uses five unused, localhost-only ROS domains. The scorer reads the original report and its adjacent `.json.ros/launch.log`, joins new observations by exposure, and checks each published eye's SHA-256 against the archived pixels. [Probe builder](../autonomy/prepare_vo_delivery_probe.py) · [Scorer](../autonomy/score_vo_delivery.py)

```bash
recording=.local/runs/autonomy-20261128T160028Z-b1cwbss6
archive=.local/runs/odometry-comparison-20261201/vo-ros-forward.json
selected=$PWD/.local/odometry/ros
build=/tmp/d455-odometry-selected-build-r2
out=$(mktemp -d "$PWD/.local/runs/vo-delivery-XXXXXXXX")
probe=$out/probe

(source "$selected/setup.bash" && python autonomy/prepare_vo_delivery_probe.py "$build" "$selected" "$probe")
bash autonomy/run_vo_delivery_trials.sh "$recording" "$selected" "$probe" "$out" full 184
bash autonomy/run_vo_delivery_trials.sh "$recording" "$selected" "$probe" "$out" segments 187
.local/export-tools/venv/bin/python autonomy/score_vo_delivery.py "$recording" "$archive" "$out/score.json" "$out"
```
