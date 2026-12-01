# D455 odometry comparison

The desktop and Isaac ROS estimators produced different motions on identical simulated D455 inputs. On a 33.97 s forward drive their VIO increments usually agreed within millimetres. During a stationary ±60° pan sweep both reported metres of chassis travel. Keep the desktop backend and the motion screen as the driving baseline. The instrumented ROS backend is available for explicit trials. These measurements cover the workstation renderer and GPU. Physical-car accuracy requires a driving measurement. [Results and software identities](odometry-replay-results.json)

| Original D455 recording | Mode | Valid desktop / ROS increments | Jointly valid | Median / maximum planar disagreement | Peak false step on stationary chassis, desktop / ROS |
| --- | --- | ---: | ---: | ---: | ---: |
| Forward, 1,020 captures | VIO | 1,019 / 1,019 | 1,019 | 0.82 mm / 60.73 mm | — |
| Forward, 1,020 captures | VO | 1,019 / 746 | 746 | 0.84 mm / 16.64 mm | — |
| Stationary pan, 160 captures | VIO | 111 / 120 | 100 | 0.148 m / 6.967 m | 1.149 m / 7.023 m |
| Stationary pan, 160 captures | VO | 159 / 75 | 75 | 0.086 m / 9.375 m | 9.373 m / 5.074 m |
| Variable S, 1,920 captures | VIO | 1,919 / 1,919 | 1,919 | 0.90 mm / 48.20 mm | — |

The follow-up investigation sampled the renderer's optical poses at each exposure, repeated the stationary sweep with controlled scene texture, and traced both eyes of the forward VO replay through the ROS estimator. Using the supported same-host DDS profile on the publisher and the estimator recovered all 1,019 forward VO intervals. The 746 above records the original replay configuration. [Stationary and delivery investigations](odometry-investigations.md)

The stationary chassis remained at the same simulated pose for all 5.3 s. Its VIO displacement from the beginning of a continuous valid segment reached 4.64 m on desktop and 11.24 m on ROS. The desktop adapter labeled 24 captures `tracking_lost` under its pose and feature checks. It used 25 captures to establish a pose anchor. Of the 40 instrumented ROS captures without usable increments, 17 timed out, 11 reported upstream tracking failure, eight returned the health reason `fresh_upstream_success_unqualified`, and four established a pose anchor. On the forward VO run, the ROS consumer recorded 160 timeouts, 87 anchors, 12 pose gaps, and 15 returns with that health reason. A timeout measures availability to the consumer at its 400 ms deadline. Native tracking failure is observable separately on the instrumented callback.

### Gravity and tracking loss

The original forward drive logged a −5.55 cm chassis increment at capture 317. Replaying its original pixels and housing IMU through desktop cuVSLAM 17.0.1 produced its first gravity vector at capture 292, followed by −2.38 cm at capture 293 against +3.33 cm true travel. Isaac ROS 4.6 with cuVSLAM 15.0.0 returned an empty native gravity optional throughout the same original run. Gravity also stayed unavailable throughout its 1,920-capture original variable-S run. The ROS success flag alone would have missed both distinctions.

For a controlled loss, we replaced both forward-drive images by black frames at captures 431–480. All original IMU samples, commands, calibration and within-drive exposure times were retained. The desktop rejected 50 image increments, while its native gravity origin stayed at capture 307 throughout that loss of usable motion. The instrumented ROS callback reported 25 genuine failures in that window. With subscribers present before the first capture, the standard visualization marker and the instrumented native gravity field both first appeared on capture 693, and all 328 positive marker stamps matched all 328 positive native stamps. An independent instrumented run on the same input acquired at 656. Three unmodified stock-wrapper repeats with a subscriber from startup emitted no gravity marker on that input. A missing marker alone cannot distinguish an empty native optional, unobserved output or a disconnected subscriber.

A second controlled trial replayed the forward recording twice in one estimator process, with a 2 s gap between the last and first exposure. Captures 431–480, 1001–1020 and 1451–1500 had black images in both eyes. The second cycle repeats the complete original IMU preroll and shifts sensor timestamps by one constant. Both implementations processed the same 2,040 captures and 13,986 IMU samples, and both reported two distinct native gravity origins. The desktop reported gravity at captures 292 and 1313. Its following increments were −1.14 cm and −9.12 cm against +3.33 cm truth. ROS reported gravity at captures 646 and 1912, and +3.34 cm and +3.36 cm on the following captures. The 1,920-capture variable-S experiment with two occlusions produced 50 instrumented ROS tracking failures and no available gravity in any epoch. A reacquired pose does not establish a new gravity origin.

On the older motion-screen fixtures, the signed native increments of −3.93 cm and +4.09 cm followed the first gravity observation. Capture 163 of the backward fixture and capture 263 of the forward fixture both triggered `gravity_g_plus_1`. With fresh cone and gyro evidence, the screen replaced the increment in both cases. Removing fresh cones stopped the car. Withholding gravity telemetry let the +4.09 cm native increment pass, while the ordinary consistency check independently rejected −3.93 cm. Those drives lack archived stereo pairs. [Portable signed handoff tests](../autonomy/test_capture_gravity_replay.py)

On the newly measured desktop and ROS handoffs, replaying the recorded command/gyro/cone evidence selected a cone-and-gyro replacement on g+1. Removing fresh cone support stopped the controller at those captures. In continuous two-cycle screen replay, unsupported prolonged loss latched `manual_restart_required` through both second handoffs. In separately reanchored 20-capture windows the desktop bridged capture 1314, and ROS stopped at capture 1913 with or without gravity evidence. Both rejected the g+1 native increment. [Two-cycle screen controls](../.local/runs/odometry-comparison-20261201/screen-repeated-epochs.json) [Screen controls on measured handoffs](../.local/runs/odometry-comparison-20261201/screen-native-gravity.json)

### Inputs and reproduction

The harness validates the original lossless left/right mono8 images, source generation, sequence, increasing exposure and IMU times, calibration, and command-derived pan transforms. For ROS it rebases sensor time onto the workstation monotonic clock by one constant per session and preserves the paired ROS header stamps. Both backends use the same 140-row hood exclusion at 640 × 480. The ROS rig body is fixed at the left optical origin with forward-left-up axes. Each exposure's camera-to-chassis transform is applied before differencing poses. Missing or unqualified outputs break displacement integration. The cone policy and simulated ground truth supply no estimator input. Full per-exposure reports remain with the local recordings. [Replay harness](../autonomy/compare_odometry_replay.py) · [Workstation outputs](../.local/runs/odometry-comparison-20261201)

From the simulator checkout, replay the original forward recording using the installed workstation packages. Use a new output filename or directory per run. The ROS process requires its prepared prefix and the simulator's existing SciPy installation.

```bash
recording=.local/runs/autonomy-20261128T160028Z-b1cwbss6
out=$(mktemp -d)
source autonomy/odometry-env.sh
.local/export-tools/venv/bin/python autonomy/compare_odometry_replay.py desktop "$recording" "$out/desktop.json"

ROS_DOMAIN_ID=147 ../rgbd_camera/tools/with_local_frames.sh ./setup/with-detector.sh bash -c '
  source .local/odometry/ros/setup.bash
  export PYTHONPATH="$PYTHONPATH:$PWD/.local/export-tools/venv/lib/python3.12/site-packages"
  exec python autonomy/compare_odometry_replay.py ros "$1" "$2" --prefix .local/odometry/ros
' bash "$recording" "$out/ros.json"

.local/export-tools/venv/bin/python autonomy/compare_odometry_replay.py compare \
  "$out/desktop.json" "$out/ros.json" "$out/paired.json"
```

Select `--estimator-mode vo` on both replay commands for stereo-only operation. Add `--occlude 431 480` to both commands to reproduce the controlled loss. The stationary recording is `autonomy-20261201T030429Z-97k4fy38`. The two-cycle comparison adds `--repeat-after-gap --occlude 431 480 --occlude 1001 1020 --occlude 1451 1500` to the forward replay. The stationary drive was captured with the baseline simulator at `b2ff584` and pinned components, using `--initial-y-m 30 --pan-rule preview --course bend --cone-layout authored --camera-model d455 --odometry vio --fps 30 --frames 160 --plant limited --record-stereo`. The drive scorer flagged course progress and tracking, as expected for this stationary off-course experiment.
