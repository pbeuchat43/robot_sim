# Driving between cones with a panning stereo camera

**An exposure-by-exposure tutorial for the Isaac Sim Slash policy** · Policy revision `c325c90`, checked 3 December 2026. [Simulator policy pin](../cone_policy.commit) · [Classroom verification](verification.md#classroom-policy-checks)

At the start of the example drive, the camera sees four blue cone surfaces on one side. Their positions already make sense in metres. The car still sends zero speed. It needs a reference for its own motion and fresh, repeated observations before it will trust an unlabelled row. Later in the same run the planner drives on remembered cones, uses cone matches and the gyro to bridge a brief interruption in native odometry, and changes to gates between two rows. This tutorial follows the information that permits each of those decisions.

[Open the frame-by-frame run player](policy-tutorial-assets/run-preview.html) · [Watch the whole annotated film](policy-tutorial-assets/run-preview.mp4)

![Two sensor branches converge on a local path, followed by speed, road-wheel steering and camera pan.](policy-tutorial-assets/overview.png)

## How to read the tutorial

1. Start with the film. Pause on a capture and compare the cone boxes on the left with the measured geometry and cone estimates on the right.
2. Follow one numbered capture through the tutorial. **Capture 960** is used repeatedly, from its RGB box to its signed wheel command.
3. Return to the player when a rule looks surprising. In older figures and recordings, “track” means a cone estimate, “track ID” is its local cone ID, and “hits” counts the observations associated with it. The replay tools translate those names when reading an old run. Compare a current detection, a cone estimate predicted from an earlier capture, a gate, a wheel pursuit target and a camera preview target. They can all occupy different positions in the same image or overhead view.

For local playback, keep the Markdown and its adjacent `policy-tutorial-assets` folder together. Open each linked HTML player in a browser. If a repository viewer shows its source, open the downloaded copy or play the linked MP4. The figures are bundled with the tutorial. Links to raw `.local` recordings and the sibling detector checkout refer to this workstation.

The Isaac adapter synchronizes two sensor pipelines and passes each matched capture to the shared Python policy. One locates cone surfaces using RGB and aligned depth. The other estimates vehicle motion using stereo images and inertial measurements. Inside `PolicySession.step()`, the motion screen selects the chassis increment, `Policy.step()` updates the cone map and computes wheel targets, and the final interlocks decide which command the adapter sends. [Policy session](../../cone_policy/src/cone_policy/session.py) · [Isaac capture loop](../autonomy/drive.py) · [Planner entry point](../../cone_policy/src/cone_policy/policy.py#L856) · [Simulator runner](../autonomy/run.py)

**The worked configuration** uses the D455 profile, 30 captures/s, blue-cone RGB-D detection, stereo-inertial odometry with the current motion screen, a 1 m/s fixed-speed request, a limited bicycle plant and `--pan-rule preview`. The example starts at station 28 m on `variable-s-regular` with deliberate cone gaps, `--offset-mode fixed` (0.6 m) and zero imposed actuation delay. The optional reposition supervisor is illustrated with a separate simulator recording. The archived film predates the shared search and shows preview returning toward center on path loss.

Today’s bare launcher also uses the D455, screened VIO, 30 Hz, a 1 m/s cruise ceiling and the limited plant. It uses pursuit-preview pan, remembered half-width and the updated camera mount. Automatic pickup recovery and bounded path continuation are disabled. A manual restart forgets the learned width, including on the same course. The current controller searches in all five pan modes, including fixed-forward, after 0.50 s without a fresh supported path. This document describes vehicle-level targets issued by the simulator controller. Electrical motor, steering and servo commands for a physical car require a vehicle adapter. [Autonomous launcher baseline](../README.md#autonomous-launcher-baseline)

| Read in pipeline order | Question to ask |
|---|---|
| [Find or change a parameter](#parameters) | Which setting controls this decision, and what value did this run use? |
| [Receive and identify the inputs](#capture) | Do the pixels, depth and result belong to the same acquisition? |
| [Convert images into cone observations](#perception) | Which measurements have plausible depth and height? |
| [Estimate and screen motion](#ego-motion) | How did the chassis move, and can that motion safely move remembered cones? |
| [Estimate cone positions, plan and steer](#planning) | Is there a supported two-sided corridor or an offset path along one row? |
| [Aim the next exposure](#gaze) | Where should the camera look independently of the wheels? |
| [Handle a stop and reposition](#restart) | Is the car grounded and still with a newly supported path? |
| [Send and apply commands](#output) | Which requested target actually goes out, and when can it take effect? |
| [Trace one exposure and reproduce](#trace) | Which logged numbers verify the chain end to end? |

Here **VO** means visual odometry, **VIO** means visual–inertial odometry and **IMU** means inertial measurement unit. **RGB-D** means a color image paired with aligned depth.

**Conventions.** Distances are metres, time intervals seconds, speeds m/s and angles radians unless labelled °. The chassis frame `B` has $+x$ forward, $+y$ left and $+z$ up. Its origin is the axle midpoint. For wheelbase $L=0.320$, the rear axle is $(-0.160,0)$ in this frame. Optical axes are right, down and forward. $T_{A\leftarrow B}$ transforms column coordinates from $B$ to $A$. $\operatorname{clip}(x,l,h)=\min(h,\max(l,x))$. An **observation** is a surface position measured in one capture. A **cone estimate** combines observations of one cone across exposures. Its local `cone_id` stays with that estimate until it expires or the planner resets. A **gate** is an opening proposed between two cone estimates. A **path** is an ordered polyline. An **increment** describes the new base in the previous base frame.

<a id="parameters"></a>

## Find and change the policy parameters

All startup tuning for the current cone-driving policy lives in one [commented TOML parameter file](../../cone_policy/src/cone_policy/policy_parameters.toml). Each section below links to the full list of settings for that stage, including gains, units, and the defaults used in the equations. The shared vehicle dimensions feed the planner, odometry prior and plant. Separate controls serve different purposes even when their default values happen to be equal.

| Parameter group | Decision it controls | Examples with the shipped defaults |
|---|---|---|
| [modes](../../cone_policy/src/cone_policy/policy_parameters.toml#L7) | Choose sensor, motion, pan, speed and restart modes | D455, 30 Hz, screened VIO, 1 m/s cruise ceiling, remembered half-width and pursuit-preview pan. The film uses preview and a fixed offset. |
| [vehicle](../../cone_policy/src/cone_policy/policy_parameters.toml#L20) | Relate the chassis, wheel commands and limited plant | 0.320 m wheelbase, 0.145 m body half-width, 0.0425 m cone flange radius, 3.0 m/s² braking. |
| [capture](../../cone_policy/src/cone_policy/policy_parameters.toml#L35) | Schedule and receive the matched result | Four cached identities, 10 ms result polling. The acquisition-relative wait uses the detector’s age budget. |
| [detector](../../cone_policy/src/cone_policy/policy_parameters.toml#L44) | Turn boxes and optical depth into measurements | Score ≥0.50, class-wise IoU cutoff 0.50, central 50% ROI in each dimension, 500 ms maximum age. |
| [observation](../../cone_policy/src/cone_policy/policy_parameters.toml#L57) | Admit cone surface observations and veto floor returns | Accept blue, forward points between −0.025 and +0.14 m in height. A near-floor box needs its own depth test. |
| [odometry](../../cone_policy/src/cone_policy/policy_parameters.toml#L112) | Accept a native stereo pose and anchor | At least eight left-eye features and eight right-eye features at initialization. Mask the lower 140 rows at 480 px height. |
| [motion](../../cone_policy/src/cone_policy/policy_parameters.toml#L119) | Screen motion, bridge a bad interval and regain native VIO | Three separated cone pairs minimum, 12 mm translation correction limit, up to four bridge steps, two native confirmations. |
| [cone_estimation](../../cone_policy/src/cone_policy/policy_parameters.toml#L222) | Associate, update and retire cone estimates | 0.30 m distance gate plus a squared Mahalanobis gate of 9.21034. Unseen lifetimes are 0.45 s and 3.2 s. |
| [gates](../../cone_policy/src/cone_policy/policy_parameters.toml#L262) | Build and score Delaunay passages | 0.62 m minimum opening, 1.20 m nominal width prior, 4 m search horizon. Includes divider checks and each path cost. |
| [row_evidence](../../cone_policy/src/cone_policy/policy_parameters.toml#L308) | Confirm both boundaries and learn width | 0.36 s freshness, 0.25 m width-jump check, 0.40 s width smoothing time. |
| [boundary](../../cone_policy/src/cone_policy/policy_parameters.toml#L324) | Fit one row and choose the side and offset | 0.60 m fixed offset, 1.8 m maximum chain gap, five-point local fit. The same offset is the fallback before a width measurement. |
| [continuation](../../cone_policy/src/cone_policy/policy_parameters.toml#L368) | Optionally reuse the previous path when its original landmarks still agree | Disabled. The experiment allowed up to 2 s and capped requests at 0.40 m/s. [Measured outcomes](path-continuation-study/README.md) |
| [pursuit](../../cone_policy/src/cone_policy/policy_parameters.toml#L376) | Turn the path into a wheel angle | Preferred radius of 1.0 m fixed or 0.75–1.60 m adaptive, clipped to a credible endpoint when necessary. Wheel limit ±0.45 rad. |
| [footprint](../../cone_policy/src/cone_policy/policy_parameters.toml#L384) | Check the body over the commanded stopping arc | 0.0125 m centerline clearance margin and sweep samples at 0.06, 0.015 and 0.003 m. |
| [speed](../../cone_policy/src/cone_policy/policy_parameters.toml#L391) | Limit the adaptive speed request | 1.0 m/s² lateral acceleration, 1.6 m/s² horizon braking, 1.5 m/s² acceleration allowance. |
| [pan](../../cone_policy/src/cone_policy/policy_parameters.toml#L74) | Aim the camera and estimate the unmeasured shaft angle | 2.0 m path preview, 0.25 m² curvature gain for pursuit-preview, two left–right search cycles, ±60° travel and a 115 RPM shaft model. |
| [ground](../../cone_policy/src/cone_policy/policy_parameters.toml#L162) | Fit the visible floor for reposition recovery | 15 × 10 candidate grid, 32 mm grounded height tolerance, 7° maximum tilt. |
| [recovery](../../cone_policy/src/cone_policy/policy_parameters.toml#L183) | Recognize handling, confirm a stable path and ramp speed | 8 mm return-to-height band, 0.23 s confirmation, 0.20 m/s restart followed by a 0.8 m/s² ramp. |

For example, change `boundary.fixed_offset_m` to drive 0.65 m beside a lone row while leaving `gates.nominal_width_m` at 1.20 m. In `remembered` mode that 0.65 m applies until the car establishes a two-sided width. Increasing `pan.preview_distance_m` moves the preview point used by `preview` and `hybrid` farther along the path. For `pursuit-preview`, set `pan.pursuit_preview_radius_m` to select a camera radius in metres from the rear axle. The default requests 1.0 m independently of steering. Zero follows the current wheel target, including adaptive lookahead.

Edit the TOML before startup or use a separate complete copy for a trial. This example runs from the `robot_sim` directory.

```bash
cp .local/policy/cone_policy/policy_parameters.toml /tmp/my-cone-policy.toml
# Edit /tmp/my-cone-policy.toml, then start the run.
CONE_POLICY_PARAMETERS=/tmp/my-cone-policy.toml python3 autonomy/run.py \
  --camera-model d455 --odometry vio --plant limited --pan-rule preview
```

Explicit runner flags take precedence over the corresponding mode defaults. For example, `--no-adaptive` selects fixed cruise for that run even if the profile enables adaptive speed. A running process keeps the values it loaded. Each new run saves its exact `policy_parameters.toml`, its SHA-256 in `setup.json`, and the command-line settings. The simulator’s post-run verifier uses those recorded values when reconstructing the commands. To reproduce a drive made before snapshots, use its historical revision and profile. The profile immediately before the launcher-default change is available as [pre-study-defaults.toml](../autonomy/profiles/pre-study-defaults.toml). [Profile loader](../../cone_policy/src/cone_policy/policy_parameters.py) · [Runner and detector launch](../autonomy/run.py)

Camera intrinsics, factory extrinsics, IMU sampling/noise calibration and trained detector weights still come from their selected device/model profiles. Numeric tolerances for matrix identities, unit conversions and protocol definitions remain beside their equations. Course layouts, injected faults and the evaluator’s surveyed clearances describe the experiment. [Camera profiles](../models/cameras/rigs.json) · [IMU profile](../autonomy/imu_profile.json) · [Cone model descriptor](../../rgbd_object_detector/models/cones.json)

## Watch a whole drive, one decision at a time

Open the frame player, press **Play**, and watch the car build a path beside the left row before two physical rows return. The slider and **Previous frame / Next frame** move by exactly one of the 1,920 original captures. The event selector jumps to the exposure that produced the decision. Turn off **Include annotation holds** to follow the 30 Hz drive clock. The standalone H.264 film includes the holds and plays in a standard video player. [Frame-by-frame player](policy-tutorial-assets/run-preview.html) · [Annotated MP4](policy-tutorial-assets/run-preview.mp4)

[![Preview frame 718 showing the RGB image, its recorded cone boxes, the chosen gates, the pursuit target and the issued commands](policy-tutorial-assets/run-preview-poster.jpg)](policy-tutorial-assets/run-preview.html)

**Read the two panels together.** Gold boxes mark detections that yielded usable observations. The right panel is a map in the vehicle frame, with forward to the right and vehicle-left up. Blue dots are cone estimates updated on this exposure. Open circles are remembered cone estimates. Numbers identify cone estimates used in the chosen chain or gates. The green line is the planned path, the ochre diamond the steering target and the thin amber ray on the car the estimated camera direction. The lower map uses surveyed cone positions and simulator vehicle poses solely to locate the car for the viewer.

| Capture | Simulation time | What to inspect |
|---:|---:|---|
| 1 → 3 | 0.000 → 0.067 s | Four usable cones are visible immediately. Native VIO establishes its first reference. At capture 3 four confirmed cone estimates support a 0.60 m offset from the left row and the first 1.00 m/s drive request. |
| 58 | 1.900 s | The estimate for cone ID 3 has 42 observations, has gone 0.50 s unseen, and still participates in the left-boundary fit. |
| 262 → 264 | 8.700 → 8.767 s | Native gravity first appeared at 261. Five unambiguous cone pairs support the gyro bridge at 262. The bridge also covers 263 while native motion is being confirmed. At 264 the policy uses native VIO again. |
| 640 | 21.300 s | The camera points 12.07° left while the requested steering is 3.90° left. The film’s 2 m camera preview and 1 m wheel pursuit use different lookaheads. |
| 718 | 23.900 s | The evaluator independently identifies the first return to physical cross-row gates. Five gates support the path. |
| 960 | 31.967 s | Eight selected gates. Fresh width evidence is 1.30 m and remembered width is 1.32 m. This drive uses the fixed single-row offset setting. |
| 1715 | 57.133 s | The rear axle crosses the evaluator’s 85.25 m finish threshold. The policy still sees a corridor and continues to drive. |
| 1796 → 1920 | 59.833 → 63.967 s | Two usable cones remain at 1796, with insufficient forward corridor. The policy commands zero while the limited plant is still traveling at 1.00 m/s. The archived preview rule returned the camera toward center during braking and the stationary tail. |

The recorded run starts at station 28 m on the regular variable-width S course, with missing cones, D455, screened VIO, fixed cruise and preview pan. All 1,920 detector responses were fresh. The route verifier measured a minimum swept body-to-cone-flange clearance of 0.168 m. The film includes 64.0 s of simulated driving and nine editorial holds, giving 88.47 s of playback. All displayed paths, accepted boxes, cone estimates and commands come from the original log. The archive retained the three original RGB images at captures 1, 960 and 1920. For every other exposure, the film labels its RGB image as a fresh Isaac render of the recorded chassis pose and shaft angle. The decisions shown over those images are the original decisions. [Run settings](../.local/runs/autonomy-20261129T151450Z-dgykdlhz/setup.json) · [Independent route verification](../.local/runs/autonomy-20261129T151450Z-dgykdlhz/verification.json)

<a id="capture"></a>

## Receive one exposure and keep its clocks straight

The D455 configuration supplies RGB at 1280 × 720, depth aligned to that RGB grid, rectified mono left and right images at 640 × 480, and a batch of camera-housing IMU samples up to the stereo exposure. The first two streams supply cone positions. The mono pair and IMU estimate chassis motion. Isaac renders both stereo eyes and RGB/depth at the same simulated pose, with a render-completion fence and at least two RTX subframes at fixed simulation time. Pixel-to-pose checks caught a one-capture lag in an earlier renderer. The current runs use the corrected renderer. In generic-camera mode, the left mono image is grayscale converted from RGB and the right eye comes from its own payload. Calibrated cameras use two independent mono payloads. [Camera grids and decoding](../autonomy/camera_setup.py) · [Renderer](../autonomy/render_drive.py) · [Pixel alignment evidence](pan-capture-audit.json)

![Measured host-time lanes for initial capture 1 and steady-state capture 960 in the film.](policy-tutorial-assets/capture-timing.png)

Keep three times on the whiteboard. For capture $k$ at simulated rate $f$, the plant's capture time is $s_k=\mathrm{round}((k-1)10^9/f)$ ns. The stereo/IMU exposure clock in this renderer is $t_k=2\times10^9+s_k$ ns. The positive offset allows stationary IMU pre-roll. A separate **host monotonic acquisition time** $a_k$ is sampled immediately before the render capture call. RGB-D freshness uses host time $t_\mathrm{host}-a_k$. Its ROS header uses $a_k+(\mathrm{unix\_now}-\mathrm{monotonic\_now})$, with the offset sampled once at controller startup. The physical profile's published stereo/IMU messages preserve their native intervals through a fixed mapping into ROS time. A slow wall-clock render can stretch host ages while $s_{k+1}-s_k$ still represents 1/30 s. [Capture adapter](../perception/adapter.py) · [IMU/stereo publisher](../autonomy/imu_publisher.py) · [Capture clock](../autonomy/imu.py)

The capture adapter puts RGB, aligned depth and their metadata into one ROS `Frame` on `<namespace>/camera/frames`. The detector validates this pairing and publishes `CaptureDetections` on `<namespace>/detector/capture_detections`. Both controller endpoints use best-effort QoS with queue depth four. The controller waits up to 40 host seconds for detector endpoint discovery before the drive. Its result is matched by **(source ID, generation, stream ID, sequence)**. In simulation the paired RGB and depth share a grid, exposure/acquisition skew is zero, and unknown exposure midpoint/duration fields are zero. A rendered positive finite optical $Z\le65.535$ m becomes $\mathrm{round}(1000Z)$ in a little-endian uint16 array. Invalid or unrepresentable values become zero. Depth means forward distance along the optical axis. Euclidean distance from the sensor would give different lateral and vertical coordinates. [Input encoding](../perception/adapter.py)

| Input or scheduling event | Implemented consequence |
|---|---|
| Camera contract is valid | Schema 2, local boot clock, ordered acquisition/receipt, rectified BGR8 and 16UC1, identical RGB/depth intrinsics and sizes, same optical frame. Skew must equal depth acquisition minus RGB acquisition and fit the positive advertised tolerance (at most 50 ms). Headers must match acquisition plus the advertised offset. Image storage/stride, calibration ID, pinhole matrix, zero distortion, rectification and exposure metadata are validated. |
| Invalid capture or stale arrival | Detector rejects the frame or counts it stale. Future times, unsupported clock, changed source ID without restart, non-increasing acquisition or same-generation sequence, and unannounced calibration changes are rejected. Within a new generation the detector resets its pending state and supersedes old in-flight outputs. |
| Worker busy | One pending capture can be replaced with a newer one. Worker checks age at admission, before processing and before publication (default maximum 500 ms). It drops superseded epochs. An empty detection **result** can still be a valid fresh response. Terminal backend/engine errors move the worker to error status. |
| Controller receives results out of order | It keeps a bounded result cache (four identities), seeks the equality match for this capture, and waits up to $a_k+0.5$ s. It verifies the capture reference, timing, calibration, dimensions, header, camera backend, model/profile/engine hashes, and detection-to-depth-result index. A contract violation raises an error. Missing/expired results go through the final zero-command interlock. |
| Invalid simulator stream | Truncated data, a missing/nonconsecutive sequence, unexpected camera model or grid, changed generation/calibration during the drive, a non-increasing acquisition time, or invalid stereo baseline fail the drive. The calibrated profile checks RGB and both eye grids (intrinsics within 0.001 px), optical frame and baseline. This is a simulator session fault, distinct from a stop on a valid capture with weak cone evidence. |

Detector source age is $t_\text{detector completed}-a_k$. Worker preprocessing, inference and postprocessing times are consecutive differences of its timestamps. Callback time includes the controller's opportunity to service ROS. Final command age is sampled on the host again. On frame 960 the detector completed at **60.89 ms** and the last pre-send age check was **92.53 ms**. A detector result can be timely when published and expire before wheel commands go out. [Detector admission and worker](../../rgbd_object_detector/rgbd_object_detector/src/detector_node.cpp) · [Controller matching and send interlock](../autonomy/drive.py)

<a id="perception"></a>

## Detect boxes, estimate optical depth and project into the chassis

### Decode the RGB model

`BGR8 source → bilinear stretch to 640 × 640 → RGB / 255, planar NCHW → TensorRT → 8,400 candidates → threshold → class-wise overlap suppression → up to 20 boxes`

For source width $W$ and height $H$, the active cone profile stretches both axes independently. Each RGB input channel is $I_c(i,j)=\mathrm{bilinearResize}(\mathrm{RGB}_c)_{ij}/255$. The batch shape is $[1,3,640,640]$. The FP16-capable engine has FP32 I/O. Its $[1,6,8400]$ output gives $(u',v',w',h',p_\mathrm{yellow},p_\mathrm{blue})$ per candidate. The learned network is the pinned ONNX/TensorRT model, a component with this observable contract. Its training loss is outside the driving loop. [Cone model descriptor](../../rgbd_object_detector/models/cones.json) · [Preprocessing and decoder](../../rgbd_object_detector/rgbd_object_detector/src/core.cpp)

Choose $c=\arg\max_c p_c$ (first class wins ties). Keep scores at least 0.5 and positive box dimensions. Convert both corners back to the source grid,

$$
u_\pm=\operatorname{clip}\big((u'\pm w'/2)W/640,0,W\big),\quad
v_\pm=\operatorname{clip}\big((v'\pm h'/2)H/640,0,H\big).
$$

Discard collapsed boxes. Sort by descending score, breaking ties by original prediction index, and take the first 1,000. For two boxes let $I=\max(0,\min x_2-\max x_1)\,\max(0,\min y_2-\max y_1)$ and $\mathrm{IoU}=I/(A_1+A_2-I)$ (zero for a nonpositive union). Greedy suppression removes a lower-ranked box when an already retained box of the **same class** has IoU **greater than** 0.5. Exactly 0.5 survives. Retain the top 20 after suppression. A nonfinite network output or class probability outside $[0,1]$ is an inference fault. The shared decoder also supports letterboxed profiles, which undo the padding and uniform resize. The selected cone profile uses stretch.

![Two same-class box pairs show when their overlap suppresses a duplicate. A central depth window includes holes and one background return.](policy-tutorial-assets/decode-and-depth.png)

The first two panels use constructed detections with scores 0.94 and 0.77. In the first, the shared area is 12.8 square units and the union is 19.2. The lower-scoring box is removed. In the second both boxes survive. On the right, three missing values leave 22 valid pixels. The isolated 3.60 m background return leaves the median at 1.20 m.

### Assign one depth estimate to each box

![Two measured cones from opposite sides of the RGB image, with their chassis-frame geometry at capture 960. Gold boxes identify examples A and B.](policy-tutorial-assets/pixels-to-base.png)

Let $(u,v)$ be the center of the clipped source box and $(w,h)$ its width and height. Sample its central half-width and half-height **region**. It includes integer pixels from $\lceil u-w/4\rceil$ inclusive to $\lceil u+w/4\rceil$ exclusive, similarly for $v$, clipped to image bounds. A valid pixel has raw depth different from the invalid sentinel and $0.1\le Z\le5.0$ m. Within this region require $n_\mathrm{valid}\ge5$ and $n_\mathrm{valid}/n_\mathrm{ROI}\ge0.05$. Empty regions, too few depth pixels and too low a fraction have distinct invalid reasons. In all three cases the 2-D box can remain in the detector result. For a valid estimate,

$$
z=\operatorname{median}\{Z_i\},\qquad
\mathrm{MAD}_z=\operatorname{median}|Z_i-z|,\qquad
p_C=\begin{bmatrix}(u-c_x)z/f_x\\ (v-c_y)z/f_y\\ z\end{bmatrix}.
$$

MAD is published as a diagnostic. The policy consumes the box-center ray and median depth as a **surface point**. The current detector emits yellow and blue classes, and the observation adapter accepts `blue_cone` only. The downstream planner uses anonymous chassis positions and inferred row geometry. A color-independent detector remains a future change. [Depth estimator](../../rgbd_object_detector/rgbd_object_detector/src/core.cpp) · [Policy observation adapter](../autonomy/drive.py)

For exposure angle $q_k$ apply $[p_B,1]^\top=T_{B\leftarrow C}(q_k)[p_C,1]^\top$. Reject nonfinite results, $x_B\le0$, $z_B< -0.025$ m or $z_B>0.14$ m. At capture 960, example A uses $(u,v)=(892.33,266.66)$ px, optical $z=1.568$ m. The chassis point is $(1.448,-0.680,0.041)$ m. Example B uses $(312.58,284.43)$ px, $z=1.370$ m and gives $(1.299,+0.631,0.039)$ m. Right in the image becomes negative chassis $y$. The film's RGB intrinsics are $(f_x,f_y,c_x,c_y)=(647.142,646.392,646.102,367.341)$ px. Its stereo baseline is 0.0950513 m and the rectified left eye has $f_x=f_y=391.897$ px.

### Veto a patch of continuous floor

![Three schematic depth boxes contrast flat ground, a raised cone and a hole in depth. The ring tests whether the surrounding surface is floor-like.](policy-tutorial-assets/floor-veto.png)

Only for $z\le2$ m and $z_B\le0.025$ m, test the hypothesis “the floor outside the box continues throughout the box.” Coordinates below are fractions of box width and height around its center.

1. If either box dimension is under 8 px, or the rectangle at $\pm0.65w,\pm0.65h$ would leave the image, skip this veto. Sample five equally spaced locations on each of four outer edges (fixed coordinate $\pm0.65$, free coordinate from $-0.48$ to $+0.48$). Round to the nearest pixel. Back-project the positive depths. Require at least 18 of 20 for a floor test.
2. Let $m$ be the mean ring point. The last right singular vector of the ring coordinates centered at $m$ gives a unit normal $n$. The ring is floor-like if $|n^\top\hat z_B^{(C)}|\ge0.90$ **and** $\max_i|n^\top(p_i-m)|\le0.008$ m. Here $\hat z_B^{(C)}$ is the chassis-up direction expressed in optical coordinates. A wall or a poorly fitted ring leaves the candidate in play.
3. Test **every** pixel in the original integer box. A missing depth leaves the candidate in play. Reject the observation as flat floor only if $\max_{\rm box}|n^\top p(u,v)-n^\top m|\le0.012$ m. A protrusion above this tolerance can preserve a small or partly occluded cone. The remaining $(x_B,y_B)$ points, in metres, are the inputs to motion screening and cone estimation. [Floor veto implementation](../../cone_policy/src/cone_policy/cone_geometry.py)

<a id="ego-motion"></a>

## Estimate how the chassis moved between two captures

A cone measured at 2.00 m can appear at 1.97 m in the next image because the car drove three centimetres. The planner needs that *vehicle* increment before updating cone memory. The odometry path therefore has two products. Native stereo or stereo–inertial odometry estimates a camera pose. A separate motion screen decides which chassis increment the planner may use. In a log these products are `vo` and, when screening is enabled, `motion_used`. All translations below are metres, angles radians and time intervals seconds unless indicated.

### Read synchronized stereo images and inertial samples

```mermaid
flowchart LR
    L[Rectified left eye] --> T[Track the stereo pair at its exposure time]
    R[Rectified right eye] --> T
    I[Time-ordered housing IMU] --> V{VIO selected?}
    V -->|yes| B[Register all samples through this exposure]
    B --> T
    T --> P[Native left-eye pose and observation counts]
```

The calibrated D455 supplies 640 × 480 mono8 eyes with a 0.0950513 m baseline. Its color image has its own camera model. Generic stereo instead converts the left BGR image to grayscale and reads the right mono image. For intuition, a rectified scene point at optical depth $Z$ produces a disparity $u_L-u_R=f_x b/Z$ for equal focal lengths and principal points. Here $f_x=391.8973$ px, so the same object gives about 37.3 px of disparity at 1 m, 18.6 px at 2 m and 9.3 px at 4 m. This is the geometric basis for stereo scale. The native tracker finds its own features in the two images. The RGB-D detector provides a separate metric observation for each cone. [Stereo inputs and camera calibration](../autonomy/camera_setup.py) · [D455 per-unit intrinsics and baseline](../models/cameras/rigs.json)

![The D455 produces smaller disparities for successively farther points. In plan view, its left eye moves on a 4.75 cm radius through three pan angles.](policy-tutorial-assets/motion-rig.png)

The policy checks the IMU rotation at startup and validates any replacement calibration supplied on a new native-motion epoch. Each entry must be finite, $R^T R=I$ and $\det R=+1$ to an absolute tolerance of $10^{-4}$. A 4 × 4 transform must also have last row $(0,0,0,1)$. The panning IMU needs the translation for its lever arm. Gyro projection alone can use a 3 × 3 rotation. Pan compensation commits its timestamps, lever velocity and corrected force together when the whole batch succeeds. A rejected batch can be corrected and replayed from the first sample. [IMU calibration validation](../../cone_policy/src/cone_policy/imu_calibration.py) · [Pan correction](../../cone_policy/src/cone_policy/pan_imu.py)

The controller validates the camera model, optical-frame identity, calibration and input shapes. For physical profiles, grid dimensions must match exactly and each $f_x,f_y,c_x,c_y$ within 0.001 px. The measured baseline must agree with its profile (`math.isclose` with absolute tolerance $10^{-8}$ m) and the incoming stream must have $0.001<b<0.5$ m. Generation, RGB dimensions/intrinsics and baseline remain constant through the run. Host acquisition times increase. VIO also requires constant IMU calibration. The stereo wrapper requires equally sized 2D uint8 arrays and unchanged dimensions. The lower $\operatorname{round}(140H/480)$ image rows are masked in each eye to exclude the vehicle body in the neutral view. The tracker uses the same mask as pan changes. [Input and calibration guards](../autonomy/drive.py) · [Native stereo configuration](../autonomy/odometry.py)

| Selected mode | Inputs, clocks and consequences |
|---|---|
| `off` | No native motion is delivered. The planning call receives the last issued speed as its uncompensated-mode input. The planner uses the distinct detections from the current exposure for gates and one-sided rows. A new exposure starts a fresh geometric map. |
| `vo` | Rectified stereo only, with the native motion model disabled. With the mount disabled (`fixed` and zero search cycles), VO timestamps images with host acquisition time. Active pan uses shared stereo exposure time so the camera transform and its images refer to the same instant. |
| `vio` | Raw housing IMU samples and both rectified eyes use the shared sensor clock. cuVSLAM 17.0.1 uses `Multisensor`, the native motion model, and an empty list of native depth-camera IDs. RGB-D cone observations enter the independent screen. |
| VIO `raw`, `screened-legacy`, `screened` | Raw delivers native validity and delta directly. Both screens apply the prior, witness matching, bounded bridge and hard-stop rules below. The current `screened` mode adds the gravity and direction checks. |

The wrapper constructs a left-eye-origin rig, validates parallel rectified eyes with right-eye translation $(b,0,0)$ (absolute tolerance $10^{-9}$, homogeneous transform), disables asynchronous sparse bundle adjustment, and requests per-camera observations for health checks. The native library owns feature tracking, visual optimization and inertial fusion. Its Python call exposes a pose, observation counts, optional gravity vector and a warmup flag. This controller obtains velocity from accepted pose increments. The complete native solver objective and covariance updates are private to the binary. [Tracker construction and fields consumed](../autonomy/odometry.py)

For VIO, first validate the **entire** IMU batch, then register every measurement in chronological order with sensor ID zero, then submit both eyes for that exposure. Angular velocity is in rad/s and acceleration is *specific force* in m/s². The positive integer timestamp $t_j$ of each sample must be later than the previous image and at most the new exposure timestamp. Consecutive IMU times must satisfy $0<t_j-t_{j-1}\le 10^9/f_g+2$ **nanoseconds**, including continuity across ordinary batches. The final sample must lie within one such interval of the exposure. Both measurements must be finite three-vectors and the batch must contain at least one sample. Violations raise errors before registration. Image timestamps must increase. If two images span more than one second, the wrapper constructs a new native tracker, forgets its old pose anchor and relaxes the continuity comparison to the pre-gap IMU sample. The first new sample must still be newer than the old image. A continuous run of the screened policy separately checks the size of the gap. [Native IMU preflight and reset](../autonomy/odometry.py)

<details>
<summary>How Isaac produces these input signals and ROS timestamps</summary>

At $f_c$ captures/s, the simulated stereo clock is $t_k=2\cdot10^9+\operatorname{round}((k-1)10^9/f_c)$ ns. The first image receives a one-second stationary IMU preroll. Gyro sample $j$ lands at $10^9+\operatorname{round}(j10^9/f_g)$ ns for $j=1,2,\ldots$. The D455 uses $f_g=200$ Hz and $f_a=100$ Hz. A slower accelerometer is held between native acceleration ticks and carries its own sample timestamp. The configured $f_a$ must divide $f_g$. The camera model supplies physical rates and available noise parameters, the bundled profile fills missing parameters, and a user IMU profile can override them. Native VIO requires positive frequency, noise densities and random walks. [Simulator IMU](../autonomy/imu.py) · [Fallback noise parameters](../autonomy/imu_profile.json)

The rotating IMU center has joint-relative velocity $v_q=\dot q\,e_z\times R_z(q)(p_{I,0}-a)$ about shaft $a$. On the planar bicycle its velocity in chassis coordinates is $(v_r-\omega_z p_{I,y},\,\omega_z(p_{I,x}+0.16),\,0)+v_q$. Rotate this into world coordinates before differencing. For the prescribed lifting/sliding trajectory, Isaac obtains the chassis-carried point's velocity by a centered position difference with $h=0.0001$ s, then adds the shaft velocity in world coordinates. Over a native IMU interval the ideal gyro is the body rotation vector of $R_{j-1}^{T}R_j$ divided by $\Delta t$ and rotated into the neutral sensor axes. Here $R_j$ includes chassis attitude and shaft yaw. The ideal specific force is the change in world velocity per acceleration interval plus $(0,0,g)$, rotated back through the midpoint chassis attitude and midpoint pan into the sensor axes. The code averages successive roll, pitch, yaw and pan angles for this force orientation. The default gravity magnitude is 9.80665 m/s². The fixed planar path specializes the same equations to yaw-only motion. Per axis the simulator draws $b_0\sim\mathcal N(0,\sigma_{b0}^2)$, $b_j=b_{j-1}+\sigma_{rw}\sqrt{\Delta t}\,\epsilon_j$ and $y_j=x_j+b_j+(\sigma_n/\sqrt{\Delta t})\eta_j$ with independent standard normal draws. The saved profile and seed describe the particular run. [Sensor lever arms, noise and clocks](../autonomy/imu.py)

The ROS stereo/IMU publisher sets $t_{ROS}=t_{sensor}+t_{ROS,first}-t_{sensor,first}$. RGB-D stays on the host-acquisition timeline. With pan active there is a dynamic base-to-mount transform at the host RGB-D stamp and a dynamic base-to-left-eye transform at every sensor sample/exposure mapped into ROS time. The mount-to-RGB, left-to-right and calibrated left-to-IMU edges are rigid. This construction preserves native capture spacing even while Isaac renders slower than real time. [Camera and IMU frame publishers](../autonomy/imu_publisher.py)

</details>

### Remove camera pan and obtain the chassis increment

```mermaid
flowchart LR
    S[Issued pan targets and time applied] --> Q[Estimated shaft angle at exposure]
    Q --> E[Chassis-from-left-eye transform for this capture]
    N[Native world-from-left-eye pose] --> C[World-from-chassis pose]
    E --> C
    C --> D[Difference the previous and current chassis poses]
    Q --> G[Remove joint rotation from the housing IMU for the screen]
```

Write $T^A_B$ for the rigid transform taking coordinates from frame $B$ into frame $A$. Let $B$ be the chassis center, $L$ the left optical eye, and $W$ cuVSLAM's local world frame. Optical axes are right, down, forward. Chassis axes are forward, left, up. The shaft pose is estimated from the history of issued pan commands. For a sensor's neutral orientation $R_0$ and position $p_0$ in the chassis, its transform at angle $q$ is

$$
R(q)=R_z(q)R_0,\qquad p(q)=a+R_z(q)(p_0-a),\qquad a=(-0.135,0,0.34)\ \mathrm m.
$$

The sensor's lever arm makes the translation angle-dependent. The archived pan figure uses the earlier midpoint pivot, with the generic left eye 4.75 cm to its left at neutral. At $+60^\circ$ it lies about 4.12 cm aft and 2.38 cm left of that shaft. The generalized calibrated transform also carries mount pitch. For the generic rig pitched down by $\theta$, the optical-to-base rotation is $[[0,-\sin\theta,\cos\theta],[-1,0,0],[0,-\cos\theta,-\sin\theta]]$, with the left origin at optical midpoint plus $(0,b/2,0)$. [Panned transform](../../cone_policy/src/cone_policy/pan_servo.py) · [Neutral optical transform](../autonomy/odometry.py)

cuVSLAM supplies $T^W_{L,k}$. The wrapper normalizes its finite xyzw quaternion ($\|q_{quat}\|\ge10^{-8}$), converts it to rotation using $I+2w[\mathbf v]_\times+2[\mathbf v]_\times^2$ for unit quaternion $(\mathbf v,w)$, and composes

$$
T^W_{B,k}=T^W_{L,k}(T^B_{L,k})^{-1},\qquad
D_k=(T^W_{B,k-1})^{-1}T^W_{B,k},\qquad
d_k=(D_{14},D_{24},\operatorname{atan2}(D_{21},D_{11})).
$$

Matrix indices here start at one. Both transforms use their **own exposure angles**. A parked chassis with its camera panning ideally gives $D_k=I$. A car moving straight ahead with a simultaneously rotating camera gives a forward increment with zero chassis yaw. Starting from a different arbitrary native world origin leaves $D_k$ unchanged. The native IMU-to-left transform is rigid because the sensor moves with the eye. The wrapper verifies finite homogeneous transforms, the last row $(0,0,0,1)$ to $10^{-8}$, and rotation orthonormality and positive unit determinant to $10^{-7}$. [Pose conversion and mounting checks](../autonomy/odometry.py)

| Native outcome | Wrapper response |
|---|---|
| No world pose, or fewer than 8 left-eye observations | Clear previous base pose and report `tracking_lost`. |
| A supported pose carries a different exposure timestamp | Raise a data-integrity error. |
| No previous pose and fewer than 8 right-eye observations | Report `awaiting_stereo_keyframe`. Right-eye observations are exported on native stereo keyframes. |
| First sufficiently supported pose | Save the chassis pose, report `initializing` (or `initializing_after_gap` on the gap capture). A second usable pose is needed for an increment. |
| Previous chassis pose and a supported current pose | Return `tracked`, with $d_k$ and `valid=true`. Later frames do not need 8 exported right features on every capture. |

Invalid native returns contain a zero placeholder and `valid=false`. Callers test the flag before using a delta. A native gravity report must be a finite three-vector when present. The warmup flag is logged separately. [Validity branches](../autonomy/odometry.py)

### Derive a chassis yaw increment from the housing IMU

![Real first-second gyro samples from an aligned preview run, with large shaft-induced pulses and the compensated chassis signal, beside a worked plan-view example of rear-axle and midpoint motion.](policy-tutorial-assets/motion-chassis.png)

There are two consumers of the same physical measurement. Native VIO tracks the **moving camera**, so it always receives the original housing IMU. The motion screen and pickup/reposition logic need **chassis** motion and receive a compensated copy when pan is active. In the left plot, the camera slews while the car begins to steer. Correcting the housing signal removes the large servo pulses while preserving the smaller vehicle yaw rate. The right plot illustrates why a change of heading moves the chassis center sideways relative to the rear axle. [Pan IMU compensation](../../cone_policy/src/cone_policy/pan_imu.py) · [Actual one-row preview run](../.local/runs/autonomy-20261129T151450Z-dgykdlhz/setup.json)

**Step through the gyro samples.** One video frame shows one real 5 ms sensor interval. Watch the housing rate at 0.135 s, inside the first quarter-second of the drive, then step into the following held camera position. Gray lines mark the 30 Hz exposures. [Frame-by-frame gyro player](policy-tutorial-assets/motion-gyro-samples.html) · [MP4](policy-tutorial-assets/motion-gyro-samples.mp4)

Let $R_0=R^B_{I,0}$, let $e_z=(0,0,1)^T$, and write $q_j=q(t_j)$. For gyro interval $h_j=t_j-t_{j-1}$, the copy used by the chassis algorithms, expressed again in the **neutral IMU axes**, is

$$
\omega'_{I,j}=R_0^T\!\left[R_z\!\left(\frac{q_j+q_{j-1}}2\right)R_0\omega_{I,j}
                  -e_z\frac{q_j-q_{j-1}}{h_j}\right].
$$

At an accelerometer tick $t_a$, set $v_q(t_a)=\dot q(t_a)e_z\times R_z(q(t_a))(p_{I,0}-a)$ and use that accelerometer's own preceding tick $t_b$ to compute

$$
f'_{I,a}=R_0^T\!\left[R_z\!\left(\frac{q(t_a)+q(t_b)}2\right)R_0 f_{I,a}
                -\frac{v_q(t_a)-v_q(t_b)}{t_a-t_b}\right].
$$

This removes joint-only lever acceleration. Chassis acceleration and coupling between chassis and shaft motion remain in the measurement. On the first sample the previous time is one nominal sensor period earlier and stored joint velocity starts at zero. The corrected force is held until the next native accelerometer tick. Gyro and accelerometer timestamps are integer nanoseconds. Each gyro tick must advance. A repeated accelerometer tick reuses the corrected force. A new accelerometer tick must advance and must be at or before its gyro tick. If a sample near the end of a batch fails these checks, correct it and resubmit the whole batch. Processing resumes from the last successfully committed batch. With the mount disabled, the downstream algorithms take the original samples. [Sample-by-sample implementation](../../cone_policy/src/cone_policy/pan_imu.py)

### Predict the interval using steering, speed and the gyro

```mermaid
flowchart LR
    V[Previous filtered rear speed] --> S[Predict rear travel]
    C[Previous issued speed and steering] --> S
    I[Chassis yaw rate samples] --> Y[Integrate yaw between exposures]
    S --> P[Predict midpoint translation]
    Y --> P
    S --> A[Compute steering-based yaw cross-check]
```

The screen advances on **sensor** timestamps. Let $h_0$ be the configured capture period, $h=(t_k-t_{k-1})$ seconds, $L=0.32$ m and $\ell=L/2$. It requires a positive integer stamp and $0.3h_0\le h\le\min(1,2.5 h_0)$ after the first capture. A violation latches `discontinuous_sensor_clock`. The first accepted timestamp establishes time only and returns `awaiting_anchor`. For gyro sample $j$, project the (corrected, when applicable) IMU vector onto chassis up, $r_j=e_z^T R_0\omega'_{I,j}$. With $s_0=t_{k-1}$, interval-end sample stamps $s_1,\ldots,s_m\le t_k$, the implemented angle is

$$
\psi=\sum_{j=1}^m r_j(s_j-s_{j-1})+r_m(t_k-s_m).
$$

For this expression the times are in seconds. Samples must be strictly increasing, in the exposure interval, finite after projection and nonempty. Each interval including the last held tail must be at most $2.5/f_g$ seconds. Failure latches `invalid_gyro_interval`. The native-ingest and chassis-screen checks serve different consumers and have different gap limits. [Clock and yaw integration](../../cone_policy/src/cone_policy/motion_filter.py)

Let $v$ be the screen's previous filtered nonnegative rear speed, $v_c,\delta_c$ the previous issued speed and steering, and $\operatorname{clip}(x,l,u)=\max(l,\min(u,x))$. The initial speed is zero. Compute

$$
\Delta v=\operatorname{clip}(v_c-v,-3h,2.5h),\qquad
s=(v+\tfrac12\Delta v)h,\qquad \psi_c=\frac{s\tan\delta_c}{L}.
$$

For proposed rear arc length $s$ and gyro yaw $\psi$, the predicted **midpoint** increment is $p=(p_x,p_y,\psi)$, with

$$
c=s\,\operatorname{sinc}(\psi/2),\quad
(p_x,p_y)=c(\cos(\psi/2),\sin(\psi/2))
 +\ell(\cos\psi-1,\sin\psi).
$$

Here $\operatorname{sinc}(x)=\sin(x)/x$ and the code sets the factor to one when $|\psi|\le10^{-9}$. The right panel above draws this construction at a larger yaw for visibility. To read a signed **rear chord** from any midpoint increment $d=(d_x,d_y,d_\psi)$, use

$$
r(d)=\big[(d_x,d_y)-\ell(\cos d_\psi-1,\sin d_\psi)\big]\cdot
       (\cos(d_\psi/2),\sin(d_\psi/2)).
$$

$r(d)$ in metres distinguishes forward and backward motion even while turning. Dividing by $h$ gives the screen's signed rear-speed measurement. The prior is an expectation based on an issued target. The screen compares that expectation with the measured pose, cone displacements and yaw. The native VIO estimate and the screen share the housing gyro. [Prior and signed rear speed](../../cone_policy/src/cone_policy/motion_filter.py)

### Check the native increment against fresh cone motion

![Translation estimates from five real cone matches around the prior, beside a constructed ambiguous pair in which two candidates are only 2.5 cm apart.](policy-tutorial-assets/motion-matches.png)

Start with native candidate $d$ only if native validity is true and all three components are finite. Write subscripts $xy$ for two-dimensional translation. The base credibility gate is

$$
\|d_{xy}-p_{xy}\|\le 0.045+0.20|s|+4h^2,
\qquad |d_\psi-\psi|\le 0.032+0.25h+0.12|\psi|.
$$

At $h=1/30$ s and $s=1/30$ m the translation tolerance is about 5.61 cm. A small negative estimate can pass this magnitude gate even though the physical car is going forward. That motivates the sign check in the next step.

The more expensive cone check runs if the base gate fails, a bridge is underway, the gravity handoff is due, or the signed-direction probe triggers. It uses fresh, **untracked** point observations from the current and preceding captures. Each capture's points are stored on entry to the screen, with an empty list for a missing or expired detector result. This two-frame witness is separate from persistent IDs in the planner. [Motion witness matching](../../cone_policy/src/cone_policy/motion_filter.py) · [Freshness at the screening call](../../cone_policy/src/cone_policy/session.py)

1. Require at least three points in each list. Predict a present point $b_j$ in the previous chassis frame as $\tilde b_j=R(\psi)b_j+p_{xy}$. Compute every $D_{ij}=\|a_i-\tilde b_j\|$ to the preceding points $a_i$.
2. In each row and column, the closest distance must be $\le0.13$ m and the second-closest distance minus the closest must be $\ge0.065$ m. Keep mutual winners only. Three distinct pairs must remain.
3. Each pair gives a translation $u_{ij}=a_i-R(\psi)b_j$. Take its componentwise median $m$. Keep pairs with $\|u_{ij}-m\|\le0.045$ m. Again require three pairs. Their largest **previous-point** separation must be at least 0.65 m.
4. Recompute the componentwise median to get $o_{xy}$ and set $o_\psi=\psi$. Log the median $\|u_{ij}-o_{xy}\|$. A lack of support at any earlier stage returns no cone delta.
5. A finite native candidate that failed the base gate gets a second chance if its yaw still passes, $\|d_{xy}-o_{xy}\|\le0.015+0.04|s|$ and $\|d_{xy}-p_{xy}\|\le0.075+0.20|s|$. This permits a motion corroborated by the observed cones even when the vehicle did not follow the speed prediction exactly.

The actual plot uses the five pairs from capture 262 of a preview drive. Two current detections swapped list positions, yet the geometric matching associated them correctly. Their median translation was $(33.40,-0.60)$ mm, with a 1.03 mm median residual. The adjacent constructed example shows why matching can fail. The old candidates are only 2.5 cm apart, so even an exact zero-distance match fails the required 6.5 cm uniqueness margin. The vertical spacing of the two rows of markers in that sketch only distinguishes the two exposures.

### Choose native motion, a short bridge, or a latched stop

```mermaid
flowchart TD
    C[Credibility and witness checks] --> H{Gravity handoff or eligible signed conflict?}
    H -->|yes| U[Native withheld this interval]
    H -->|no| N{Native credible and confirmations sufficient?}
    N -->|yes| A[Deliver native and clear bridge]
    N -->|no| U
    U --> Q{Already anchored or native credible?}
    Q -->|no| W[Wait for first anchor]
    Q -->|yes| B{Supported bridge within all three budgets?}
    B -->|yes| D[Deliver cone translation plus gyro yaw]
    B -->|no| S[Latch stop]
```

The cone/gyro bridge requires $o$ and agreement with both the translation prior and the steering-based yaw prediction.

$$
\|o_{xy}-p_{xy}\|\le 0.055+0.15|s|,
\qquad |\psi-\psi_c|\le0.075+0.45h+0.35|\psi_c|.
$$

Let $e=o_{xy}-p_{xy}$. Its candidate output is

$$
b_{xy}=p_{xy}+\min\!\left(1,\frac{0.012}{\max(10^{-12},\|e\|)}\right)e,\qquad b_\psi=\psi.
$$

A bridge can correct the prior translation by at most 12 mm per delivered increment. Across consecutive bridge deliveries the count may reach four, accumulated time may reach 0.17 s, and accumulated $\sum\|b_{xy}\|$ may reach 0.20 m. Crossing **any** limit latches a stop.

**Gravity handoff.** In current `screened` mode, $g$ is the first capture of a native tracking epoch with a non-null gravity vector from cuVSLAM. Accelerometer samples have already been arriving. At $g$ the screen processes the increment normally and arms a flag for $g+1$. At $g+1$ the native increment is unconditionally ineligible, including a finite, positive, otherwise credible increment. The screen tries the ordinary bridge if it already has an anchor. A native tracker restart or a `tracking_lost` invalid capture explicitly reporting null gravity resets the epoch so the next first gravity arms another handoff. A pending mask is consumed on its due capture even if that capture resets tracking. A valid frame with a transient null gravity report alone does not start another epoch. The binary returns the gravity-availability marker. The implementation uses that event as a temporal guard and makes no claim about an internal optimizer reset. [Gravity epoch and mandatory mask](../../cone_policy/src/cone_policy/motion_filter.py)

**Signed-direction conflict.** Outside the mandatory interval, probe any finite candidate with $r(d)<0$ and $r(p)>0.010$ m. Suppress it with `forward_direction_conflict` only if the screen is anchored, native would otherwise be deliverable (including any pending confirmation), a supported cone/gyro bridge exists, $r(o)>0.010$ m, and this proposed bridge fits all three budgets. This protects a real backward motion or a weakly supported scene from an unconditional sign veto. For example, at 1 m/s a candidate of −6 mm can satisfy the ordinary magnitude test against the approximately +33 mm prior. Three or more clear forward cone witnesses can veto that small sign error. With missing witnesses the optional veto cannot displace an otherwise deliverable native increment. [Direction check and regression examples](../autonomy/test_motion_filter.py)

| State and evidence after the two overrides | Delivered increment and next state |
|---|---|
| A stop is already latched | Emit `manual_restart_required`, with no motion. The optional reposition supervisor has its own evidence-gated reanchor path. |
| No anchor and no credible native estimate | Emit `awaiting_anchor`. Stay unlatched while the sensor clock and gyro interval are good. A bridge cannot create the initial anchor. |
| Credible native, no bridge outstanding | Deliver native immediately and mark anchored. Reset bridge counters. |
| Bridge outstanding, credible native | Increment the consecutive native credibility count. The first credible frame still needs a supported bridge (`confirming_native`). On the second consecutive credible frame, deliver native and reset the bridge. |
| Anchored, native ineligible or still confirming, supported bridge | Deliver $b$ within all three budgets. Ineligible native resets the confirmation count and gives `native_inconsistent`. |
| Anchored and bridge unsupported, or a budget exceeded | Latch `insufficient_recovery_support` or `recovery_budget_exhausted`, respectively. Discontinuity and invalid gyro intervals also latch. A planner path alone cannot release the latch. |

On every valid native or bridge output $d_*$ the screen updates its own speed prior as

$$
v\leftarrow\max\big(0,\ v+0.5\,\operatorname{clip}(r(d_*)/h-v,-4h,4h)\big).
$$

For a backend that reports explicit telemetry, `first_gravity_sequence` identifies acquisition *g* in a particular sensor clock, camera generation and tracking epoch. The veto applies to the increment ending at acquisition *g+1*. An unknown marker leaves the general motion checks active. Late delivery or a skipped exposure never transfers the veto to a different acquisition. [Backend contract](../../cone_policy/README.md#the-first-vio-gravity-estimate)

This speed belongs to the motion screen. The planner derives its own speed and lookahead downstream. A new filter initializes its capture count and gravity epoch. A supervisor-authorized `reanchor()` clears the local time/point baseline, speed, anchor, latch, bridge and confirmation counters while preserving the live native gravity epoch and pending handoff. The final command interlock receives an invalid motion on a stop and sets wheel speed and steer to zero in motion-enabled modes. [Output selection, speed update and reset](../../cone_policy/src/cone_policy/motion_filter.py) · [Controller interlocks](../autonomy/drive.py)

![Actual captures 258–266 from a preview drive. First gravity appears at 261. At 262 the forward native estimate is withheld, 263 confirms and bridges, and 264 resumes native motion.](policy-tutorial-assets/motion-gravity.png)

**Read a real handoff.** In this one-row D455 run $g=261$. Native proposed **+35.87 mm forward** at capture 262. The unconditional mask fired and five matched cones delivered **+33.40 mm** with gyro yaw. Capture 263 produced a credible native candidate, yet the bridge still supplied **+33.69 mm** during its first confirmation. Capture 264 delivered the native **+33.40 mm**. These are chassis-forward components expressed in the preceding frame. The figures use the saved measurements from that run. [Source run and configuration](../.local/runs/autonomy-20261129T151450Z-dgykdlhz/setup.json) · [Motion data by capture](../.local/runs/autonomy-20261129T151450Z-dgykdlhz/frames.jsonl)

<a id="planning"></a>

## Keep a cone in the same place as the car moves

Imagine a cone 1.75 m ahead and 0.82 m left. Between captures the chassis moves 0.35 m forward, 0.03 m left, and yaws 0.22 rad left, all expressed relative to the old chassis. In the new chassis frame that same cone is at **(1.539, 0.465) m**. Updating a cone estimate begins with this change of coordinates, before attempting to match a detection. Each cone estimate carries a local integer ID, a two-dimensional mean $\mu$, a $2\times2$ position covariance $P$, the number of associated observations (`observation_count`) and time since last seen. Reappearance under the same ID preserves its side history.

![Three examples showing inverse ego-motion, the two simultaneous association gates, and a one-to-one assignment between two cone estimates and two observations](policy-tutorial-assets/plan-tracking.png)

*Panel A uses the displacement above. In B the ellipse is the statistical gate and the dashed circle is the hard 0.30 m limit. In C the vertical lanes separate cone estimates from observations for legibility. Only the horizontal coordinates enter that example.*

**Validate the motion interval.** Write the new base pose relative to the old base as $d=(d_x,d_y,\psi)$, $t=(d_x,d_y)$ and the capture interval as $\Delta t$. The planner requires three finite components, $0<\Delta t\le1$ s, $\lVert t\rVert\le0.50$ m and $|\psi|\le0.65$ rad. Missing or discontinuous motion clears cone estimates, side anchors, the prior path and the width estimate, resets the observation and bilateral-age timers to infinity, and returns zero speed and steering with reason `missing_or_discontinuous_vo`. A newly constructed policy also starts its ID counter at 1 and prior mode at `none`. The discontinuity branch itself retains the next ID counter and last successful mode. Explicit odometry-off operation uses the last transmitted speed as its speed reference. Accepted observations become new cone estimates on each capture, without predicting or associating previous positions. The planner discards the previous path and side assignments while retaining the scalar width estimate until a session reset or discontinuity. The prediction, association and retention equations below apply when odometry supplies a valid increment. Its API requires no simultaneous ego delta and a finite previous speed in $[0,10]$ m/s.

With $\ell=\lVert t\rVert$, the default motion covariance is

$$
Q=\operatorname{diag}\left[(.002+.045\ell)^2,\ (.002+.035\ell)^2,\ (.0015+.035|\psi|+.015\ell)^2\right].
$$

An explicitly supplied $Q$ must be finite, $3\times3$, symmetric under NumPy's `allclose` with absolute tolerance $10^{-9}$, have minimum eigenvalue at least $-10^{-9}$ and diagonal no larger than $(.25^2,.25^2,.18^2)$. Failure takes the same missing-motion return. With the planar rotation $R(\alpha)=\bigl[\begin{smallmatrix}\cos\alpha&-\sin\alpha\\\sin\alpha&\cos\alpha\end{smallmatrix}\bigr]$, define $U=R(-\psi)$. For every cone estimate,

$$
\mu^- = U(\mu-t),\qquad G=\left[-U\ \middle|\ (\mu^-_y,-\mu^-_x)^\top\right],\qquad
P^-=UPU^\top+GQG^\top,\qquad t_{\rm unseen}\leftarrow t_{\rm unseen}+\Delta t.
$$

The yaw column in $G$ explains why a yaw error moves a distant cone sideways more than a nearby one. Each vertex of the previous successful path also becomes $U(p-t)$. This transported polyline supplies the continuity reference for the next search.

**Match detections simultaneously.** Retain finite two-vectors with $-.2\le x\le7$ and $|y|\le4$ m, in arrival order. Suppress an observation within **strictly less** than 0.085 m of an earlier retained one. At range $r=\sqrt{x^2+y^2}$ its measurement covariance is

$$
V(z)=\operatorname{diag}[(.025+.012r)^2,(.020+.007r)^2].
$$

For predicted cone estimate $i$ and observation $j$, form the innovation $e_{ij}=z_j-\mu_i^-$, $S_{ij}=P_i^-+V_j$ and squared Mahalanobis distance $D_{ij}=e_{ij}^\top S_{ij}^{-1}e_{ij}$. A pair requires **both** $\lVert e_{ij}\rVert\le.30$ m and $D_{ij}\le9.21034$. The latter is the 99% two-coordinate chi-square threshold. A linear assignment chooses the greatest possible number of one-to-one allowed matches, then minimizes their total $D_{ij}$. With $n$ cone estimates and $m$ observations it uses $n$ dummy columns of cost $C=(\min(m,n)+1)9.21034$, allowed real costs $D_{ij}$ and forbidden real costs $2C$. Empty input on either side yields zero matches. In panel C, choosing the locally nearest +0.10 m observation for ID 1 would strand ID 2. The global solution gives ID 1 the −0.14 m observation and ID 2 the +0.10 m observation.

**Update, create, expire.** The Kalman update for a matched estimate uses the Joseph covariance form,

$$
K=P^-S^{-1},\quad \mu^+=\mu^-+Ke,\quad
P^+=(I-K)P^-(I-K)^\top+KVK^\top.
$$

A match increments `observation_count` and sets unseen time to zero. An unmatched observation starts a new cone estimate with its own local ID, $\mu=z$, $P=V$, `observation_count = 1` and zero unseen time. An unmatched cone estimate keeps its predicted mean, predicted covariance and previous observation count. After all updates it survives only while **all** of the following hold.

| Cone estimate property | Retention condition |
|---|---|
| Time unseen | At most 0.45 s for a cone observed once, or 3.2 s for a cone observed at least twice |
| Current position | $-.75\le x\le7$ m and $-4\le y\le4$ m |
| Largest position uncertainty | $\lambda_{\max}(P)\le.25^2$ m² |

An accepted observation resets the global observation timer, even when it created a new cone estimate. Otherwise the timer advances by $\Delta t$. More than 0.45 s with **no** retained observations clears the previous path and returns `no_recent_cone_observations`. Thus a particular cone can persist for 3.2 s while other cones replenish the view, but memory alone cannot keep the car driving indefinitely. Calling the planner with `estimation_only=True` for the manual display returns the newly updated cone estimates before any of the driving decisions. [Prediction and assignment](../../cone_policy/src/cone_policy/policy.py#L40) · [Policy update and lifetime rules](../../cone_policy/src/cone_policy/policy.py#L757)

## Choose a corridor from the local cone estimates

The next calculation uses the cone estimates to choose a passage. A local cone ID identifies one estimate throughout its lifetime. A left/right label expresses its role **in a particular proposed passage**. The car can use a center divider as the right boundary of one lane or the left boundary of the other. Each capture constructs candidate geometry anew. Successful nearby paths can leave side anchors on IDs for subsequent captures.

```mermaid
flowchart TD
  M[Retained cone estimates and transported prior path] --> F{Observation within 0.45 s?}
  F -- No --> Z[Stop]
  F -- Yes --> D[Search Delaunay gate sequences]
  D --> B{Supported bilateral path?}
  B -- Yes --> W[Update side anchors and width]
  B -- No --> C[Fit one-sided chains and try both offsets]
  C --> O{One supported side wins?}
  O -- Yes --> L[Update selected row anchors]
  O -- No --> Z
  L --> P[Pursuit, speed and output interlocks]
  W --> P
```

Discard side anchors whose IDs have expired. The local planning set requires $-.75<x<4.85$ m and $|y|<3$ m. Define the rear axle $r_0=(-.16,0)$ relative to the base origin, the wheelbase $L=.32$ m, and the search horizon $H=4$ m. In the equations below, planar cross product means $a\times b=a_xb_y-a_yb_x$ and angle differences are the absolute wrapped difference in $[-\pi,\pi]$. All internal angles are radians.

The rear-axle speed magnitude used for lookahead and braking distance follows from the measured **base-center** motion,

$$
\Delta r=(d_x-.16(\cos\psi-1),d_y-.16\sin\psi),\qquad v=\lVert\Delta r\rVert/\Delta t.
$$

In odometry-off mode substitute the last issued speed. Fixed mode requests a preferred wheel lookahead $L_d=1.00$ m. Adaptive mode requests $L_d=\operatorname{clip}(.75+.38v,.75,1.60)$ m. Width and side evidence near the car use radius $h_a=L_d+.75$ m. Before selecting a path the planner computes the rear-axle distance over which a proposed steering command must clear known cones,

$$
v_n=\begin{cases}v_{\rm cruise}&\text{fixed}\\\min(v_{\rm cruise},v+1.5\Delta t)&\text{adaptive},\end{cases}
\quad v_s=\max(v,v_n),\quad
s_{\rm sweep}=\max(.30,v_s(\Delta t+.10)+v_s^2/6).
$$

The terms allow one capture, a 0.10 s command-transit budget, and braking at 3 m/s². At 1 m/s and 30 Hz this gives 0.30 m. It checks the proposed constant-steering motion on currently mapped cones. The actual platform may have different delay, braking and steering response.

### Build gates and search their midpoints

![Examples of accepted gates in a wide lane and at a divider, plus the central obstacle test for a raw edge](policy-tutorial-assets/plan-gates.png)

*The first two panels run the current policy on constructed cone coordinates. Blue triangles mark cones, thin grey edges show the triangulation, blue segments are selected gates, and green joins their midpoints. In A the measured width is 2.70 m. In B the divider separates two passages. C isolates the raw-edge veto geometrically.*

1. Delaunay-triangulate the local cone centers. In a nondegenerate Delaunay triangle the open circumdisk contains no other input point. Each distinct triangle edge is a potential gate between its two cones. Fewer than three points or a Qhull geometric failure yields no triangles and allows the one-row fallback.
2. For endpoints $a,b$, let $e=b-a$, $w_{\rm raw}=\lVert e\rVert$, and midpoint $m=(a+b)/2$. Reject $w_{\rm raw}<.62$ m. For each local point $p$ compute $f=(p-a)\cdot e/w_{\rm raw}^2$ and $d_\perp=|(p-a)\times e|/w_{\rm raw}$. Reject the edge if any point satisfies $.22<f<.78$ **and** $d_\perp<\min(.45,.25w_{\rm raw})$. This catches an apparent opening across a divider even if its estimated cone position sits a little off the proposed edge. There is no upper width cutoff. A surviving edge connects to every other surviving edge of the same triangle.
3. Require collision clearance for any proposed midpoint segment $[a,b]$. For each local cone $p$, use $f=\operatorname{clip}((p-a)\cdot(b-a)/\lVert b-a\rVert^2,0,1)$ and require $\lVert p-a-f(b-a)\rVert\ge.20$ m. That distance accounts for 0.145 m body half-width, 0.0425 m flange radius and 0.0125 m margin.
4. Pick possible **roots** to start the graph search. With $(X,Y)=m-r_0$ and initial transverse width $w_0=|e_y|$, require $.055<X\le2.5$, $|Y|\le.25+.20X$, $w_0\ge.62$, $w_0\ge.5w_{\rm raw}$ and a clear segment $[r_0,m]$. Once any local cone has been observed at least twice, **both** endpoints of every selected gate must meet that same observation count. On an entirely new first view the search can use singleton endpoints. Sort roots by distance from the rear axle. Search the nearest group out to its first distance plus 0.38 m. If it has no supported winner, start a new group at the next root. Once a group supplies a credible path reaching the preferred wheel radius, the search can stop before the next group. If none reaches it, the planner checks the shorter candidates starting with the nearest root group.
5. Grow paths by traversing adjacent gate midpoints. A chain cannot reuse a gate or a traversed triangle. If the step from the last midpoint to the next is $d$, let $s=\lVert d\rVert$, $\theta'=\operatorname{atan2}(d_y,d_x)$ and $w'=|d\times e'|/\max(s,10^{-10})$, where $e'$ is the next raw edge. Require $.07\le s\le.92$, $|\theta'|\le1.32$, $w'\ge.62$, $w'\ge.5\lVert e'\rVert$ and a clear connecting segment. Let $b$ be the wrapped change from the prior heading $\theta$. Require

$$
b\le .55+\operatorname{clip}\bigl(.85(1.10-\min(w,w')),0,.17\bigr)+.50s.
$$

Beyond the first transition, also require $|(\cos\theta,\sin\theta)\times e'|\ge.45\lVert e'\rVert$. This catches a gate that seems transverse to a new direction but lies almost along the direction just driven. Stop extending a chain once its accumulated length reaches $H$. The last accepted step can cross $H$.

**Rank the viable sequences.** The root contributes the initial penalty $J_0=1.8|Y|$ plus $0.4|\log(w_0/\bar w)|$ if a remembered width $\bar w$ exists. Its initial heading is $\operatorname{atan2}(Y,X)$, its length $s_0=\sqrt{X^2+Y^2}$. For each transition add

$$
J_{\rm step}=.45b^2+.35|\log(w'/w)|+.40s\,d_{\rm prev}+.35s|\log(w'/w_{\rm ref})|.
$$

Here $w_{\rm ref}=\bar w$ when known, otherwise 1.2 m. $d_{\rm prev}$ is the smallest distance from the new midpoint to a segment of the transported prior path, capped at 1 m, or zero without a prior path. For that projection the squared segment length denominator is floored at $10^{-10}$. The log ratios give comparable costs to proportional widening and narrowing.

A candidate must contain at least three gates and add at least .37 m after the root. First rank paths that reach $L_d$. If none passes, rank the shorter paths in the first root group with a credible candidate and use its final midpoint. Both searches apply the same width, side-evidence and swept-clearance tests. With total length $S$ and $N$ gates, its starting score is $\min(S,4)+.025N-J_0-\sum J_{\rm step}$. Find the proposed pursuit target and let $\Delta_y=|y_{\rm target}-y_{\rm prior\ target}|$ if both exist, otherwise zero. Subtract $1.1\Delta_y$. Test the commanded body sweep and the bilateral evidence below. Within 0.5 s of the last bilateral path also subtract **2 per fresh side anchor** whose proposed sign conflicts with its recorded sign. Only a strictly higher supported score replaces the incumbent. The search keeps that candidate’s path, gate endpoints, steering, target, anchor sides and measured width. The controller then uses the winning values directly. This gives forks a concrete decision rule based on progress, smoothness, width, recent path, side evidence and clearance. `best_path_update_count` counts successive accepted improvements during the search. [Gate creation and root search](../../cone_policy/src/cone_policy/policy.py#L122) · [Graph traversal and costs](../../cone_policy/src/cone_policy/policy.py#L242)

### Confirm two sides and measure width

![Transverse versus raw width of an oblique gate, and a worked width-filter step](policy-tutorial-assets/plan-width.png)

*Panel A uses endpoints (0.28, −0.66) and (1.14, +0.66) m and a horizontal path tangent. Their 1.58 m separation measures a 1.32 m passage. Panel B shows a sustained, corroborated change from 1.2 to 1.6 m at 30 Hz.*

For path vertices $p_0=r_0,p_1,\ldots,p_N$, use the local tangent $t_i=p_{\min(i+1,N)}-p_{i-1}$ and normal $n_i=(-t_{iy},t_{ix})/\lVert t_i\rVert$. Reject a tangent shorter than $10^{-6}$ m. For endpoints $u,v$, the signed width is $w_i^s=(u-v)\cdot n_i$. If positive, $u$ is left and $v$ right, otherwise swap them. A single cone estimate cannot be on both sides of this candidate. Skip consecutive repetitions when constructing each row's ordered vertex list. Beyond $h_a$, consecutive row segments $e_1,e_2$ with both $|e_1\times e_2|>.65\lVert e_1\rVert$ and $|\operatorname{atan2}(e_1\times e_2,e_1\cdot e_2)|>.85$ reject the candidate. A row that hooks abruptly toward a return lane can fail this test.

| Evidence | Exact acceptance condition |
|---|---|
| Freshness | An endpoint is fresh at unseen time $\le.36$ s. At least two distinct fresh IDs on each side across the path, and at least one gate with both endpoints fresh. |
| Measured width | Take the median $\hat w=\operatorname{median}\vert w_i^s\rvert$ of gates with **both** endpoints fresh. Record side anchors only for gates within $h_a$ of the rear axle. |
| Width jump | With a previous width, if $\vert \hat w-\bar w\vert >.25$ m, require at least two distinct fresh IDs per side among the near anchors. Alternatively the root satisfies $\vert p_{1y}\vert \le.24(p_{1x}+.16)$ and each side supplies at least two distinct fresh cones observed at least twice each on gates within 1.20 m of the root midpoint. The running policy enables this jump check. |
| Handover from one row | If the previous successful mode was one-row and $\Delta_y>.20$ m, each side also needs at least two fresh cones **each observed at least twice** among the near anchors. |

On success, store the near anchors, reset elapsed time and distance since a bilateral path to zero, and update

$$
\alpha=1-e^{-\Delta t/.4},\qquad \bar w\leftarrow\hat w\quad\text{on the first measurement},\qquad
\bar w\leftarrow\bar w+\alpha(\hat w-\bar w)\quad\text{thereafter}.
$$

The fixed one-row mode uses the configured offset, 0.60 m by default. The remembered mode uses $\bar w/2$ when available and the configured default otherwise. A one-row success preserves the last width. Outside bilateral success the timers advance by $\Delta t$ and $\lVert t\rVert$ (by $v\Delta t$ with odometry off). They report how long the car has relied on one boundary. A continuously supported one-row path can continue for any duration. A manual restart that constructs a new policy or a discontinuity that clears it discards the width estimate. [Evidence and width](../../cone_policy/src/cone_policy/policy.py#L440) · [Accepted-path state update](../../cone_policy/src/cone_policy/policy.py#L929)

## Follow a boundary when bilateral support runs out

If the gate search yields no pursuit target, try anonymous cone chains. The planner tests both side assignments and only saves the winning chain's side on those local cone IDs. Only participating IDs receive these labels. The next capture reassesses the evidence. A supported gate path takes priority as soon as both rows qualify again.

![Mirrored cold starts alongside a perturbed row and the two offset settings on a previously measured 1.6 m track](policy-tutorial-assets/plan-one-row.png)

*In A and B the coordinates are mirror images. The current implementation selects IDs 1, 2, 4, 5, 6 and skips the knocked third cone. The second stationary sighting produces targets at $y=+0.187$ and $-0.187$ m. In C an earlier 1.60 m two-row passage established the width. Keeping only the left row at $y=.80$ gives a centerline at $y=.20$ for the 0.60 m fixed offset and $y=0$ for the 0.80 m remembered offset.*

**Build multiple chains.** From local cone estimates keep $-.7\le x\le4.5$, $|y|<3$ and unseen time $\le.85$ s, sorted by increasing $x$. Each point with $x\le1.85$ can start a chain with score 0 and heading 0. Append a point if its forward increment $\Delta x\ge.08$, gap $.20\le g\le1.8$ m, and link heading $|\theta|=|\operatorname{atan2}(\Delta y,\Delta x)|\le1.38$. Stop scanning backwards through the sorted predecessors once $\Delta x>1.8$. The wrapped heading change $b$ must be at most .90 rad for the first link or $.45+.32g$ for subsequent links. Each extension adds $.30+.35g-.95b^2$ to the chain score. Keep the five best partial chains **per ending point** and consider completed chains with at least three vertices. This permits different cone spacings or a skipped outlier without assuming each neighboring pair is consecutive on the row.

**Fit local position and tangent.** A chain must span at least .90 m between first and last points. It needs two fresh cones observed at least twice each if it contains a remembered side anchor. Without an anchor it needs three fresh cones when cold starts are enabled. With VO or VIO each must have at least two sightings. In explicit Off mode all three must be distinct accepted observations in this exposure. The lower-level `allow_cold=False` option requires at least one anchor. Use chord stations $s_0=0$, $s_i=s_{i-1}+\lVert p_i-p_{i-1}\rVert$. At each $i$ fit a two-coordinate quadratic on up to five consecutive vertices. With zero-based indices and $n$ vertices the window starts at $\max(0,\min(i-2,n-5))$. For $u_j=s_j-s_i$, solve

$$
D_j=[1,u_j,u_j^2],\qquad B=\arg\min_B\sum_j\lVert p_j-D_jB\rVert^2.
$$

With more than three fit points, compute $a_j=\min(1,.075/\lVert p_j-D_jB\rVert)$, taking $a_j=1$ at zero residual. Refit once by minimizing $\sum_j a_j\lVert p_j-D_jB\rVert^2$. The fitted point $f_i=B_0$ and tangent angle $\theta_i=\operatorname{atan2}(B_{1y},B_{1x})$ give left normal $n_i=(-\sin\theta_i,\cos\theta_i)$. This downweights a deviating cone in a longer fit even if it survives chain selection.

**Test both offset paths.** For a boundary on the left use $\sigma=+1$ and for one on the right use $\sigma=-1$. Let $o$ be the selected offset and $d_0=(f_0-r_0)\cdot n_0$. The candidate center vertices are $c_i=f_i-\sigma o n_i$.

| Check | Rule |
|---|---|
| Side | Every existing anchor in the chain must agree with $\sigma$. For an unanchored chain require $.22\le\sigma d_0\le o+.60$ m and $\vert \theta_0\vert \le.83$ rad. The near tangent supplies the reference for the vehicle's placed side. |
| Reachability | Keep centers with $c_{ix}>-.16+.045$. Need at least two, the first at $x\le1.9$, and every retained forward increment strictly greater than .02 m. Prepend the rear axle to these centers. |
| Steering and clearance | Require a forward pursuit target, a clear commanded body sweep, and every path segment at least .20 m from every local cone. A target far to one side raises the curvature used for speed selection. All local cone estimates participate as obstacles, including those omitted from the fit. |
| Opposite interpretations | With cold start enabled, reject the winner if an opposite-side candidate scores strictly above best minus .45 **and** differs in steering by more than .11 rad. With cold start disabled, any surviving opposite side is ambiguous. |

Use full-radius row candidates if available, otherwise use the short candidates. Within the selected group apply the opposite-side ambiguity check to the winner of

$$
J_{\rm row}=J_{\rm chain}+.12\min(3,N_{\rm anchors})-.45|d_0-\sigma o|-2.3|y_{\rm target}-y_{\rm ref}|-2\,\operatorname{mean}_i\lVert f_i-p_i\rVert.
$$

Here $y_{\rm ref}$ is the transported prior pursuit target's lateral coordinate, or zero. A winning one-row path stores side anchors for its chain IDs and returns `supported_boundary_row`. A gate path returns `supported_gate_path`. With the default settings, failure of both searches clears the prior path and returns zero wheel targets with `insufficient_forward_corridor`. If bounded continuation is enabled and eligible, the planner first tests the saved path against fresh measurements of its original cones, remaining stopping distance and clearance. A passing path yields `path_continuation` with a speed cap. Otherwise the same stop applies. The previous-mode flag retains the most recent successful gate or boundary mode. [Chain search and robust fit](../../cone_policy/src/cone_policy/policy.py#L506) · [Side hypotheses, clearance and ambiguity](../../cone_policy/src/cone_policy/policy.py#L559)

On the classroom handover course, the unpaired car followed a row across the unmarked edge at station 4.85 m while still clearing every cone. With paired cross-sections at the row transitions, the same policy finished at 11.35 m. The planned row comes from local cone evidence. Only the evaluator sees the surveyed edge used to measure departure. [Compare the two trajectories](classroom-handover.md#measured-in-isaac) · [Bounded continuation experiment](path-continuation-study/README.md)

## Turn a candidate path into steering, then check the moving body

![Pure pursuit on left and right paths and a cone hit by the front corner in a turning sweep](policy-tutorial-assets/plan-pursuit.png)

*The left and right paths come from the planner on curved two-row layouts. The dashed circle is the 1 m lookahead around the rear axle. The steering requests are +4.4° and −4.3°. The third panel is a separate constructed case. The cone lies on the front-right corner after 0.40 m at +0.42 rad steering, although the cone center is over 0.25 m from the rear-axle arc.*

**Pure pursuit.** The preferred wheel target is a lookahead-*circle* intersection. When a credible path ends inside that circle, its final supported point becomes the wheel target. Walk polyline segments in order from the rear axle. With segment start $p$, end $q$, $a=p-r_0$, $d=q-p$, compute

$$
A=d\cdot d,\quad B=a\cdot d,\quad D=B^2-A(a\cdot a-L_d^2),\quad
u=\frac{-B+\sqrt D}{A},\quad T=a+ud.
$$

Skip $A\le10^{-10}$ or $D<0$. Use the displayed root when $0\le u\le1$ and $T_x>.10$ m. Take the first qualifying segment. When every path vertex lies inside or on the circle and there is no qualifying intersection, use $T=p_N-r_0$ if $T_x>.10$ m. The logged target is $T+r_0$ in chassis coordinates. The effective lookahead $L_{\rm eff}=\lVert T\rVert$ is the straight-line distance from the rear axle. For a short bilateral path the selected point is the final measured gate midpoint. For a short one-row path it is the final supported offset center. Its lateral coordinate equals $T_y$. The unbounded curvature and the commanded road-wheel angle are

$$
\kappa_{\rm pursuit}=2T_y/L_{\rm eff}^2,\qquad
\delta=\operatorname{clip}(\arctan(L\kappa_{\rm pursuit}),-.45,.45).
$$

Positive $\delta$ turns left. An empty path or the absence of both a valid intersection and a usable endpoint returns zero steering and no target. The calling planner then tries its next available geometric option or stops. Path validation uses the **clipped** steering angle and its achievable turn radius.

**Whole-body clearance.** The sweep is a proposed-command check before accepting a gate or boundary path. It complements the midpoint/offset segment checks. Use $k=\tan\delta/L$ and $s\in[0,s_{\rm sweep}]$. In rear-axle coordinates the rectangle extends from −0.12 m to +0.44 m lengthwise and ±0.145 m laterally. Treat each cone flange as a disk of radius 0.0425 m.

* When $|k|<10^{-8}$ the swept region is an extended rectangle in chassis coordinates. For cone $(x,y)$ let $g_x=\max(0,r_{0x}-.12-x,x-(r_{0x}+s_{\rm sweep}+.44))$, $g_y=\max(0,|y|-.145)$. All cones must satisfy $g_x^2+g_y^2\ge.0425^2$.
* Otherwise the rear-axle position and heading are $r(s)=r_0+(\sin(ks)/k,(1-\cos(ks))/k)$ and $\theta(s)=ks$. Let $R_c=\sqrt{.44^2+.145^2}$. Only cones within $s_{\rm sweep}+R_c+.043$ of $r_0$ can interfere. If none are nearby, the sweep passes.
* Start with sample spacing .06 m. With $N=\max(1,\lceil s_{\rm sweep}/\mathrm{spacing}\rceil)$ use the $N+1$ equally spaced endpoints and intermediate poses. Express each nearby cone at each sample as $(x_b,y_b)=R(-\theta)(p-r(s))$. Along-body and across-body gaps are $g_x=\max(0,-.12-x_b,x_b-.44)$, $g_y=\max(0,|y_b|-.145)$. Take $c=\min_{p,s}\sqrt{g_x^2+g_y^2}-.0425$. A sampled $c\le0$ vetoes this candidate, including exact flange tangency on a curved sweep. Finer samples can still distinguish a flange brush from a cone centre entering the body. The veto persists across refinements. With no overlap witnessed, $c>\frac{s_{\rm sweep}}{2N}(1+R_c|k|)$ certifies a clear path because even the outer corner cannot cover the remaining gap between samples. Otherwise retry with .015 m and then .003 m spacing. An inconclusive final bound rejects the path.

The capture log records what the planner learned from these tests under `policy.cone_contact`. A rejected sweep with a cone centre in or on the sampled rectangle counts as `cone_center_in_footprint`. A witnessed flange overlap with positive centre clearance over the entire sweep counts as `possible_flange_brush`. On a curve the same inter-sample bound above must certify that centre clearance. The remaining uncertified cases count as `clearance_uncertain`. The three counts live under `rejected_sweeps`. For example, `possible_flange_brush: 2` with `selected_sweep: "clear"` means two candidate checks found a possible brush and the planner chose a clear arc. Both rejected sweeps could have encountered the same cone. `selected_sweep` is `"clear"` on a planner-selected driving arc and `null` when no arc was selected. Consult the outgoing command for the final wheel action.

[Circle intersection and wheel angle](../../cone_policy/src/cone_policy/policy.py#L387) · [Segment and body clearance](../../cone_policy/src/cone_policy/policy.py#L158)

## Set the requested speed

![Fixed and adaptive lookahead versus estimated speed, and an example of curvature and horizon speed limits](policy-tutorial-assets/plan-speed.png)

*A 1 m radius curve contributes a 1 m/s curvature limit. A shorter visible path can call for an even lower speed. The orange example at 1.5 m/s corresponds to a supported path length of about 1.25 m. The smallest applicable limit wins.*

Fixed mode requests a constant cruise speed and wheel radius. Both driving modes apply the target limits below on each supported capture. The shipped startup profile sets a 1 m/s ceiling for both the policy constructor and launcher. The policy constructor accepts a finite cruise speed in $(0,10]$ m/s, a finite positive one-row default offset, and offset mode `fixed` or `remembered`. Invalid configuration raises an error before driving.

For *either* speed mode, calculate the path length $S=\sum_j\lVert p_{j+1}-p_j\rVert$ and preview curvature. Sample the polyline by linear interpolation in arc length from 0 to $s_p=\min(3,S)$ using $N=\max(2,\lfloor s_p/.50\rfloor)$ equal intervals. For each consecutive triple let $a,b$ be its two segment vectors. Its unsigned three-point circle curvature is

$$
k_i=\frac{2|a\times b|}{\lVert a\rVert\lVert b\rVert\lVert a+b\rVert},\qquad k_{\rm preview}=\max_i k_i.
$$

Set the triple's curvature to zero when the denominator is at most $10^{-12}$. For both modes, two limits depend on the selected wheel target,

$$
v_{\rm distance}=v_{\rm cruise}\min(1,L_{\rm eff}/L_d),\qquad
v_{\rm target}=\sqrt{1.0/\max(|\kappa_{\rm pursuit}|,.001)},\qquad
v_{\rm fixed}=\min(v_{\rm distance},v_{\rm target}).
$$

For example, a credible straight that ends 0.80 m from the rear axle with a 1 m preference and a 1 m/s cruise gives a 0.80 m/s request. On a full-length target requiring curvature $1.44$ m⁻¹, the lateral acceleration budget caps the same cruise at 0.83 m/s. Both limits are recomputed at the next capture. Driving records expose the requested radius as `preferred_lookahead_m`, the effective radius as `lookahead_m`, and the two speed ceilings as `lookahead_speed_limit_m_per_s` and `target_speed_limit_m_per_s`. With no target, the speed command is zero and both ceilings are null.

The two ends of the marked shuttle provide worked examples of these limits in closed-loop driving. [Target distances, speeds and clearances at the U-turns](preferred-lookahead-study/first-uturns.md)

In adaptive mode also compute

$$
\begin{aligned}
k_{\rm safe}&=\max(k_{\rm preview},|\kappa_{\rm pursuit}|,.001),&
v_{\rm curve}&=\sqrt{1.0/k_{\rm safe}},\\
v_{\rm horizon}&=\sqrt{2(1.6)\max(.05,S-.55)},&
v_{\rm accel}&=v+1.5\Delta t,\\
v_{\rm request}&=\min(v_{\rm fixed},v_{\rm curve},v_{\rm horizon},v_{\rm accel}).
\end{aligned}
$$

The curvature limit budgets 1.0 m/s² lateral acceleration, the horizon limit uses a 1.6 m/s² stopping model, and the acceleration limit allows an increase of 1.5 m/s². For example, with $v=.6$ m/s, $\Delta t=1/30$ s, $k_{\rm safe}=1$ m⁻¹, $S=1.25$ m and a 2.5 m/s cruise ceiling, the three limits are 1.00, 1.50 and 0.65 m/s. The request is **0.65 m/s**. These are the geometric planner's proposals. Sensor freshness, delivered-motion validity and optional reposition recovery can still override the outgoing commands. [Path preview curvature](../../cone_policy/src/cone_policy/policy.py#L419) · [Speed selection](../../cone_policy/src/cone_policy/policy.py#L820)

<a id="gaze"></a>

## Choose where the camera looks on the next exposure

The steering target asks “which axle arc should I drive now?” The pan target asks “where on this path do I want to see farther ahead?” The wheels steer about the rear axle. Camera bearings are measured from the pan shaft. With fixed steering and the shipped 1.0 m camera and wheel radii, both calculations start from the same point on the path. A positive steering angle turns the road wheels left. A positive normalized pan command rotates the camera left. The wheel planner runs first. The gaze rule uses the planner’s path and cone estimates, the estimated shaft angle at exposure and the freshness of the detector result. Pursuit-preview also uses the accepted chassis increment.

![Left, right and short paths illustrate the signed bearing from the shaft to the 2 m preview point or endpoint.](policy-tutorial-assets/pan-geometry.png)

### Compute the preview bearing

Walk the path vertices $p_0,\ldots,p_n$ from its first vertex, the rear axle, subtracting $\|p_{i+1}-p_i\|$ from a 2.0 m distance budget. For a remaining distance $d$ inside a segment of length $\ell$, take $g=p_i+(d/\ell)(p_{i+1}-p_i)$. Use $g=p_n$ if the polyline ends first. The measured mount places the neutral pan pivot at $a=(-0.135,0,0.340)$ m. The archived examples on this page used $a_x=-0.080$ m. For $g_x-a_x>0.05$ m the target is

$$
\theta_P=\operatorname{atan2}(g_y-a_y,g_x-a_x).
$$

The ordinary preview bearing is available for a path with at least two points and a target more than 0.05 m forward of the pivot. The search tests **path support** separately. It requires a fresh detector result, planner state `driving` and at least two selected path points. The final wheel interlocks can still hold the vehicle.

### Predict the next bearing from the pursuit-preview point

The shipped camera radius is `pan.pursuit_preview_radius_m = 1.0`. Fixed wheel lookahead also requests 1.0 m. Adaptive wheel lookahead requests the current speed-dependent radius of 0.75–1.60 m, while the camera still requests its own 1.0 m radius. Set the camera radius to zero to use `policy.target` directly at every capture, as in older profiles.

With a positive independent camera radius, $g$ is the first usable forward intersection between that rear-axle circle and the selected polyline. If the whole path lies inside the circle, $g$ is the final supported point. If the path reaches the circle but no forward intersection passes the wheel geometry’s forward-distance check, $g$ is the supported wheel target. The pan record identifies which case applied in `preview_target_source`. It stores $g$ in `preview_target_xy`, the effective requested radius in `preview_requested_radius_m`, and the distance from the rear axle to $g$ in `preview_actual_radius_m`. These distances are measured before the lateral shift and motion prediction. Coordinates below use chassis $(x,y)$, with left positive.

1. Find $g$’s station along the selected polyline. Sample the path at three equally spaced stations around it. The spacing comes from `pan.curvature_sample_m`, 0.40 m by default. Slide the window inward at either end and shorten it when the whole path is shorter than 0.80 m.
2. For successive sample displacements $u,v$, compute signed local curvature $\kappa=2(u_xv_y-u_yv_x)/(\|u\|\|v\|\|u+v\|)$. A left bend has positive curvature and a straight or degenerate triple gives zero. The tangent $t=(t_x,t_y)$ is the normalized derivative of the quadratic through the three samples, evaluated at $g$’s station. The left normal is $n=(-t_y,t_x)$.
3. Move the gaze point laterally to $g_b=g+d\,n$, where $d=\operatorname{clip}(K\kappa,-h,h)$. The gain `pan.curvature_gain_m2` supplies $K$, 0.25 m² by default. A curvature of $-1$ m⁻¹ therefore shifts gaze 0.25 m right if the inside half-width $h$ permits it.
4. Predict one capture ahead by repeating the most recent accepted chassis increment $(\Delta x,\Delta y,\Delta\psi)$. A world-fixed point has predicted coordinates $g_{k+1}=R(-\Delta\psi)\big[g_b-(\Delta x,\Delta y)\big]$. With no accepted increment, use $g_{k+1}=g_b$. Subtract the physical shaft pivot $a$ **after** this transformation. The gaze bearing is $\operatorname{atan2}(g_{k+1,y}-a_y,g_{k+1,x}-a_x)$ when the point is more than 0.05 m ahead of the pivot.

The width cap uses the planner’s selected inside boundary. For a gate, identify its inner endpoint using the direction of travel through that gate. For a single row, use the selected chain when the planner puts that row on the inside of the bend. The cone must have been seen within 0.36 s, and a single-row cone estimate needs at least two associated observations. The locality threshold is `pan.boundary_support_radius_m`, 0.75 m by default. It applies both to the gate midpoint or inferred center’s distance along the path from the pursuit station and to the cone’s longitudinal separation from $g$ along $t$. Among eligible cones on the inward side, choose the one closest in that longitudinal direction.

Let $r$ be the cone’s inward distance measured perpendicular to $t$, and let $f$ be `pan.max_lateral_width_fraction` (default 0.50, allowed range 0–0.50). A gate supplies its full width $W$ projected onto the same normal, giving $h=\min(r,fW)$. For a single inside row, use $h=2fr$. With no eligible measured inside cone, use $f$ times the remembered corridor width, or $f$ times the nominal 1.20 m width before a measurement exists. The log records the cone ID, cap source, signed curvature, offset and predicted point. [Gaze geometry](../../cone_policy/src/cone_policy/pursuit_gaze.py) · [Closed-loop camera comparisons](camera-pan.md)

Applying this rule offline with the film’s −80 mm shaft position at capture 960 gives $g=(0.83965,-0.02641)$ m. The path is nearly straight there ($\kappa=+0.00030$ m⁻¹). Repeating the recorded chassis increment gives $g_{k+1}=(0.80610,-0.02478)$ m and a bearing of **1.60° right**. The original drive used ordinary 2 m preview and requested **2.80° right** at that exposure. [Recorded capture data](../.local/runs/autonomy-20261129T151450Z-dgykdlhz/frames.jsonl)

### Choose the normal aim

| Rule | Target before the common search takes over |
|---|---|
| `fixed` | Aim straight ahead. With search enabled, this mode also drives the shaft during a loss episode. |
| `preview` (shown in the film) | Use the 2 m path bearing. Aim at center on a fresh view without a usable supported preview. |
| `pursuit-preview` (default) | Use the predicted bearing to the curvature-biased point on the selected path. Aim at center on a fresh view without a usable supported prediction. |
| `coverage` | Choose the best view of retained cones with eligible bearings. Aim at center if none qualify. |
| `hybrid` | Score visible cones with a preference for the 2 m preview bearing when supported. With cones only, use coverage. With just a supported preview, use its bearing. Otherwise aim at center. |

For each cone estimate relative to the shaft, let $r_i=\sqrt{x_i^2+y_i^2}$, $\beta_i=\operatorname{atan2}(y_i,x_i)$ $t_i$ be seconds unseen and $n_i$ be its observation count. Include $x_i>0.05$, $0.30\le r_i\le4.5$, $t_i\le1.2$. Its weight is

$$
 w_i=(1\text{ if }n_i\ge2,\text{ else }0.5)\,
 e^{-t_i/0.8}\,(1.35\text{ if }x_i\le1.8,\text{ else }1).
$$

Search $\theta=-60^\circ,-57^\circ,\ldots,60^\circ$. Let $h=\arctan(W/(2f_x))$ be the calibrated RGB half field of view and $e_i=|\theta-\beta_i|$. Visibility $v_i$ is zero at $e_i\ge h$ and otherwise

$$
v_i=\min\left(1,\frac{h-e_i}{\min(12^\circ,h)}\right)
       \left(1-0.20(e_i/h)^2\right).
$$

Maximize the weighted average $\sum w_i v_i/\sum w_i$ minus the penalty $0.045(\theta/60^\circ)^2+0.04|\theta-q_k|/60^\circ$. When hybrid has a supported path also subtract $0.75((\theta-\theta_P)/h)^2$. A nonfinite or nonpositive capture interval, a nonfinite angle, or a horizontal half field of view outside $(0,\pi/2)$ raises a pan input error. Score ties prefer the candidate closer to estimated pan $q_k$, then closer to center, then the first candidate on the grid.

### Search after losing a supported path

All five rules share the same finite search. The first unsupported exposure in a new scene starts the sensor-time clock at zero. After a supported exposure, each subsequent unsupported capture adds its elapsed interval. Missing and stale detector results count toward the same loss episode. During the initial 0.50 s, a fresh view uses the selected rule’s normal aim and a stale view holds the previous issued target.

![Hairpin steering target and inward camera aim at left. At right, the independently recorded shaft angle during a complete 30 Hz preview search on the angled start.](policy-tutorial-assets/pursuit-search.png)

The diagram shows the order of the four stops. Actual motion begins from the current pan angle. With the defaults, the controller visits **+60°, −60°, +60°, −60°**. Each left–right pair counts as one cycle. Each one-second hold starts on the first exposure where both the issued command and the estimated shaft angle have reached that stop. After the last hold, the shaft returns to center and parks for the rest of the loss episode.

A fresh supported path at any stage immediately restores the selected rule and resets the cycle count for a later loss. The shaft follows the new command at the normal rate limit. Wheel stop and recovery checks run independently throughout. In `frames.jsonl`, inspect `pan.path_supported`, `pan.lost_s`, `pan.search_phase` and `pan.search_extrema_completed` alongside `pan.estimated_angle_rad`.

Set `pan.search_cycles` in the startup TOML to choose the cycle count. Zero disables searching. With `fixed` and zero cycles, the runner uses a stationary mount and omits the pan command. The start delay, hold duration and travel bound come from `pan.search_delay_s`, `pan.search_hold_s` and `pan.limit_deg`. [Search and ordinary aiming](../../cone_policy/src/cone_policy/pan_policy.py) · [Results on the driving courses](camera-pan.md)

### Smooth the requested angle and estimate the shaft

`Chosen angle → ±60° clamp → ordinary aim filter or rate-limited search step → normalized target → estimated shaft angle at exposure`

For ordinary preview, pursuit-preview, coverage and hybrid aiming, let $b$ be the previous **issued** pan target in radians and $\theta_d$ the chosen bearing clipped to $\pm\pi/3$. If $|\theta_d-b|\le1.25^\circ$ retain $b$. For a larger error use

$$
b^+=b+\operatorname{clip}\left((1-e^{-\Delta t/0.16})(\theta_d-b),
      -75^\circ\Delta t,\;75^\circ\Delta t\right),\qquad u_\mathrm{pan}=b^+/(\pi/3).
$$

Fixed-forward aiming and the search use the same 75°/s command slew limit and take the exact remaining step when they can reach the target. This lets the shaft settle exactly at a mechanical stop or at center. Here the 75°/s rate is converted to radians/s in the implementation. The goBILDA model then targets $q^*=(\pi/3)u_\mathrm{pan}$. Model speed is $\omega=115(2\pi)/60$ rad/s $=690^\circ/\mathrm{s}$. From application time $t_a$ up to the next target,

$$
q(t)=q(t_a)+\operatorname{clip}(q^*-q(t_a),-\omega(t-t_a),+\omega(t-t_a)).
$$

The command-only estimator starts centered, schedules the new target in the exposure clock at $t_k+D$ (integer nanoseconds), and evaluates the piecewise history at each needed image/IMU timestamp. Submission requires an ordered integer application time and a normalized command in $[-1,1]$. A repeated target keeps its existing trajectory. The estimator uses earlier targets up to their replacement times. The right-hand rate is $\pm\omega$ while slewing and zero after reaching a target. At 30 Hz the policy can move its target at most 2.5° per capture, while the model can traverse that 2.5° in 3.62 ms. Position at a new exposure and velocity within an IMU interval can therefore tell different stories. A reposition reanchor clears the loss timer, dwell timer and completed-stop count while retaining the issued pan target. The mount survey locates the neutral optical midpoint. The horizontal shaft offset and loaded servo response still need measurement on the car. [Servo and transform](../../cone_policy/src/cone_policy/pan_servo.py) · [Command-only sensitivity](pan-servo-sensitivity.json)

<a id="restart"></a>

## When the car is stopped, decide whether it can resume

Without `--auto-recover` the ordinary planner reevaluates every capture. Loss of a path can clear when fresh geometry returns. A latched screened-motion failure continues to inhibit driving. A manual restart constructs fresh local state, including a fresh width estimate. The optional recovery supervisor can be enabled only for the **current** policy, a **calibrated** camera, **VIO** and the **current screened** mode. It preserves the authorization of a car that stopped autonomously. A deliberate external operator hold belongs to the surrounding vehicle system. This supervisor uses camera and IMU signals only. The evaluator's hand-motion flag, exact release time and simulator position are excluded from its decisions. [Supervisor](../../cone_policy/src/cone_policy/reposition_recovery.py) · [Invocation restrictions](../autonomy/run.py)

`Depth plane + previous resting height → grounded / still / handling evidence → reset scene when settled → confirm fresh path → ramp drive`

![An ordinary stop can return through Waiting. A handled car reanchors in Reacquiring before either route can resume through Ramping.](policy-tutorial-assets/recovery-states.png)

### Find the floor and remember the resting height

![Examples of three fitted floor planes relative to the resting chassis and the tight return-to-height band.](policy-tutorial-assets/ride-height.png)

Sample a 15-column × 10-row grid spanning $0.10W\ldots0.90W$ and $0.43H\ldots0.79H$ (integer indices). Back-project each aligned depth as above using the exposure's panned RGB transform. Keep optical depth $>0.15$ m, chassis $0.32<x<3.5$ m and $|y|<1.8$ m. At least 40 points are required. Fit a plane $z=ax+by+c$ by least squares with rows $A_i=[x_i,y_i,1]$.

1. For three fits require at least 30 retained points and design rank 3. For each fit compute $e_i=|A_i[a,b,c]^\top-z_i|$ over all candidate points. The next mask uses $e_i\le\max(0.012,2.5\,\mathrm{median}(e))$ m.
2. On the last residuals take $e_i\le0.018$ m. Require support $\ge\max(40,0.6N)$, forward span $\ge0.24$ m and lateral span $\ge0.35$ m. Refit on this final mask. Otherwise the return is ungrounded with unknown height and tilt.
3. The estimated floor-height error is $h_f=-c$ and tilt is $\gamma=\arctan\sqrt{a^2+b^2}$. **Grounded** requires $|h_f|\le0.032$ m and $\gamma\le7^\circ$. A missing plane by itself does not constitute positive lift evidence.
4. While sensors are sound, grounded and not flagged relocated, gather the resting height during driving/ramping. Retain at most 32 samples from the last 0.65 s. A median reference $h_0$ requires at least five samples spanning $\ge0.10$ s with median absolute deviation $\le0.0025$ m. Waiting, stationary and lacking a reference, the supervisor may complete an existing pre-stop history if the new height is within 0.008 m of its median.
5. Once external movement is confirmed, require a grounded measurement within **8 mm** of the frozen $h_0$. Clear the height-return window if it departs. Keep 0.23 s of good samples and require span $\ge0.16$ s with $\max h_f-\min h_f\le0.003$ m. The return gate passes by default before relocation, except that a parked departure from a known reference already blocks it. A 20 mm quiet hover can pass the broad 32 mm test and still fail the 8 mm return test.

### Recognize lifting, sliding and quiet motion

`Raw VIO displacement magnitudes + compensated gyro/force extrema + floor history → motion and quiet timers`

Compute $s=\|d_{xy}\|/\Delta t$ and $\Omega=|d_\psi|/\Delta t$ from finite **raw chassis** VIO. The motion screen may already have stopped the wheels. Interval integrity requires finite $0.3\Delta t_0\le\Delta t\le\min(1,2.5\Delta t_0)$, a nonempty IMU batch, finite force/gyro components, ordered ticks not after exposure, and gaps from the preceding exposure, between ticks, and up to exposure no longer than $2.5/f_\mathrm{gyro}$. The first batch has no preceding exposure. A failed interval is a persistent `inconsistent_sensor_interval` fault.

For a parked car, rotate successive translations into one common frame using **all** intervening yaws. Maintain only the window younger than 0.21 s, omit the largest translation from its sum, and omit that interval from its elapsed duration $\tau$. Coherent translation is present if $\tau\ge0.09$ s and $\|\sum_{i\ne j}R(\psi_{\rm accumulated,i})d_{xy,i}\|>\max(0.004,0.020\tau)$ m. An invalid increment or nonparked observation clears this window. Here parked means `handling`, `reacquiring` or `waiting` after rest has been established. This catches a slow slide and discounts a single VIO jump.

**Still** requires valid VIO, $s\le0.040$ m/s, no coherent translation, $\Omega\le0.15$ rad/s, $\max\|\omega_\mathrm{IMU}\|\le0.17$ rad/s, and $\max|\|f_\mathrm{IMU}\|-9.80665|\le0.65$ m/s². The extrema are over the current compensated batch. **Stable** adds sound sensor timing, grounded floor and returned resting height. Its continuous timer resets as soon as a condition fails.

| Evidence | How it changes the state |
|---|---|
| Sustained elevation | A measured height exists, and either the broad floor test fails or a parked waiting/handling/reacquiring car departs $h_0$ by more than 8 mm. Accumulate continuously for at least 0.06 s to mark a lift and relocation. |
| Faster slide or rotation | In reacquisition or in waiting after rest, select intervals with valid VIO and either $0.10<s<3$ m/s or $0.25<\Omega<4$ rad/s. Compose their planar increments in a common frame. Require $\ge0.06$ s and either net travel $\ge0.025$ m or absolute accumulated yaw $\ge0.045$ rad. A break clears the accumulation. |
| Slow slide | Coherent translation as defined above counts as external motion in waiting/reacquisition. It blocks stillness during handling too. Elevation or detected external movement marks the scene relocated and sends the supervisor to handling unless faulted. |
| Floor no longer grounded while driving/ramping | Enter waiting, clear the rested flag and path-confirmation timer. A waiting car becomes rested after $\ge0.12$ s continuously stable. |
| Handling, then stable for $\ge0.10$ s | Enter reacquiring, increment the local epoch, discard old target/path dwell and motion-latch reason. The controller reanchors the motion screen, constructs a fresh planner (cone estimates, side, path and width), and resets scene-specific pan search history. The live native tracker keeps its gravity epoch. |

### Allow forward motion again

`driving → waiting → handling → reacquiring → ramping → driving` is the demonstrated slide path. Waiting can also go straight to ramping if a lost path reappears with quiet, stable support. A sensor-integrity fault leads to `fault`. The detector can be seeing cones throughout these transitions.

* On a latched motion screen, only the first latch reasons `insufficient_recovery_support` and `recovery_budget_exhausted` are eligible for recovery through the handling logic. Other latch reasons set a fault. A usable command requires fresh detector input, valid delivered motion and positive planner speed.
* A driving/ramping car that has already driven and loses that support enters waiting and clears quiet/path dwell. Handling, fault, ungrounded or unreturned ride height suppress both speed and steer. Waiting/reacquiring also suppress both until the next gate opens.
* In waiting/reacquiring, require a supported positive path, at least two current points, raw stillness and a pursuit target. Track the key `(path_mode, boundary_side)` and the lateral target coordinate. Missing confirmation clears the dwell. Changed key or a target step $>0.18$ m restarts it. Both the path dwell and stable/quiet dwell must reach **0.23 s**.
* On resume enter ramping, clear lift/relocation flags and return-height history. From resume time $t_r$, cap requested speed by $v_\mathrm{cap}=0.20+0.8(t-t_r)$ m/s. When the cap reaches configured cruise and the policy requests positive speed, return to driving. Losing freshness while final processing is underway expires the input, cancels the path dwell and can return driving/ramping to waiting. Final actuation still enforces the output interlock.

![Real slide trial, including speed, supervisor state and dwell evidence. Handling truth is shaded only to evaluate the result.](policy-tutorial-assets/recovery-trace.png)

[Scrub the slide one capture at a time](policy-tutorial-assets/recovery-player.html). The recording uses a test-only eight-capture VIO dropout to create a reproducible stop. At capture 370 the motion bridge exhausts its budget. External movement starts at 388. The supervisor recognizes handling at 393. The evaluator records placement and the first usable view at 441. At 447 the policy reanchors. At 455 the path dwell is still only 0.200 s. At 456 it reaches 0.233 s and issues **0.20 m/s**. The car resumed 0.50 s of **simulated** time after placement, 2.18 s of host time under that workstation load, and drove a further 11.72 m. With only camera and IMU evidence a still hand-held car can be indistinguishable from a grounded one within the tolerances of the floor measurement. [Recovery verification](../.local/runs/autonomy-20261129T150611Z-n5on1mh9/verification.json) · [Measured edge cases](reposition-recovery.md)

<a id="output"></a>

## Send the drive and steer commands

`Planner request → optional recovery hold/ramp → final detector age and motion check → command socket → scheduled target → plant`

The session reads the planner’s `speed_m_per_s` and `steering_rad`, applies optional reposition recovery and calculates camera pan. A matched result is fresh when $0\le t_\mathrm{host}-a_k\le\texttt{max_frame_age_ns}$. The motion screen checks age before using cone pairs. The planner checks it again before admitting points to the map. Missing, expired or future-dated evidence supplies zero new observations in every mode. A fresh result with zero detections can still drive a path supported by earlier valid observations. The session checks again at dispatch, including after recovery and pan scoring. If the result expires after points enter the map, those points age normally and the wheels hold for this capture. A hold persists through the end of dispatch. [Session contract](../../cone_policy/README.md#adapter-contract)

| At dispatch | Wheel targets sent |
|---|---|
| Missing or stale exact result, even if a path was found | $v=0,\ \delta=0$. |
| Odometry enabled and delivered increment invalid | $v=0,\ \delta=0$. This includes missing anchors, unsupported or latched motion. |
| Valid motion/fresh input but no supported planner path, or a recovery hold/fault | Both wheel targets zero. Fresh empty observations can briefly leave a supported path through cone memory, subject to the planner's age and evidence gates. |
| Fresh, supported, positive, recovery permits | Planner $v,\delta$, with any recovery ramp cap on $v$. Odometry-off mode bypasses the increment-validity interlock and uses its own planner assumptions. |

The message sent over the simulator's Unix socket is one newline-delimited JSON object per capture, containing the matching integer `sequence`, forward target `speed_m_per_s` and road-wheel target `steering_rad`. Active pan also sends `pan_command` in $[-1,1]$. It is computed separately from the final wheel stop. The renderer requires the expected sequence, a complete line, $0\le v\le10$ m/s, $|\delta|\le0.55$ rad and a finite in-range pan target when enabled. The planner itself caps its pursuit steering at 0.45 rad. The previous command used for the next motion prior is the **issued** one, including a zero or a cap. Run truth, evaluated pose and realized wheel speed are logged after send for scoring. The simulator protocol ends here as far as the policy is concerned. Converting these physical units into an ESC pulse width and a steering-servo position belongs to the vehicle adapter. [Final command checks](../../cone_policy/src/cone_policy/command_output.py) · [Dispatch](../autonomy/drive.py) · [Command reader](../autonomy/render_drive.py)

### Interpret what the car does after a command

![Actual launch and stop show requested speed stepping while the limited plant changes speed over several frames.](policy-tutorial-assets/command-plant.png)

For a nonnegative imposed capture-to-command delay $D$, application is at $s_k+D$. Before the first application the target is neutral. Targets stay ordered, and a change inside an integration interval splits that interval at its exact scheduled time. Delayed commands can be outstanding when a drive recording ends. `D=0` in the film. The measured host inference and callback times still appear in the timing diagram. The real vehicle would need send and exposure timestamps on a calibrated clock relationship.

In the **ideal** plant, rear-axle distance is $d=v\Delta t$ and curvature $\kappa=\tan\delta/L$. In the **limited** plant, split the interval into $N=\lceil200\Delta t\rceil$ substeps, subdividing at a target change if necessary. With length $h$,

$$
v_1=\operatorname{clip}(v_\text{cmd},v_0-3.0h,v_0+2.5h),\quad
\delta_1=\operatorname{clip}(\delta_\text{cmd},\delta_0-3.0h,\delta_0+3.0h).
$$

Use the endpoint averages $\bar v,\bar\delta$. For $\bar v\ne0$ clip $\tan(\bar\delta)/L$ to $\pm3.2/\bar v^2$. At zero speed use the geometric curvature directly. Set $d=\bar v h,\ \eta=d\kappa,\ c=d\,\operatorname{sinc}(\eta/2)$, where $\operatorname{sinc}(x)=\sin(x)/x$ and $\operatorname{sinc}(0)=1$. For the rear axle, $\Delta p=c[\cos(\psi+\eta/2),\sin(\psi+\eta/2)]^\top$ and $\psi'=\psi+\eta$. The logged axle-midpoint displacement additionally includes $(L/2)([\cos\psi',\sin\psi']^\top-[\cos\psi,\sin\psi]^\top)$. Zero commanded speed can therefore precede physical rest. [Command scheduler](../autonomy/command_timing.py) · [Vehicle integration](../autonomy/plant.py)

<a id="trace"></a>

## Trace capture 960 from an image to a command

| Stage | Value in this exposure | What to check |
|---|---|---|
| Time | 31.967 s of driving simulation, sensor timestamp 33.966666667 s | The 2 s sensor origin is shared with the IMU. |
| Depth observation A | Pixel (892.33, 266.66), depth 1.568 m, score 0.930 | The point is 1.448 m forward and 0.680 m right of the chassis origin. Nine observations survived in this capture. |
| Vehicle motion | Native chassis increment $(+0.033592,-0.000212,-0.001672)$ | The gyro/command prior was $(+0.033186,-0.000275,-0.001556)$. Current screen accepted native. |
| Geometry | Bilateral gate path, measured width 1.2968 m, remembered width 1.3190 m | The path begins at $(-0.16,0)$ and reaches $(3.062,-0.288)$ m. In this run the offset stays fixed while width is measured and logged. |
| Wheel pursuit | $L_d=1.00$ m, target $(0.83965,-0.02641)$ m | Relative to the rear axle the forward component is 0.99965 m. The signed angle is $-0.0169014$ rad or about 0.97° right. |
| Camera preview | Desired bearing $-0.048905$ rad, estimated exposure angle $-0.049059$ rad | The issued target stays inside the pan deadband. $u=-0.046848$ corresponds to about 2.81° right. |
| Send | `{"sequence":960,"speed_m_per_s":1.0,"steering_rad":-0.01690136,"pan_command":-0.04684777}` | Valid motion, fresh exact detector, no recovery override. The full-precision log is the source for these rounded values. |

Compare this with the opening of the same drive and its final stop. Frame 1 had valid cone surface points, yet native motion was awaiting an anchor. At the end of the recording, the sparse forward view yielded `insufficient_forward_corridor` and a zero wheel command. The archived preview rule requested center during that stop. With today’s defaults the shared search starts after 0.50 s of continuous path loss.

### Reproduce and audit the example

The film and numerical trace use the archived first preview run. To repeat its settings with the current controller, run the following from the `robot_sim` checkout. The temporary profile uses the film’s pan pivot and disables search to reproduce its return toward center on path loss. A new launch can vary in native feature tracking and timing.

```bash
sed -E -e 's/^search_cycles[[:space:]]*=.*/search_cycles = 0/' \
  -e 's/^pivot_xyz_m[[:space:]]*=.*/pivot_xyz_m = [-0.080, 0.0, 0.340]/' \
  .local/policy/cone_policy/policy_parameters.toml > /tmp/film-preview.toml
CONE_POLICY_PARAMETERS=/tmp/film-preview.toml python3 autonomy/run.py --course variable-s-regular --start-station-m 28 \
  --initial-y-m 0 --cone-layout missing --offset-mode fixed \
  --camera-model d455 --odometry vio --vio-motion screened \
  --fps 30 --plant limited --speed-m-per-s 1 --pan-rule preview \
  --command-delay-ms 0 --frames 1920 --timeout 720
```

The relevant `frames.jsonl` fields are `sequence`, `timing`, `observations`, `observation_details`, native `vo`, delivered `motion_used`, `policy.cone_estimates`, `policy.gate_cone_ids`, `policy.boundary_cone_ids`, `policy.path`, `policy.target`, `pan` and the issued `command`. Current runs also log `policy.cone_contact.selected_sweep` and `policy.cone_contact.rejected_sweeps`. The film predates these diagnostics. Optional recovery adds `recovery`. `pan-truth.jsonl`, `truth_xy_yaw`, known track layout, `plant` and external handling truth are evaluation inputs. The physical camera has command-only pan feedback.

The source snapshot for this film records controller `drive.py` SHA-256 prefix `84dc9e1984ba`, `policy.py` `498f3590266f`, `motion_filter.py` `d38ef3523730`, `reposition_recovery.py` `fb754b3ba886`, `pan_policy.py` `0f39823cff89` and `pan_servo.py` `0da481ab86bf`. These identify the implementation that produced the recording. The current source reads its tuning from the grouped parameter file. The film trace reports the original commands. The worked pursuit-preview calculation uses the recorded capture and its historical pan pivot. The cone detector checkout is `1a8583e01922`. Archived `--policy-version before-unified`, `before-split` and `original` select historical comparators. The equations here describe `current`. All illustrations and the run player travel with this Markdown file in `policy-tutorial-assets`. Workstation links to raw run evidence and sibling ROS repositories resolve in the shared workspace.

[Run arguments](../.local/pan-study-aligned/one-row-preview-1.json) · [Pinned artifacts and calibration](../.local/runs/autonomy-20261129T151450Z-dgykdlhz/setup.json) · [Original frame records](../.local/runs/autonomy-20261129T151450Z-dgykdlhz/frames.jsonl) · [Course verification](../.local/runs/autonomy-20261129T151450Z-dgykdlhz/verification.json)
