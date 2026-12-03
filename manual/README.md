# Drive the simulated Slash

From a terminal in this simulator checkout on the configured RTX workstation, run

```bash
./manual/run.py
```

Plug in the Logitech gamepad. For an F310 or F710, set the switch to **X**. Click the driving window and release both triggers before driving. The car starts from rest on the 145.62 m expanded circuit. **Tire grip** starts at **80%**. The **Max speed** slider sets the speed at full right trigger, from zero to **5 m/s** (18 km/h). Open **Driving controls and settings → Driving** to change either slider while driving. Lowering the speed limit lets the vehicle decelerate under its current tire grip. The launch options `--max-speed` and `--grip` set the initial slider positions.

| Action | Logitech in X mode | Keyboard |
|---|---|---|
| Steer | Left stick | A / D or left / right arrows |
| Set forward speed | Right trigger, proportional | W or up arrow for full throttle |
| Brake | Left trigger | S, down arrow or Space |
| Reverse | Hold B and squeeze the right trigger | Hold R |
| Pan the onboard camera | Right stick horizontally | Hold Q / E for left / right, Home to center |
| Choose view | Y cycles available views | 1 camera, 2 raw cones, 3 filtered cones, 4 track, 5 external |
| Enter or leave fullscreen | Fullscreen button | F11. Tab reveals or hides controls |
| End session | Close the window | Esc in windowed mode |

The left stick has a 2% center trim to absorb resting drift. Steering then increases continuously, with finer wheel-angle control near center and full lock at the ends of travel. At 10%, 25% and 50% stick travel, the requested front-wheel angles are about 0.54°, 1.76° and 5.43°. Full lock is 25.8°. The curve stays consistent as speed changes. Keyboard steering requests full left or right.

Both front wheels show the steering angle the planar model has reached, including while parked. Each tire rolls according to its hub’s travel along the direction the wheel points. The outside front wheel therefore spins faster through a turn. On a straight, each 105 mm tire makes one revolution per 330 mm of travel.

You can also click the view buttons. Release the throttle to decelerate. Losing window focus or disconnecting the controller releases the drive command. **Reset to start** returns your car to its starting pose at rest. Your speed and grip settings stay selected. Driving across a cone is possible in this version.

To put an off-road car back on the course, open **Driving controls and settings → Driving** and click **Pick up and return to track**. A moving car brakes first. The simulated hand lifts the camera tower 45 cm and carries the car 30° nose-down to the nearest centerline, facing the direction of travel. It eases the tilt to 20° to clear the front bumper, touches down on the front tires, then lowers the rear tires until the chassis is level. On an open track it leaves enough room at either end for the whole car.

Use **External** to watch the wheels touch down from a level viewpoint, or **Camera** to follow the onboard view. The sensor streams and policy history continue through the pickup, so you can see how the selected odometry mode handles the move. If you held the throttle through set-down, release and press it again to drive. Autonomous waits for a decision from a post-landing capture. If the policy reports **manual restart required**, use **Policy overlays → Restart policy here**.

## Camera, external viewpoint and tracks

Open **Driving controls and settings → Cameras**, select **RealSense D455**, **OAK-D Pro FF**, **OAK-D Pro FF 97°** or **ZED 2i**, then click **Start new run**. The same window stays open while Isaac loads the selected housing, optics and IMU. The car returns to the start grid. Each run has its own recording and capture generation. Odometry and the cone map initialize from the new exposures.

The window keeps its size, fullscreen state, settings tab, overlays and driving controls, including pan, external viewpoint and pace-car settings. The new run uses the loaded track, cone rows and selected odometry mode. In Manual, release and reapply any throttle held through the change. In Autonomous, the car waits for a policy command from the new camera before driving. Braking during the change takes back manual control.

The default camera is the D455, with 1280 × 720 RGB and 640 × 480 stereo. To start directly with another model, use e.g. `./manual/run.py --camera-model zed-2i --odometry-mode vo`. The other calibrated IDs are `oak-d-pro-ff` and `oak-d-pro-ff-97`. The legacy `generic` rig is also available. The filtered simulator uses the desktop cuVSLAM reference backend for VO and VIO on all four models. Each run’s `setup.json` records the selected model, initial odometry mode and backend. Changes to the mode during a run appear in `render.jsonl`.

**Camera** shows the active model’s RGB image. Fullscreen preserves its aspect ratio and scales it to fit the monitor. Esc leaves fullscreen. Tab or moving the pointer to the top edge reveals the controls.

Manual pan turns the simulated shaft through up to 60° either side of center. The RGB camera, stereo pair, IMU and housing move together. In **External** view the observer follows the chassis. Use **Cameras** under the settings expander to adjust its height, fore–aft position and downward tilt. You can watch the mast turn from behind the vehicle. **Reset external viewpoint** restores the initial observer position. The detector and policy use the onboard sensors in every view.

**Track** shows the surveyed cone rows, the start line and the car’s position and heading. In **Tracks**, choose a layout and click **Load track**, or click **Random track** to generate a closed circuit. The cars return to the new grid in the same window. The view, fullscreen state, driving and camera settings, overlays, odometry and Manual/Autonomous selection stay as you set them. In Autonomous, the car waits for a fresh decision from the new track. Under **Cone rows**, choose **Both**, **Left only**, or **Right only** before clicking **Load track** or **Random track**. Left and right follow the direction of travel from the start grid. To compare both sides of the same bend, keep the track selected and click **Load track** after each row change. The onboard camera and track map show the cones on the selected side. Generated circuits appear in the selector by seed. To revisit one in another session, use, for example, `./manual/run.py --course random-42`.

Forward and reverse use the same steering and grip model. Reverse speed is limited to 1 m/s or the selected manual max speed, whichever is lower. Braking brings the car to rest in either direction.

## Inspecting and driving with cone_policy

With the default **filtered** pipeline, open **Driving controls and settings → Driving → Odometry** to change the policy’s motion input while driving. The car stays where it is. Each selection starts a fresh cone map and policy history. Autonomous waits for a fresh decision from the selected mode. The status line shows the selected mode alongside the wheel targets and policy decision.

| Mode | What the policy uses |
|---|---|
| **VIO** (default) | Stereo images and the camera IMU estimate the car’s motion between exposures. |
| **VO** | The stereo images alone estimate the car’s motion. |
| **Off** | RGB-D cone detections still update cone estimates and drive the planner and overlays. Each fresh exposure supplies its own cone positions and can qualify a one-sided row. An empty exposure clears the displayed points. The planner uses the magnitude of the last issued speed as its speed reference. |

For a slow comparison, turn the manual **Max speed** down to 0.3 m/s, select **Raw cones**, and open **Policy overlays**. Start with the green **Chosen centerline** and yellow **Pursuit target**, then enable the amber **Chosen gates** and blue **Delaunay graph** to see which connections support the path. **One-sided boundary** highlights the supporting row in pink when the planner follows one side. The same overlays are available in all three odometry modes.

The simulator uses the package selected by `cone_policy.commit` when you run `./setup/install_policy.sh`. To try edits from the sibling policy checkout, run `./setup/install_policy.sh ../cone_policy` before starting a new drive. Each filtered session records the installed planner and parameter hashes in `setup.json`.

Each layer can be toggled independently in manual or autonomous mode. Camera overlays project the geometry on the ground using the lens calibration and pan angle at the displayed exposure. The raw and filtered views show that same planner decision over their respective observations. A fresh decision can include an empty path. Layers disappear when the displayed capture has no corresponding fresh geometry.

In the raw and filtered pipelines, a separate thread sends captures to perception. Each capture keeps its original exposure time, reset IDs and RGB-D data together with any stereo eyes and IMU samples. Up to three complete captures can wait behind the one being sent. This lets the camera keep acquiring during a short pause in VIO, such as its first gravity estimate. If the queue fills, acquisition waits for space. The policy and the wheel-command watchdog still measure freshness from the original exposure.

Click **Autonomous** to give the policy control of speed, steering and pan. Click it again, brake, or leave the driving window to take back manual control. While engaging, the car waits for a fresh decision from the new control mode. Loss of fresh policy output brings the wheel targets to zero. If the motion screen reports **manual restart required**, use **Restart policy here** in the overlays tab to clear the policy’s local map and reacquire from your current position. Re-engaging Autonomous also restarts a latched policy. The full-course survey and external viewpoint are for the driver. The policy plans from its onboard observations.

On the RTX 4090, a 560-capture D455 demo with the pace car enabled averaged 22.6 captures/s and painted all five views with zero source mismatches. In a separate autonomous drive on the 31.20 m circuit, the car traveled 9.58 m into the first bend. Two consecutive odometry-recovery intervals exhausted the policy’s 170 ms recovery budget and it stopped. [Five-view timing report](../.local/runs/manual-20261201T164726Z-xc0z5wf4/report.json) · [Autonomous drive measurements](../.local/runs/manual-20261201T163807Z-plr2k_k_/sustained-autonomy.json)

On `random-635133157`, the old synchronous sender delayed acquisition when VIO first reported gravity. The cone/gyro fallback then needed to cover 211 ms over two exposures, exceeding its 170 ms budget. With queued delivery, two D455 drives needed 81 ms and 80 ms of cone/gyro motion before stereo-inertial motion resumed. They traveled 29.42 m and 27.70 m without a manual restart. In the first run the wheel target briefly expired during processing delays and recovered as fresh commands arrived. [Synchronous reproduction](../.local/diagnostics/manual-stop-3045/live-synchronous.json) · [760-capture run](../.local/runs/manual-queued-qualification-khp4eoeg/qualification.json) · [701-capture run](../.local/runs/manual-queued-qualification-jgxbb19v/qualification.json)

## Chasing the pace car

The orange RC truck waits 2 m ahead until you first apply throttle. It then drives the surveyed centerline at its own pace. **Link to max speed** ties its full-speed limit to your manual speed slider. **Link to tire grip** ties its cornering limit to the estimated onset of rear tire slip on your car. Both start checked. Uncheck either one to adjust that pace-car slider independently. Rechecking picks up your current manual setting immediately.

| Driving-window control | What happens |
| --- | --- |
| **Reset to start** | Your car returns to the grid at rest. If the pace car is enabled, it waits 2 m ahead. The camera keeps streaming while the selected estimator and the policy reacquire at the new pose. |
| **Reset pace car** | Your car keeps driving. The pace car parks 2 m farther along the centerline from the point nearest your current position. On the open S-bend it can park at the finish. |
| **Pace car** | Uncheck to remove the car from the scene. Check to add it ahead, ready for a new chase. You can also launch with `./manual/run.py --no-pace-car` and add it later. |
| **Show pace car on cone views** | Draw an orange arrow at the pace car's simulated position and heading in both raw and filtered cone views. The legend shows its distance, including when it is off the plot. The overlay starts off. |

After a reset or after adding the pace car, release and reapply the throttle if you were already holding it. The reference arrow uses the exact capture displayed on screen. Blue dots and the cone count continue to come from the detector or cone estimator.

In a 630-frame test on the RTX 4090, resetting the pace car at a manual speed of 1.25 m/s parked it while the driver continued moving. After a reset to the start, the filtered view had ten cones again on the third capture. All 1,260 raw and filtered packets carried the pace-car position and heading for their own capture, or an empty reference while the car was removed. [Recorded control test](../.local/runs/manual-20261130T011632Z-zdhhuejy/reset-overlay-check.json)

The pace car uses the known radius of each bend. It starts braking on approach and targets `min(max speed, √(cornering acceleration × radius))` through the bend. It accelerates at up to 2.5 m/s² and brakes at up to 3 m/s². Lowering a slider while driving takes braking time. On the expanded circuit's tightest bend (1.855 m radius), the 5 m/s speed setting gives 3.81 m/s through the turn at 80% linked grip and 2.18 m/s at 50%. The pace car repeats laps on the closed circuits and stops at the end of the open S-bend. Its CPU controller uses the course geometry. Only the player's camera rig renders sensor images.

The two cars can pass through each other. The pace car occludes the track in RGB and depth. Its nearest visible surface measured 1.81 m optical Z from the left eye on the starting grid. [Starting camera image](../.local/runs/pace-rgbd-20261130/onboard-chase.png)

Four matched 390-capture runs exercised the complete filtered pipeline at a nominal 30 Hz on the RTX 4090, with the speed slider at 0.18 m/s to keep the lead car in view. Solo capture averaged 29.41 and 29.63 Hz. Chase capture averaged 29.63 and 29.48 Hz. The median whole-GPU utilization was 74–75% in both configurations. All four runs matched every detector result and delivered 389 valid VIO updates. A separate run let the pace car reach 5 m/s and measured a peak cornering acceleration of 7.84 m/s². [Solo run 1](../.local/runs/manual-20261130T005439Z-ykbdsxoe/pace-comparison.json) · [Chase run 1](../.local/runs/manual-20261130T005459Z-zo4a3g5g/pace-comparison.json) · [Chase run 2](../.local/runs/manual-20261130T005520Z-sxhv8c4j/pace-comparison.json) · [Solo run 2](../.local/runs/manual-20261130T005540Z-3cz4tsi_/pace-comparison.json) · [5 m/s run](../.local/runs/manual-20261130T005601Z-zhky4c9c/report.json)

## Tire grip and skidding

| Tire grip | Nominal straight-line traction limit | Estimated cornering acceleration at first rear slip |
| --- | ---: | ---: |
| 0% · Slippery | 1.0 m/s² | 0.80 m/s² |
| 50% | 3.2 m/s² | 2.56 m/s² |
| 80% · Default | 9.8 m/s² | 7.84 m/s² |
| 100% · Kinematic | Unlimited tire grip | Unlimited |

The corner estimate assumes a steady turn on level ground. Acceleration and braking consume part of the available tire force. Steering rate, acceleration and braking actuator limits still apply at every grip setting.

For a quick comparison, drive the same bend at 100% and at 25% grip using the same throttle. The slider sets a modeling parameter. It is nonlinear and the percentage is independent of the throttle setting. The finite-grip model integrates forward and sideways momentum and yaw at up to 5 ms per step. It assumes equal axle loading and drive/brake force distribution, with rear lateral capacity set to 80% of the front. The camera IMU follows the resulting slide. These values are provisional until measured on the car. The autonomous lap runner keeps its own handling model.

In a repeatable straight-line test from 5 m/s, full braking took **12.50 m at 0%** and **4.17 m at 50% or 100%**. Holding a 20.1° steering target for one second from 5 m/s on the slippery setting produced **0.91 m/s of sideways rear-axle velocity**. The kinematic setting gave zero rear-axle slip. The older manual plant limited cornering to 3.2 m/s² without modeling sideways momentum. Even at full steering, 1 m/s on the 320 mm chassis requires only about 1.51 m/s². [Manual dynamics](manual_dynamics.py)

## Onboard sensor views

1. **Camera** shows the actual onboard RGB exposure. The generic rig uses its left stereo eye for RGB. The default D455 has a separate RGB lens.
2. **Raw cones** shows the pinned TensorRT detector's blue-cone positions from this RGB-D capture, projected into the car frame. An empty detection batch clears the plot.
3. **Filtered cones** shows this exposure’s accepted cone positions in Off mode. VO and VIO associate detections across captures and display a cone after two associated observations. A filled marker includes a measurement from this frame. A hollow marker is a prediction for a previously confirmed cone. In VO and VIO, an unusable motion update clears the displayed cone estimates. The display reports tracking loss and resumes drawing when fresh estimates become available. View **2** continues to show raw detections during recovery.

Both cone plots use the same scale. Forward is up, the car's left is left, and grid lines are one metre apart. The HUD gives the age of the displayed capture. Starting in the default configuration keeps the cone estimator running as you switch views. Rendering or detection delays can delay a new observation while the wall-clock vehicle continues moving under the current input.

In the reported 278 m drive, the detector returned 2,479 results. All 264 frames painted while the filtered view was selected had lost usable motion. To verify recovery on the RTX 4090, we re-rendered the 2,479 recorded chassis poses with their original stereo exposure intervals and regenerated the 240 Hz IMU by interpolating the logged chassis states. The updated pipeline produced 2,446 usable motion estimates, published confirmed or predicted cones on 2,421 captures and finished with 15 cones visible. It recovered from 16 implausible estimates. Among accepted updates, the median frame-to-frame translation error against simulated motion was 1.1 mm and the 95th percentile was 0.24 m. A separate 360-frame run through the normal launcher displayed cones on all 91 filtered frames painted. [Recorded drive](../.local/runs/manual-20261130T001528Z-2kjkj6zp/report.json) · [Re-rendered drive](../.local/runs/manual-20261130T002641Z-l7nyd399/report.json) · [Normal launcher](../.local/runs/manual-20261130T002849Z-5fxy23dh/report.json)

## Smaller configurations and repeatable tests

From the `robot_sim` checkout, these commands start the live window with fewer sensor outputs or run the repeatable input test.

```bash
./manual/run.py --pipeline camera
./manual/run.py --pipeline raw --view raw
./manual/run.py --course circuit --max-speed 0.5
./manual/run.py --max-speed 3 --grip 0.25
./manual/run.py --demo
```

The camera-only configuration renders one RGB image. The raw configuration adds aligned optical-Z depth and the cone detector. Use the default filtered configuration to run the cone policy and switch odometry modes. It starts in VIO and keeps the simulated sensor rig streaming so you can switch back to stereo tracking while driving. The 900-capture demo uses the same command, estimator and GTK drawing paths as the interactive session. It applies a gentle forward and steering command and switches views every three seconds.

Each session prints its directory under `.local/runs/`. The timing report measures unique samples while each view is selected. It includes acquisition-to-availability times and acquisition-to-GTK-after-paint times on the same host monotonic clock. GTK reports a software paint event. Monitor scanout and pixel response require a separate measurement. Full per-frame evidence and, for demo runs, an image from each drawn view remain in the session directory.

To measure how much the raw and filtered points move between consecutive frames for the same stationary cone, run `python3 manual/compare_jitter.py SESSION_DIRECTORY` on a filtered recording. This offline comparison uses the surveyed layout and logged poses only for scoring. Neither is passed to the live detector, VIO or the cone estimator.

## Camera alignment during motion

The original recording showed the LiDAR cap jumping vertically by up to 35 pixels. The renderer now waits for the updated chassis and cameras to finish rendering at the same fixed pose before it reads an image. This applies to the camera-only, raw and filtered pipelines. The live input and vehicle motion continue on the workstation clock during a capture.

On the RTX 4090, each pipeline passed 30 moving-pose comparisons against settled reference images, covering straight motion at 1 and 5 m/s and turns in both directions at 5 m/s. The LiDAR cap shifted **0 pixels** in all three modes and in the filtered right eye. In both depth modes the measured hood depths agreed with their references. To repeat the moving-pose check, run this command from the repository root.

```bash
.local/isaac-sim-6.2.0/python.sh manual/check_camera_stability.py --pipeline filtered \
    --output .local/runs/manual-stability.json
```

In a 360-frame interactive GTK test, full throttle reached 5.00 m/s and the rear axle slid sideways at up to 0.49 m/s during a low-grip turn. Its lateral slip went to zero by the first captured frame after returning to 100% grip. Camera-only capture averaged 29.35 Hz. A separate 360-frame filtered demo averaged 21.51 Hz, matched all 360 detections to their frames and produced 359 valid stereo-inertial motion estimates after initialization. Both tests shared the GPU with an already running manual session. [Interactive run](../.local/runs/manual-20261130T000828Z-31gwmsrg/report.json) · [Filtered run](../.local/runs/manual-20261130T000755Z-fc9k3tld/report.json)

## Original single-subframe RTX 4090 timing and filter comparison

Two 900-capture demos ran on the expanded circuit with the actual TensorRT detector and native stereo-inertial cuVSLAM. The scripted input drove about 5.4 m in 30 wall-clock seconds per run. The workstation monitor was asleep, so a private local X11 display exercised the same GTK window and recorded actual after-paint events. Display rates below cover the intervals during which the respective view was selected. [Both timing reports and cone measurements](benchmark.json)

| Selected view | Unique updates drawn per second, run 1 / run 2 | Median capture-to-paint, run 1 / run 2 | p95 capture-to-paint, run 1 / run 2 |
|---|---:|---:|---:|
| Camera | 29.99 / 29.94 Hz | 25.9 / 26.8 ms | 41.0 / 44.4 ms |
| Raw cones | 30.05 / 30.20 Hz | 35.0 / 34.8 ms | 55.1 / 51.6 ms |
| Filtered cones | 30.02 / 30.20 Hz | 36.8 / 35.8 ms | 54.0 / 53.9 ms |

Whole-run camera acquisition rates were 29.77 and 29.91 Hz. Both runs matched all 900 detector results to their source frames and produced 899 valid VIO increments after initialization. For the same capture the additional wait from raw data to filtered data was 0.79 / 0.80 ms at the median and 1.93 / 1.94 ms at p95. VIO runs concurrently with detection. A newly observed cone also takes at least one additional observation interval to confirm. A missed association can extend that wait. These measurements include occasional intervals over 33.3 ms.

On the two drives, the median frame-to-frame apparent displacement of a stationary cone was 0.67 mm raw and 0.14 mm filtered. The p95 values were 1.76 / 1.77 mm raw and 0.46 mm filtered in both. Each comparison used more than 9,800 matched consecutive observations from 25 surveyed cones. Predicted-only points were excluded. These values characterize the simulator's ideal aligned depth and this drive.
