# Drive the simulated Slash

From a terminal on the configured RTX 4090 workstation, run

```bash
${HOME}/git_repos/robot_workspace/robot_sim/manual/run.py
```

Plug in the Logitech gamepad. For an F310 or F710, set the switch to **X**. Click the driving window and release both triggers before driving. The status line shows the detected controller name or the keyboard controls. The first session starts from rest on the 145.62 m expanded circuit. The default maximum forward speed is 1.0 m/s.

| Action | Logitech in X mode | Keyboard |
|---|---|---|
| Steer | Left stick | A / D or left / right arrows |
| Set forward speed | Right trigger, proportional | W or up arrow for full throttle |
| Brake | Left trigger | S, down arrow or Space |
| Choose view | Y cycles views | 1 camera, 2 raw cones, 3 filtered cones |
| End session | Close the window | Esc |

You can also click the view buttons. Release the throttle to decelerate. Losing window focus or disconnecting the controller releases the drive command. To return to the start, close the window and rerun the command. The plant models forward motion, steering rate, acceleration, braking and lateral grip. Driving across a cone is possible in this version.

## The three views

1. **Camera** shows the actual left-eye RGB image from the generic 640 × 480 stereo rig, mounted at the measured camera position on the Slash.
2. **Raw cones** shows the pinned TensorRT detector's blue-cone positions from this RGB-D capture, projected into the car frame. An empty detection batch clears the plot.
3. **Filtered cones** uses the same measurements plus native stereo-inertial cuVSLAM motion from the stereo pair and simulated 240 Hz IMU. The existing per-cone Kalman filters predict positions as the car moves, associate detections, and update estimates. A cone appears after two associated observations. A filled marker includes a measurement from this frame. A hollow marker is a prediction for a previously confirmed cone. Loss of valid VIO clears the tracks.

Both cone plots use the same scale. Forward is up, the car's left is left, and grid lines are one metre apart. The HUD gives the age of the displayed capture. Starting in the default configuration keeps the tracker running as you switch views. Rendering or detection delays can delay a new observation while the wall-clock vehicle continues moving under the current input.

## Smaller configurations and repeatable tests

From the `robot_sim` checkout, these commands start the live window with fewer sensor outputs or run the repeatable input test.

```bash
./manual/run.py --pipeline camera
./manual/run.py --pipeline raw --view raw
./manual/run.py --course circuit --max-speed 0.5
./manual/run.py --demo
```

The camera-only configuration renders one RGB image. The raw configuration adds aligned optical-Z depth and the cone detector. The default filtered configuration also renders the right eye and runs VIO. The 900-capture demo uses the same command, estimator and GTK drawing paths as the interactive session. It applies a gentle forward and steering command and switches views every three seconds.

Each session prints its directory under `.local/runs/`. The timing report measures unique samples while each view is selected. It includes acquisition-to-availability times and acquisition-to-GTK-after-paint times on the same host monotonic clock. GTK reports a software paint event. Monitor scanout and pixel response require a separate measurement. Full per-frame evidence and, for demo runs, an image from each drawn view remain in the session directory.

To measure how much the raw and filtered points move between consecutive frames for the same stationary cone, run `python3 manual/compare_jitter.py SESSION_DIRECTORY` on a filtered recording. This offline comparison uses the surveyed layout and logged poses only for scoring. Neither is passed to the live detector, VIO or tracker.

## RTX 4090 timing and filter comparison

Two 900-capture demos ran on the expanded circuit with the actual TensorRT detector and native stereo-inertial cuVSLAM. The scripted input drove about 5.4 m in 30 wall-clock seconds per run. The workstation monitor was asleep, so a private local X11 display exercised the same GTK window and recorded actual after-paint events. Display rates below cover the intervals during which the respective view was selected. [Both timing reports and cone measurements](benchmark.json)

| Selected view | Unique updates drawn per second, run 1 / run 2 | Median capture-to-paint, run 1 / run 2 | p95 capture-to-paint, run 1 / run 2 |
|---|---:|---:|---:|
| Camera | 29.99 / 29.94 Hz | 25.9 / 26.8 ms | 41.0 / 44.4 ms |
| Raw cones | 30.05 / 30.20 Hz | 35.0 / 34.8 ms | 55.1 / 51.6 ms |
| Filtered cones | 30.02 / 30.20 Hz | 36.8 / 35.8 ms | 54.0 / 53.9 ms |

Whole-run camera acquisition rates were 29.77 and 29.91 Hz. Both runs matched all 900 detector results to their source frames and produced 899 valid VIO increments after initialization. For the same capture the additional wait from raw data to filtered data was 0.79 / 0.80 ms at the median and 1.93 / 1.94 ms at p95. VIO runs concurrently with detection. A newly observed cone also takes at least one additional observation interval to confirm. A missed association can extend that wait. These measurements include occasional intervals over 33.3 ms.

On the two drives, the median frame-to-frame apparent displacement of a stationary cone was 0.67 mm raw and 0.14 mm filtered. The p95 values were 1.76 / 1.77 mm raw and 0.46 mm filtered in both. Each comparison used more than 9,800 matched consecutive observations from 25 surveyed cones. Predicted-only points were excluded. These values characterize the simulator's ideal aligned depth and this drive.
