# Fixed command delay on the autonomous Slash

The autonomous runner accepts `--command-delay-ms` on every course and camera. The default is zero. The delay uses simulated time from RGB-D capture to delivery of the steering and speed targets. The vehicle then responds according to the selected plant. With the limited plant, acceleration, steering slew and grip still affect the motion.

At 30 Hz and 50 ms delay, frame 1 is captured at 0 ms, frame 2 at 33.333 ms, and the target from frame 1 takes effect at 50 ms. The 66.667 ms capture includes 16.667 ms of motion under that target. The car starts with neutral targets. The rule applies to every issued target, including stops. Identical successive targets still have distinct source identities. The plant keeps its ordinary integration grid and splits a substep at a target change. The IMU samples the resulting motion on its calibrated clock.

Isaac waits for the exact frame's policy response in wall time. The simulation gives every frame a turn through the detector, VIO, filters and planner. The fixed delay models the **age of the command at delivery**. Contention, overlapping frames, skipped inputs and Jetson jitter are separate experiments. The pinned detector still uses host-monotonic freshness. The delay adds no wall-clock sleep.

## RTX 4090 results, 27 November 2026

All ten runs completed a clean first lap. Each paired run started from rest on the same cone survey, with the same limited plant, controller, simulated 30 Hz calibrated D455, 1280 × 720 RGB-D stream, stereo-inertial cuVSLAM and TensorRT cone detector. Each run restarted the renderer, detector and estimator. The two adaptive repeats on the original circuit used opposite run orders. Each cell separated by a slash gives **0 ms / 50 ms**. Times use the simulation clock. [Machine-readable paired results and source hashes](command-latency-results.json) · [Raw-run index on this workstation](../.local/runs/fixed-command-latency-matrix-01.json)

| Course and speed control | Lap time (s) | Time change (s) | RMS center error (mm) | 95th percentile absolute center error (mm) | Minimum lane margin (mm) | Minimum cone clearance (mm) |
| --- | ---: | ---: | ---: | ---: | ---: | ---: |
| Original, fixed 1.5 m/s | 21.08 / 21.05 | −0.035 | 32 / 27 | 71 / 59 | 331 / 341 | 327 / 336 |
| Original, fixed 2.0 m/s | 15.93 / 15.99 | +0.058 | 30 / 27 | 68 / 57 | 331 / 319 | 325 / 317 |
| Original, adaptive up to 2.5 m/s, repeat 1 | 22.14 / 23.70 | +1.555 | 48 / 42 | 99 / 91 | 307 / 312 | 300 / 306 |
| Original, adaptive up to 2.5 m/s, repeat 2 | 22.69 / 23.90 | +1.210 | 47 / 41 | 96 / 90 | 304 / 311 | 298 / 305 |
| Expanded technical, adaptive up to 2.5 m/s | 87.43 / 90.83 | +3.398 | 46 / 39 | 96 / 82 | 252 / 266 | 255 / 268 |

On the **31.20 m original circuit**, fixed-speed lap times changed by less than 0.06 s. The fixed 1.5 m/s baseline issued six zero-speed decisions after it first started driving. Its delayed partner issued none. At 2.0 m/s the delayed car kept a smaller minimum cone clearance despite spending most of its lap closer to the centerline.

The **adaptive controller** took longer to accelerate with delay. It limits each new speed target to the VIO speed estimate plus 0.05 m/s at 30 Hz. A later application of that target feeds a later speed increase into the next observations. On the two original-circuit repeats the car first reached 1 m/s at the 0.87 and 0.90 s captures with zero delay, and at 1.80 and 1.83 s with 50 ms delay. Peak speeds changed from 2.20 and 2.19 m/s to 1.94 and 1.89 m/s. The lap-time penalty was 5.3–7.0% across the two repeats.

On the **145.62 m expanded technical circuit**, both cars reached the 2.5 m/s ceiling. The 50 ms car averaged 1.59 m/s for the lap versus 1.66 m/s at zero delay. It finished 3.40 s later (+3.9%) and kept 13 mm more minimum cone clearance. The experiment includes one long-course pair. The observed clearances depend on the speed profile and on which path the cone planner selected in each run.

![Signed centerline error by track position for each of the four original-circuit pairs](command-latency-tracking.png)

**Sensor and timing checks.** All 13,790 RGB-D frames returned fresh detections with matching capture identity. Native VIO returned all 13,780 motion increments after the ten initialization frames and registered all 93,862 IMU samples. Across the full recordings the verifier confirmed 6,890 applications at exactly 0 ms and 6,885 at exactly 50 ms. In each delayed trial frame 1 issued a neutral target that took effect at 50 ms. Frame 2 issued the first positive drive target, which took effect at 83.333333 ms. The independent vehicle replay matched the logged pose and actuator state at every capture. Host capture rates over the scored laps were 20.66–22.22 Hz. The host interval from render start to command write had a per-run 95th percentile of 59.8–68.5 ms.

The first zero-delay technical launch timed out before producing a frame. The retry completed the lap. During verification, one interval in the delayed technical run exposed an error in the offline replay. Frames 1314–1315 changed the command's source identity while holding identical numeric targets. The original replay unnecessarily split a plant integration step there. The corrected verifier preserves the plant grid on identical targets and rechecked all ten raw recordings.

## Reproduce

From the configured `robot_sim` checkout, this runs one delayed lap with the calibrated D455, its simulated IMU, native cuVSLAM VIO and the pinned TensorRT cone detector.

```bash
./autonomy/run.py --course circuit --camera-model d455 --odometry vio --fps 30 \
    --plant limited --adaptive --speed-m-per-s 2.5 --command-delay-ms 50
```

For the full comparison, choose a new index filename. The driver runs the matched trials serially on one GPU. The index points to the raw records in `.local/runs/`. The comparison checks driving source and asset hashes, engine, camera profile and settings before computing the differences.

```bash
python3 autonomy/run_command_latency_trials.py --index .local/runs/latency-repeat.json
python3 autonomy/compare_command_latency.py --index .local/runs/latency-repeat.json \
    --output .local/runs/latency-repeat-results.json
.local/export-tools/venv/bin/python autonomy/plot_command_latency.py \
    .local/runs/latency-repeat.json .local/runs/latency-repeat-tracking.png
```

## How to read the evidence

Each run contains `setup.json`, `frames.jsonl`, `verification.json` and a USD trajectory. On a frame row, `command_schedule` identifies the target issued for that frame. `applied_commands` lists actual target switches during the preceding motion interval. The start of that interval is included and its end is excluded. A switch at a capture time first affects the interval **following** that capture. `active_command_sequence` and `pending_command_count` describe the state before the current frame submits its command. The recording ends at the final capture. With 30 Hz captures this leaves the last issued command pending at zero delay and the last two pending at 50 ms.

The verifier independently derives the expected source frame, simulated arrival time, queued count and targets from the fixed delay and issued commands. It replays the motion against logged poses and actuator states and checks the native VIO registration receipts against the full IMU clock. Lap scoring ends at the first forward start-line crossing after seven ordered gates, or at the recording horizon. The lane and cone margins are conservative lower bounds for the swept 560 × 290 mm body. Cone clearance is measured to the 85 mm flanges. [Scheduler](../autonomy/command_timing.py) · [Vehicle integration](../autonomy/plant.py) · [Independent verification](../autonomy/evaluate.py)

## Zero-delay regression

Starting from the recorded initial pose, replaying the original control commands at zero delay reproduced all 20,203 archived poses and actuator states and all 171,586 timestamped IMU readings exactly. The comparison covered the ZED 2i with the ideal plant on the bend and all four calibrated cameras with the limited plant on the expanded technical circuit. Replaying recorded inputs isolates the vehicle and IMU from variation between new rendered runs.

```bash
python3 autonomy/check_zero_latency_parity.py \
    .local/runs/autonomy-20261126T061426Z-kkqppf0c \
    .local/runs/autonomy-20261126T064150Z-5vf0c3u0 \
    .local/runs/autonomy-20261126T064558Z-4wjw034b \
    .local/runs/autonomy-20261126T065007Z-vpf9xf_t \
    .local/runs/autonomy-20261126T065414Z-ip4pplxm
```
