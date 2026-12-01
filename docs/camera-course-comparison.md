# Calibrated cameras on the cone courses

The workstation comparison uses Isaac Sim 6.2, the pinned TensorRT cone detector, and native stereo-inertial cuVSLAM on one RTX 4090. Each drive starts a fresh detector, tracker and renderer. Cameras run one at a time with their own calibration, stereo resolution, measured IMU rates and a common 1280 × 720 RGB-D detection grid. The control policy sees only camera observations and odometry. The course survey and simulator poses are available to the offline verifier.

## Reproduce the comparison

Run from the configured `robot_sim` checkout. Each index must have a new filename. It lists directories under `.local/runs` with the settings, hashes, raw frame log, USD replay and independent verification. A run that stops on course or departs remains in the comparison. If Isaac never connects and the controller times out waiting for its first capture, the batch saves the failed attempt and retries once.

```bash
python3 autonomy/compare_camera_courses.py --index .local/runs/camera-baseline.json
python3 autonomy/compare_camera_courses.py --courses technical --index .local/runs/camera-technical.json
python3 autonomy/compare_camera_courses.py --courses technical-scaled --index .local/runs/camera-expanded.json
python3 autonomy/summarize_camera_trials.py --index .local/runs/camera-baseline.json \
    --index .local/runs/camera-technical.json --index .local/runs/camera-expanded.json \
    --output .local/runs/camera-report.json
.local/export-tools/venv/bin/python autonomy/plot_camera_laps.py \
    .local/runs/camera-technical.json technical .local/runs/technical-laps.png
```

## 30 Hz bend

The reference bend uses a fixed 0.5 m/s command, a 140 mm initial lateral offset, the ideal vehicle model and 375 captures at a requested 30 Hz. Successive simulation steps are exactly 1/30 s apart. Host capture rate uses the first and last render-start timestamps. Control rate uses the first and last completed command writes, including stop commands. Detector age is the duration from render start to detector completion on the host monotonic clock. Every matched result must identify its exact input frame.

| Camera | Host capture Hz | Host control Hz | Detector age p95 | Capture to command p95 |
|---|---:|---:|---:|---:|
| RealSense D455 | 22.49 | 22.66 | 52.4 ms | 55.4 ms |
| OAK-D Pro FF | 22.09 | 22.29 | 51.3 ms | 61.7 ms |
| OAK-D Pro FF-97 | 22.16 | 22.32 | 55.8 ms | 59.7 ms |
| ZED 2i | 22.55 | 22.73 | 51.2 ms | 54.2 ms |

All four drives matched 375/375 detector results and delivered 374/374 valid VIO motion increments after initialization. All 1,496 host capture intervals and all 1,496 host command intervals exceeded the 33.33 ms period. Each drive still advanced through the simulated bend. The pinned detector uses a separate 500 ms host-monotonic freshness limit.

| Median duration in ms | Render and read back all camera outputs | Transfer and decode | Detector processing | TensorRT inference within detector | VIO update |
|---|---:|---:|---:|---:|---:|
| RealSense D455 | 24.95 | 7.09 | 2.18 | 0.93 | 3.99 |
| OAK-D Pro FF | 24.76 | 8.14 | 2.13 | 0.88 | 3.08 |
| OAK-D Pro FF-97 | 25.02 | 7.71 | 2.14 | 0.88 | 3.25 |
| ZED 2i | 26.59 | 7.04 | 2.05 | 0.83 | 1.94 |

Rendering, readback and grayscale conversion occupied the largest part of the cycle. The transfer figure includes packing, Unix socket transfer and host decoding. Detector processing and VIO can overlap, and TensorRT inference is part of detector processing. The [per-run data](calibrated-camera-trials.json) include measured median and p95 durations for each stage. Each rate is based on its own first and last event, so the long first command latency can make the measured control rate slightly higher than the capture rate.

## Adaptive S-bend and original circuit

All four cameras used the same 2.5 m/s adaptive ceiling, speed-dependent lookahead, grip- and actuator-limited vehicle, fixed 30 Hz simulation steps and independent cone placement on each side. The car started from rest on the centerline. Times below use the simulation clock. The S-bend exit gate is at station 11.19 m. The original full lap is 31.20 m and requires seven ordered sector gates followed by a forward start-line crossing. Full-lap clearance measures the closest distance from the swept vehicle body to a cone flange, with a conservative allowance between samples.

| Camera | S-bend exit | Original lap | Lap RMS center error | Minimum cone clearance on lap |
|---|---:|---:|---:|---:|
| RealSense D455 | 8.34 s | 22.24 s | 47 mm | 301 mm |
| OAK-D Pro FF | Stopped at 6.74 m, repeat reached exit in 8.93 s | 22.94 s | 48 mm | 301 mm |
| OAK-D Pro FF-97 | 9.14 s | 22.42 s | 46 mm | 296 mm |
| ZED 2i | 8.18 s | 22.19 s | 48 mm | 297 mm |

In the first OAK FF S-bend run the planner lost a supported forward corridor at station 6.55 m in the right bend. The car braked to rest at station 6.74 m. It had fresh detections and valid VIO throughout the final 366 frames. During that interval five observations per frame matched surveyed left-boundary cones, and none matched the right boundary within 250 mm. The repeat reached the exit gate with the same controller and calibration. Across the four first laps all detector results matched their input frames, and every stereo interval yielded a valid VIO estimate after initialization.

The first FF-97 bend launch and the first D455 original-circuit launch timed out while the controller waited for Isaac's first connection. Neither recorded a frame. Both recovered on a fresh launch. Their reports are retained alongside the measured runs.

## Technical circuit

The reference photograph inspired the folded diagonal, inner return, lower chicane and outer sweeper. The 83.21 m centerline uses tangent straights and circular arcs. Three hairpins turn through 180°, with both left and right turns represented. Turn radii range from 1.06 to 3.40 m. The centerline spans about 12.0 × 14.8 m.

The lane is 1.20 m wide. Its left boundary has 106 blue cones and its right boundary has 116. Each side uses a separate seeded placement along its own offset curve. The realized gaps range from 0.502 to 1.000 m on the left and 0.510 to 1.000 m on the right, including the closing gaps. All cones have the measured 85 mm flange. Adjacent folds place cones belonging to different parts of the lap in the same view. [Open the USD scene](../scenarios/blue_cone_technical.usda) · [Survey and generator](../autonomy/courses.py)

![Technical circuit survey with independent cone rows, folded diagonal, chicane and hairpins](technical-course.png)

Run the tight circuit with the D455 using

```bash
./autonomy/run.py --course technical --camera-model d455 --odometry vio \
    --fps 30 --plant limited --adaptive --speed-m-per-s 2.5
```

The four-camera comparison uses the same 2.5 m/s ceiling and independent first-lap verifier as the original circuit. The verifier records the earliest cone flange contact or lane departure even if the car subsequently moves back inside the lane. A car stopped partway around the course has an incomplete lap.

| Camera | First outcome on the 83.21 m circuit | Station along centerline |
|---|---|---:|
| RealSense D455 | Stopped inside the lane in the inner hairpin | 41.43 m |
| OAK-D Pro FF | Contacted the right cone flange at 0.95 m/s | 41.77 m |
| OAK-D Pro FF-97 | Contacted the same flange at 0.64 m/s | 41.77 m |
| ZED 2i | Stopped inside the lane in the lower hairpin | 73.14 m |

Each run matched all 2,898 detector results to the captured frame and obtained valid VIO for all 2,897 intervals. The D455 and ZED stopped after losing support for a forward corridor. Both OAKs chose a gate between two right-boundary cones from different folds. Those cones were 8.87 m apart measured along the track. The resulting turn brought the body into contact with cone R63 in the 1.20 m inner hairpin. The recorded data distinguish the first contact from any progress made after it. [Inspect cone observations against the survey](../autonomy/inspect_stop_observations.py)

![Survey and first autonomous stop or cone contact for each camera](technical-camera-laps.png)

### Can the chassis make the 1.06 m turn?

At 0.50 m/s, a separate simulation steered the same grip- and actuator-limited car along the surveyed hairpin, including its entrance and exit. It needed 17.6° peak front-wheel steering against the controller's 25.8° command limit. The swept 560 × 290 mm footprint kept at least 336 mm of lane margin and 331 mm to every cone flange. This establishes low-speed feasibility for the modeled chassis. Physical steering lock has yet to be measured. The autonomous drives above had to infer the corridor using the camera and VIO. [Reproduce the mechanical check](../autonomy/check_hairpin.py) · [Recorded steering and clearance](technical-hairpin-feasibility.json)

### Expanded technical circuit

The second layout scales the centerline by 1.75. The lap is 145.62 m long, the inner hairpin radius is 2.10 m and the smallest radius is 1.855 m. The car, 1.20 m lane and cone dimensions retain their original size. Each boundary has a fresh, independently spaced row, with 189 cones on the left and 199 on the right and realized gaps of 0.500–0.998 m. The wider separation between folds gives the planner a second test of gate association. [Expanded USD scene](../scenarios/blue_cone_technical_scaled.usda)

To reproduce an expanded lap from the configured checkout, run

```bash
./autonomy/run.py --course technical-scaled --camera-model d455 --odometry vio \
    --fps 30 --plant limited --adaptive --speed-m-per-s 2.5
```

| Camera | First lap, simulated time | Lap RMS center error | Minimum cone clearance | Minimum lane margin |
|---|---:|---:|---:|---:|
| RealSense D455 | 86.27 s | 47 mm | 255 mm | 252 mm |
| OAK-D Pro FF | 86.71 s | 49 mm | 237 mm | 226 mm |
| OAK-D Pro FF-97 | 86.72 s | 44 mm | 256 mm | 252 mm |
| ZED 2i | 88.47 s | 45 mm | 258 mm | 255 mm |

All four recorded a clean, forward start-line crossing after the seven sector gates, with positive full-body clearance throughout the scored lap. Together these laps yielded 10,452/10,452 exact detector results and 10,448/10,448 valid VIO intervals after initialization. Each result is one first lap on this particular survey. The expansion changes both turn radii and which cones appear together in the camera view. [Machine-readable launch and timing data](calibrated-camera-trials.json)

![First verified lap on the expanded technical circuit for each of the four cameras](expanded-camera-laps.png)
