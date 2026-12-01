# How the car completed the two U-turns

These are the **first matched runs** on the densely marked east and west ends of the J08 shuttle. All four passed the tip, took the opposite arm and cleared the exit mouth with the entire body. All four had positive clearance to the surveyed rows and the physical cone flanges throughout the scored drive. The closest pass occurred on the east return with adaptive steering and speed.

## What carried the car around the apex

![Measured gate endpoint and outer-row wheel target from the first fixed east U-turn](targets.png)

The selected cone estimates are blue. Pale triangles show other mapped cones. In the first capture the orange wheel target is the midpoint of the last supported gate. Nineteen captures later, the fitted outer row supports an offset path that reaches the preferred circle farther to the left. The dark cross marks the rear axle. [Plot from the recorded policy decisions](../../autonomy/plot_preferred_targets.py)

Angles below measure the rear axle’s position around the semicircle. The entry is 0°, the tip is 90° and the return arm begins at 180°. “Short” means the issued wheel target was at least 1 μm inside its preferred radius. “High bearing” counts one-row targets with an absolute sine of the target bearing greater than 0.54, the limit in the previous policy. A capture can satisfy both conditions.

| Run | Short targets on the arc, gates + row | Shortest actual radius | First to last one-row capture | High-bearing one-row captures | First returning bilateral target |
|---|---:|---:|---|---:|---|
| East fixed | 7 + 0 | 0.835 m | 346–380, 26–106° | 35 | 381 at 108° |
| East adaptive | 12 + 4 | 0.790 m | 353–395, 19–108° | 43 | 396 at 110° |
| West fixed | 4 + 8 | 0.694 m | 340–384, 11–121° | 39 | 385 at 122° |
| West adaptive | 2 + 11 | 0.702 m | 349–399, 6–119° | 47 | 403 at 126° |

East fixed illustrates both changes in sequence. The car used short connected gates between 4° and 24°, commanding 0.84–0.97 m/s. It then held a full 1.0 m wheel lookahead on the outer row for 35 consecutive captures across the apex. Every one of those targets exceeded the previous sideways limit. Delaunay supplied the path from 108° through the end of the semicircle. The earlier fixed 1.0 m camera and steering run had stalled at 36°. Establishing whether either rule alone would have sufficed would require changing them individually. [Earlier camera and steering control](../camera-preview-study/README.md)

West adaptive briefly lost support during the handoff. On captures 400, 401 and 402 the detector supplied 7, 8 and 10 accepted observations, respectively, with fresh inputs and valid motion. The planner returned `insufficient_forward_corridor` and issued three zero-speed commands. The simulated car was still rolling at 0.39 m/s when Delaunay recovered on capture 403 and requested 0.49 m/s. The loss lasted 0.10 s, below the 0.50 s pan-search delay.

## Where clearance was smallest

The row gap is the minimum distance from the rectangular vehicle body to the surveyed boundary line between cones. The flange gap measures the distance to the circular base of an installed cone. The first number in each clearance cell is the conservative lower bound throughout motion. The number in parentheses is the minimum sampled gap. “Return +0.08 m” means the rear axle has travelled 0.08 m past the end of the semicircle, projected along the arm. Times run from spawn to the instant the complete body cleared the exit mouth.

| Run | Exit time | Minimum row gap, bound (sampled) | Where the row was closest | Minimum flange gap, bound (sampled) | Where the cone was closest |
|---|---:|---:|---|---:|---|
| East fixed | 21.47 s | 43.6 (46.9) mm | Capture 415, return +0.05 m | 73.1 (76.4) mm | Capture 364, inner bulb divider cone 3, 71° |
| East adaptive | 22.00 s | **6.7 (10.0) mm** | Capture 430, return +0.08 m | **19.2 (22.1) mm** | Capture 445, left outer cone 49, return +0.59 m |
| West fixed | 21.39 s | 82.4 (85.8) mm | Capture 409, 176° | 87.5 (90.6) mm | Capture 419, left outer cone 2, return +0.28 m |
| West adaptive | 22.09 s | 51.6 (55.0) mm | Capture 431, 179° | 44.5 (47.6) mm | Capture 440, left outer cone 2, return +0.29 m |

On **east adaptive**, the front-right body corner passed closest to the outer boundary on the return arm. At capture 430 the planner had 18 accepted observations and a bilateral gate path. It requested its full 1.127 m adaptive radius, 1.00 m/s and 14.85° of left steering. The plant reported 15.11° of left steering. The minimum flange clearance came 0.51 s later, beside an installed outer cone. The smaller row and flange margins occurred after Delaunay had reacquired the return arm and the car had regained cruise speed.

Both modes came closest to the same outer-row segment on each end. It was the front-right corner on the east turn and the front-left corner on the west turn. The comparison measures the combined effect of adaptive wheel lookahead and speed on these margins.

## Verify a capture

The raw records below are local Isaac Sim artifacts. Capture numbers are one-based, matching the `sequence` field of `frames.jsonl`. Each row includes the wheel target, preferred and achieved radii, selected cone IDs, command and plant telemetry. The scorer replayed seven actuator substeps per 30 Hz capture and subtracted a bound on body motion between substeps. The run was scored from spawn to full-body exit. A complete round trip on the shuttle is a separate, longer test. [Turn scorer](../../autonomy/compare_uturn_lookaheads.py) · [Swept-clearance calculation](../../autonomy/split_sensor.py)

| First run | Sensor, policy and command history | Full-window verification |
|---|---|---|
| East fixed | [Frames](../../.local/runs/autonomy-20261130T144118Z-1lwj2vx0/frames.jsonl) | [Checks](../../.local/runs/autonomy-20261130T144118Z-1lwj2vx0/verification.json) |
| East adaptive | [Frames](../../.local/runs/autonomy-20261130T144118Z-j7jsl4v1/frames.jsonl) | [Checks](../../.local/runs/autonomy-20261130T144118Z-j7jsl4v1/verification.json) |
| West fixed | [Frames](../../.local/runs/autonomy-20261130T144247Z-459m9ioi/frames.jsonl) | [Checks](../../.local/runs/autonomy-20261130T144247Z-459m9ioi/verification.json) |
| West adaptive | [Frames](../../.local/runs/autonomy-20261130T144247Z-rbbhn2ja/frames.jsonl) | [Checks](../../.local/runs/autonomy-20261130T144247Z-rbbhn2ja/verification.json) |
