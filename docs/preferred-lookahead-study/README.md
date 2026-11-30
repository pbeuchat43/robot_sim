# Preferred wheel-target distance in closed-loop Isaac Sim

**Keep the 1.0 m fixed preference with target-based speed reductions as the starting configuration for the current marked tracks.** Both controllers cleared all eight cases shared with the earlier 1.0 m study, including both U-turns. The earlier fixed policy cleared six. On the east U-turn the new fixed mode left at least 4.35 cm to the surveyed row in both launches. Adaptive left 0.67 cm and 1.26 cm. Adaptive has a measurable benefit on a faster circuit, where it reduced peak lateral acceleration and made smaller frame-to-frame steering changes.

Across **13 distinct course/start conditions at a 1 m/s ceiling**, fixed reached 9 of 13 goals and adaptive reached 9. Both passed 6 of 13 strict evaluations. The strict requirements also check the selected fork path and the response inside each prescribed bend. Fixed touched a surveyed row on 2 of these drives and adaptive on 1. Physical cone-flange clearance stayed positive in all 34 rendered drives. The suite includes two additional independent U-turn launches per mode, one higher-speed two-lap drive per mode, and a shorter pilot of the S-gap start per mode. All 43,450 captures had fresh detector results. The measured results describe these fixed cone placements, initial conditions and calibrated simulator.

## Matched 1 m/s drives

F is fixed and A is adaptive. “Pass” includes the extra course-specific tests. A dash in the time column indicates the car did not reach the goal within the recording. A shorter target means the actual wheel target was more than 1 µm inside its preferred circle on a positive drive command.

| Case | Fixed outcome | Adaptive outcome | Time to goal, s (F / A) | Minimum margin, cm (F / A) | Short wheel targets (F / A) |
|---|---|---|---:|---:|---:|
| East marked U-turn | Pass | Pass | 21.47 / 22.00 | 4.4 / 0.7 | 7 / 16 |
| West marked U-turn | Pass | Pass | 21.39 / 22.09 | 8.2 / 4.5 | 16 / 19 |
| Ordinary bend | Pass | Pass | 5.23 / 5.43 | 27.4 / 27.5 | 0 / 0 |
| Mirrored fork | Pass | Pass | 29.83 / 30.10 | 15.4 / 15.0 | 0 / 0 |
| Returning second row | Pass | Pass | 57.13 / 57.37 | 16.9 / 16.8 | 0 / 0 |
| Pure left row | Finish, missed check | Finish, missed check | 12.12 / 12.36 | 29.5 / 28.5 | 0 / 0 |
| Pure right row | Finish, missed check | Finish, missed check | 12.12 / 12.36 | 29.4 / 28.4 | 0 / 0 |
| Irregular right row | Pass | Pass | 12.59 / 12.91 | 23.3 / 21.8 | 0 / 0 |
| Irregular fork from station 20 | Finish, missed check | Finish, missed check | 29.80 / 30.17 | 13.5 / 13.6 | 0 / 0 |
| Same fork from station 8 | Stopped | Stopped | — / — | 12.3 / 12.3 | 0 / 0 |
| Full S with a 3.54 m gap | Stopped, touched row | Stopped | — / — | -0.3 / 11.6 | 0 / 1 |
| Same S from station 59 | Stopped, touched row | Stopped, touched row | — / — | -0.3 / -0.3 | 0 / 0 |
| Full two-ended shuttle | Stopped | Stopped | — / — | 4.3 / 1.2 | 11 / 21 |

![Minimum margins and fraction of shortened wheel targets in the paired drives](comparison.png)

## Where the controllers differed

**U-turns.** The previous fixed 1.0 m wheel and camera setup parked at 36.1° on each end. In the first new east fixed run, the car accepted short connected gates on the approach, took 35 successive high-bearing one-row targets around the apex, and reacquired bilateral gates at 108°. The first east adaptive run passed especially close to the outer wall after regaining bilateral support. Its closest swept row margin was 0.67 cm and its closest flange margin was 1.92 cm. A body can stay clear of each cone while passing closer to the curve interpolated between cones. The first west adaptive run briefly commanded zero speed for three captures before continuing. [First U-turn capture notes and target traces](first-uturns.md)

![New fixed, new adaptive, and previous fixed rear-axle trajectories with applied speed in the current runs](turns.png)

**One row and the returning second row.** All six pure-row drives finished. Across positive commands up to their finish gates, neither controller selected a false bilateral gate or the wrong side. The three curves on the irregular row passed their heading-response checks. On each mirrored row the last curve turns 36° over its marked arc. The car delivered about 12.7° of that heading change inside the arc in fixed mode and 12.0° in adaptive mode. Both missed the 18° requirement. Each mode also reacquired genuinely cross-row gates on the mixed S and sustained bilateral driving for more than 25 m beyond station 55. None of those six pure-row or two mixed-S drives needed a shorter-than-preferred wheel target before the finish.

**The long-gap fork.** On the same irregular placement, spawning at station 8 tested the approach to a 3.04 m outer-row gap beginning at station 11.93. Fixed stopped at station 11.27 and adaptive at 11.03. The first zero commands in either run came near station 10.67; both cars briefly recovered. At the sustained stop, fixed capture 204 and adaptive capture 210 each accepted six observations and had valid native motion. An offline replay matched three cones to each physical row, but most were distant. Each case had one cone within about 1.3 m forward and the other five beyond 3.1 m. The planner could form neither a connected credible gate path nor a three-cone row chain. VIO subsequently stopped providing usable motion in the fixed run. The first stop in both runs was geometric.

Starting at station 20 bypassed the gap and isolated the divider. Each car chose one lane, merged, and finished with at least 13.5 cm of cone clearance. The scorer found a selected path segment crossing the surveyed divider on 10 fixed captures and nine adaptive captures. The vehicles stayed on their chosen branch. This geometric flaw makes both strict scores fail despite the successful driven trajectories.

**The irregular S.** From station zero, fixed stopped at 10.12 m and adaptive at 22.80 m. Both are upstream of the designated 3.54 m gap at stations 63.15–66.69. At fixed capture 341, the sensor policy placed a physical left-row cone only 0.57 m ahead and 0.07 m right of the chassis origin. The connecting segment failed clearance and every one of 28 one-row steering candidates failed the swept-body check. At adaptive capture 702 the detector supplied three accepted observations, the bilateral candidates failed their evidence checks, and the one-row stage had no eligible chain. The drives reached these decisions from different vehicle poses and observation histories.

In the full S run, fixed retained 9.48 cm to the nearest physical cone, while the scorer confirmed that the vehicle touched the interpolated row between cones. The conservative swept-row bound was −0.28 cm. Adaptive retained 15.81 cm to the row and 11.56 cm to the cones.

**Full two-ended shuttle.** From station zero, both cars rounded the complete east U-turn, took the opposite arm and rejoined the trunk. Both stopped on that trunk near world position (15.7, 9.8) m, before reaching the west mouth. Fixed capture 1775 and adaptive capture 1789 both had valid native motion and seven accepted observations. Each remaining bilateral candidate passed the target and swept-body checks, but had two distinct fresh left-row IDs and only one fresh right-row ID. The planner requires two on each row. On the previous capture a three-cone one-row chain was available; at the stop there was none. Clearing both isolated U-turn fixtures therefore leaves a separate return-trunk evidence problem.

**Direct S-gap approach.** In the 460-capture pilot both cars crossed the physical gap between stations 63.15 and 66.69, then stopped with search still active. A fresh pair ran for 900 captures (30 s) from the identical station-59 pose. The extended runs are the single scored condition in the table. Fixed reached station 67.19 m (0.50 m beyond the gap) and ended in the parked search phase. Adaptive reached station 67.14 m (0.45 m beyond the gap) and ended in the parked search phase. The clearance scorer tests the interpolated boundary across an omitted cone interval. The two-metre post-gap goal is at station 68.69 m.

## Repeated U-turns

| End / launch | Fixed time, s | Adaptive time, s | Fixed row / flange, cm | Adaptive row / flange, cm |
|---|---:|---:|---:|---:|
| East / 1 | 21.47 | 22.00 | 4.36 / 7.31 | 0.67 / 1.92 |
| East / 2 | 21.47 | 21.95 | 4.35 / 7.30 | 1.26 / 2.16 |
| West / 1 | 21.39 | 22.09 | 8.24 / 8.75 | 5.16 / 4.45 |
| West / 2 | 21.40 | 22.04 | 7.88 / 8.49 | 5.84 / 4.91 |

Each cell comes from an independent renderer, detector and odometry launch. The car took the legal opposite arm with its whole body clear of the exit mouth in all eight drives. At both ends and in both launches, fixed provided greater swept row and cone-flange margins. Two launches per condition show repeatability for these fixtures.

## Speed sensitivity on a 31.20 m circuit

| Controller | Lap 1 | Lap 2 | Applied mean / peak speed | Peak lateral acceleration | Lane / cone clearance |
|---|---:|---:|---:|---:|---:|
| Adaptive | 21.50 s | 20.72 s | 1.46 / 2.00 m/s | 1.00 m/s² | 26.2 / 25.6 cm |
| Fixed | 16.92 s | 16.48 s | 1.85 / 2.00 m/s | 1.13 m/s² | 27.1 / 26.7 cm |

At a 2 m/s cruise ceiling both cars completed two directed laps, with positive continuously bounded clearance throughout. Fixed took 33.39 s and adaptive took 42.22 s. Both attained 2 m/s. Adaptive lowered its command below the shared limits due to preview curvature on 826 captures, its acceleration limit on 369, and the available horizon on 11. Fixed hit the shared curvature limit from the actual steering target on 476 of 1,002 positive-command captures. Both retained their preferred target radius throughout. The 95th-percentile inter-frame steering step was 0.52° fixed and 0.28° adaptive.

![Standard circuit rear-axle trajectories and applied speeds through two laps](circuit.png)

## Steering stability, speed and computation

| Case | Mean applied speed, m/s (F / A) | 95th-percentile steering step, ° (F / A) | ≥1° immediate reversals (F / A) | Workstation policy p50 / p95, ms (fixed · adaptive) |
|---|---:|---:|---:|---:|
| East marked U-turn | 0.98 / 0.95 | 0.57 / 0.66 | 1 / 1 | 2.83 / 9.43 · 2.87 / 8.34 |
| West marked U-turn | 0.98 / 0.94 | 0.67 / 0.62 | 0 / 0 | 2.81 / 7.42 · 2.75 / 6.39 |
| Ordinary bend | 0.95 / 0.92 | 0.25 / 0.26 | 0 / 0 | 3.19 / 3.44 · 3.13 / 3.50 |
| Mirrored fork | 0.99 / 0.98 | 0.30 / 0.26 | 0 / 0 | 2.77 / 4.47 · 2.77 / 4.48 |
| Returning second row | 1.00 / 0.99 | 0.17 / 0.14 | 0 / 0 | 2.45 / 4.08 · 2.46 / 4.10 |
| Pure left row | 0.98 / 0.95 | 0.49 / 0.36 | 0 / 0 | 3.83 / 7.55 · 3.51 / 6.75 |
| Pure right row | 0.98 / 0.95 | 0.45 / 0.41 | 0 / 0 | 3.52 / 6.71 · 3.53 / 6.67 |
| Irregular right row | 0.98 / 0.95 | 0.59 / 0.50 | 0 / 0 | 2.60 / 5.45 · 2.57 / 5.54 |
| Irregular fork from station 20 | 0.99 / 0.98 | 0.34 / 0.28 | 0 / 0 | 2.61 / 20.62 · 2.62 / 20.62 |
| Same fork from station 8 | 0.07 / 0.06 | 0.29 / 0.30 | 0 / 0 | 0.01 / 1.35 · 0.56 / 1.51 |
| Full S with a 3.54 m gap | 0.11 / 0.22 | 0.65 / 0.27 | 0 / 0 | 4.76 / 9.58 · 0.40 / 2.78 |
| Same S from station 59 | 0.28 / 0.28 | 0.86 / 0.52 | 2 / 0 | 0.66 / 12.82 · 0.69 / 14.14 |
| Full two-ended shuttle | 0.39 / 0.39 | 0.46 / 0.43 | 1 / 0 | 0.78 / 11.56 · 0.80 / 11.15 |

Mean applied speed includes time spent stopped. The steering step uses adjacent positive drive commands. An immediate reversal is two consecutive steering changes of at least one degree in opposite directions. These summaries distinguish an isolated jump from regular alternating commands. For example, the first east adaptive run had one immediate reversal and one 22.1° single-capture steering change, despite a 0.66° 95th percentile. The actuator model rate-limits the applied steering.

Across the primary cases, fixed produced 34 shortened targets in 8,496 positive commands, and adaptive produced 57 in 8,981. After driving got underway, 4 fixed drives and 5 adaptive drives issued at least one zero-speed command before the goal or recording end. After the initial exposure, an invalid motion increment occurred in 1 fixed and 0 adaptive drives over those windows. The JSON includes the first zero-command capture of each episode and its reason.

Policy compute time measures `policy_end_ns − policy_start_ns` on the RTX 4090 workstation while two simulator processes ran in parallel. It includes parked captures on unfinished drives. Sensor inference, VIO, command transport and physical actuator response have separate clocks. Real-car policy latency requires on-car measurement.

## What the comparison measures

Every matched pair starts from rest. Both drives use the same installed cone positions, spawn pose, observation budget, D455 camera model, independent 1.0 m pursuit-preview gaze, loss search, 30 Hz controller, screened stereo-inertial odometry, and rate-limited steering and longitudinal plant. The policy receives anonymous cone observations. The scorer uses surveyed cones and independently replays the actual actuator commands. The study checks the archived profile, runtime source hashes, detector engine, physical scene, IMU profile and pose across the pair. The high-speed circuit has its own two-lap goal and 2 m/s ceiling.

**Fixed** requests a 1.0 m wheel target and the configured cruising speed. **Adaptive** requests a speed-dependent wheel radius and additionally limits speed by preview curvature, remaining supported path length and acceleration. Both modes shorten their target at a credible path endpoint, use the actual rear-axle radius for steering, and can reduce speed for short targets and target curvature. All shared limits apply to both columns of the comparison. Its design measures the combined effect of adaptive speed and adaptive lookahead. [Policy and equations](../cone-policy-tutorial.md) · [Parameter values](../../autonomy/policy_parameters.toml)

A U-turn passes when the entire car leaves the original mouth on the opposite arm with positive swept margins. The full shuttle requires opposite-arm visits at both ends followed by a return to the starting pose. The fork requires one legal passage and a finish at station 48.7 m. The variable S requires station 85.25 m and, for a strict pass, sustained bilateral driving after its missing row returns. The ordinary bend requires 5 m of forward progress. Each pure-row course has a directed finish and a separate minimum heading-response requirement on every prescribed curve. The high-speed circuit checks ordered sector gates and directed finish crossings on each lap. [Scoring implementation](../../autonomy/compare_preferred_lookahead.py)

Clearance values are conservative signed lower bounds that account for the swept body between actuator substeps. The table reports the smaller of the surveyed row and physical cone-flange margins. The standard circuit uses its surveyed nominal lane for the boundary metric. Turn, full-shuttle and pure-row margins stop at the goal. Fork, variable S and ordinary-bend margins use the native recording-wide score, including any motion beyond the goal. Controller statistics and arrival times stop at the first goal or at the final capture if the goal was missed. A positive physical margin and a missed route goal can occur together.

## Reproduce the drives and scores

In the configured simulator repository, the following launches the paired cases, repeats each isolated U-turn with fresh detector and odometry processes, and rebuilds the JSON and figures. `--cases` accepts a subset, including `east`, `west`, `fork-gap3-approach`, `full-s-gap3`, `round-trip`, and `circuit-2mps`. Use a fresh output directory for a new profile or source revision. The launcher can resume a partial batch when the archived source and profile match. The 30 November recordings use a pan shaft at chassis X = −80 mm. The current −135 mm shaft location changes the camera geometry on a new drive. The earlier fixed trajectory overlay uses the corresponding camera-preview recordings when those files are available locally.

```sh
python3 autonomy/run_preferred_lookahead.py .local/preferred-lookahead-repeat
python3 autonomy/run_preferred_lookahead.py .local/preferred-lookahead-repeat --cases east west --repeats 2
.local/export-tools/venv/bin/python autonomy/compare_preferred_lookahead.py .local/preferred-lookahead-repeat --output .local/preferred-lookahead-repeat/analysis
```

The run-relative paths, original command settings in each launcher manifest, and archived `frames.jsonl`, `setup.json`, `policy_parameters.toml` and `verification.json` support inspection down to an individual exposure. The JSON includes completion, clearance, fresh capture counts, invalid motion increments, effective radii, cap activity, stopped-command episodes, and steering and timing distributions. [All per-drive measurements](results.json) · [Trial launcher](../../autonomy/run_preferred_lookahead.py) · [Geometric stress tests](geometric-stress.md) · [First U-turn capture notes](first-uturns.md)
