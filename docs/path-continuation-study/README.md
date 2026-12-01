# Following the last supported path through a brief gap

**Keep bounded path continuation disabled.** It did not convert a stop into a completed course on any of the 16 matched course/controller conditions. Both arms reached 10 goals. All five continuation episodes ended in another stop. The fixed controller lost 0.42 m of progress on the upstream fork relative to its baseline launch.

## Closed-loop comparison

Each entry covers one fixed and one adaptive controller. A shuttle goal requires two legal U-turns via opposite arms and a return to the start. The last column counts positive continuation commands up to the scored finish, or through the full recording when the goal was missed.

| Course | Goal with baseline | Goal with continuation | Continuation captures, fixed / adaptive |
|---|---|---|---:|
| Original J08 shuttle | Both stopped on the return trunk | Both stopped on the return trunk | 3 / 4 |
| Regular held-out shuttle | Both completed round trip | Both completed round trip | 0 / 0 |
| Independently seeded shuttle, 6104 | Both stopped at west bulb | Both stopped at west bulb | 4 / 0 |
| Fork with 3.04 m upstream gap | Both stopped before the divider | Both stopped before the divider | 7 / 7 |
| Ordinary mirrored fork | Both finished on the correct branch | Both finished on the correct branch | 0 / 0 |
| Pure one-row courses, left, right and irregular | All six reached finish | All six reached finish | 0 / 0 on each course |

Thirty-two closed-loop Isaac Sim drives contributed 71,880 captures. Twenty drives were newly rendered and twelve matched baseline recordings were reused. Every capture had a fresh detector result. Both arms retained positive surveyed row and cone-flange clearance across all the scored windows. Each passed all course-specific checks in 6/16 conditions. The four regular left/right one-row drives in each arm reached their finish but missed the opposing-turn steering check. The irregular one-row drive passed that check in both controller modes. One adaptive irregular-row launch timed out before its first capture and was repeated with the same settings. This is one successful simulator launch per arm and condition. The results describe these placements and starts. [Per-drive results, native checks and recording manifests](native-results.json)

On seed 6104 the fixed controller's last accepted path came from bilateral gates. It continued until only one original anchor was updated, despite eleven cone observations that capture. Only about five pixels of the disappearing anchor's projected width remained inside the 1280-pixel image. Adaptive never used continuation on its way to the same west-bulb stop. Both controllers cleared both bulbs on the other held-out placement, with continuation unused. [Seeded geometry](seed-6104-geometry.json) · [RGB projections](shuttle-visibility.json)

On the upstream fork the fixed baseline briefly reacquired after its first stop. With continuation enabled it stayed parked after the first seven-command episode and ended 0.42 m earlier. Adaptive also issued seven continuation commands and finished 0.023 m farther along the course. Neither reached the divider. The regularity of cone IDs at one capture was sufficient to justify a short command on these tests, but it did not establish that the next part of the corridor would become observable.

The experimental switch remains off in the shared policy profile. The policy, verifier and fixture regression suites passed 272 autonomy tests and 11 course-fixture tests.

## What caused the original stop?

Both original J08 shuttle drives cleared the east U-turn. They stopped on the shared trunk on the way back. In the fixed drive, Delaunay last accepted a path at capture 1771. The one-row planner then accepted three successive paths through capture 1774. On capture 1775 both planners rejected the scene. The adaptive drive followed the same sequence, four captures from its last accepted Delaunay path to the first stop at 1789.

| At the first stop | Fixed | Adaptive |
|---|---:|---:|
| Age of the third cone in the last accepted row | 0.867 s | 0.867 s |
| Prior observations of that cone | 140 | 150 |
| Its principal position uncertainty | 2.11 cm | 2.11 cm |
| Largest error between a current observation and one of the two transported row anchors | 2.15 cm | 2.07 cm |
| Rear-axle distance to the transported endpoint | 0.937 m | 0.953 m |
| Minimum surveyed body-to-row gap along the hypothetical pursuit arc to that endpoint | 0.335 m | 0.333 m |

The one-row fit requires three cones. Its third cone had aged from 0.833 s to 0.867 s, across the 0.85 s cutoff. A **different** remembered cone prevented bilateral acquisition. The same three gate pairs seen four captures earlier were still the only candidate. Three of their four cones were updated, but the fourth had last been seen 0.467 s earlier. The freshness limit is 0.36 s and each side needs two fresh cone estimates. That cone had 128 or 134 prior observations and approximately 1.7 cm uncertainty. Changing only its age on a diagnostic copy made the gate evidence pass in both replays. The short-lived one-row fit and bilateral rejection therefore have distinct, reproducible explanations. [Gate and cone estimate replay](shuttle-evidence.json) · [Previous-path geometry](previous-path-geometry.json)

## What the experiment lets the car do

The ordinary Delaunay and one-row planners run on every capture. Each accepted path can supply a snapshot of its vertices and original support cones. For a bilateral path these are the cone IDs used as nearby left and right anchors. All snapshot anchors must be confirmed and have principal position uncertainty at most 8 cm. If both planners fail on a later capture while the car is moving, the experiment tries the following steps.

1. Express the remaining vertices and original anchor positions in the new vehicle frame. For ego translation $t$ and yaw change $\psi$, each point becomes $p' = R(-\psi)(p-t)$. Drop leading vertices that are now behind the rear axle. Connect the rear axle to the remaining vertices, preserving their order and the original endpoint.
2. Require at least two distinct original anchor IDs to have matched detections on this capture. Bilateral origins require one on each side. For each matched anchor, the largest covariance standard deviation must be at most 8 cm, and the raw detection must be within 10 cm of the transported original position. The original positions stay fixed in the world implied by the selected ego motion throughout the episode.
3. Apply the usual steering law and clearance checks. All remembered cones are obstacles. Check every path segment and the swept vehicle footprint over the normal control, transit and braking horizon. With endpoint distance $d$ from the rear axle, brake capability $a$, and reaction interval $\tau=\Delta t+t_{\mathrm{transit}}$, require $v\tau + v^2/(2a)\le d$ at measured approach speed $v$. In addition to the existing caps, the command must satisfy $v_{\mathrm{cmd}}\le\min(0.40,\sqrt{(a\tau)^2+2ad}-a\tau)$ in m/s. The actual plant may carry more than 0.40 m/s briefly during deceleration.
4. Give ordinary planning first choice on the next capture. Continuing never renews the snapshot or extends its endpoint. Two seconds from the last normal decision is the absolute limit. Loss of motion compensation or corroboration, a measured speed at or below 0.04 m/s, or a stopped command ends eligibility. Starting, restarting and selecting a new branch require normal path acquisition.

The camera follows the ordinary pursuit-preview rule during continuation. Its geometric target comes from the transported path, with the remembered or nominal width available for the curvature offset. The camera and steering retain their separate 1 m fixed preferences. The adaptive wheel controller can change its own preferred distance. No survey coordinates, simulator pose or future detections enter a decision. [Implementation](../../autonomy/policy.py) · [Parameters](../../autonomy/policy_parameters.toml) · [Independent command and history checks](../../autonomy/verify_policy.py)

## Recorded-input controls

The paired replay covers 9,064 captures across 14 archived drives. Each comparison runs to a genuine driving-to-stopped transition with the same observation and motion history as the original policy. After testing the candidate command, it restores the baseline state before testing a later transition. There were 12 such transitions. The candidate continued at eight and stopped at four. The left, right and irregular one-row drives in both controller modes had no loss of support over the scored portions.

Two controls explain the value of keeping the evidence and clearance checks separate.

- On the upstream fork, the rule accepted the first loss of support in each controller mode. At the later loss it stopped in both. A cone in the last accepted row then had only one associated observation, so the original path had never qualified for continued use.
- At the fixed controller's final stop on the S-course, four original landmarks agreed within 3.2 mm. The candidate still stopped because the steering arc failed the swept-body check. The original brake-to-rest trajectory itself just intersected the interpolated row there. On the adaptive recording the final loss had only one matched original anchor.

One candidate command followed immediately by braking stayed clear in all eight accepted replay cases. The minimum surveyed body-to-row and body-to-flange margins across those maneuvers were 17.0 cm and 13.6 cm respectively. These are local counterfactuals. The downstream detector, VIO and planner outcomes come from the rendered drives. [Matched decisions](matched-onsets.json) · [Steering-hold comparison](steering-hold.json)

## What happened in the J08 camera loop?

The rule fired once in each 4,500-capture drive. On the fixed controller it issued three successive 0.40 m/s commands (captures 1775–1777). On adaptive it issued four (1789–1792). Normal planning never reacquired the trunk. Both cars completed the east turn, stopped before the west turn, and remained there until the 150 s recording ended.

| Measured on the return trunk | Fixed | Adaptive |
|---|---:|---:|
| Duration of continuation commands | 0.100 s | 0.133 s |
| Vehicle midpoint travel over those captures | 8.16 cm | 9.13 cm |
| Baseline travel over the corresponding captures | 8.19 cm | 9.13 cm |
| Final midpoint position difference between launches | 0.61 cm | 1.01 cm |

Ordinary braking already carried the car almost exactly that far. When the second confirmation disappeared, the applied speeds were still 0.665 and 0.484 m/s. Some of the centimetre-scale difference between launches was present before the first intervention.

The near confirming cone was authored outer-row cone 65, on the car's left as it traveled in reverse along the trunk. Projecting its complete mesh using the measured simulator pose, RGB calibration and exposure-time pan gives a direct explanation. At the last fixed-mode continuation capture, the rightmost point of the cone projected to image column **14.2**. One capture later it projected to **−6.5**. In adaptive those columns were **12.6** and **−0.5**. At that point one original anchor remained visible. Other cones still produced detections, but the near one was physically outside the image. The remaining last-supported endpoint was still about 0.87 m away on the preceding capture. [Exposure-by-exposure projection](shuttle-visibility.json)

![Original cone evidence and rear-axle travel with each controller at the same return-trunk approach](shuttle-comparison.png)

The two travel traces in each panel are aligned at the same surveyed cross-section 0.60 m before the original loss, facing the same direction. They almost coincide. The orange markers show actual captures using the previous path. Local cone IDs in the schematic belong to the archived fixed-mode run.

## Reproduction

Run from the `robot_sim` directory on the Isaac Sim workstation. The study launcher writes separate parameter snapshots and ROS domains for the two experimental arms, plus a manifest for each recording. Trial arguments set the D455 camera, screened VIO, limited actuator plant, pursuit-preview pan, 30 Hz captures, and 1 m/s cruise ceiling. This study predates the change to the −135 mm pan pivot. Both arms used the −80 mm pivot. A repeat with the current mount requires freshly rendered drives for both arms. These commands render every arm independently in a new directory and score the resulting recordings.

```sh
.local/export-tools/venv/bin/python autonomy/run_continuation_study.py --no-reuse-archived-baselines --output .local/continuation-repeat
.local/export-tools/venv/bin/python autonomy/compare_continuation_study.py --input .local/continuation-repeat .local/continuation-repeat/results.json
```

The regular held-out shuttle uses different cone stations from J08 but shares its original placement seed. The independent seed 6104 redraws stations, offsets, knocks and omissions on the same road geometry while keeping its 28 dense outer U-turn markers. Its physical scene has 195 cones. An independent continuous check of the prescribed route found at least 9.40 cm from the car to the cone flanges and a required steering angle of at most 0.412 rad against the car's 0.45 rad limit. [Seeded placement and route check](seed-6104-geometry.json)
