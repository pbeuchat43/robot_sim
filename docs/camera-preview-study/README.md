# Choosing a camera preview distance independently of steering

**Recommendation.** Keep the shared pursuit-preview camera rule with an independent 1.0 m camera radius. The 0.5, 1.0 and 1.5 m settings produced the same route outcomes on these eight scenarios. Looking a different distance along the selected path changed the pan angle but did not resolve the U-turn stalls. The ordinary rule both maintained a single row and recognized an actual second row when it returned.

## Results at fixed 1.0 m planner and steering lookahead

| Course | 0.5 m camera | 1.0 m camera | 1.5 m camera |
|---|---:|---:|---:|
| Dense east U-turn | Stopped at 38.8° | Stopped at 36.1° | Stopped at 39.0° |
| Dense west U-turn | Stopped at 36.1° | Stopped at 36.1° | Stopped at 33.2° |
| Ordinary bend | Passed | Passed | Passed |
| Fork | Passed, right branch | Passed, right branch | Passed, right branch |
| Left row with right row returning | Passed | Passed | Passed |
| Pure left row | Clear finish, final arc 12.9° | Clear finish, final arc 12.6° | Clear finish, final arc 12.2° |
| Pure right row | Clear finish, final arc 12.8° | Clear finish, final arc 12.6° | Clear finish, final arc 12.2° |
| Irregular right row | Passed | Passed | Passed |

There was one independent launch per cell. The hairpin angles measure the furthest rear-axle progress around the bend. The mirrored-course angles measure the magnitude of the change in chassis heading **inside the final 36° arc**. Its pass threshold was 18°. All six mirrored drives tracked through the curve and crossed the finish, but spread some of the yaw change into the approach and exit straight. The smallest swept body-to-cone flange clearance on the irregular row was 22.3 cm. Across the nine pure-row drives, all 3,309 positive drive commands through the finish selected the correct physical boundary, and no drive commanded motion through a false two-sided gate. Pure-row RMS errors relative to the intended 0.6 m-offset driving line ranged from 7.8 to 8.6 cm.

All 20,265 captures had fresh matched detector input. All 24 drives retained positive swept clearance. Eighteen reached the course goal, and twelve passed every course requirement including the in-arc heading check. These results cover the layouts, initial poses and single returning-row arrangement exercised here. [Complete per-drive measurements](results.json)

![Matched driving outcomes for all 24 camera-radius settings and courses](outcomes.png)

![Recorded paths on the three pure-row courses at all three radii](single-row-paths.png)

The cameras did point differently even where the drive outcome agreed. At the same elapsed time on the irregular row, the shafts pointed 30.2°, 12.4° and 15.8° right respectively, and each policy accepted four cone observations. These are the original RGB captures from the three separate drives.

![Three original camera views on the irregular right row, at 10.8 seconds](camera-views.jpg)

## What changed in the policy

The planner first chooses a cone-supported path. Pure pursuit picks the wheel target on that path using its steering lookahead. Pursuit-preview can now pick a second point on the same measured path for the camera. Set `pan.pursuit_preview_radius_m` to a positive radius in metres to enable independent gaze. The shipped value is an independent **1.0 m**. Set it to zero to follow the actual wheel target, including changes under adaptive wheel lookahead. With a positive camera setting, switching to adaptive steering keeps the camera radius independent. Earlier recorded parameter files retain their original behavior. [Parameter file](../../autonomy/policy_parameters.toml) · [Camera target selection](../../autonomy/pursuit_gaze.py)

Let the rear axle be $a$, the selected path $p(s)$, and the camera radius $L_c$. The camera anchor is the first usable forward intersection satisfying $\|p(s)-a\|=L_c$. When the whole supported path lies inside that circle, the camera uses its final measured path point. When the path reaches the radius but the intersection fails the forward check, it falls back to the wheel target. The camera then applies the existing inward curvature offset at its own anchor, bounded by the measured or remembered track width, predicts one capture of vehicle motion, and aims from the pan pivot. The recorded pan diagnostics include the wheel target, the camera anchor, the radius actually achieved, and the reason the anchor was chosen. The ordinary path-loss search is shared by all three radii. [Camera steering equations](../cone-policy-tutorial.md#gaze)

## Matched Isaac drives

We tested three independent camera radii, 0.5, 1.0 and 1.5 m. Wheel and planner lookahead were fixed at **1.0 m** on every capture, with adaptive wheel lookahead off. Each condition started from rest, using D455 RGB/stereo, the same cone detector, screened stereo-inertial odometry, command-only pan estimation and the rate-limited 1 m/s plant at 30 Hz. Within each course we held spawn, cone placement, offset behavior, observation window and speed fixed. The survey was used to score the drives. The policy received the estimated cone positions.

| Case | What earns a pass |
|---|---|
| Dense J08 east and west | Clear the entire car through the original mouth on the opposite arm with positive swept row and cone clearance. |
| Ordinary bend | Drive at least 5 m of the two-sided 7 m-radius bend with positive physical clearance. |
| Mirrored fork | Select one of the two passages, clear the divider and finish on the shared route with positive clearance. |
| One side returning to two | Start at station 28 m with a single left row, reacquire gates that genuinely connect the left and returning right row, then finish the variable S course. |
| Three purely one-sided tracks | Drive through all three alternating bends, remain on the starting side, and cross the directed finish gate with clearance to the only physical row and the cone flanges. There is extra marked straight beyond the finish for camera visibility. |

The left-row and right-row courses are exact reflections. Their turning radii are 2.4–2.8 m. The third course has a right row, different alternating bends with 2.15–3.10 m radii, and lateral cone-placement scatter up to 8.5 cm. All three have occasional deliberate omissions. Along the mirrored rows the largest resulting cone-to-cone gap is 1.52 m. On the irregular row it is 1.65 m. [Track dimensions, launch commands and scoring](single-row-fixtures.md)

![The three fully one-sided courses, with cone gaps and directed finish gates](single-row-fixtures.png)

## Why the U-turns stopped

These runs used the earlier controller that required the gate path to reach its requested radius and limited one-row target bearing. The revised policy can use a shorter endpoint and slow for target curvature. [Subsequent fixed and adaptive drives](../preferred-lookahead-study/README.md)

None of the six drives cleared a U-turn with wheel/planner lookahead held at 1.0 m. All retained positive swept clearance. Across camera radii 0.5 / 1.0 / 1.5 m, the rear axle reached 38.8° / 36.1° / 39.0° around the east arc and 36.1° / 36.1° / 33.2° around the west arc before parking. The geometric nose is at 90°. Earlier 0.5 m wheel **and** camera runs cleared both ends. [Earlier matched steering and camera study](../uturn-lookahead.md)

At the first stop commands, detector data and stereo-inertial odometry were fresh. At all three east stops, the policy accepted eight outer-arc observations and one inner-divider observation. The west runs accepted seven to eight outer-arc observations and two divider observations. The planner generated 22 candidate gates in each east case and 25 in each west case. None led to an admissible 1.0 m path; the single-row alternative also failed. On the last supported path, the 1.5 m camera request could reach only about 1.06 m in the east and 1.08 m in the west. This is where the supported-endpoint fallback matters.

We replayed each exact first-stop capture and its complete cone-estimate history. With the same camera evidence and vehicle pose, each of the six cases admitted a path at every tested shorter planner/pursuit radius from 0.5 to 0.9 m. Some east cases produced genuine gates across the divider, while the west cases could follow the marked outer row. This isolates a local planner limitation. Completing the maneuver after such a fallback would require separate closed-loop tests. [Frozen-capture evidence and reproduction commands](frozen-stops.json)

## Would a periodic check find the second row earlier?

The pure courses measure how the car maintains its only boundary. The mixed S course measures what happens when a second row actually appears. All three camera radii first drove through **five genuine cross-row gates on capture 718** (23.90 s). The first returning-cone observation was at capture 661 in all three runs. Each car reached three continuous metres of verified cross-row driving on capture 807. At capture 718, the rear axle was at station 51.98 m, about 3.19 m before the first returning right-row cone at station 55.17 m. The scorer matches gate endpoints to physical rows offline.

We also projected surveyed cone centers into the RGB image at the recorded car positions, using the recorded detector depth limits and forward observation bounds. We compared the physical shaft angle on each exposure with angles sampled every 5° from −60° to +60°. This is an optimistic geometric check. It allows an instantaneous pan and does not predict occlusion, detector success, a valid gate, or the resulting vehicle trajectory.

- Without a planar range limit, keeping **two** known left-row centers within 2 m in the same image permitted one returning right-row center to project at capture **624**, about 1.2–1.3 s before it projected at the actual pan. That far cone was **6.31 m** away in the ground plane. The detector uses optical-axis depth, which is shorter for cones near an image edge. The first sampled angle achieving this joint view was +60° (left), even though the new row was on the right of the route.
- When the returning cone also had to be **within 4 m** of the car, the actual pan and the best sampled alternative both achieved the joint view at **capture 696**, for all three drives. The recorded camera already retained the near row while looking far enough to see the returning row.

For these layouts, I would keep one pursuit-preview rule and reserve the existing sweep for loss of a supported path. A useful reason to try an occasional check while driving would be evidence that a returning row stays outside the ordinary view long enough to delay a decision. An especially informative test would put the returning row around a bend on the far side, then compare a brief glance with ordinary gaze, measuring near-row freshness as well as time to a usable two-sided path. [Geometric measurements](return-visibility.json) · [Projection code](../../autonomy/preview_return_visibility.py)

## Reproduce

From the configured simulator repository, `python3 autonomy/run_camera_preview_study.py .local/camera-preview-repeat` launches all conditions in a fresh directory. The published runs used the earlier pan pivot at chassis X = −80 mm. The current mount uses −135 mm. Use `--cases` and `--radii` to select a subset. Each recording includes its parameter file, renderer pose and shaft angles, policy decisions, observations, applied actuator commands and verification results. [Trial launcher](../../autonomy/run_camera_preview_study.py)

Rebuild the published measurements and figures from the original `.local/camera-preview-study` manifests with these commands. The full regression suite passed 258 tests, including both native GPU odometry checks.

```sh
.local/export-tools/venv/bin/python autonomy/compare_camera_preview.py
.local/export-tools/venv/bin/python autonomy/preview_return_visibility.py
.local/export-tools/venv/bin/python autonomy/plot_preview_camera_samples.py
```
