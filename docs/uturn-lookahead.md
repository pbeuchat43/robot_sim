# Can better cone placement carry the car through the J08 hairpin?

## Results from the camera-driven car

**Marking the outside of the bend made both turns drivable with the existing policy at 0.5, 0.6 and 0.7 m. At the current 1.0 m default, both cars still stopped.** The original layout yielded zero clear returns in 12 drives and the smoothly marked layout yielded seven in 12. A clear return includes the entire car exiting the mouth on the opposite arm. The two layouts share the same nominal geometry. New drives on the nine long double-turnaround variants now default to the dense outer arc. Choose `--cone-layout missing` to reproduce the sparse comparison.

| Fixed lookahead | Original east | Original west | Marked east | Marked west |
|---:|---:|---:|---:|---:|
| 0.5 m | Stopped at 50° | Stopped at 58° | Clear · 13.0 cm | Clear · 13.2 cm |
| 0.6 m | Stopped at 64° | Stopped at 62° | Clear · 12.8 cm | Clear · 13.4 cm |
| 0.7 m | Searching at 104° | Stopped at 65° | Clear · 11.4 cm | Clear · 13.3 cm |
| 0.8 m | Stopped at 50° | Stopped at 67° | Clear · 9.5 cm | Stopped at 101° |
| 0.9 m | Stopped at 51° | Stopped at 68° | Stopped at 55° | Stopped at 51° |
| 1.0 m | Stopped at 50° | Stopped at 57° | Stopped at 36° | Stopped at 36° |

Angles measure the furthest the rear axle traveled around the bend. The clearance shown for each successful drive is the smaller of the conservative minimum swept body-to-row and body-to-cone flange margins. All 24 drives retained positive clearance, including the ones that stopped. All 19,680 captures had fresh detector input. Each row has one live run at each end on each of the two layouts. The live car chose east right-to-left and west left-to-right throughout. [Machine-readable results and per-drive archives](uturn-lookahead/results.json)

![24 measured outcomes at six fixed lookaheads](uturn-lookahead/outcomes.png)

The solid lines below show the rear axle in local coordinates. The dotted line cuts through the geometric nose of each turn. The return arm runs back toward the left of each panel. Across the marked east successes, the trajectories lie close together despite the different lookaheads.

![Rear-axle traces over the measured cones at each end of both layouts](uturn-lookahead/traces.png)

## Two checks beyond the matched comparison

We repeated the original east 0.7 m condition in a new 40 s run to give the camera time to finish its search. It reached 103°, completed the sweep, parked, and requested zero speed for the last 20.0 s. On the common 820-capture prefix, the two recordings’ chassis-center positions differed by at most 2.4 cm. The primary table retains the 104° measurement and “searching” status of the original drive.

We also shifted the starting pose **5 cm to vehicle left** on the marked layout with 0.5 m lookahead. Both cars completed the return again, with **12.9 cm east and 10.9 cm west** minimum swept clearance. The shifted drives chose the same arms as their centered counterparts. Each of these checks is an independent Isaac launch. [All three follow-up drives](uturn-lookahead/sensitivity.json)

For this car I would use a well-marked outer curve as a course-design assumption and **0.5 m as the next test setting**. It cleared both ends from both tested start offsets. The 0.6 m centered drives also cleared both ends with very similar margins. To decide whether to change the general policy default, compare those two settings with 1.0 m on the ordinary S-bends, one-sided sections and forks. To find a practical marking tolerance, next try widening the 0.28 m arc spacing toward 0.4–0.5 m or omitting one apex cone, one change at a time. The 0.28 m spacing is a successful example for these two U-turns. The coarsest workable spacing is still open.

## What the car was driving

The two ends of the J08 shuttle each split around a divider and turn back onto the shared trunk. On the original course, each outer semicircle had six irregularly spaced cones. At the east end the straight-line distance between neighboring cone centers on the arc ranged from 0.44 to 1.11 m, and at the west end from 0.40 to 1.03 m. Individual cones sat up to 7 cm and 8 cm radially off the nominal east and west curves, respectively. In the figure, the spacing labels follow the nominal arc, which gives a slightly longer distance across the largest east gap.

For the second layout, we placed **14 blue cones on each 1.2575 m radius outer semicircle**, one every 0.282 m measured along the arc. Both ends have half that spacing between the last cone and the tangent point. We kept the divider, the approach cones, the nominal pavement width and the surveyed route fixed. One important feature of this particular fixture is a 1.22 m gap from the preceding east approach cone to the first arc cone on one side. This experiment tests denser and more accurate placement together. The measured row follows the physical markers, so replacing the coarse chords also changes the room available at individual points on the bend. [Cone-placement recipe](../scenarios/course_designs/long_irregular/smooth_outer.py)

![Both physical layouts, overlaid for each end of the course](uturn-lookahead/outer-markings.png)

## What the driving policy knew

The camera supplied the ordinary detector with rendered images of blue cones. The policy saw estimated cone positions, with no survey, row IDs or indication that a U-turn lay ahead. Its usual planner searches chains of adjacent Delaunay gates, needs at least three gates for a two-sided path, and can fall back to a fitted one-sided row. The check on fresh evidence when a gate width jumps applies to every corner. The six possible pairings from the earlier four-cone image were an offline probe. The outside-entry trajectories were also offline. Neither experiment added a maneuver to the live policy. The pursuit-preview camera bias turns the camera toward the inside of any curved path. [Live planner](../../cone_policy/src/cone_policy/policy.py) · [Camera aiming](../../cone_policy/src/cone_policy/pursuit_gaze.py) · [Earlier gate-pair experiment](../autonomy/probe_hairpin_pairs.py)

Each Isaac drive started from rest 3.35 m along the approach before the mouth at the selected end. The car chose its own arm. We used the D455 camera model, the cone detector, screened stereo-inertial odometry, remembered-width mode, pursuit-preview pan and the rate-limited plant. Cruise speed was 1 m/s. Each drive ran for 820 captures at 30 Hz, about 27.3 s. There was one drive per layout, end and fixed lookahead, with adaptive lookahead disabled.

The lookahead is the radius of a circle centered on the rear axle. If $y_t$ is the lateral coordinate of the first forward path intersection, $b$ the wheelbase and $L$ the radius, the requested road-wheel angle before saturation is $\delta=\arctan(2b y_t/L^2)$. The deployed policy also uses $L$ when deciding whether a Delaunay path reaches far enough, how far along the path to check row anchors, and how much lateral displacement a one-sided target can have. In this archived wheel sweep the pursuit-preview camera followed that target. Its reproduction launcher sets `pan.pursuit_preview_radius_m = 0.0` to retain that coupling. Consequently the Isaac sweep measures the effect of changing the real policy parameter. The separate known-path experiment below isolates the effect on steering. [Pursuit and path checks](../../cone_policy/src/cone_policy/policy.py) · [Trial launcher](../autonomy/run_uturn_lookahead.py)

A **clear return** requires the rear axle to turn around the divider and cross the same mouth on the opposite arm, with positive swept-body clearance to both the surveyed rows and the cone flanges until the entire body has cleared the exit plane. The angular progress in the figures measures rear-axle travel around the semicircle. Turn-in is 0°, the geometric nose is 90°, and the end of the semicircle is 180°. The mouth is farther down the outgoing arm. The original simulator's “apex reached” flag covers a region before the geometric nose, so we report angles as well. [Route scoring](../scenarios/course_designs/long_irregular/stress_series/shuttle.py) · [Comparison and plotting](../autonomy/compare_uturn_lookaheads.py)

## How the extra outer cones helped at 0.5 m

At capture 345, the rear axle was 7.76 m beyond the approach mouth in all four drives. On the original layout, the controller accepted four cone observations at each end. On the denser layout it accepted ten in the east and nine in the west. Nine of the ten and eight of the nine respectively matched cones on the new outer arc. These identities come from matching observations to the survey offline.

The marked east and west drives reached the geometric nose near captures 375 and 373. Delaunay found 20 and 18 candidate gates respectively, yet could form no supported path. In both runs the existing one-row fallback selected **six cone estimates**, all on the marked outer curve. At that moment two fresh observations matched the curve at either end. Only one of the six selected cone estimates had been updated on that capture. The oldest selected cone estimate was 0.70 s old in the east and 0.73 s old in the west. At the geometric nose the rear axles had progressed 89.5° around their respective arcs. Both cars first regained a bilateral path after the nose, on capture 380 in the east (101° around the arc) and 383 in the west (114°). By captures 404 and 402 the cars had changed heading by 156° and 154°, respectively. Those later captures correspond to rear-axle progress of 159° and 160°. West briefly used a single row again on captures 420–442. On the original layouts both cars instead issued a stop for insufficient forward corridor and parked before reaching the nose.

![The outer cone estimates at both noses and the first bilateral gates on each return](uturn-lookahead/cone-memory.png)

The nose panels use green for the selected cone estimate updated on that exposure and orange for the five selected cone estimates carried forward. Labels give age in seconds. The second accepted outer-arc observation is a green cross. The five older centers lay outside the RGB image. The middle panels show the first supported bilateral path after the nose. East took five captures (0.17 s) from its nose snapshot to that first bilateral path, and west took ten (0.33 s). [Local cone IDs, ages and gate pairs](uturn-lookahead/cone-memory.json)

### Camera snapshots every 20 degrees

The two galleries follow the successful centered 0.5 m drives on the marked course. Use the side-by-side viewer to advance from 0° to 180°, or open an annotated sheet for the capture number, true pan angle at exposure, and chassis heading. Here 0° is the entry tangent of the semicircle, 90° is its nose, and 180° is the outgoing tangent. The car still has to drive along the return arm to clear the mouth. [Step through both camera views](uturn-lookahead/compare-views.html) · [East contact sheet](uturn-lookahead/views-east.jpg) · [West contact sheet](uturn-lookahead/views-west.jpg) · [All native-resolution PNGs](uturn-lookahead/views.md)

The original drives saved RGB checkpoints at captures 1, 410 and 820. We reconstructed the intermediate exposures in Isaac from the recorded chassis poses and physical shaft angles on the original scene. Every exposure is within 1.2° of its requested sample angle. At capture 410 the 99th percentile absolute RGB-channel difference between the original and reconstructed view was 3 levels out of 255 at each end. The manifests give the actual angles and all six checkpoint comparisons. [East samples and checks](uturn-lookahead/views-east.json) · [West samples and checks](uturn-lookahead/views-west.json)

![Original rendered camera images at capture 410, showing how the two runs developed at each end](uturn-lookahead/camera-views.jpg)

The four images share the capture time, about 13.6 s into each drive. By then the marked runs were already facing down their return arms, while the original runs were searching from a standstill. The different camera views are a consequence of where the policy drove and aimed the camera.

### Could looking farther around the corner reveal the exit earlier?

The surveyed-path experiment establishes that the steering geometry at 1.0 m permits a clear return. It bypasses the cone detector, cone estimator, route selection and pan. In the camera-driven trials a change to the wheel lookahead also changes the planning checks and the gaze target. A separate camera-only comparison is needed to measure the causal effect of pan.

We tested a specific visibility question without letting the car move. At each recorded pose, we projected the centers of the **first two outer cones beyond the outgoing arc tangent** through the calibrated RGB lens at the recorded shaft angle and again at the full inward limit. Both projections use the same vehicle pose and the current forward-chassis requirement. This answers when these landmarks could fit in the image and pass the forward check. Actual detection also depends on occlusion, depth, image quality and the detector.

| At the first zero-speed request with 1.0 m lookahead | East | West |
|---|---:|---:|
| Capture | 344 | 343 |
| Rear-axle progress around arc | 22° | 21° |
| Actual pan into the turn | 46° left | 48° right |
| Far-half outer arc centers at actual pan → full inward limit | 7 → 7 | 7 → 6 |
| First two exit outer cones in forward RGB view, actual pan → full limit | 0 → 0 | 0 → 0 |

At those first zero-speed requests the exit markers were 0.60 and 1.62 m behind the chassis origin in the east, and 0.23 and 1.32 m behind it in the west. The car then coasted, so the stop-command angles above precede the furthest-progress angles in the results table.

Along the successful 0.5 m trajectories, the first of these two exit landmarks entered the forward RGB view at 54° around the arc in the east and 43° in the west. A hypothetical camera already at full inward pan on every capture reached each milestone on **the identical exposure**. At the nose both actual pans were already about 59° into the turn. Other landmarks, or a different sequence of car poses, could respond differently. [Projection measurements, camera angles and marker locations](uturn-lookahead/exit-sightlines.json) · [Reproduce the sightline check](../autonomy/uturn_exit_sightlines.py)

A general camera rule worth testing is to look farther along a supported curve while the near boundary is still well observed. Reduce that lead if the curve direction becomes uncertain or the near row is about to leave view. On a fork, aiming aggressively toward one possible exit could make the assumed branch look better supported simply by cropping the competing branch. On a single row, the same motion could let the near anchors age out before the next set is detected.

A first closed-loop test would give the camera its own preview distance, then compare short and long camera preview with the steering and planner fixed at 1.0 m. Repeat both camera settings with steering and planner fixed at 0.5 m. Use the estimated path in every case, with the same camera slew rate, curvature bias and sweep behavior across the comparisons. Measure clean returns, clearance, freshness of selected near cones and time to a sustained two-sided path. Repeat on ordinary bends, forks and one-sided sections to measure the cost of extra camera lead.

### Why the west drive stopped at 0.8 m

On capture 368 the car was still following a single row. One capture later it had turned 85° and had six accepted observations. Delaunay produced 18 candidate gates and zero supported paths. On the one-row route, the lookahead-circle intersection lay 0.4432 m sideways from the rear axle. The current one-row check permits $|y_t| \leq 0.54L = 0.4320$ m. The target exceeded the limit by **11.2 mm**. Other candidates failed their own support or clearance checks. The car stopped and finished its search. Five observations in its final view matched the marked outer arc.

Replaying the same capture with the same cone estimates and history and changing only $L$ caused the planner to accept a seven-cone chain at 0.5, 0.6 and 0.7 m. This explains how lookahead can matter to recognizing a usable single-row path even when the vehicle has ample physical clearance. [Three frozen captures and all six target radii](uturn-lookahead/replay.json) · [One-row acceptance conditions](../../cone_policy/src/cone_policy/policy.py)

At the current 1.0 m default the first stop occurred at capture 344 in the east and 343 in the west on the marked layout. Each had **nine accepted observations**. Eight in the east and seven in the west matched the new outer arc. The east and west searches had 22 and 25 Delaunay gates respectively, with zero supported paths. The best one-row alternative identified by a shorter lookahead on the same capture missed the 1.0 m lateral cap by just 0.7 mm in the east and 2.3 mm in the west. This single-capture replay identifies a decision boundary. At the end of both 1.0 m drives the camera still supplied seven accepted arc observations. A gain change that admits a path on one capture still needs closed-loop testing, as the separate 0.9 m drives illustrate. [Frozen-capture measurements and replay command](uturn-lookahead/replay.json)

## Steering with a known path

We supplied the surveyed route directly to the same pure-pursuit controller and the same limited bicycle plant, starting from rest at each of the two poses. This time we explicitly requested each of the two legal entry arms. The 24 trajectories, each scored on both physical layouts, covered 48 combinations of arm, end, placement and lookahead. **All 48 returned** with positive row and flange clearance. The reference scores clearance through the control tick when the rear axle crosses the mouth. Rear-axle return times ranged from **21.17 to 21.40 s**. A 1.0 m lookahead can steer this particular car around this geometry when it has the route early enough.

| Lookahead | Worst body-to-row margin on the smoothly marked layout | Worst body-to-cone flange margin on the smoothly marked layout |
|---:|---:|---:|
| 0.5 m | 121 mm | 112 mm |
| 0.6 m | 112 mm | 101 mm |
| 0.7 m | 99 mm | 87 mm |
| 0.8 m | 83 mm | 70 mm |
| 0.9 m | 63 mm | 49 mm |
| 1.0 m | 40 mm | 25 mm |

Each minimum spans four traversals on the marked geometry. Changing the physical markers leaves the surveyed steering path and its commands identical and changes the obstacles used for scoring. [All 48 steering-only trials](uturn-lookahead/survey-steering.json) · [Reproduce the control experiment](../autonomy/reference_uturn_lookahead.py)

## Reproduce the comparison

The full regression suite passed all 244 tests on repeat. A native stereo-inertial test on a separate synthetic sequence measured a 0.0181 m pose effect against a 0.0200 m threshold on its first invocation. All 27 driving archives passed their own fresh-input, odometry-input, command-timing and actuator-replay checks.

From the simulator repository with its usual Isaac Sim and detector environments installed, run the following. The launch commands archive the settings and telemetry for each drive. The comparison and projection commands read those archives.

```sh
python3 autonomy/run_uturn_lookahead.py .local/uturn-lookahead-study
python3 autonomy/run_uturn_lookahead.py .local/uturn-lookahead-study/extended --layouts original --ends east --lookaheads 0.7 --frames 1200
python3 autonomy/run_uturn_lookahead.py .local/uturn-lookahead-study/offset --layouts marked --lookaheads 0.5 --initial-y-m 0.05
.local/export-tools/venv/bin/python autonomy/compare_uturn_lookaheads.py .local/uturn-lookahead-study
.local/export-tools/venv/bin/python autonomy/reference_uturn_lookahead.py docs/uturn-lookahead/survey-steering.json
.local/export-tools/venv/bin/python autonomy/plot_uturn_markings.py
.local/export-tools/venv/bin/python autonomy/uturn_exit_sightlines.py
.local/export-tools/venv/bin/python autonomy/plot_uturn_cone_memory.py
```
