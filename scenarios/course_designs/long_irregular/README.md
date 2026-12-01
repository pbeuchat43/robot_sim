# Matched blue-cone courses

Open any of the nine original standalone scenes in Isaac Sim to inspect the layout. All dimensions below are metres. The three scenes in each row share the same intended boundaries, route geometry, vehicle start, floor and cameras. Each displayed cone is an instance of the measured blue cone. Route lines, boundary assignments and knock markers appear in the drawings and offline survey only.

| Course | Reference distance | Clean | Regular | Stress |
|---|---:|---|---|---|
| [Variable-width S-bend](variable_width_s.png) | 88.87 m fixed offset or 89.25 m remembered width | [Scene](variable_width_s_clean.usda) | [Scene](variable_width_s_regular.usda) | [Scene](variable_width_s_stress.usda) |
| [Split and rejoin](split_rejoin.png) | 51.86 m or 53.67 m by branch | [Scene](split_rejoin_clean.usda) | [Scene](split_rejoin_regular.usda) | [Scene](split_rejoin_stress.usda) |
| [Double turnaround](double_turnaround.png) | 121.14 m per round trip | [Scene](double_turnaround_clean.usda) | [Scene](double_turnaround_regular.usda) | [Scene](double_turnaround_stress.usda) |

The S-bend has a 31 m stretch with only the left row installed. Its vehicle starts inside that stretch. The split has two legal lanes in a 2 m corridor, with a 14 m centre divider. At each end of the shuttle the car can take either arm, make a forward U-turn and return along the same 42.7 m trunk. Every course includes sections with a nominal width of 0.80 m.

The eighteen matched stress scenes add three lateral-scatter settings and an independent missing-gap series for each course. [Stress fixtures, physical clearances and driving trials](stress_series/README.md)

## Driving with isolated missing cones

New drives through `autonomy/run.py` use `smooth-outer` on all nine `double-turnaround-*` variants. Each end has 14 blue cones spaced 0.282 m apart along the outer semicircle. The approaches, trunk and dividers follow the selected variant’s missing-cone layout. Select `--cone-layout missing` to drive the same shuttle with its earlier sparse turn markings. Run `python3 smooth_outer.py` in this directory to regenerate the nine dense overlays. [J08 dense scene](stress_series/double-turnaround-j08-smooth-outer.usda) · [Matched J08 driving study](../../../docs/uturn-lookahead.md)

The S-bend and split still default to `missing`. All 27 long courses have a companion USD scene in `missing_cones/`. Each scene omits individual blue cones independently along each physical row, including the remaining boundary of the one-sided S-bend. Consecutive omissions are 5–10 cone positions apart on that row. The first and last two cones of each row and both ends of pre-existing deliberate gaps stay in place. Very short divider rows can remain intact. Where possible, the two sides lose cones at staggered positions. Mirrored split drives remove the same physical cone IDs as their unmirrored partner. [Example split scene](missing_cones/split-rejoin-j08.usda) · [All source IDs, per-row seeds and scene hashes](missing_cones/manifest.json)

Use `--cone-layout authored` to reproduce the original placements. Replay and scoring read the recorded layout from `setup.json` and use the authored geometry for archives that predate this setting. Flange clearance uses the cones physically present. Boundary-crossing checks retain the original surveyed row across each new gap. To regenerate the 27 companion scenes and their manifest, run `python3 missing_layout.py` in this directory.

Across the long layouts, 696 of 5,338 cones were removed (13.0%). On the regular split, the left row's median ordinary spacing is 0.86 m and the new gaps are 1.68–1.79 m. The right row's median is 0.55 m and its new gaps are 1.01–1.16 m. The same procedure covers the five classic autonomous tracks (102 omissions) and three shorter concept scenes (26 omissions). Each USD layer disables specific cone instances, so position, appearance and identity of the remaining cones stay fixed. [Examples from the gapped layouts](missing-cones.png) · [Five classic courses](missing_cones/legacy/manifest.json) · [Three short concept stages](../missing_cones/manifest.json)

We checked swept body-to-flange clearance along 45 prescribed rear-axle routes on the 27 long layouts. Forty-two have positive clearance. On the original highest-stress split, the two prescribed routes intersect retained outer cones near stations 19.3 and 19.7 m. The original highest-stress shuttle intersects a retained outer cone near station 48.6 m. These three limits concern the prescribed path through the displaced cones. [Per-route geometry and closest cones](missing_cones/reference-clearances.json)

## Cone placement

| Variant | Ordinary dense and sparse row gaps | Additional gaps | Everyday lateral scatter | Extra displacement on knocked cones |
|---|---|---|---|---|
| Clean | Both 0.65–0.75 m | None | None | None |
| Regular | 0.50–0.60 m and 0.80–0.90 m | 1.20–1.70 m | Uniform ±0.05 m | 0.05–0.20 m |
| Stress | 0.40–0.50 m and 1.00–1.30 m | 1.80–2.60 m | Uniform ±0.15 m | 0.15–0.60 m |

Gaps are measured along the intended boundary. In each regular or stress scene, two locations have a deliberate long gap and two locations have a group of one to three consecutive knocked cones. Every cone in these scenes gets an independent lateral displacement along its local normal. The group knock is added on top of that displacement. Regular and stress scenes share the same nominal feature zones and per-course seed. Changing the row density changes the physical set of cone stations. The seeds are 6101 for the S-bend, 6102 for the split and 6103 for the shuttle.

## Reading the results

[The cone survey](surveys.json.gz) records the intended rows, prescribed rear-axle routes, starting body pose and the exact cone placements for each scene. Its cone records include nominal position, lateral displacement and physical position in the stage. The displacement is fixed for the entire run.

[The geometry checks](geometry-checks.json) give the signed body-to-flange clearance for the prescribed paths and the initial pose. Negative sampled clearance means the reference path intersects a physical cone flange. An alternative path can still be feasible. World positions use the metre-scale stage frame.

[The original planner diagnostic](planner-diagnostic.json) records the policy at commit `9f9c28a` on exact cone positions within a forward field of view as the rear axle follows the same prescribed poses in all variants. Its support percentages measure how often the planner supplied a pursuit target. A target on the wrong branch can still count as supported. The diagnostic bypasses image rendering, detection and vehicle response.

### Prescribed-pose replay

From an environment with NumPy and SciPy, run `python3 replay.py` in this directory. The replay uses the local policy and the archived survey. For each course it samples one reference route at 10 Hz and 1 m/s, supplies exact relative motion and perfect cone positions in a ±45° forward fan, and records whether the policy provides a target. For open courses it excludes the final four metres from scoring. The S-bend also has a separate cold restart at station 28 m.

The following measurements are the baseline from before one-sided restart support.

| Course | Clean target availability | Regular | Stress |
|---|---:|---:|---:|
| S-bend | 52.1% | 71.4% | 54.3% |
| Split and rejoin | 85.5% | 86.7% | 96.6% |
| Double turnaround | 95.0% | 94.4% | 94.3% |

The original sweep found 0 targets in 221 sampled poses from a cold restart on the one-row S-section in every variant. Both prescribed branches of the stress split and both directions of the stress shuttle intersect cones. All six clean and regular scenes and the stress S-bend have positive clearance on their prescribed routes.

## Driving with the one-sided policy

Run `python3 closed_loop.py --levels clean regular --jobs 4` in this directory to drive the S-course with exact cone observations and relative motion. At 10 Hz the policy commands the acceleration- and steering-rate-limited vehicle model. The scorer checks the full vehicle footprint against each cone at 200 Hz and bounds clearance between samples.

The four start stations are 0 m (entry), 12 m (widening two-sided approach), 18 m (wide approach), and 28 m (one-row restart). The finish gate is at station 85.25 m, four metres before the open survey ends. The tests include a reflected course with the marked row on the right. The car must clear the physical cones, stay on its starting side in the single-row section, and reacquire genuine gates from both rows for at least three consecutive metres after the missing row returns.

| Placement | Finished / drives | Smallest swept body-to-flange clearance |
|---|---:|---:|
| Clean | 16 / 16 | 156 mm |
| Regular | 16 / 16 | 122 mm |
| Stress | 14 / 16 | Contact in two drives |

On the left-marked clean and regular courses, a fresh policy began driving on the second stationary capture; both modes held a median physical offset of about 0.60 m. From the 12 m approach, median offsets were 0.600 m and 0.601 m in fixed mode, and 0.800 m and 0.795 m in remembered mode. On the stress course the two remembered-width drives from station 0 contacted a cone at station 66.28 m, after the two rows had returned. Six successful stress drives passed within 0.8–2.2 mm of a cone. Fourteen stress drives briefly issued zero speed after launch and subsequently resumed. The earlier policy completed zero of 24 drives under the same conditions, using its sole fixed-offset mode. [Closed-loop results](closed-loop-results.json) · [Pre-change baseline](closed-loop-baseline.json)

## Driving in Isaac Sim with stereo and IMU

The rendered trials used the D455 camera model, RGB-D cone detector, stereo-inertial odometry and limited vehicle model at 1.0 m/s and 30 Hz. Starting at station 12 m supplies a two-sided approach. Starting at station 28 m places the car in the single-row section. Each launcher invocation creates a fresh controller. From the robot_sim checkout, one of the four runs can be reproduced with

```bash
./autonomy/run.py --course variable-s-regular --offset-mode remembered --start-station-m 12 \
  --camera-model d455 --odometry vio --plant limited --fps 30 --speed-m-per-s 1 --frames 2460 --record-camera
```

For the corresponding cold restart, select `--start-station-m 28 --offset-mode fixed --frames 1920`. Use `--course variable-s-clean` for the clean control. The independent verifier reads the archived survey after driving. It measures progress, identifies whether selected gates connect cones from opposite physical rows, and checks clearance between the body and cone bases.

| Rendered S-course | Start and offset mode | Median rear-axle distance to the marked row, stations 29–49 m | Minimum sampled body-to-cone clearance |
|---|---|---:|---:|
| Clean | One-row restart, fixed | 0.614 m | 0.169 m |
| Regular | One-row restart, fixed | 0.616 m | 0.168 m |
| Clean | Two-sided approach, remembered | 0.801 m | 0.170 m |
| Regular | Two-sided approach, remembered | 0.798 m | 0.167 m |

All four drives crossed station 85.25 m. Both cold starts first commanded motion on capture 3 (0.067 s); the original planner issued zero drive commands on the same 60-capture clean restart. No final run interrupted its drive command between launch and the end of the markings. The second row becomes visible ahead of the car, so the first gates between the surveyed left and right rows were reacquired at rear-axle stations 51.98–52.32 m. [Stereo and IMU run records](stereo-imu-restart-results.json) · [Regular-course camera frame, driven trajectory and selected gates](sensor-drive.png)

## Choosing a lane through the split

The outer rows widen to 2 m. A third row of identical blue cones divides the road into two nominally 1 m lanes from station 22 m to 36 m. Either lane is legal. For the upstream trials the rear axle starts at about station 2.5 m. For the fork-near trials it starts at station 20 m, centred between the outer rows or displaced 0.15 m to the driver's left or right. At that station the two reference paths are already 0.74 m apart. Starting between them gives the planner a choice. A mirrored trial reflects the course across the world x-axis and keeps the car's stereo rig right-handed. Positive starting offset always means driver-left.

The survey is available to the scorer. It identifies which side of the physical divider the car occupied, checks the swept footprint against the cones, and examines the cone IDs used for each selected gate. A gate between the outer rows is valid on the common approach or after the merge. A gate that crosses the installed divider would assign the car both lanes at once. Width measurements are scored at stations 24–34 m, with the car fully inside the divided section. Peak steering changes are absolute differences between successive commands at fork entry (stations 17–25 m) and at the merge (stations 34–42 m).

The old policy stopped on the clean widening approach. In a stationary D455 capture, four real cross-row edges projected to about 1.77, 1.87, 1.87 and 1.97 m. The relaxed Delaunay search admitted only the first of those widths. The archived `before-unified` policy tried its nominal gates, its relaxed gates, and its supported one-row path first. When all three searches failed, it tried Delaunay gates with transverse widths up to 2.18 m and raw edge lengths up to 2.45 m. For a raw edge longer than 1.78 m, a cone estimate within 0.45 m of its central 22–78% vetoes that edge. Each segment to or between gate midpoints must clear every local cone estimate by at least 0.20 m. The same fresh two-row evidence is required to update lane width. The controller receives anonymous cone positions and ego motion throughout.

### Current gate search and exact-cone drives

The controller builds one local Delaunay triangulation and searches connected gate midpoints. Raw edge length and transverse gate width have no maximum. The contour of the road still matters. The gate width projected perpendicular to the incoming travel direction must reach both 0.62 m and half the raw edge length. A changing width adds a continuous score penalty. Two fresh cone estimates on each side must support the rows, with additional corroboration for a width change over 0.25 m. Once any local cone estimate has received a second observation, a cone observed only once can block a path but cannot serve as a gate endpoint. The initial all-new bilateral map can use one capture.

An observed cone inside a proposed gate can divide it into two narrower passages. Farther along the path, a row that suddenly moves sideways more than 0.65 m and turns more than 0.85 rad relative to its preceding segment loses support. The selected steering arc must clear the cone flanges with the full rectangular body, including the turning front corner, through the next capture, command transit and braking distance. A supported single row can still supply the fixed or remembered offset.

In capture 495 of the archived clean D455 approach, the old strict limits were 1.776 m raw and 1.572 m transverse. Its relaxed transverse limit was 1.78 m. Cone estimates 50 and 54 formed a genuine 1.883 m edge with 1.813 m transverse width. The unified search accepted it and the next two widening gates, then followed the divider-to-outer gates into one passage. [Gate IDs, measurements, clearance model and reproduction commands](unified-gates-results.json)

| Original placement | Passed with prior / current policy | Minimum current swept flange clearance among finishers | Current fork / merge peak step |
|---|---:|---:|---:|
| Clean | 24/24 · 24/24 | 49.9 mm | 8.98° / 8.95° |
| Regular | 24/24 · 24/24 | 34.8 mm | 10.03° / 8.87° |
| Stress | 20/24 · 20/24 | 34.0 mm | 20.03° / 8.75° |

All 32 clean and regular S drives passed, as did all 144 split drives in the newer calibrated stress series. Per-drive median widths in the divided lane ranged from 1.000–1.001 m on the original clean placement, 0.989–0.994 m on regular, and 0.917–0.945 m on stress. On the curved shuttle, three of four isolated 4.29 m gap drives finished. The westbound fixed-offset drive stopped. All four 6.16 m gap drives crossed the intended road edge, and all 120 turnaround/round-trip trials stopped before completing a turn. [Matched fixture measurements](stress_series/README.md)

### Archived three-pass policy exact-cone drives

| Placement | Passed before | Passed after | Smallest swept body-to-flange clearance among finishers | Largest fork / merge command change at 10 Hz |
|---|---:|---:|---:|---:|
| Clean | 18/24 | 24/24 | 49.9 mm | 18.42° / 8.95° |
| Regular | 24/24 | 24/24 | 34.8 mm | 11.88° / 4.95° |
| Stress | 20/24 | 20/24 | 26.3 mm | 11.30° / 12.64° |

All 68 finishers kept one branch, cleared the physical divider and re-established gates between the two outer rows. All six recovered drives were clean upstream starts in fixed-offset mode. The 62 drives that passed under both policies kept the same branch in the retest. The median measured width in the divided section was 1.000–1.001 m on clean, 0.985–0.994 m on regular, and 0.914–0.920 m on stress across the finishing trials. The four stress failures began with a 0.44 mm overlap between the car body and a cone flange before the car moved. Ten of the 20 stress finishers briefly commanded zero speed and recovered. Clean and regular drives retained positive speed commands from launch to the 48.7 m finish gate.

From this directory, `python3 split_loop.py --jobs 4 --compare-with split-loop-baseline.json` runs both offset modes on the two start stations, three lateral offsets, both orientations, and three placements. It requires NumPy and SciPy. Add `--policy-file policy-before-split.py.gz` to drive the archived controller. [Before](split-loop-baseline.json) · [After and matched comparisons](split-loop-results.json)

The 32 clean and regular S-course drives produced the same trial records under both policies. Replaying the four previously recorded D455 S-course drives also reproduced every speed and steering command over all 8,760 captures.

### D455 stereo and IMU closed-loop drives

Each placement had one upstream drive in fixed-offset mode and six fork-near drives in remembered-width mode (both orientations and all three offsets). Isaac Sim rendered stereo and optical depth, the cone detector ran on the rendered images, and cuVSLAM estimated relative motion from the stereo pair and IMU. The policy issued commands at 30 Hz and 1.0 m/s to the limited vehicle model. The physical finish gate was 48.7 m, four metres before the surveyed markings end.

| Placement | Finished and held one lane | Passed every gate and sensor check | Smallest swept body-to-flange clearance | Per-run median measured width inside the split | Largest fork / merge command change at 30 Hz |
|---|---:|---:|---:|---:|---:|
| Clean | 7/7 | 6/7 | 193.9 mm | 0.988–0.989 m | 16.37° / 6.43° |
| Regular | 7/7 | 6/7 | 113.7 mm | 0.972–0.985 m | 11.28° / 8.81° |

The original full clean drive braked to a standstill at 18.63 m. With the revised policy all 14 drives passed the fork, held one branch, and reacquired gates between the two outer rows after the merge. No drive issued a stop command between launch and the finish gate. The detector delivered a fresh result on all 15,420 frames. No width estimate in the core reached 1.5 m. In all eight off-centre fork starts the car took the lane on its starting side. The clean centred start picked left on the authored course and right in its reflection. The regular centred start picked driver-right in both orientations, so the rendered choices on that layout did not exhibit perfect reflection symmetry.

Two mirrored drives starting 0.15 m to driver-right missed the independent cone-identity check. The scorer requires a tracked endpoint within 0.15 m of a surveyed cone and a 0.05 m margin over the next nearest physical row. Some endpoints exceeded the distance limit across 33 captures on clean and 61 on regular. The largest position discrepancies were 0.182 m and 0.297 m respectively. Each vehicle cleared the divider, and neither drive invoked wide-gate recovery. [Driven lanes, estimated width and steering for the two offset starts on the regular course](split-sensor-paths.png)

Both starts passed every check when repeated separately. On capture 297 of the failed clean run, visual-inertial odometry estimated 0.099 m backward motion as the vehicle moved 0.033 m forward. On capture 251 of the failed regular run it estimated 0.152 m backward. Starting from the true body pose at capture 250 and integrating the next 55 reported increments gave a position error of 0.155 m on clean and 0.269 m on regular. On their repeats the errors were 0.002 m and 0.004 m over the same capture interval. All of these increments carried a valid odometry flag. The experiment did not isolate the cause of the variation between runs. [Rendered results, baseline comparisons and diagnostic repeats](split-stereo-imu-results.json)

To reproduce the full clean approach, run the following from the `robot_sim` checkout. Add `--policy-version before-split` to run the archived planner with the same scene, sensors and starting pose. For a fork-near run, add `--start-station-m 20 --initial-y-m 0.15`, select `--offset-mode remembered` and set `--frames 1020`. Add `--mirror-course` to reflect the layout.

```bash
./autonomy/run.py --course split-rejoin-clean --offset-mode fixed \
  --camera-model d455 --odometry vio --plant limited --fps 30 --speed-m-per-s 1 --frames 1590
```

## Stereo-inertial reverse estimates

The regular and clean mirrored runs at a −0.15 m restart offset reported −15.2 cm and −9.9 cm of forward-axis travel on captures 251 and 297. Ground truth was +3.3 cm on each capture. Both events followed the first gravity estimate by one frame. The older logs contain raw inertial samples and native increments. Only a few camera stills were saved.

We rerendered the first 360 stereo pairs of each original trajectory in Isaac Sim. For each trajectory we crossed the authored or perturbed cone spacing with the authored or plain floor. The perturbation moves interior cones along their rows by up to 30% of the smaller adjacent gap while preserving their lateral offsets. The plain-floor condition hides the aggregate above the floor plane. Every condition shared the same vehicle poses, exposure times, calibration and IMU samples as its source trajectory. Each image sequence ran three times through a fresh native tracker. All 24 passes produced 359 valid increments. None reported more than 5 cm backward travel; the worst 2D single-increment error was 5.2 cm. On a separate live drive captured losslessly, three replays of the **identical** 1,020 stereo pairs first reported gravity on frames 309, 317 and 314, versus 303 live. The experiment leaves both appearance aliasing and the native cause of the original jumps unresolved. [Measurements and input hashes](stereo-appearance-results.json)

A new regular mirrored drive captured a third reversal with both original camera images saved. At frame 317, one capture after gravity first appeared, the vehicle moved +3.33 cm forward and cuVSLAM reported −5.55 cm. Sixteen cone matches supported the screened +3.35 cm estimate. Planar displacement error dropped from 9.41 cm to 0.017 cm on that frame. The vehicle passed all course checks. Across five fresh replays of the **exact failing stereo and inertial stream**, frame 317 returned +3.2 to +3.4 cm each time. No replay produced a backward jump larger than 5 cm. All three observed events cluster around initialization. The internal cause remains unresolved. [Live event, input hashes and native reruns](stereo-appearance-results.json)

To preserve all actual tracker inputs on a drive, add `--record-stereo` to a calibrated `--odometry vio` run. The files in `stereo/` contain lossless left and right mono8 arrays indexed by the sequence in `frames.jsonl`. The first frame includes rig and IMU calibration. To rerender an archived trajectory or replay a newly recorded one, use a fresh output directory and run from the repository root.

```bash
.local/isaac-sim-6.2.0/python.sh autonomy/stereo_experiment.py render \
  .local/runs/autonomy-20261128T144134Z-xg1gaufg .local/runs/prescribed-regular-plain \
  --spacing authored --floor plain --frames 360
source autonomy/odometry-env.sh
.local/detector/.pixi/envs/default/bin/python autonomy/stereo_experiment.py replay \
  .local/runs/prescribed-regular-plain .local/runs/prescribed-regular-plain/native.json --repeats 3
```

The replay command also accepts a directory produced by `--record-stereo`. The vehicle pose is used for scoring after each native update.

## Motion screen

The current controller screens each native stereo-inertial increment before using it to move the cone estimates. It predicts rear-axle travel from the previous issued speed and the last accepted signed speed, allowing acceleration and braking. It integrates the calibrated body yaw rate over the two exposure timestamps and moves that rear-axle arc to the axle midpoint where cuVSLAM reports motion. A native increment that agrees with this prediction passes through unchanged. When the speed or yaw differs, the controller can retain a real maneuver if consecutive raw cone observations and the gyro corroborate it. [Motion filter](../../../autonomy/motion_filter.py)

The filter accepts exposure intervals from 0.3 to 2.5 nominal frame periods, capped at one second. It integrates over the actual elapsed time and allows gyro sample gaps up to 2.5 nominal sample periods. At 30 Hz with a 200 Hz gyro these limits are 10–83.3 ms between exposures and 12.5 ms between gyro samples. A duplicate, reversed or out-of-window exposure timestamp, or incomplete gyro coverage, latches a stop.

After tracking starts, a suspect increment needs at least three mutually nearest, one-to-one cone matches between consecutive fresh captures. Each match must lie within 13 cm of the prediction and beat the next alternative in both directions by at least 6.5 cm. The matched points must span at least 65 cm, and offsets more than 4.5 cm from the median are excluded. The gyro and prior steering must also agree. During recovery, cone observations can adjust the predicted translation by up to 1.2 cm per exposure. The first two consecutive credible native estimates confirm reacquisition, with native motion resuming on the second. Recovery is limited to four delivered increments, 0.17 s and 0.20 m of cumulative translation. Exceeding any limit or having too few witnesses latches a stop until the operator restarts the drive. Each screened recording retains both the raw native increment and the increment delivered to the planner. [Independent motion audit](../../../autonomy/audit_motion.py)

On the original 14 split drives and two serial controls, we replayed the archived planner with each capture's original cone observations and previous issued command. On the failing regular drive the largest selected endpoint error fell from 29.7 cm to 6.4 cm. On clean it fell from 18.2 cm to 7.9 cm. The original counts of 220 and 64 gates with unmatched endpoints fell to zero, and all other recordings kept zero unmatched gates. The filter used native motion unchanged throughout both serial controls after initialization. Across 533 turning intervals above 0.25 rad/s and 160 braking intervals above 0.5 m/s² deceleration, the translation and yaw RMS errors were unchanged to seven decimal places. These comparisons use the recorded trajectories. [Original and screened increments](motion-outliers.png) · [Replay measurements](split-motion-replay.json)

For a matched live comparison, run the same launch command twice with `--odometry vio`, once with `--vio-motion raw` and once with `--vio-motion screened`. The current planner defaults to screened VIO. Archived planners default to raw VIO and accept the same override. The run manifest records the effective selection. To repeat the fixed-trajectory comparison with NumPy and SciPy installed, run `python3 replay_motion.py` from this directory with the source run directories available under `robot_sim/.local/runs`. [Replay script](replay_motion.py)

Two later drives selected single-observation cone estimates whose original RGB-D positions already missed the survey. On the irregular split, two divider cones projected into one detector box and the reported depth fell between them. On the clean split, an extra detection appeared at 1 mm inferred height while the true cone was separately detected in the same frame. [Raw detections, estimate histories and survey comparisons](split-endpoint-diagnostics.json)

On a later full clean approach the controller braked at station 20.50 m. Fourteen raw cone matches at capture 548 gave a rigid motion of 6.6 cm forward and −0.042 rad yaw, approximately twice the simulated motion and gyro turn for that exposure interval. Four captures earlier, the cones had shown nearly zero relative motion as the vehicle advanced. This is consistent with a timing mismatch in the visual measurements. The log does not identify the component responsible. The filter latched its stop and the vehicle came to rest at station 20.67 m. [Per-capture motion, cone matches and two passing comparisons](split-motion-stop-diagnostic.json)

## Rendered drive results for the unified policy

These drives use the calibrated D455, the workstation cone detector, native stereo and IMU odometry, and the limited bicycle model at 1 m/s and 30 captures per simulated second. The scorer checks all selected gates against the surveyed cones, recomputes commands from the logs and sweeps the body against cone flanges and road boundaries. Each row below counts the first scored drive for each start. [Per-run results and settings](unified-native-results.json)

| Starts | Met every check | Observed outcome |
|---|---:|---|
| Original clean and regular splits, including reflections | 13/14 | All 14 stayed in one lane, reached the finish and rejoined. Minimum swept flange clearance across the 14 was 150 mm. |
| Original clean and regular S controls | 2/2 | Both the cold fixed-offset restart and the remembered-width approach completed the course. |
| S with ±8 cm scatter, remembered width | 1/1 | The car reached the finish with 139 mm minimum swept flange clearance. |
| Split with ±8 cm scatter | 0/1 | The car finished in the left lane with 136 mm flange clearance. The survey could not match a gate endpoint on two captures. |
| Shuttle with ±8 cm scatter | 0/1 | The car reached the east apex, then stopped before entering the return arm. |

The frozen three-pass planner previously finished all 14 original split starts and qualified on 12. An intermediate unified planner also qualified on 12, with one motion interlock and one far preview crossing the divider. Its independent serial repeat of the interlocked clean approach passed. [Frozen split results](split-stereo-imu-results.json) · [Intermediate drives and separate repeat](unified-native-intermediate.json)

The simulated actuator delay was set to zero. Across the 14 split runs, the per-run 95th percentile of host capture-to-command time ranged from 83 to 101 ms. Policy computation accounted for 3.5 to 4.1 ms at the same percentile. The simulator holds vehicle motion while each frame is processed. A physical car moving at 1 m/s would travel about 8–10 cm over the measured end-to-end interval.

At the regular fork, a previous version selected a gate between the two outer rows even though the centre divider continued between them. The figure shows the actual camera image at capture 6 and the candidate gate 3.46 m from the rear axle. Replaying the identical observations with the current policy trims that extension. On a fresh rendered drive from the same +0.15 m offset, the car followed the left lane, rejoined, and passed the gate checks with 163 mm of swept cone-flange clearance. [Recorded gate and corrected path](divider-gate.png)

On the primary full clean approach the car drove the right lane. At station 20.76 m the nearest gate was only 0.20 m ahead of the rear axle. Its bearing made the continuation of the right lane exceed the first-bend limit. A second entrance to the same lane was still visible 0.92 m ahead. The planner chose the left lane for four captures (0.13 s), then returned to the right. Its largest consecutive steering change was 32.8°. Replaying both unified versions on all 1,590 identical inputs gave the same steering. A separate serial repeat also finished in the right lane and briefly planned the left lane, again missing the strict branch-consistency check. Its largest fork steering change was 32.8°. This case measures a repeatable limitation in how the search prioritises its nearest gates. [Gate groups, steering commands and footprint margins](split-fork-hesitation.json)

On the ±8 cm split, two selected endpoints missed the survey's 15 cm tolerance at captures 544 and 545. Both cone estimates had repeated observations. Their last raw measurements came from captures 543 and 545. Scoring all raw detections in those two captures at the logged poses gave median survey discrepancies of 7.05 cm and 8.85 cm. Using the immediately preceding exposure poses reduced those discrepancies to 1.97 cm and 1.96 cm. The visual points appear to be about one exposure out of step with the labelled pose on these frames. The available data do not establish where the timing discrepancy originated. [Raw RGB-D points, cone estimates and surveyed positions](split-endpoint-diagnostics.json)

On the ±8 cm shuttle, the vehicle entered the east turnaround on the right arm and reached the apex, 7.79 m beyond the mouth. It stopped with valid native motion when the planner lost forward corridor support. The drive's minimum swept clearances were 123 mm to a cone flange and 166 mm to a surveyed boundary. The stop occurs with the return arm still to be negotiated. [Vehicle, camera view and visible cones at rest](stress_series/turnaround-stop.png)

To reproduce the new S and shuttle cases from the `robot_sim` checkout, use the following commands. The individual trial records include the starting pose, camera model, offset mode, timing, policy hash and log digest.

```bash
./autonomy/run.py --course variable-s-j08 --cone-layout authored --start-station-m 12 --offset-mode remembered \
  --camera-model d455 --odometry vio --plant limited --fps 30 --speed-m-per-s 1 --frames 2460
./autonomy/run.py --course double-turnaround-j08 --cone-layout authored --offset-mode remembered \
  --camera-model d455 --odometry vio --plant limited --fps 30 --speed-m-per-s 1 --frames 4120
```

## Gravity initialization and reverse-motion handling

In the 38 recorded drives from the two unified-planner evaluations, the simulator advanced 33.30–33.33 mm along the vehicle's forward axis on the first capture after gravity appeared. Raw native odometry reported backward motion on 24 of those captures. Nine reported more than 5 cm backward. All nine large reversals in the cohort occurred at this transition. These are repeated tests of the same courses, so the counts describe this dataset.

### What changes inside the tracker

Let `g` denote the first exposure for which the pinned cuVSLAM 17.0.1 Multisensor API returns an estimated gravity vector. Accelerometer and gyro samples have already been arriving. The pose solver at `g` still uses visual observations. At the end of this frame, initialization fits gravity, velocities and biases across earlier keyframes. It also refines keyframe poses and landmarks. It writes the refined map back, copies velocity and biases into live tracking state and updates its IMU preintegrations. The live position and orientation retain their earlier values. At `g+1` the inertial solver tracks against the refined map. The reported increment is the transform from the previously returned rig pose to the newly returned pose. A change in where the map locates the vehicle can therefore enter the reported increment together with physical travel. [Solver selection](https://github.com/nvidia-isaac/cuVSLAM/blob/v17.0.1/libs/pipelines/track_online_multisensor.cpp#L205-L223) · [Initialization and state updates](https://github.com/nvidia-isaac/cuVSLAM/blob/v17.0.1/libs/pipelines/imu_fusion_context.cpp#L342-L423) · [Native increment](https://github.com/nvidia-isaac/cuVSLAM/blob/v17.0.1/libs/odometry/multisensor_odometry.cpp#L176-L181)

We replayed the original first 480 stereo pairs and their IMU samples from two recorded failures through the stock native library, starting a fresh tracker for each pass. With the usual landmark-export setting, five of eight fused passes reproduced a backward step exceeding 5 cm. Reversals occurred both with fast playback and with the original host call spacing. Repeating an identical sensor stream could change the initialization frame and reversal magnitude. A further six fused passes exported feature landmarks with stable identifiers. For each consecutive frame pair, we converted common landmarks from rig coordinates to world coordinates and fitted a robust rigid transformation to their displacement. We evaluated the fitted displacement at the vehicle, in forward and left axes. This estimates the local effect of a map revision. Individual landmarks also moved relative to each other.

For example, on a replay of the regular mirrored fork, 149 shared landmarks at frame 191 gave a fitted map displacement of **−11.99 cm forward, +3.73 cm left** at the vehicle. The pose increment returned on that frame still agreed with the simulator. On frame 192 the car advanced **+3.33 cm** and shifted **+0.08 cm left**. Native odometry returned **−8.90 cm forward, +3.78 cm left**. Its error vector matched the previous map displacement to **2.4 mm** in the plane. In five of the six landmark-export passes, the vectors agreed within 1.2 cm. The remaining pass differed by 4.7 cm. In all six, the public IMU-state velocity at initialization pointed forward. The public native increment also matched the difference of the reported poses to within a micrometre in translation. This identifies a map revision crossing the pose handoff as the leading mechanism. Isolating the optimizer contribution would require a controlled change inside the native library. [Native replay results](gravity-native-results.json) · [Capture-by-capture figure](gravity-handoff.png)

The visual-only initialization path also computes world velocity from the translation of the previous pose times the inverse current pose. For straight translation with constant orientation this gives the opposite sign of the world position difference. Initialization refits the velocities. On all 14 fused passes, the reported forward component at `g` was positive (0.88–1.08 m/s), including those with a large reversal at `g+1`. A reversed velocity carried into the first fused interval is therefore a poor explanation on its own. [Velocity update before and after initialization](https://github.com/nvidia-isaac/cuVSLAM/blob/v17.0.1/libs/pipelines/imu_fusion_context.cpp#L193-L235)

### Evidence from a physical D455

One of 15 archived D455 device-clock recordings reached gravity initialization. On the hand-guided recording, frame 680 first reported gravity. At frame 681 (33.376 ms later), fused odometry estimated **69.58 mm** of camera translation. Stereo-only odometry on the same images estimated **4.29 mm**. An independent stereo-depth and optical-flow calculation returned **2.59 mm**, or **0.83 mm** after suppressing the active infrared projector dots. On those 485 matched features the fused pose missed the next image location by a median **11.38 px**, versus **0.52 px** for stereo-only. The gyro measured **1.13°** of rotation and the dot-suppressed image calculation estimated **1.15°**. This is a visual inconsistency on physical inputs. The camera was moved by hand and the recording has no external reference for vehicle motion. A separate stationary recording supplied 1,321 frames without reporting gravity. [Physical measurements and input digests](gravity-hardware-results.json)

### Historical replay of the direction check

This experiment isolated the direction check. The baseline in its table is available as `--vio-motion screened-legacy`. The current `screened` mode also withholds the first native increment after each gravity initialization, including forward increments.

We replayed candidate decisions on the recorded trajectories with the recorded commands, cone observations and exposure timestamps. The ordinary filter reproduced the logged motion decisions. The proposed additional check uses signed rear-axle displacement over the interval between exposures. When native motion would otherwise pass, test whether its displacement is negative while **both** the command/gyro prediction and the displacement supported by fresh cone matches and gyro exceed **+1 cm**. In that case, use the existing bounded replacement if it passes all of its checks. If evidence for this optional change is weak, keep the ordinary filter decision. The command and cone estimates share inputs because matching uses the prediction and gyro. A commanded speed alone cannot establish a direction of travel. The threshold was tested at 30 Hz and about 1 m/s.

| Motion passed to the cone estimator at `g+1` | Backward steps, 38 drives | Planar RMS error | Maximum planar error |
|---|---:|---:|---:|
| Raw cuVSLAM | 24 | 7.63 cm | 18.06 cm |
| Legacy filter | 5 | 2.24 cm | 4.77 cm |
| Legacy filter plus the direction check | 0 | 1.55 cm | 4.07 cm |

Over all 55,902 scored intervals, this check changed 126 decisions or delivered increments relative to the current filter. Planar error improved by more than 1 mm in 104 and worsened by more than 1 mm in one. There were no additional stops and no changes on the logged braking and near-stationary intervals. In a separate 16-recording historical cohort it removed the two remaining backward steps at `g+1`. Elsewhere in the primary cohort it still delivered 70 steps of at least 5 mm backward while truth advanced more than 1 cm. Withholding every native step from `g` through `g+2` also introduced a latched stop on one drive. The proposed check uses data available on the physical car, whose current odometry message omits gravity availability. Existing recovery limits are four delivered increments, 0.17 s and 0.20 m. The second consecutive credible native estimate resumes native motion. Keep differencing consecutive raw native poses even when a replacement moves the remembered cones. Otherwise the skipped pose correction could be delivered again on reacquisition. [Replay results and alternatives](gravity-motion-results.json) · [Current motion filter](../../../autonomy/motion_filter.py)

For the next vehicle validation, log the proposed decision alongside the active filter on forward starts, coasting, braking, deliberate backward movement, turns and sparse cone views. Compare with an independently measured direction of travel. These recordings contained no true reverse motion exceeding 1 mm per interval. For an upstream fix, the discriminating experiment is to preserve a continuous odometry reference across map refinement, then repeat the same sensor streams while inspecting the pre- and post-refinement poses. The production estimator and policy were unchanged during these experiments.

### Reproducing the measurements

From the `robot_sim` repository, set `CUVSLAM_SRC` to a checkout of NVIDIA's `v17.0.1` tag. The probe builds a small Python extension against the installed wheel and uses its public C++ API.

```bash
study=scenarios/course_designs/long_irregular
envroot="$PWD/.local/detector/.pixi/envs/default"
wheel="$PWD/.local/odometry/site-17.0.1-cu12/cuvslam"
probe_dir=$(mktemp -d)
"$envroot/bin/c++" -O2 -std=c++17 -fPIC -shared \
  -I"$envroot/include" -I"$envroot/include/python3.12" -I"$CUVSLAM_SRC/libs/cuvslam" \
  "$study/gravity_probe.cpp" -L"$wheel" -Wl,-rpath,"$wheel" -lcuvslam -o "$probe_dir/gravity_probe.so"
source autonomy/odometry-env.sh
LD_LIBRARY_PATH="$envroot/lib:$LD_LIBRARY_PATH" PYTHONPATH="$probe_dir:$PYTHONPATH" \
  OPENBLAS_NUM_THREADS=1 "$envroot/bin/python" "$study/gravity_native_replay.py" \
  .local/runs/autonomy-20261128T164941Z-m4402xzj --landmarks --output /tmp/regular-gravity.json
.local/export-tools/venv/bin/python "$study/gravity_hardware_check.py" --output /tmp/hardware-gravity.json
OPENBLAS_NUM_THREADS=1 "$envroot/bin/python" "$study/gravity_motion_audit.py" --output /tmp/policy-gravity.json
```

Use `--pace recorded` to follow the original host schedule as closely as playback permits, or `--mode stereo` to run the same native Multisensor tracker with cameras alone. Sensor timestamps are preserved in each case. Each replay starts a new tracker and retains the input digest. The saved results give the observed spread across repeated runs.

## Closed-loop drives with the gravity-handoff check

Both policies drove the same limited vehicle model from rest with stereo D455 images, IMU samples, rendered cone detections, a 30 Hz capture rate and a 1 m/s speed request. Each pair shared the cone layout, starting pose, camera calibration, IMU seed and planner settings. Each controller steered its own simulation. The independent route verifier uses the surveyed geometry and simulated vehicle pose. A second comparison runs both motion filters on each drive's exact recorded inputs and issued commands to measure which motion decisions the filter itself changed.

We completed eleven distinct paired conditions and two paired repeats, totalling 26 drives and 46,820 captures. Legacy reached the course finish in 8 of 13 runs and passed all strict checks in 7. The updated policy reached the finish in 7 and passed all checks in 5. No car contacted a cone on its driven trajectory. The minimum swept clearance to a flange across all runs was 7.59 cm. Both repeats passed with both controllers. These deliberately difficult cases include several different failure mechanisms. The totals describe this test matrix. [Scored drives and fixed-input comparisons](gravity-drive-results.json) · [Matched run IDs](gravity-drive-pairs.json) · [Independent scorer](gravity_drive_score.py)

On the same recorded inputs, the direction check intervened 43 times. All 43 reduced the planar displacement error. Median error fell from 36.2 to 11.2 mm on those captures. Withholding the native increment at `g+1` produced 20 comparisons. Six improved, twelve agreed with legacy within 1 µm, one error grew by 0.86 mm, and one handoff lacked sufficient support to deliver motion. Across the actual updated drives, ten reached a gravity handoff. Nine used a cone/gyro replacement and one latched a stop. The first five matched pairs used an earlier build of the screen. The final build adds support for a second gravity initialization in the same drive and exactly reproduces the logged outputs on all 46,820 captures.

| Original matched test | Legacy | Updated | Observed outcome |
|---|---|---|---|
| Authored clean and regular split controls | Both passed | Both passed | All four drives finished on the right. |
| Gapped clean split | Failed gate check | Failed gate check | Both finished on the right. An early planned gate spanned the divider. |
| Gapped regular split | Passed | Failed gate check | Both finished on the right with at least 15 cm of cone clearance. A duplicate cone estimate near the divider tip supplied an endpoint outside the 15 cm survey tolerance. Both filters reproduce the error on the updated car's recorded inputs. [Gate replay](gravity-gap-split-diagnostics.json) |
| Gapped clean S, two rows at start | Passed | Passed | Both traversed the one-row section, reacquired the second row and finished beyond 88 m. |
| Gapped regular S, one row at restart | Passed | Stopped at handoff | Legacy reached 88.16 m. The updated controller first requested a stop at 40.02 m and came to rest at 40.19 m. |
| Gapped ±8 cm S, two rows at start | Stopped | Stopped | Both reached 29.17 m. The one-sided chain lost support. |
| Gapped ±8 cm split, full approach | Stopped | Stopped | Both reached 11.31 m, before the fork. |
| Gapped ±8 cm double turnaround | Stopped | Stopped | Both reached the east apex on the right arm. The planner lost forward corridor support before the return leg. Minimum swept cone clearance exceeded 7.5 cm in both drives. |
| Gapped extreme and extended-gap S, one row at restart | Both stopped | Both stopped | The planner lost corridor support before gravity initialized. The cars came to rest at 29.39 m and 30.62 m respectively. |

The regular S restart shows why two matching cones can be misleading. At the mandatory handoff there were three observations in each exposure and two unambiguous common cones. Their separate gyro-corrected estimates of forward travel were 6.54 and 6.62 cm. The calibrated simulator measured 3.33 cm. Raw native VIO reported 7.07 cm forward and 2.54 cm left. On these same inputs the legacy screen accepted this increment. The updated screen withheld it, had fewer than the required three cone matches and latched a stop.

In the independent repeat of that restart, the updated car had five matching cone pairs at the handoff and continued. A separate calibrated stereo-feature fit estimated 6.76, 3.39 and approximately 0.00 cm of forward travel over the next three intervals starting at `g+1`. The logged vehicle pose advanced 3.33 cm in each. The three-interval totals agreed to 1.5 mm. Both repeat arms showed an interval of near-zero visual travel at `g+3`. The saved images support a per-capture mismatch between visual motion and the logged pose. Locating its source requires checking which rendered exposure each timestamp and pose describe. The first stopped drive did not save its stereo pixels. [Exposure-by-exposure stereo fits](gravity-repeat-stereo.json) · [Stereo diagnostic](gravity_sim_stereo_check.py)

To repeat the regular one-sided restart from 28 m, run this command from `robot_sim` once with `screened` and once with `screened-legacy`. The second capture with a credible native increment ends a supported recovery. An unsupported mandatory handoff during driving issues a latched stop.

```bash
autonomy/run.py --course variable-s-regular --cone-layout missing --start-station-m 28 \
  --offset-mode fixed --camera-model d455 --odometry vio --vio-motion screened \
  --plant limited --fps 30 --speed-m-per-s 1 --frames 1920 --record-stereo
```

The gapped ±8 cm S-bend gives a reproducible example of how placement affects one-sided planning. Both cars first requested a stop at station 29.00 m. At the previous capture, cones 027, 028 and 029 still formed a usable row. Cone 027 had now been unseen for 0.867 s, past the 0.85 s limit for chaining. Cone 030 was one of the omitted cones. The next visible cone, 031, lay 2.33 m ahead of 029, past the 1.80 m link limit. With no qualifying three-cone chain, the planner stopped before evaluating an offset path. Both drives had valid motion and coasted to station 29.17 m. [Boundary chain and eligibility checks](../../../autonomy/policy.py)
