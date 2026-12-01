# Camera pan on the simulated Slash

The simulator accepts a normalized camera position command alongside wheel speed and steering. Positive pan looks left. The mount starts centered. Select the normal aiming rule with `--pan-rule fixed|preview|pursuit-preview|coverage|hybrid`. The default is `pursuit-preview`. Every rule shares the same finite search on path loss.

## Pursuit preview and path-loss search

`preview` aims 2 m along the planned path. `pursuit-preview` uses `pan.pursuit_preview_radius_m`, an independent 1.0 m camera radius by default. Adaptive steering can vary its own lookahead from 0.75 to 1.60 m while the camera continues to request 1.0 m. The camera uses the first forward intersection of that rear-axle circle with the selected path. If the circle encloses the entire path, the camera uses its last supported point. If the path reaches the circle but yields no usable forward intersection, the camera uses the steering point. Set the camera radius to zero to follow the steering point directly, including its changes in adaptive mode.

At the selected camera point $p_{\rm preview}$, the controller estimates signed curvature from three path samples spaced 0.40 m apart. With inward offset gain $K=0.25\,\mathrm{m}^2$, signed curvature $\kappa$, unit left normal $n$, and width-based cap $b$, it aims at

$$
p_{\rm aim}=p_{\rm preview}+n\,\operatorname{clip}(K\kappa,-b,b).
$$

An observed inner cone belonging to the chosen gate or fitted row bounds the offset. For a gate, the cap is also limited to half its projected transverse width. In the absence of local evidence the controller uses half the remembered width, or half the nominal 1.20 m before the first measurement. Assuming the most recent accepted chassis increment $(d,\Delta\psi)$ repeats once, the next-exposure coordinates are $R(-\Delta\psi)(p_{\rm aim}-d)$. With no accepted increment the controller uses the current coordinates. Subtract the physical shaft pivot in that frame and take the bearing. This changes the camera command alone. [Worked geometry, cap and fallback equations](cone-policy-tutorial.md#gaze)

After 0.50 s without fresh supported path geometry, all rules go first to +60°, then −60°, +60°, −60°. Each one-second dwell starts when the command-based shaft estimate reaches the limit. The search issues targets at up to 75°/s, then returns to center and parks. A fresh supported path cancels any phase on that capture and restores the selected rule. Wheel motion still requires its own valid inputs. Set `pan.search_cycles = 0` to disable search or change the positive integer to select another number of complete left–right cycles. [Common controller](../autonomy/pan_policy.py) · [All tunable values](../autonomy/policy_parameters.toml#L76)

![Recorded pursuit gaze on the hairpin and a complete four-stop search on the angled start](policy-tutorial-assets/pursuit-search.png)

On hairpin capture 33, the steering target remained on the chosen path. The fitted curvature was +0.84 m⁻¹, so the initial gain of 0.25 m² moved the camera target 0.21 m toward the inside. The predicted bearing was 16.3° left. The right panel follows a separate 30 Hz angled-start drive through the entire scan. It shows the renderer’s shaft angle at each exposure.

The independent camera-radius study holds wheel and planner lookahead at 1.0 m across two marked U-turns, a fork, a bend, a returning boundary and three fully one-sided courses. [Camera-only comparison and track layouts](camera-preview-study/README.md)

### Search verification

All five modes started searching at 0.50 s in an empty-view Isaac test. For every mode the renderer recorded the four specified limits, **1.00 s at each**, then center park at 11.125 s on the 8 Hz exposure clock. Drive and steering requests were zero throughout. A sixth run with preview and zero search cycles stayed centered. These deliberately off-course runs test the search independently of route completion.

In two on-course tests we briefly paused the ROS cone detector while the simulated chassis, camera and policy kept running. With pursuit preview the detector missed six frames. The policy recovered on capture 20 at 42.2° during the first sweep. With ordinary preview the detector missed twelve frames. The policy recovered on capture 26 at +60° during the first dwell. Both runs resumed their original aiming rule and issued a positive wheel request on the first fresh supported capture. These eight tests used real rendered images, the D455 model, the limited plant and odometry disabled to isolate the path-loss response. The driving comparisons below enable screened stereo-inertial odometry. [Eight test reports](pan-search-validation.json) · [Reproducible search tests](../autonomy/validate_pan_search.py)

### Measuring the next view at the steering target

Fourteen closed-loop Isaac drives compared the two preview modes with the same starts, layouts and tuning. All 14,160 detector results were fresh. Entries in each column show **ordinary preview / pursuit preview**. The hairpin and fixed-speed fork each had two independent launches per rule on the same layout. The other conditions each had one. Repeated results are averaged.

| Section | Route result for both rules | Rear-axle travel (m) | Next view with cones on both sides of wheel target | Shaft travel while moving |
|---|---|---:|---:|---:|
| S course, one row at start | Regained two rows and finished | 59.73 / 59.73 | 77.1% / 76.5% | 96° / 284° |
| Fork, fixed lookahead | Chose one branch, rejoined, finished | 32.70 / 32.70 | 83.5% / 82.6% | 123° / 228° |
| Fork, adaptive lookahead | Chose one branch, rejoined, finished | 32.67 / 32.67 | 86.5% / 85.7% | 112° / 200° |
| Hairpin | Reached east apex, stopped before return arm | 11.57 / 11.50 | 84.7% / 85.6% | 122° / 223° |
| 35° angled start | Searched, parked, remained stopped | 0 / 0 | No moving captures | 0° / 0° |

Both rules achieved the same section outcomes. The simulator now defaults to pursuit preview for the next experiments. Pursuit preview gave slightly more two-sided evidence on the hairpin and slightly less on the other three moving sections. It used 1.8–3.0 times as much shaft travel while moving. At the hairpin, mean minimum swept body-to-row margin increased from 9.4 to 13.8 cm, while minimum body-to-cone flange clearance stayed at about 11.4 cm. The first sustained stop on both repetitions of both rules reported insufficient forward corridor. The camera could see cones at the stop, but the planner could not establish a return path. The comparison uses the initial curvature gain on these layouts. [Per-drive results, setup references, clearances and gaze telemetry](pursuit-pan-results.json)

Take the target used for steering on capture $k$. From the detections on capture $k+1$, count accepted cone observations within 0.55 m along the path tangent on either side of this cross-section, and between 0.10 and 1.10 m transversely on each side. A view succeeds when at least one observation lies on each side. The offline scorer uses the two recorded chassis poses to express the next observations in capture $k$ coordinates. It includes only moving, fresh, bilateral steering decisions, scores a stale next view as a miss, averages within 25 cm travel bins, and compares bins shared by every run of that section. This measures observed evidence around the wheel target. At a fork it does not establish the physical lane identity of each observed cone. The independent route and clearance checks address lane choice. [Scorer](../autonomy/compare_pursuit_gaze.py)

The recordings also separate the two contributions to the desired bearing before command smoothing. In the first fixed-speed fork, the inside offset changed the bearing by a median absolute 1.84° and the one-frame pose prediction changed it a further 0.11°. In the first hairpin those values were 4.25° and 0.25°. On the adaptive fork the actual steering lookahead varied from 0.750 to 1.180 m. Pursuit preview used the exact steering point on all 991 supported captures there.

## Why the east hairpin stops

The car enters the east bulb of `double-turnaround-j08` through the right arm and needs to turn left onto the opposite arm. The course scorer marks the apex region before the geometric nose. The two archived pursuit-preview drives stopped about 0.66 m of surveyed arc length short of that nose. The behavior repeated in a new drive with the shipped default and no pan flag.

![First stop at capture 348 and leftward search at 410, with four physical cones identified in each view](policy-tutorial-assets/hairpin-gate-pairs.jpg)

The labels identify physical cones from the survey for this investigation. The running planner receives estimated cone positions. Capture 410 is the original RGB. Capture 348 was re-rendered at the recorded vehicle and shaft poses. Across the three checkpoints with original images, the 99th percentile RGB-channel error was at most one level out of 255. [Six camera views from the approach through the search](policy-tutorial-assets/hairpin-apex-views.jpg)

**The planner mistook an opening for part of a boundary.** At capture 334 the reachable two-sided path just crossed the 1.00 m steering lookahead circle. At 335 its last gate was 0.98 m from the rear axle. The planner switched to following a single row. In every one of the next 13 captures that row joined two east-divider cones to cone L51 on the outer boundary. The dashed segment D3–L51 in the image shows the problem: the planner fitted a boundary *along* a gap the car could have steered *through*. On capture 347 the resulting command was 9.8° left. Applying the same pursuit controller and lookahead to the surveyed path at that pose gives 22.8° left.

Captures 347 and 348 admitted the same four cones. At 348 the alternative single-row path passed 0.19999 m from an estimated outer cone position, just inside the 0.200 m centerline exclusion distance. Relaxing that check by 0.02 mm in a replay restored the mixed-row path for one frame. The full path check had spotted a real problem with the inferred geometry. Both archived drives reproduced the sequence. [Replay the planner decisions](../autonomy/inspect_apex_decision.py)

### Would aiming for one pair help?

For each of the six pairs at frame 348 we aimed the limited bicycle plant at its midpoint using the measured cone positions. We held that initial wheel command for three or six captures, then supplied the same surveyed route to the controller to measure whether a clean return was still achievable. The experiment starts with the recorded pose, speed and steering, uses the 1 m/s cruise setting, and checks the swept body against the surveyed rows and cone flanges. The live planner would have to reacquire guidance from new images.

| Pair at first stop | Initial road-wheel steer | Clear return after 0.10 s of that steer | Clear return after 0.20 s |
|---|---:|---|---|
| D3–L51 | 25.7° left | Yes | Yes |
| D3–R132 | 20.0° left | Yes | Yes |
| L51–R132 | 12.8° left | Yes | No |
| L51–R131 | 10.5° left | Yes | No |
| D3–R131 | 7.3° left | No | No |
| R131–R132 | 10.2° right | No | No |

All six initial 0.20 s motions cleared the rows and cones. Only the two strongest left turns led to a clear return with the reference continuation. For D3–L51, the complete maneuver had at least 17 mm of row clearance and 46 mm of flange clearance. Starting a surveyed path at capture 335, with the original 1 m wheel lookahead and speed, completed the return with 39 mm of row clearance. [Reproduce the six-pair test](../autonomy/probe_hairpin_pairs.py)

**After braking, the geometry is different.** The rear axle traveled another 0.167 m before coming to rest at capture 358. At the +60° search limit the camera sees four cones. The two divider cones have chassis-forward coordinates of −0.08 and −0.35 m, so the observation filter admits only the outer two. We also gave the midpoint test exact survey positions for those two excluded cones. One midpoint was behind the rear axle. The other five all lost row clearance on the reference continuation. From this particular stopped pose, *any* 0.50 m of forward-only rear-axle travel must carry part of the body at least 0.052 m beyond the surveyed outer edge, even allowing instantaneous steering up to the simulated lock. This is a row crossing between cones and does not require a cone strike. [Reachability calculation and survey drives](../autonomy/analyze_hairpin_apex.py)

![Survey plan showing the mixed row, a feasible earlier turn, and the vehicle footprint at the outside edge](policy-tutorial-assets/hairpin-apex-plan.png)

### Matched driving checks and next test

The new default stopped after 11.50 m. Doubling its camera curvature gain from 0.25 to 0.50 m² gave 11.57 m. Halving its cruise speed to 0.50 m/s gave 11.50 m with twice the frame budget. Shortening wheel lookahead from 1.00 to 0.75 m, with the independent 2 m preview camera rule held fixed, gave 11.62 m against that rule’s 11.57 m baseline. All four new runs reached the scored apex region and stopped before the return arm. Every one of their 4,100 detector results was fresh. [Drive settings, results and per-pair evidence](hairpin-apex-results.json)

Test a **one-gate continuation** when the two-sided path becomes too short. Keep two interpretations of a plausible cone pair: a segment of the same row, and an opening between rows. Score each against recent row assignments, the last supported path tangent, turn direction and track width. For a gate candidate, check the swept footprint and room to brake, then advance briefly and replan on each new capture. Use the archived 334–348 sequence first, followed by closed-loop runs on both ends, mirrored entries and an ordinary fork. Score legal return, minimum row and flange clearance, and false departures through same-row gaps. Hold the pan rule fixed for this comparison. Then test pointing toward the *next cone needed to distinguish the hypotheses* on the approach. Capture 320 supplies a specific camera test. The shaft was 22° left. D1 and L50 were still ahead of the chassis and their centers would have projected into a +60° view, outside the recorded view. Check whether that earlier look actually yields usable detections and changes the chosen passage.

The subsequent study varied outer-curve cone placement and fixed lookahead at both ends of this shuttle. It also isolated steering with a surveyed path. [U-turn markings and lookahead comparison](uturn-lookahead.md)

## Earlier comparison of four rules

This earlier experiment used the original search behavior. Path preview looked about 26° into the hairpin and required less physical camera travel than coverage and hybrid on the longer drives. Coverage gave the most cone observations on the fork and hairpin approaches. The 40 historical trials below predate pursuit preview and the shared four-stop search.

The 40 closed-loop drives produced 37,440 fresh detector results. Each rule met six of its ten section objectives with positive physical clearance. On both repetitions it finished the S course and fork, and drove 15.0 m from the 17.5° restart. At 35° each car stayed at its start. At the hairpin each car reached the apex and stopped before completing the return. The five conditions use three cone layouts, and the repetitions are independent launches on those same layouts. [All 40 results, per-run commands and course checks](camera-pan-results.json)

| Rule | Usable cones, one-row S | Usable cones, fork | Usable cones, hairpin approach | Servo travel while moving on the S course | Travel before stopping at hairpin |
|---|---:|---:|---:|---:|---:|
| Fixed | 8.00 | 12.90 | 13.94 | 0° | 11.27 m |
| Preview | 7.87 | 12.47 | 13.72 | 95° | 11.57 m |
| Coverage | 7.92 | 13.05 | 14.34 | 1,291° | 11.57 m |
| Hybrid | 7.88 | 12.80 | 13.91 | 1,041° | 11.55 m |

These are means of two independent launches per rule and section. Cone observations use matched distances. Servo travel sums absolute camera-angle changes while the car moves faster than 0.05 m/s. On the fork the corresponding totals were 0°, 124°, 642° and 442°. Every rule took one lane, rejoined and finished on both fork repetitions. Minimum swept flange clearance on the fork was 15.4–15.5 cm across rules. On both S-course repetitions all four reacquired two rows and finished, with minima of 16.8–16.9 cm.

At the hairpin, each rule passed the east apex threshold, then stopped before exiting on the opposite arm. Moving the camera bought 0.26–0.30 m of additional rear-axle travel. Minimum row clearance over the two drives was 15.8 cm with fixed forward and 9.4–9.7 cm with the active rules. A stationary hybrid scan at the first stop saw about two to three usable cones across its sweep and did not produce a driving command.

![Four rendered camera views and exposure-angle traces on the hairpin](camera-pan-hairpin.png)

Each panel shows capture 410 of its own run (13.63 s). The cars started in the same place and followed their respective closed-loop trajectories. The dashed line marks these exposures on the pan-angle plot.

## Command-only transfer

In the nominal model the command-based estimator agreed with the renderer's shaft angle at every exposure. To probe sensitivity, the logged commands were also replayed with a physical onset delay and a slower shaft while the estimator retained its nominal parameters. An extra 15 ms and a reduction from 115 to 100 RPM still let the shaft reach each target before the next 30 Hz exposure in these zero-imposed-delay drives. Inside the frame, the 200 Hz gyro samples placed the turn at different times. After the motion screen integrated those samples across one camera interval, the change in its chassis-yaw prior reached 0.77°. The counterfactual uses recorded commands and does not estimate a new driving outcome. I would measure the real servo's onset and response by commanding left/right steps with the chassis stationary and recording camera and IMU timestamps. The physical shaft-to-camera offset is the other calibration input. [Perturbations, assumptions and frame-integrated effects](pan-servo-sensitivity.json)

## Actuator and frames

For a command $u\in[-1,1]$, the target angle is $q^*=60^\circ u$. At the scheduled application time the servo moves toward the latest target at up to 115 RPM, or 690°/s. Given an interval of length $\Delta t$ seconds without a target change,

$$
q(t+\Delta t)=q(t)+\operatorname{clip}\big(q^*-q(t),-690^\circ\Delta t,+690^\circ\Delta t\big).
$$

This takes 87 ms from center to a limit and 174 ms from one limit to the other. The archived trials on this page used a vertical shaft through the neutral stereo midpoint at chassis (−80, 0, 340) mm. A subsequent measurement on the physical car places the shaft 55 mm aft of the neutral stereo midpoint, at chassis X = −135 mm, Y = 0. Its housing carries the same 20° downward pitch around the shaft. The trials use ideal target following with no fitted acceleration, backlash, or load-dependent delay. [Photographed mount and dimensions](../models/cameras/README.md#housing-and-mount)

The controller estimates the angle at **exposure** from its own time-stamped command history. The simulated servo and estimator run separately. Evaluation reads the simulated shaft position from a separate file. Each cone measurement uses the exposure-specific RGB-to-chassis transform. For a neutral calibrated sensor origin $p_0$, orientation $R_0$, and pan pivot $a$, the moving origin and orientation in the chassis frame are

$$
p(q)=a+R_z(q)(p_0-a),\qquad R(q)=R_z(q)R_0.
$$

The left eye, right eye, RGB camera and housing IMU all move. Native VIO receives the original housing IMU and stereo images. Its camera pose is converted to chassis pose *before* differencing consecutive frames, using each frame's own extrinsic. The separate chassis motion screen removes the commanded joint rotation over each gyro interval. The reposition detector also accounts for the motion of the IMU about the pan shaft at the accelerometer cadence. This allows a stationary car to look sideways without reporting chassis rotation solely from that command.

## Policy rules

| Rule | Target after each exposure |
|---|---|
| Fixed | Hold 0° during normal driving. With search disabled, fixed runs the stationary mount without a pan actuator command. |
| Preview | Look toward a point 2 m along the selected path, measured along its segments. Use the endpoint of a shorter path. |
| Pursuit preview | Look toward the curvature-offset path point from the predicted next camera pose. The archived comparison used the wheel target as that point. |
| Coverage | Evaluate angles from −60° to +60° in 3° increments. Favor views that keep distinct cones with recent observations in the RGB field. Penalize large pan angles and movement from the current view. |
| Hybrid | Combine the coverage score with a preference for the 2 m preview direction. With only bearings use coverage, with only a usable path bearing use preview. |

Coverage scores cone estimates in front of the pan pivot, 0.30–4.5 m away and unseen for at most 1.2 s. A repeat sighting gets twice the weight of a singleton. Age reduces weight by $\exp(-t/0.8)$, and cone estimates within 1.8 m longitudinally get a factor of 1.35. Write $h$ for the calibrated horizontal RGB half field of view, $e_i=|\theta-\beta_i|$ for the angular distance from candidate view to cone bearing and $w_i$ for the weight. In a view, the contribution tapers over the outermost 12° and favors points nearer the optical axis. Outside the field it is zero.

$$
v_i(\theta)=\begin{cases}
\min(1,(h-e_i)/\min(h,12^\circ))\,[1-0.20(e_i/h)^2], & e_i<h,\\
0,& e_i\ge h.
\end{cases}
$$

The coverage rule maximizes the weighted mean contribution minus $0.045(\theta/60^\circ)^2+0.04|\theta-q|/60^\circ$. When it has a path, hybrid also subtracts $0.75[(\theta-\theta_{preview})/h]^2$. The active rules smooth target changes with a 0.16 s time constant, a 1.25° deadband and a maximum target change of 75°/s. At 30 Hz, successive targets differ by at most 2.5°. The servo can traverse each increment faster and then hold. The 75°/s policy limit gives a minimum of 1.6 s to command a full 120° sweep.

## What counts as success

Each rule gets the same vehicle pose, cone layout, speed target and time budget. A section success requires the stated objective, positive swept body-to-cone-flange and row clearances over the whole recording, and, on the S course, remaining inside the nominal lane. The complete route verifier also records checks such as which gate the planner selected at a fork. Its full verdict is retained in the results.

| Section | Start and objective |
|---|---|
| One row | Start at station 28 m on the regular S course with one row visible. Reacquire two physical rows and reach the 85.25 m finish gate. |
| Fork | Start 15 cm off center at station 20 m on the mirrored regular split. Take one branch, rejoin the outer rows and reach the 48.7 m finish gate. |
| Hairpin | Start at station 18 m on the stress-series J08 shuttle, approach the east bulb, pass its apex and return to the trunk via the opposite arm. The 27.3 s window covers one end. |
| Angled start | Cold-start on the same S course at 28 m, heading 35° away from the remaining left row. Advance at least 10 m along the course within 15.3 s. |
| Moderate angled start | Use the same 10 m objective with 17.5° of heading error. This additional comparison uses the midpoint between tangent and 35° after the first four rules all stayed stopped at 35°. |

Visibility is the number of fresh, usable chassis-frame cone observations at equal 25 cm intervals of rear-axle travel. For each section the comparison ends at the shortest distance driven among the rules and repeats. A stopped car accumulating more detections while it waits cannot inflate this metric. If a rule never advances to the first bin, the comparison is undefined. Detection counts before geometric filtering are also retained.

On capture 100 of the first 35° coverage drive, the stationary car panned 40.8° left and observed five cones. The highest-scoring four-cone chain (local cone IDs 6, 5, 4, 1) fitted the remaining boundary. Offsetting that row by 0.6 m gave a pursuit target at chassis coordinates (0.632 m, 0.611 m). The single-boundary planner accepts a target only when its lateral displacement is at most 0.54 times lookahead. Here the limit was 0.540 m. Across the 455 stopped frames with a geometrically plausible fresh chain in this drive, even the candidate with the smallest lateral displacement required at least 0.585 m. The camera acquired the row while the controller held the wheels stopped. [Frame recording](../.local/runs/autonomy-20261129T151026Z-s4359jh8/frames.jsonl) · [Single-boundary pursuit criteria](../autonomy/policy.py)

## Exposure alignment

A pilot drive exposed a one-capture lag between the reported camera pose and the rendered image. At one reversal, 190 matched stereo features had a median reprojection error of 32.4 pixels for the reported pose and 0.17 pixels for the preceding pose. A second experiment held the chassis still, commanded seven pan steps, and compared RGB, depth, left-eye and right-eye pixels against settled images. Five of the seven single-subframe transitions returned the previous angle's depth.

All ranked drives use Isaac's zero-delay render synchronization and at least two RTX subframes at a fixed simulated time. With that configuration every tested depth view matched its settled reference, and all three color or grayscale images followed the new angle. The pilot drives are excluded from the comparison. [Controlled image and depth measurements](pan-render-alignment.json)

Re-rendering the same moving trajectory and the same 43 ms delayed pan commands gave a second check. On the reversal frame, the current-pose median error fell from 32.41 to 0.146 pixels. Every one of the 53 distinguishable transitions in the corrected recording favored the current pose. With these corrected images and the original raw IMU, peak per-frame native chassis motion error across the replay runs was 2.36 mm and 0.055°. The trajectory, sensor clocks, commands and IMU inputs were held fixed in this diagnostic. [Matched before-and-after pixel and VIO replay evidence](pan-capture-audit.json)

In a separate integrated preview run, the car stopped, was slid to a new location, and restarted on camera and IMU evidence. Wheel commands stayed at zero throughout handling. Drive resumed 0.50 s of simulated time after the first usable view, and continued for 11.72 m with at least 0.387 m of swept cone clearance. Peak pan was 12°. This is one slide test. The observed wall-clock interval was 2.18 s with Isaac running slower than real time. [Recovery run and its 22 checks](../.local/runs/autonomy-20261129T150611Z-n5on1mh9/verification.json)

## Reproduce the comparison

Run these commands from the `robot_sim` checkout on the configured Isaac workstation. The batch runs the same detector, depth, D455 stereo/IMU and screened VIO as the autonomous policy, with the limited bicycle plant, a 1 m/s speed ceiling and 30 Hz. Each section uses the layout with missing cones. These comparisons use zero imposed command delay. Each run saves its invocation, source hashes, sensor and actuator evidence, rendered replay and independent course verification.

The fourteen published pursuit-preview comparisons shared one archived parameter profile. It selects wheel-following gaze, including on the adaptive fork. The reproduction commands use that profile only for these trials. On a fresh checkout, setting `pan.pursuit_preview_radius_m = 0.0` in a copy of the shipped profile also reproduces the camera coupling.

```bash
(
recorded_profile="$PWD/.local/runs/autonomy-20261130T032454Z-z2ukyyn_/policy_parameters.toml"
export CONE_POLICY_PARAMETERS
CONE_POLICY_PARAMETERS=$(PYTHONPATH=autonomy python3 -c \
    'import sys; from recorded_schema import replay_profile_path; print(replay_profile_path(sys.argv[1]))' "$recorded_profile")
python3 autonomy/run_pan_trials.py .local/pan-pursuit-search \
    --cases angled-start hairpin fork adaptive-fork one-row --rules preview pursuit-preview
python3 autonomy/run_pan_trials.py .local/pan-pursuit-search \
    --cases hairpin fork --rules preview pursuit-preview --repeat 2
)
python3 autonomy/compare_pursuit_gaze.py .local/pan-pursuit-search docs/pursuit-pan-results.json
python3 autonomy/validate_pan_search.py
```
