# Marking a change of cone boundary

When a one-sided section ends and the next visible row starts on the opposite side, cones on different sides can look like one smooth curve. This Isaac course tests a change to physical cone placement. Both layouts share the same survey, starting pose, 35 original blue cones and 11.35 m goal. The policy sees its usual detector and motion inputs. The scorer uses the surveyed edges, including the unmarked edge of a one-sided section.

![Isaac trajectories on the original and paired course, with added cones drawn as open blue circles](classroom-handover.png)

## Place the cones

The one-sided intervals on this layout run from stations 2.2 to 5.4 m and 7.1 to 10.3 m. At each entrance and exit, lay out one cross-section 0.55 m before the transition and another 0.55 m after it. Each cross-section has a cone on both sides. Count an existing cone within 0.20 m along its edge toward that cross-section. Add only missing cones. The 12 additions on this course have up to 4 cm of lateral placement error. The middle 2.10 m of each one-sided section stays one-sided. All station distances follow the curve. [Survey and USD scenes](../scenarios/course_designs/classroom_handover)

## Drive both layouts in Isaac

From the simulator checkout, install the pinned policy and run the two trials.

```bash
./setup/install_policy.sh
python3 autonomy/run.py --course classroom-handover --frames 540
python3 autonomy/run.py --course classroom-handover --frames 540 --cone-layout authored
```

Selecting `classroom-handover` defaults to the paired layout. The second command drives the original unpaired challenge. The course uses the launcher’s ordinary D455, screened VIO, fixed preferred lookahead, 1 m/s ceiling and pursuit-preview pan. The default course for a bare launcher is the bend. [Launcher settings](../README.md#autonomous-launcher-baseline)

Open the run directory printed by each command and read `verification.json`. For this course the first geometric event ends scoring. The car finishes when its centre reaches the goal, departs when a body corner goes more than 0.10 m beyond a surveyed edge, and stalls after 7 s of consecutive zero-speed commands. A run that exhausts its captures first reports `time_limit`. Minimum flange clearance is the surveyed distance from a cone flange to the car body, sampled at recorded poses and intervening half steps through the event. The scorer reports geometric cone contacts separately. [Scoring implementation](../autonomy/classroom_handover.py)

## Measured in Isaac

The red lines in the figure follow the simulated chassis centre through the first scored event. Both runs recorded 540 captures with the D455 at 30 Hz, using the same policy, start, floor texture and dynamics. All captures through each event had matched detections.

| Layout | First event | Station | Minimum body-to-edge margin | Minimum flange clearance |
| --- | --- | ---: | ---: | ---: |
| Paired | Finished on capture 348 | 11.35 m | +17.4 cm | +9.4 cm |
| Authored | Departed on capture 156 | 4.85 m | −10.4 cm | +8.3 cm |

The unpaired car crossed the unmarked edge without touching a cone. Its first departure was at the half step preceding capture 156. The scorer measures the most exposed body corner, while the figure plots the chassis centre at the recorded captures. The paired car stayed inside the surveyed corridor. Each result describes one run on this geometry.

The source revisions were `cone_policy` `06ed5aa` and `robot_sim` `a2bd7f2`. Each run directory retains the exact settings, source file hashes, commands and geometric verdict. [Paired verification](../.local/runs/autonomy-20261201T161821Z-nmkg638u/verification.json) · [Authored verification](../.local/runs/autonomy-20261201T161909Z-qwzeshzy/verification.json)
