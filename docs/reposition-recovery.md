# Resuming after the car is moved

The experimental `--auto-recover` option keeps an Isaac drive active after a recoverable stop. The controller uses RGB-D depth from the calibrated camera, cone detections, stereo VIO increments and the camera IMU. The fixture can move the simulated vehicle without giving its position, event phase or release time to the controller. All drives here use the D455 profile, blue cones, the limited vehicle model, 30 Hz exposures and a cruise request of 1 m/s.

## What counts as recovery

The S-bend has a single left row at both test sites. Each intervention waits for a zero drive command and zero realized speed at the source station before moving the car. A slide stays on the ground. A lift includes roll and pitch, a level pause 24 cm above the floor, and a smooth set-down. A harder variant adds a second level pause close to the floor. Each held pose continues to produce camera, detector and IMU measurements. The drive and steer command schedule keeps running throughout the intervention.

The scorer tests the following conditions independently of the controller.

- A forward command issued or applied at any point during handling fails the trial. A car held still in the air can still see the track.
- After set-down at a viable location, the first applied forward command must arrive within one second of a fresh usable view. A view qualifies when raw image detections match surveyed cones that form a usable near boundary. The first autonomous drive after release must cover at least 3 m continuously with positive body-to-flange and marked-side clearance. Distance supplied by handling earns no credit.
- At the deliberately sparse location, the correct behavior is to remain stopped with sensors running. A run in which the expected original stop never occurred is reported as unexercised.

The regular S-bend stopped near station 40.19 m in an earlier drive when fresh cones could not support a mandatory gravity handoff. The native tracker can initialize on a different capture on repeated drives. To exercise the motion latch reproducibly, the matched fault trials withhold eight native VIO increments starting at capture 366. Each logs the unchanged original estimator outputs and continues delivering real images, detections and IMU samples. The irregular S-bend trials start from 12 m and reach their planner stop near 29.17 m with ordinary sensor inputs.

## What the controller measures

The controller samples 150 locations on the depth image and fits a plane in the calibrated vehicle frame. Enough inliers must remain spread across the floor patch for a height estimate. The time history of good fits before handling provides a local resting height. Calculating that reference requires at least five samples spanning 0.10 s, with median absolute deviation at most 2.5 mm. The reference freezes when the car stops so that a steady hand cannot teach the controller a new resting height.

After confirmed external motion, the measured floor must return to within 8 mm of the frozen reference. Its measured height must vary by at most 3 mm across at least 0.16 s. The controller checks the IMU, raw VIO and sensor timestamps, starts a fresh motion baseline, and clears the old cone estimates, side, path and learned width. A stable, freshly observed path and quiet motion must persist for at least 0.23 s before drive resumes. The first command is capped at 0.20 m/s, with the cap increasing by 0.8 m/s each second. A genuine clock or IMU integrity fault continues to inhibit driving. A sustained image of a usable lane alone cannot release the hold.

The stationary check also accumulates planar movement over a 0.21 s window. This catches a slow hand-slide whose individual frame displacements are small. It discounts the largest single translation in the window so that one VIO outlier does not clear the old cone map. The slow-slide test advances the last 22 cm over seven seconds, including 6.73 s at 3.20 cm/s, before set-down.

On the irregular slow-slide recording, the preceding controller and the final controller issued identical first 633 commands when replayed on the same inputs. At capture 634 the preceding controller would have requested 0.20 m/s. The car was still sliding at 3.20 cm/s and had 0.21 m and 6.67 s remaining until release. The final controller held drive at zero.

## Matched controls and design correction

With automatic recovery disabled, the original planner began applying throttle 24 captures before the end of the irregular-course slide. With the motion filter latched on the regular course, the original controller remained stopped after set-down. Both outcomes appeared with the camera and inertial pipelines running throughout.

The first camera-based rule classified a floor within 32 mm of nominal as ground. During a level hold 20 mm above the floor, the camera measured 19.8 mm and the IMU was quiet. That controller issued 43 positive commands before release. Repeating the same scenario with the measured resting-height rule kept the applied target at zero through both suspended pauses, followed by a restart 0.50 s after release. [Applied commands and measured height across both drives](../scenarios/course_designs/long_irregular/reposition-low-hold.png)

The 5 mm hold exposes a remaining limit. With the car level, cones visible and the floor inside the 8 mm return band, the controller can command the wheels while the car is still held. The physical D455's floor-fit variation, suspension travel and loaded ride height have yet to be measured on the car. Touching a car at its exact resting pose can produce the same camera and IMU data as letting go. A motors-disabled physical recording can measure how often this prototype would restart during an actual pickup, slide or set-down.

## Placement results

The study contains 27 complete drives and 25,730 captures across baseline controls, development runs and validation. In three drives the car never reached a stationary stop inside the specified intervention window, so those drives did not exercise a reposition.

| Placement | Result |
|---|---|
| Ordinary ground slide to a usable one-sided view | The final controller resumed in 0.47 s on the irregular S and 0.50 s on the regular S. The first uninterrupted drives covered 4.09 m and 11.72 m respectively. On the irregular S the planner then encountered another sparse stretch. One separate regular-course drive latched near station 35.80 m, before its intervention window. |
| Irregular S, slide to 30.67 m | The placed car lacked a usable near cone chain. Drive remained zero throughout the observation window. |
| Irregular S, slide to 31.92 m with a slow finish | Drive remained zero while the car was being moved. The first forward command took 0.37 s from release on the simulation clock. |
| Regular S, slide to 41.69 m with a slow finish | Drive remained zero throughout handling and resumed 0.40 s after release. |
| Ordinary 24 cm lift, level hold, then set-down | Both S-bend placements resumed in 0.50 s on the ride-height build. Replaying the final supervisor on both recordings preserved their drive commands. |
| Regular S, 24 cm hold followed by a 2 cm hold | The final controller kept drive at zero through both holds. In a serial run with 80 ms configured command transit, application occurred after 0.547 s. The host sent the command 0.624 s after the usable exposure. |
| Regular S, added 5 mm hold | Failed the handling check. The final supervisor issued 41 positive commands before release. The first was 1.37 s early. The measured separation was within the configured ground-return tolerance. |

Simulation time runs on the sensor/plant clock. The host processes synthetic frames in lockstep, so the wall time from the first usable exposure to command transmission also includes the workstation's rendering and scheduling delays. That wall interval reached 1.23 s on a paired lift trial. Neither measurement includes a physical vehicle actuator receipt. The report records source versions, goals for each placement, commands, independent clearances, replay comparisons and the timing on both clocks. [Complete trial results](../scenarios/course_designs/long_irregular/reposition-drive-results.json)

## Reproduction

From the `robot_sim` checkout, this runs the regular S-bend case with its additional 2 cm pause.

```bash
autonomy/run.py --course variable-s-regular --cone-layout missing --start-station-m 28 \
  --camera-model d455 --odometry vio --vio-motion screened --plant limited --fps 30 \
  --speed-m-per-s 1 --offset-mode fixed --frames 810 --auto-recover \
  --handling-event lift --handling-station-m 40.19 --handling-target-m 41.69 \
  --handling-low-hold --test-vio-dropout-frame 366
```

For the matched control, omit `--auto-recover`. For the natural irregular stop, use `variable-s-j08`, starting station 12 m, remembered width, 1,100 frames and no injected dropout. Set the handling source to 29.17 m and the target to 31.92 m for a viable one-sided view, or 30.67 m for the sparse placement. Screened VIO uses its existing motion latch by default. [Recovery logic](../autonomy/reposition_recovery.py) · [External trajectory](../autonomy/handling_fixture.py) · [Independent scorer](../autonomy/score_reposition.py)
