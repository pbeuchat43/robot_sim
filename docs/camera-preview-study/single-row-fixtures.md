# Single-row cone courses

Each course starts the vehicle at the origin facing +X. One physical row of blue cones runs from the start through three bends and into the exit straight. The opposite side stays open throughout. The driver sees the normal camera stream. The intended driving line and finish gate appear in this diagram and in offline scoring.

![Top views of the three open courses, showing all blue cones, the nominal driving line, the initial heading, and the finish with 2.5 metres of runout. The first two layouts are exact reflections.](single-row-fixtures.png)

| Course | Row seen from the start | Turns in travel order | Cones | Neighbour spacing¹ | Finish station | Survey length |
| --- | --- | --- | ---: | ---: | ---: | ---: |
| [single-row-left](../../scenarios/blue_cone_single_row_left.usda) | Left | Left 52°, right 82°, left 36° | 17 | 0.65–1.52 m | 12.095 m | 14.595 m |
| [single-row-right](../../scenarios/blue_cone_single_row_right.usda) | Right | Right 52°, left 82°, right 36° | 17 | 0.65–1.52 m | 12.095 m | 14.595 m |
| [single-row-irregular](../../scenarios/blue_cone_single_row_irregular.usda) | Right | Right 43°, left 81°, right 55° | 16 | 0.56–1.65 m | 12.542 m | 15.042 m |

¹ Measured straight-line distance between adjacent physical cone centres, including omitted sites. The matched pair reflects every cone and the intended line across the X axis, with a constant 0.60 m nominal offset. Both omit source positions 04, 10 and 15 out of 20. The irregular row varies spacing and lateral placement and omits source positions 05 and 13 out of 18. Its cones lie approximately 0.52–0.68 m from the intended line. Each scene uses the measured 85 mm blue cone flange and the existing textured driving surface. [Reproduce the diagram](plot_single_row_fixtures.py)

## Run a fixture

From the repository root on the configured simulation workstation, this example records a 30 Hz drive with the D455, visual-inertial odometry and the limited plant. Substitute any course name from the table. The normal runner selects the authored layout automatically for these courses.

```bash
python3 autonomy/run.py --course single-row-left --cone-layout authored \
  --camera-model d455 --odometry vio --plant limited --no-adaptive \
  --speed-m-per-s 1 --fps 30 --frames 650 --pan-rule pursuit-preview
```

## Read the score

`verification.json` records the directed passage of each turn exit and the finish under `course_completion`. A completed drive starts at the start gate, progresses continuously in order, and crosses the finish in the forward direction within 0.60 m of the intended line. The turn check requires at least half the nominal signed heading change in each turn and at least 0.15 s of steering in its direction. RMS lateral error to the intended line must stay below 0.30 m.

The `single_row_sweep` section measures the 560 × 290 mm body against the finite segments joining successive physical cone centres and against every cone flange. The sign of the row margin reflects the side occupied by the vehicle. A segment through the body yields zero sampled row margin even between cones. Each certified minimum subtracts a bound on the motion of every body point between consecutive replayed actuator states. Both certified minima must be positive. `first_departure` identifies the first sampled row crossing, wrong-side placement or flange contact. A nonpositive bound can also indicate unresolved clearance between two clear samples.

Geometry and tracking are scored through the first capture that crosses the finish, or through the last capture of an incomplete run. The 2.5 m runout keeps cones in view at the finish. The row ends are open. The scorer records the capture count and the timestamp of the interpolated crossing separately. Timing and estimator-input audits retain the entire recording. [Course generator](../../autonomy/courses.py) · [Progress and checks](../../autonomy/evaluate.py) · [Footprint sweep](../../autonomy/single_row_score.py)
