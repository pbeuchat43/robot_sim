# Geometric shuttle stress tests

The fixed controller cleared 9 of 12 dense U-turn approaches and the adaptive controller cleared 8. Neither completed a full shuttle round trip in the 18 starts tested with this sensor model. Both drove across a surveyed row on five of their 36 drives. Neither touched a cone flange before a trial ended. These are 36 deterministic pairs on six related placements of one shuttle, with one drive per mode per starting condition. They complement the rendered Isaac camera trials.

| Objective | Matched starts | Fixed passes | Adaptive passes | Fixed stops / row crossings | Adaptive stops / row crossings |
|---|---:|---:|---:|---:|---:|
| One U-turn, exiting via the opposite arm | 12 | 9 | 8 | 2 / 1 | 3 / 1 |
| Full round trip from the trunk | 18 | 0 | 0 | 15 / 3 | 15 / 3 |
| Traverse the designated large-gap interval | 6 | 0 | 0 | 5 / 1 | 5 / 1 |

Eight fixed and nine adaptive trunk drives completed one legal U-turn en route. A round trip requires legal turns at *both* ends followed by a return within 0.35 m of the starting rear-axle position, facing within about 26° of its starting direction.

**U-turn approaches.** The four approaches per placement combine east or west with entry in either arm, 0.50 m off the fork axis. The surveyed outer arc has 14 equally spaced cones at each end. The rest of the course has unequal densities, periodic omissions, individual 5–12 cm displacements, and per-cone jitter up to 5, 8 or 12 cm. The only matched pair with different terminal outcomes was the 12 cm placement, east end, +0.50 m approach. Fixed exited after 13.92 m of travel and adaptive stopped after 7.07 m. Over the eight approaches both cleared, median elapsed time was 14.40 s fixed and 14.85 s adaptive. The median of each run’s minimum swept flange clearance was 7.26 cm fixed and 3.81 cm adaptive. The narrowest passing adaptive run had only 3 mm of certified clearance.

**Gap approaches.** Both modes attempted each gap in each direction. The fixtures share the same 8 cm jitter pattern, with designated gaps of 3.42, 4.29 or 6.16 m in the surveyed row. Completion requires traversing the entire interval and then continuing 2 m. The limited view matters here.

| Gap | Eastbound | Westbound |
|---|---|---|
| 3.42 m | Both stopped before entry. Two cones on one row remained visible. | Both stopped before entry. Two cones on one row and one on the other remained visible. |
| 4.29 m | Both stopped before entry. Two cones on one row and one on the other remained visible. | Both stopped before entry. Two cones on one row remained visible. |
| 6.16 m | Fixed entered the interval. Adaptive stopped before entry. Both stopped with two cones on one row in view. | Both crossed the surveyed left outer row before entry, with a supported one-row command and two cones in view. |

At the first stop in all five paired stop cases, each controller had at most one fresh cone on the physical right outer row. This precluded two fresh cones on each side. For the eastbound 4.29 and 6.16 m approaches, even the larger one-row eligibility window contained at most two cone estimates on either physical row. The other three approaches still had at least three remembered cone estimates on a row at the first stop. Their count alone cannot establish why the fitted row failed. After three stationary seconds all five stopped pairs had too few visible cones to establish either path type afresh. These results measure approaching and traversing a gap with a fixed forward cone fan. They do not establish a maximum crossable gap length.

**Conditions and scoring.** The policy received exact, anonymous cone centers at 10 Hz in a chassis-fixed ±45° fan with forward distance between 0.25 and 4 m, together with exact relative motion. This fixture omits camera pan, occlusion, images, detector noise, and VIO errors. Both modes started from rest, used remembered-width offset and a 1 m/s cruise setting, and controlled the same rate- and acceleration-limited plant. The trunk starts varied lateral offset across −0.15, 0 and +0.15 m in both driving directions on the three jitter placements. A separate scorer checked the swept body against physical cone flanges and surveyed boundary segments through the gaps. The first sampled intersection ended a trial. A pass required reaching the specified objective with positive lower bounds on both swept clearances. Counts across starts share geometry and should be read as matched comparisons.

[Per-drive results, survey settings and source hashes](geometric-stress.json) · [Reproduction script](../../autonomy/stress_preferred_lookahead.py)
