# Matched cone stress series

Each course has six Isaac scenes built from the same blue-cone stations, two missing intervals and groups of one to three knocked cones. The S, split and shuttle retain seeds 6101, 6102 and 6103. [Source survey](../surveys.json.gz)

| Isaac scenes | Jitter sweep | Independent gap sweep |
|---|---|---|
| S-bend | [5 cm](variable-s-j05.usda) · [8 cm](variable-s-j08.usda) · [12 cm](variable-s-j12.usda) | [3 m](variable-s-gap3.usda) · [4 m](variable-s-gap4.usda) · [6 m](variable-s-gap6.usda) |
| Split and rejoin | [5 cm](split-rejoin-j05.usda) · [8 cm](split-rejoin-j08.usda) · [12 cm](split-rejoin-j12.usda) | [3 m](split-rejoin-gap3.usda) · [4 m](split-rejoin-gap4.usda) · [6 m](split-rejoin-gap6.usda) |
| Shuttle | [5 cm](double-turnaround-j05.usda) · [8 cm](double-turnaround-j08.usda) · [12 cm](double-turnaround-j12.usda) | [3 m](double-turnaround-gap3.usda) · [4 m](double-turnaround-gap4.usda) · [6 m](double-turnaround-gap6.usda) |

| Fixture | Everyday lateral scatter | Additional displacement on a knocked cone | Longest gap |
|---|---|---|---|
| `j05`, `j08`, `j12` | Uniform ±5, ±8 or ±12 cm | Uniform 5–12 cm, with the original group direction | Original stress spacing |
| `gap3`, `gap4`, `gap6` | Same realization as `j08` | Same realization as `j08` | Expanded to at least 3, 4 or 6 m |

Jitter levels rescale the same draws. Gap levels remove adjacent cones around one existing missing interval. Every retained cone stays at its `j08` position. Dense and sparse spacings are 0.40–0.50 m and 1.00–1.30 m. The S gap lies beyond its separate 31 m one-sided section. [Generation and scene lookup](fixtures.py)

| Realized longest along-row gap | Original | `gap3` | `gap4` | `gap6` |
|---|---:|---:|---:|---:|
| S-bend | 2.51 m | 3.54 m | 4.64 m | 6.99 m |
| Split | 2.17 m | 3.04 m | 4.43 m | 6.34 m |
| Shuttle | 2.55 m | 3.42 m | 4.29 m | 6.16 m |

## Physical feasibility

All 18 scenes admit both authored routes. The check sweeps the 0.56 × 0.29 m footprint against 42.5 mm cone flanges and the intended road boundaries. Rear-axle poses are sampled at most 8 mm apart, with a conservative motion allowance between them. Peak steering is bounded by 0.411 rad on the shuttle against a 0.45 rad limit. [Physical checks including individual starts and closest cone IDs](geometry-results.json)

| Minimum reference clearance | ±5 cm | ±8 cm | ±12 cm |
|---|---:|---:|---:|
| S-bend | 152 mm | 123 mm | 84 mm |
| Split | 142 mm | 113 mm | 74 mm |
| Shuttle | 87 mm | 60 mm | 25 mm |

The widened gaps retain the ±8 cm minima. Shuttle clearance to the continuous surveyed edge drops to 31, 21 and 6 mm across the jitter levels. The ±12 cm split upstream offset starts with 11.5 mm flange clearance. An optional S entry start 0.15 m right of centre has 24.6 mm at ±5 cm, 6.2 mm at ±8 cm and a pre-existing 18.3 mm flange overlap at ±12 cm. The routine S matrix uses centred starts.

## Driving experiments

The controller sees anonymous forward cone positions and relative motion at 10 Hz. The 200 Hz limited plant drives at 1.0 m/s. Both offset modes cover four S starts on either marked side and two split starts at three offsets, including reflections. [Driving harness](benchmark.py)

Shuttle trials start on the central trunk in both directions, or inside either arm 3.5 m beyond each mouth. A turn must reach the cap and return to the trunk through the opposite arm. A round trip must turn at both ends, then return within 0.35 m of its starting position in the original heading. Gap-only trials begin 7 m either side of the midpoint and must travel 2 m beyond the far edge of the gap. [Independent shuttle scorer](shuttle.py)

Inside a missing interval the scored boundary follows the designed curve, interpolating the displacement of its endpoints. Cone-flange and straight-chord clearances are reported separately. Twelve upstream split drives encounter the gap, while 12 fork-near drives start beyond it. Shuttle round-trip starts are inside the gap.

### Measured driving limits

The pre-unified policy `5314ddd0425b` and unified policy `498f3590266f` each drove 384 matched cases. They agreed on 383 individual qualifications. The baseline qualified 216 and the unified policy qualified 215. The table gives the number that met all task and physical checks. The arrow marks the one change from baseline to unified. [Baseline records](baseline-results.json) · [Unified records](current-results.json)

![Qualified drives by course, task and physical placement](closed-loop-outcomes.png)

| Trial and count per fixture | j05 | j08 | j12 | gap3 | gap4 | gap6 |
|---|---:|---:|---:|---:|---:|---:|
| S, 16 | 12 | 8 | 8 | 8 | 16 | 0 |
| Split, 24 | 24 | 24 | 24 | 24 | 24 | 24 |
| Shuttle across-gap, 4 | 4 | 4 | 4 | 4 | 4 → 3 | 0 |
| Shuttle full round trip, 12 | 0 | 0 | 0 | 0 | 0 | 0 |
| Shuttle isolated turn, 8 | 0 | 0 | 0 | 0 | 0 | 0 |

Four ±5 cm S cold starts saw just two cones and stayed stationary. A third cone fell inside the forward field of view at ±8 and ±12 cm. Every S drive reached the finish in those two fixtures and in the widened-gap fixtures. All fixed-offset drives crossed the curved road edge at `j08`, `j12` and `gap3`, while all remembered-width drives stayed inside. At `gap4` both modes passed. At `gap6` both crossed the boundary.

**The 4.29 m shuttle gap** separated the two policies in one westbound, fixed-offset drive. At 4.0 s both saw three fresh cones on one outer row and two on the other. The baseline reacquired bilateral gates measuring 1.02 m, then continued on the right row. The unified policy retained its 0.76 m width estimate for one more capture, briefly regained bilateral gates, then chose the left row. It stopped after 5.17 m with 91 mm swept flange clearance. The other three unified drives passed. At the 6.16 m gap, both policies crossed a surveyed road edge in all four drives while clear of the physical cones. Eastbound they cut across the missing right row. Westbound they crossed the opposite left row.

**The turnaround** remained a limit despite the feasible swept reference. Both controllers stopped before returning to the trunk on all 120 bulb and round-trip attempts. Centred ±8 cm trunk launches drove about 29 m into the first turnaround before stopping. The width sweep, gap sweep and tight turn test different limits, and this fixed placement does not establish a universal maximum tolerable gap.

Across all driven starts, the unified policy's smallest swept clearances to a cone flange were 40.7 mm on the S, 11.3 mm on the split and 14.9 mm on the shuttle. The final gate-filter change preserved all 384 terminal outcomes and branch choices from the preceding unified policy (`25366060b7d3`). The largest reduction in an individual drive's swept clearance was 0.08 mm to a flange and 1.47 mm to a surveyed edge. One already unsuccessful east-end shuttle turn at ±12 cm stopped 0.40 m earlier, after 3.77 m.

## Reproduction

From this directory, use a Python environment with NumPy and SciPy for the physical checks and ideal drives.

```sh
python benchmark.py geometry --output /tmp/cone-geometry.json
python benchmark.py drive --policy ../policy-before-unified.py.gz --jobs 8 --output /tmp/cone-baseline.json
python benchmark.py drive --jobs 8 --output /tmp/cone-current.json
python test_fixtures.py
```

`python fixtures.py` rebuilds and verifies all 18 USD overlays with OpenUSD Python bindings. With the pinned Isaac installation, run the following from the `robot_sim` root in Bash.

```bash
isaac="$PWD/.local/isaac-sim-6.2.0"
usd=("$isaac"/extscache/omni.usd.libs-*)
PYTHONPATH="${usd[0]}" LD_LIBRARY_PATH="${usd[0]}/bin:$isaac/kit:$isaac/kit/kernel/plugins" \
  "$isaac/python.sh" scenarios/course_designs/long_irregular/stress_series/fixtures.py
```

Select a fixture in the normal drive launcher with `--course variable-s-j08`, `--course split-rejoin-j12` or `--course double-turnaround-gap4`, for example.
