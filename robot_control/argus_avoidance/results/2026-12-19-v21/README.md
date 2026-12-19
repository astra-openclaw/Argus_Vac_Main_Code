# V2.1 · Coverage memory in simulation

**Opt-in experiment.** The default policy and the deployed robot are unchanged. This is a comparison with the [December 19 delay-aware V2 runs](../2026-12-19/README.md). The V1 proposal of 70% traversal and physical pickup tests remain separate.

## Results on December 19

[Candidate CSV](coverage.csv) · [Reference CSV](../2026-12-19/delay-aware.csv) · [Side-by-side replay](comparison.mp4)

| Metric | V2 delay-aware | V2.1 delay-aware |
| --- | ---: | ---: |
| Mean traversal | 20.65% | 22.05% |
| Mean repeat entries | 38.45% | 42.18% |
| Five-minute timer finishes | 35/48 | 40/48 |
| Incomplete runs | 13 | 8 |
| Sampled contacts | 0 | 0 |
| Minimum sampled gap | 5.66 cm | 4.82 cm |

V2.1 gained 1.40 percentage points on average. It covered more floor in 31 cases and less in 17. Nine incomplete runs reached the timer and four previously timed runs ended early. Among the 31 pairs where both reached the timer, mean traversal rose from 23.36% to 24.76%. The proposed 30% milestone remains open.

| Layout (16 runs each) | V2 traversal | V2.1 traversal | V2.1 timer finishes |
| --- | ---: | ---: | ---: |
| Alcove | 24.26% | 26.38% | 16 |
| Galley | 18.35% | 18.70% | 10 |
| Office | 19.35% | 21.06% | 14 |

The four lost finishes were galley A (seed 73, slip), galley B (73, lag), office A (41, lag) and office B (41, slip). In office A the run ended at 41.6 s and lost 16.6 points. The smallest sampled gap was in galley B (73, slip). These regressions and increased repeat entries warrant keeping the policy experimental. Next, examine turning loops and odometry error on unfamiliar layouts without changing stop deadlines.

The 56-second replay shows three illustrative pairs at 20× speed. Alcove A (41, nominal) gains 1.4 points. Galley A (73, slip) loses 14.6 points and stops after repeated pivots at 121.8 s. Office A (41, nominal) gains 13.8 points. Shading uses the independent scorer, checked against every recorded pose and the final cell counts for both controllers.

## What changed

[CoverageTrail](../../argus_avoidance/coverage_v21.py) keeps the short-term V2 trail and adds a sparse grid of estimated visits for one mission. Each translational update marks a 16 cm reference strip on a 5 cm grid using wheel estimates. Long updates are subdivided. A pivot alone adds no planner visits. Starting another run creates an empty grid.

At a stationary assessment with no pending commands, the planner estimates straight travel up to 2.5 m from scan returns. It ranks directions by estimated new strip length, room to continue, recent overlap and turn cost. Returning through familiar floor is still possible. Forward gets a small preference. After a pivot, the existing heading history favors taking a verified forward exit until the robot has moved 12 cm from its anchor, to limit repeated voluntary turns.

The preference cannot approve movement. The existing LiDAR adapter still checks fresh observations, swept clearance and pivot reserve. The navigator can reject the preferred direction. The supervisor still handles blocked routes, timeouts and faults. No occupancy map, absolute room coordinates or scoring cells are given to the coverage planner.

## How to reproduce

Tested code commit [5f21227](https://github.com/minesoil/Argus_Vac_Main_Code/commit/5f21227bbb774616f9b9c31fdd5df31f4fa74f4f) passed 364 Python tests, the browser control check and ESP32 and Mega host checks. The comparison reused the existing V2 traces and ran 48 new V2.1 trials. No robot was connected.

Use Python 3.12 with NumPy and OpenCV. Run `python robot_control/check_offline.py` from the code repository root with Node.js and g++ available. From `robot_control/argus_avoidance`, give each benchmark a new output directory.

```sh
python -m argus_avoidance.robustness_v2 v2-reference --delay-aware --workers 7
python -m argus_avoidance.robustness_v2 v21-candidate --policy coverage --delay-aware --workers 7
```

Compare by room, seed and stress profile. Each policy uses three layouts, two starting poses per layout, two seeds and four profiles. All 48 pairs use the same initial scans. These layouts were used during earlier evaluations. They are regression cases, not independent evidence of generalization.

The independent scorer samples the simulated poses every 40 ms. It counts unique reachable cells under a 16 cm strip and counts repeat entries separately. Its rotating strip can touch new cells during a pivot. That differs deliberately from planner memory. Neither measure establishes debris pickup or physical safety. Drift can shift the estimated grid away from the actual path.
