# V2.2 · Loop recovery in simulation

[Five-minute comparisons](paired-v22.mp4) · [Continuous replay](duration-v22.mp4) · [Trial data](loops.csv) · [Minute readings](duration.csv) · [V2.1 reference](../2026-12-19-v21/README.md)

**Keep this policy experimental.** More runs reached the timer. Average traversal improved by 0.40 percentage points, while repeat entries increased. In the 37 pairs where both versions reached the timer, mean traversal fell from 24.29% to 23.98%. The proposed 40% milestone for five minutes remains open.

## What changed

- The [new policy](../../argus_avoidance/loops_v22.py) counts a return to a cell only after 25 cm of estimated travel since it was last crossed. It lowers the rank of paths through repeatedly visited floor. Stationary scans and pivoting add no planner visits.
- The planner remembers the last eight selected turn targets at a pivot site. Each attempt costs 0.9 in the ranking within 22.5° of that target. Moving 12 cm from the anchor clears that history. A penalized direction can still be the only permitted exit.
- The controller reserves another 3.5 cm of travel for pivot space, capped at the existing checked horizon. The 18-second progress deadline, blocked-route retry limit and live clearance checks remain in force.

These are offline heuristics. Wheel estimates can drift. The scorer uses simulated poses independently and counts unique reachable cells touched by a rotating 16 cm reference strip. The planner has no access to the room map or the scorer.

## Five-minute comparison

Both versions used delay compensation. We paired 48 new runs with 48 saved V2.1 traces by room, start, seed and disturbance profile. The initial scans matched in every pair. The same layouts were used in prior testing, so results do not establish performance in unfamiliar rooms.

| Measure | V2.1 | V2.2 |
| --- | ---: | ---: |
| Mean traversal | 22.05% | 22.44% |
| Mean repeat entries | 42.18% | 44.35% |
| Timer finishes | 40/48 | 45/48 |
| Incomplete runs | 8 | 3 |
| Minimum sampled gap | 4.82 cm | 5.44 cm |
| Sampled contacts | 0 | 0 |

| Layout | V2.1 traversal | V2.2 traversal | Timer finishes, V2.1 → V2.2 |
| --- | ---: | ---: | ---: |
| Alcove | 26.38% | 25.77% | 16 → 16 |
| Galley | 18.70% | 20.91% | 10 → 14 |
| Office | 21.06% | 20.66% | 14 → 15 |

V2.2 covered more floor in 23 of 48 cases. It recovered all eight earlier incomplete cases but lost three other finishes. Galley A with seed 41 and motor lag exhausted four blocked-route checks. Galley A with seed 73 and combined disturbances stopped after repeated turns. Office B with seed 41 and motor lag also ended early.

The 20× replay shows alcove A (41, nominal), then two runs from galley A (73). Under slip, traversal rose from 8.67% to 16.85%. With both slip and lag it fell from 28.79% to 7.52%. Each panel freezes when that trial ends.

## Does a longer run help?

![Elapsed minutes against floor traversal](duration.svg)

Alcove A, seed 41, nominal conditions, no restart. These are snapshots from two continuous one-hour simulations, not five separate timed trials.

| Elapsed time | V2.1 | V2.2 |
| --- | ---: | ---: |
| 5 min | 25.80% | 25.35% |
| 15 min | 44.25% | 40.46% |
| 30 min | 52.24% | 51.98% |
| 45 min | 54.38% | 53.44% |
| 60 min | 54.78% | 55.90% |

V2.2 added 26.63 percentage points from minute 5 to 30, then only 3.92 points over the final half-hour. It travelled 365.88 m and 89.59% of cell entries were repeats. Neither version reached the proposed 70% goal. Both stopped on the timer with no sampled contact. More time helped here, but this single pair cannot predict eventual completion in other rooms.

## Reproduce

The [tested revision](https://github.com/minesoil/Argus_Vac_Main_Code/commit/5c9033dcbe6e487fd86976ac490df5ce315c42d3) passed 372 Python tests, the browser control check and ESP32 and Mega host checks. Run `python robot_control/check_offline.py` from the code repository root. For the benchmark, use fresh output directories from `robot_control/argus_avoidance` with Python 3.12, NumPy and OpenCV.

```sh
python -m argus_avoidance.robustness_v2 reference --policy coverage --delay-aware --workers 6
python -m argus_avoidance.robustness_v2 candidate --policy loops --delay-aware --workers 6
```

For the duration comparison use the same directory and run this Python snippet in a fresh interpreter. It records the independent scorer at one-minute intervals. No observation is passed to navigation.

```python
from argus_avoidance import closed_loop_v2 as sim
from argus_avoidance.heldout_v2 import CASES

class MinuteObserver(sim.Scorer):
    steps = -1

    def update(self, pose):
        gap = super().update(pose)
        self.steps += 1
        if self.steps % 1500 == 0:  # Initial pose, then every 60 s at 25 Hz
            print(self.steps // 1500, self.report()['coverage_pct'])
        return gap

sim.Scorer = MinuteObserver
for policy in ('coverage', 'loops'):
    print(policy)
    trial = sim.run(CASES['alcove-a'], seconds=3600, seed=41,
                    policy=policy, delay_aware=True)
    print(trial['result'])
```

No firmware or robot deployment changed. A timer finish says nothing about pickup or physical stopping distance. The next experiment should give the planner explicit targets in missed regions and check localization drift against independent measurements.
