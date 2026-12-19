# December 19 · Half-turn regression and matched rerun

Tested [d680b18](https://github.com/minesoil/Argus_Vac_Main_Code/commit/d680b183e1d520194dc6310be6ee060d9c2a1dfa) on Windows with Python 3.12. The original tables and CSVs in [the baseline report](../../CLOSED_LOOP_V2.md) describe [ec037b7](https://github.com/minesoil/Argus_Vac_Main_Code/commit/ec037b7ab29447b69405a9c916d37d366a8ac843).

Before angular motion starts, subtracting the estimated heading from the target can turn a valid half-turn into 180.00000000000003°. The simulator now rounds only overshoots within 1e-10° of 180° for an active turn. The input and clearance checks still reject unsupported angles. Both directions failed the new delayed-turn test on the original simulator and passed after the fix.

From the repository root, run `python robot_control/check_offline.py`. For the paired rerun, start in `robot_control/argus_avoidance` and supply two unused output directories.

```sh
python -m argus_avoidance.robustness_v2 rerun-recovery --workers 7
python -m argus_avoidance.robustness_v2 rerun-delay --workers 7 --delay-aware
```

Each command writes 48 traces and a summary. Match rows by room, seed and stress condition. Compare each run with the same policy at the earlier revision. Different systems can produce different trajectories, so confirm any change on the same machine before assigning a cause.

## Results

[Recovery CSV](recovery.csv) · [Delay-aware CSV](delay-aware.csv)

| Run | Timer finishes | Mean traversal | Repeat entries |
| --- | ---: | ---: | ---: |
| Dec 18 recovery | 29/48 | 17.76% | 36.34% |
| Dec 19 recovery | 27/48 | 17.48% | 36.52% |
| Dec 18 delay-aware | 36/48 | 21.24% | 38.53% |
| Dec 19 delay-aware | 35/48 | 20.65% | 38.45% |

All 48 pairs had identical initial scans. With delay compensation, nine cases reached the timer that otherwise ended early, and one changed in the opposite direction. Neither policy recorded contact at the sampled positions. The smallest sampled gaps were 5.04 cm for recovery and 5.66 cm for delay-aware. These values cannot establish physical stopping distance.

| Condition | Recovery finishes | Delay-aware finishes |
| --- | ---: | ---: |
| Nominal | 10/12 | 10/12 |
| Slip | 9/12 | 9/12 |
| Lag | 3/12 | 8/12 |
| Combined | 5/12 | 8/12 |

### Why the totals changed

The original simulator was replayed on the same computer for the rows that differed from the published CSVs. Two timer finishes changed to incomplete runs after the fix, both with combined slip and lag.

| Case | First changed decision | Result |
| --- | --- | --- |
| Galley A, seed 41, recovery | At 212.4 s a right turn continued instead of entering a false hold. | Repeated turns without sufficient forward progress. Stopped at 225.4 s. |
| Galley B, seed 41, delay-aware | At 52.6 s a left turn continued instead of entering a false hold. | Insufficient progress before the deadline. Stopped at 67.8 s. |

The other lost recovery finish was office B, seed 73, combined. On this computer the original and corrected recovery traces were identical and ended incomplete at 270.8 s. The delay-aware run ended incomplete at 259.6 s. The December 18 recovery finish could not be reproduced. The original and corrected recovery traces also matched each other in alcove A, seed 73, combined, despite different metrics in the published CSV. The reason for those discrepancies is unknown.

Five other runs changed trajectory while retaining their outcome. Both policies first diverged at 113 s for galley B (seed 41, slip) and 52.8 s for office B (seed 41, slip). Office A (seed 73, combined, recovery) also changed at 148.4 s without changing the outcome. Each first divergence replaced a geometry hold with a valid turn.
