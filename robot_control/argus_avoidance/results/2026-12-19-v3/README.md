# V3 alpha · Local mapping and coverage guidance

**19 December 2026 · Simulation only.** Keep V3 experimental. It improved the five-minute average and reached more timers. Coverage fell on the additional layouts as a group and over a continuous hour. The largest observed position error exceeded the width of the robot.

[48 pairs](paired.csv) · [Additional layouts](new-rooms.csv) · [Position error](drift.csv) · [Brush widths](widths.csv) · [Minute readings](duration.csv) · [Hour widths](hour-widths.csv) · [V2.2](../2026-12-19-v22/README.md)

## Open in VS Code

Open the **repository root** on the V3 branch. Use the VS Code Python and Python Debugger extensions. Select a Python 3.12 environment containing NumPy and OpenCV. To prepare a fresh environment, use **Python: Create Environment**, select Venv and install the dependencies in its activated terminal.

```sh
python -m pip install -r robot_control/argus_avoidance/requirements-v3.txt
```

- Press F5 with **Argus V3 doorway (offline)** selected for a 30-second simulated run. The JSON result appears in the terminal.
- Under **Tasks → Run Task**, choose **Argus offline - Compare V2.2 and V3**. Use a fresh folder such as `.state/v3-demo` under `robot_control/argus_avoidance`. This runs one simulated minute per version.
- Choose **Measure brush widths** and **Render comparison** with that same folder. The outputs include `widths.csv`, `drift.csv` and `comparison.mp4`. Rendering needs FFmpeg with libx264 on PATH. Use a new folder for each run to preserve earlier traces.
- **All checks** additionally needs Node.js and g++. The tasks use the selected Python interpreter. None start a robot service.

## How the navigation works

1. [Mapping](../../argus_avoidance/v3/mapping.py) starts in a local frame. Wheel increments predict movement. Scan alignment searches one 5 cm cell per axis and up to 2° per update. Rays update a 401 × 401 grid. Only translated motion with accepted scans marks the separate planner swath. The first scan establishes the frame.
2. [Planning](../../argus_avoidance/v3/planner.py) proposes edge targets and alternating lanes split around obstacles. A four-neighbour search connects observed free cells. If less than one metre of new strip area accumulated over the last minute, the planner prioritizes dense missed patches. It used return guidance in 26 of 48 runs. A suggestion can still be vetoed.
3. [Heading selection](../../argus_avoidance/v3/pilot.py) ranks directions by new floor, edge opportunity, turn cost, recent attempts and alignment with that route. Guidance is reconsidered at stationary assessments. V3 does not continuously steer along a lane, track a wall at a fixed offset or declare the room finished.
4. [Simulation](../../argus_avoidance/closed_loop_v2.py) keeps the live clearance veto, pivot reserve, turn history and bounded retries. Candidate turns and active turns use their checked angles. Inactive directions during motion cannot start a turn. Missing scans or fit below 45% withhold guidance and feed the existing hold and fault path. No reverse escape or motor interface was added.

## Five-minute trials

Six layouts × two seeds (41 and 73) × four profiles (nominal, slip, lag and combined). We compared to saved V2.2 runs at `09e5297` with delay compensation on both sides. Room geometry, seed, stress and the initial sweep matched for every pair. These are development comparisons. The same layouts were used during iteration.

| Metric | V2.2 | V3 alpha |
| --- | ---: | ---: |
| Timer reached | 45/48 | 47/48 |
| Mean reference traversal | 22.44% | 24.08% |
| Mean where both reached the timer (44 pairs) | 23.35% | 24.33% |
| Mean repeat entries | 44.35% | 44.96% |
| Mean distance | 24.38 m | 26.07 m |
| Smallest sampled chassis gap | 5.44 cm | 5.89 cm |
| Galley mean | 20.91% | 23.92% |
| Office mean | 20.66% | 21.16% |
| Alcove mean | 25.77% | 27.17% |

V3 gained in 33 pairs. Galley A, seed 73 with combined stress, rose from 7.52% to 21.85%. Galley B, seed 41 with lag, fell from 33.17% to 24.14%. **Galley B, seed 73 with lag** exhausted recovery at 183.4 s after a half-turn, repeated holds and very little translation. Keep this case as a regression test. No sampled contacts occurred. A timer finish includes braking and does not indicate completion.

Three additional layouts used seed 97 with nominal and combined conditions. Both versions reached all six timers. V3 won three pairs, with mean traversal falling from 31.65% to 30.84%. The nominal elbow fell by 9.41 points. The combined U-shaped pocket gained 6.23 points.

## One hour in Alcove A

![Alcove A coverage after each simulated minute](duration.svg)

Seed 41, nominal. The continuous run differs from a five-minute trial because braking happens at the end of the hour. V3 led at 5 minutes (32.52% vs 25.35%) and trailed at 30 minutes (46.31% vs 51.98%) and 60 minutes (54.04% vs 55.90%). Repeats reached 90.46% in V3. The 40% five-minute and 70% one-hour reference goals remain open.

## Brush reach and wall gaps

The independent [replay scorer](../../argus_avoidance/v3/metrics.py) reconstructs 25 Hz poses from queued commands, validates the logged poses and checks the original 16 cm cell counts. Width comparisons replay the same paths. The 5 cm grid, reference mask and 38 cm chassis width stay fixed. The reference approximates where a 16 cm strip can reach, using a 19 cm disk for the axle. All-floor percentages include open cells close to obstacles.

| Ideal strip | V2.2 reference mean | V3 reference mean | V3 all-floor mean | V3 hour reference | V3 hour all floor |
| --- | ---: | ---: | ---: | ---: | ---: |
| 16 cm | 22.44% | 24.08% | 17.28% | 54.04% | 39.64% |
| 38 cm | 40.70% | 44.03% | 31.54% | 78.91% | 57.88% |
| 44 cm | 45.30% | 49.05% | 35.14% | 85.91% | 63.02% |

At 44 cm V3 reached a mean 0.17% of the 15 cm band beside any solid and **0% beside outer walls** across the 48 trials. The proposed brushes extend 3 cm per side in this idealized model. Actual reach, pickup and clearance are unmeasured. Changing the planner width also changes lane spacing, a separate experiment.

## Why this stays offline

After aligning only the first pose, the largest position errors were 39 cm in the 48 runs, 92 cm in the nominal pocket and 52 cm in the hour. All three peaks had 100% scan fit. Fit measures how many endpoints lie within two cells of the estimated obstacles. Drift can move both the map and the estimated robot. The next experiment should reject ambiguous alignments and compare against independent position measurements, then rerun the pocket and delayed galley before changing edge clearances.

## Reproduce from robot_control/argus_avoidance

```sh
python -B ../check_offline.py
python -B -m argus_avoidance.robustness_v2 .state/v22 --policy loops --delay-aware --workers 2
python -B -m argus_avoidance.robustness_v2 .state/v3 --policy v3 --delay-aware --workers 2
python -B -m argus_avoidance.v3.metrics .state/v22
python -B -m argus_avoidance.v3.metrics .state/v3
python -B -m argus_avoidance.v3.experiments new-rooms .state/new
python -B -m argus_avoidance.v3.experiments hour .state/hour
python -B -m argus_avoidance.v3.metrics .state/hour
python -B -m argus_avoidance.v3.replay .state/hour --speed 90
```

Pair robustness summaries by room, seed and stress. For the additional layouts use the same metrics and replay commands with `.state/new` and playback speed 20. Use `experiments demo .state/wide --width-cm 44` with the same module prefix to change planner width. The headline score still uses the 16 cm strip. Generated traces stay local.
