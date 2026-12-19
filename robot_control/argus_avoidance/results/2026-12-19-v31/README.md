# V3.1 navigation experiment

**19 December 2026 · Keep this policy in simulation.** Wall registration improved the estimated pose. V3.1 still spent too much time crossing the same floor and abandoned most of its routes. Leave the physical controller and the simulator defaults unchanged.

[Previous V3 alpha](../2026-12-19-v3/README.md) · [V2.2](../2026-12-19-v22/README.md) · [Regression tests](../../tests/test_v31.py)

## What changed

- [Registration](../../argus_avoidance/v3/registration.py) estimates a common orientation from straight runs of four returns. It models the nearest of five simulated rays in each bin, then compares signed wall distances against fixed line coordinates. After initialization, the search spans ±4° about predicted heading and ±8.5 cm in translation. Comparable separated offsets or a missing axis withhold registration. Rejected scans cannot update occupancy. The simulator withholds their guidance and uses the existing HOLD and fault deadlines. The V3.1 confidence field is a binary gate.
- [Tracking](../../argus_avoidance/v3/tracking.py) keeps an ordered path between decisions. It trims lane ends by 20 cm and favors wall-parallel strips near obstacles. It checks the next ten cells and requests a stationary reassessment for large bearing errors or an approaching endpoint. Only estimated axle proximity within 8 cm counts as arrival. This is discrete stop-and-turn guidance. It cannot regulate a continuous side gap.
- After low estimated growth, four-connected reachable patches of at least 12 cells compete by area and distance. A target with over nine seconds of stalled progress is dropped. Abandoned destinations and nearby cells are excluded from new targets for 45 seconds. The planner still uses estimated coverage, which can differ from scored traversal.
- The [simulator](../../argus_avoidance/closed_loop_v2.py) enables the policy only with `--policy v31`. A pause can withhold motion, including the adapter’s forward fallback. It cannot grant clearance, reset the mission or authorize reverse. Existing turn checks, stopping horizon, delay budget and pivot reserve still apply. No physical entry point changed.

## Matched trials

Six standard layouts × two seeds × four profiles. The [trial table](standard/trials.csv) includes contact flags, elapsed time, repeat entries, position and heading errors, and waypoint outcomes. The [strip table](standard/widths.csv) uses the same paths. All averages include early stops unless stated otherwise.

| Five-minute metric | V2.2 | V3 | V3.1 |
| --- | ---: | ---: | ---: |
| Reference traversal | 22.44% | 24.08% | 22.03% |
| Timer reached | 45/48 | 47/48 | 45/48 |
| Repeat entries | 44.35% | 44.96% | 46.78% |
| Mean distance | 24.38 m | 26.07 m | 25.32 m |
| Smallest sampled gap | 5.44 cm | 5.89 cm | 6.18 cm |
| Runs with sampled contact | 0 | 0 | 0 |
| Peak position error | — | 38.95 cm | 3.56 cm |
| Peak heading error | — | 8.93° | 1.24° |

V3.1 gained traversal in 16 of 48 pairs against V3. Where both reached the timer (44 pairs), the mean fell from 24.50% to 22.83%. Office A, seed 73, gained 7.78 points under nominal conditions and lost 13.40 under lag. Across the 48 trials, V3.1 recorded **69 arrivals and 409 abandoned routes**. Ten runs recorded no arrivals. These counts exclude routes still active at shutdown.

| Galley case | V3 | V3.1 |
| --- | --- | --- |
| B, 73, lag | Incomplete at 183.4 s, 13.61% | Timer at 300.4 s, 19.59% |
| A, 41, combined | Timer, 24.11% | Incomplete at 88.8 s, 9.49% |
| A, 73, combined | Timer, 21.85% | Incomplete at 71.2 s, 6.74% |
| B, 73, combined | Timer, 18.65% | Incomplete at 219.0 s, 17.24% |

All three early exits were bounded recovery stops. No ambiguous registration was logged in the scored V3.1 trials. Separate injected occlusion and conflicting-offset tests exercise rejection. A binary pass cannot establish absolute accuracy, especially in repetitive or non-orthogonal rooms.

## Additional rooms and long runs

The [elbow, pocket and split](new/trials.csv) averaged 31.65%, 30.84% and 29.84% for V2.2, V3 and V3.1. All six V3.1 trials reached the timer. In the nominal pocket, peak error fell from 92.23 to 0.94 cm and from 20.45° to 0.50°. Traversal barely changed, from 27.70% to 27.63%. In four additional [zigzag and pillar trials](extra/trials.csv), V3.1 finished all four and trailed V3 in each, averaging 22.69% against 24.02%. [Six-run widths](new/widths.csv) · [Four-run widths](extra/widths.csv)

![Alcove A minute-by-minute reference traversal](hour/traversal.svg)

[Continuous hour](hour/trials.csv) · [Minute readings](hour/minutes.csv) · [Width checkpoints](hour/widths.csv)

Alcove A, seed 41, nominal. V3.1 reached 28.43% after five minutes, 51.62% at 30 minutes and 52.99% at 60 minutes. V3 rose from 46.31% to 54.04% in the second half. V3.1 recorded seven arrivals and 123 abandoned routes, with 90.54% repeat entries. Its peak position error fell from V3’s 51.57 cm to 1.55 cm and peak heading error from 12.48° to 1.00°. One long run cannot establish reliability.

## Ideal cleaning strips

| Width | Standard V2.2 | Standard V3 | Standard V3.1 | Hour V2.2 | Hour V3 | Hour V3.1 | Hour V3.1 all floor |
| --- | ---: | ---: | ---: | ---: | ---: | ---: | ---: |
| 16 cm | 22.44% | 24.08% | 22.03% | 55.90% | 54.04% | 52.99% | 38.87% |
| 38 cm | 40.70% | 44.03% | 40.10% | 80.71% | 78.91% | 77.97% | 57.19% |
| 44 cm | 45.30% | 49.05% | 44.77% | 87.43% | 85.91% | 84.63% | 62.08% |

The planner used 16 cm throughout. The [scorer](../../argus_avoidance/v3/metrics.py) reconstructs 25 Hz travel and checks recorded poses, covered cells and passes. Each ideal strip uses the same fixed reference mask and unchanged 38 cm chassis. The all-floor denominator also includes inaccessible open cells. At 44 cm, V3.1 reached a mean 0.16% of the 15 cm band beside any solid and **0% of the outer wall band** in standard trials. Real brush reach, pickup, chassis gaps and braking remain unmeasured.

## Verification and next decision

401 Python tests passed, plus the browser checks and ESP32 and Mega host checks. The independent reviews led to an occlusion test, a stationary veto before conflicting forward motion, correct cancellation at startup and removal of abandoned waypoints from diagnostics. The tests also cover delayed Stop, persistent HOLD, unreachable patches and actual estimated arrival. No robot was connected.

The next experiment should isolate registration from planning by pairing the new estimator with the V3 heading selector. Log why each route is abandoned, then compare turn execution and forward vetoes in all three combined-stress failures. Keep clearance limits fixed. The 40% five-minute and 70% hour goals remain open.

## Reproduce

Open the code repository root in VS Code. Use Python 3.12 with [NumPy and OpenCV](../../requirements-v3.txt), FFmpeg with libx264 for rendering, and Node.js and g++ for all checks. F5 runs **Argus V3.1 doorway (offline)**. Choose **Compare V3 and V3.1**, **Measure brush widths** and **Render V3 and V3.1** using one new folder such as `.state/v31-demo`.

Run from `robot_control/argus_avoidance` with fresh output folders. The three standard policies can also be run separately.

```sh
python -B ../check_offline.py
for p in loops v3 v31; do python -B -m argus_avoidance.robustness_v2 ".state/$p" --policy "$p" --delay-aware --workers 4; done
python -B -m argus_avoidance.v3.compare .state/standard-data --count 48 --loops .state/loops --v3 .state/v3 --v31 .state/v31
python -B -m argus_avoidance.v3.experiments new-rooms .state/new --policies loops v3 v31
python -B -m argus_avoidance.v3.experiments hour .state/hour --policies loops v3 v31
python -B -m argus_avoidance.v3.experiments extra .state/extra --policies v3 v31
python -B -m argus_avoidance.v3.compare .state/new-data --count 6 --loops .state/new --v3 .state/new --v31 .state/new
python -B -m argus_avoidance.v3.compare .state/hour-data --count 1 --loops .state/hour --v3 .state/hour --v31 .state/hour
python -B -m argus_avoidance.v3.compare .state/extra-data --count 4 --v3 .state/extra --v31 .state/extra
python -B -m argus_avoidance.v3.replay .state/hour --before v3 --after v31 --speed 90
python -B -m argus_avoidance.v3.replay .state/new --before v3 --after v31 --speed 20
```

The standard comparison reuses saved V2.2 and V3 synthetic traces from the V3 study and runs V3.1 afresh. The [comparison tool](../../argus_avoidance/v3/compare.py) verifies matching room geometry, envelope, initial scan, stress, seed and reference cell count before scoring. Simulator truth is used only for plant simulation, evaluation and visualization. A single alignment at the initial pose defines position and wrapped heading error. V2.2 lacks the comparable local-map estimate. A TIMEOUT includes braking and says nothing about whether the floor was cleaned.
