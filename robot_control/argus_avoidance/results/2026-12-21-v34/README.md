# Argus V3.4 · More floor covered in five minutes

21 December 2026 · Offline navigation experiment · [Prior plan](../2026-12-19-v31/README.md)

**Use V3.4 for the next short simulation study.** It covered 25.40% of the reference floor, up 3.37 percentage points from V3.1. It won 36 of 48 matched trials. The gain was 2.70 points in the 44 pairs where both reached the time limit. The advantage reversed in a continuous hour in Alcove A, where V3.4 finished 1.56 points behind V3.1.

## What changed

Both candidates use V3.1's wall registration. **V3.4** (`v34`) uses the original V3 planner and heading scores, making a new route suggestion at each stationary assessment. **V3.4 rank** (`v34rank`) keeps the V3.1 route tracker, including its braking checks, but removes its extra heading preferences. This isolates the effect of ranking. The full change gained 2.11 points over the ranking change alone.

No default or live controller changed. The simulated 38 cm chassis, 16 cm scoring strip, clearance limits, pivot reserve, stop deadlines and delay model stayed fixed. Simulated true position is available only to the plant, scoring and replay. Each position error uses a single initial alignment.

## Five-minute results

[All 192 standard runs](standard/trials.csv) · Six layouts, two seeds (41 and 73), four conditions (normal, wheel slip, delay, and both). Early stops count in every average. A timer finish means the time budget expired and the controller stopped. It does not certify complete cleaning.

| Method | Coverage | Timers | Repeat entries | Peak error | Peak yaw error | Min. sampled gap | Runs with contact |
| --- | ---: | ---: | ---: | ---: | ---: | ---: | ---: |
| V3 | 24.08% | 47/48 | 44.96% | 38.95 cm | 8.93° | 5.89 cm | 0 |
| V3.1 | 22.03% | 45/48 | 46.78% | 3.56 cm | 1.24° | 6.18 cm | 0 |
| V3.4 | 25.40% | 46/48 | 41.26% | 2.79 cm | 1.23° | 5.89 cm | 0 |
| V3.4 rank | 23.29% | 46/48 | 45.61% | 5.57 cm | 1.32° | 5.96 cm | 0 |

The recommendation required higher coverage than V3.1, at least 45 timer finishes, peak position error within 5 cm and heading error within 2°, and zero sampled contacts. V3.4 passed all five checks. V3.4 rank exceeded the 5 cm limit in Office A with seed 41 under slip (5.57 cm). The longer-term targets of 40% in five minutes and 70% in an hour remain open.

### Why did the tracking method lose ground?

V3.1 logged 69 arrivals and 409 abandoned routes. Of those, **372** occurred when the suggested forward movement conflicted with the route's bend or endpoint check. Another 33 routes became invalid and four stalled. The ranking-only variant logged 55 arrivals, 405 abandoned routes and 366 forward vetoes. The counts describe where routes were dropped. They do not prove that overriding the brakes would be safe. V3 and V3.4 have no persistent waypoint counters, so their fields are blank.

### Slip and delay together

Each entry shows the time limit or the early stop time, followed by coverage. All four examples appear in the video.

| Layout and seed | V3.1 | V3.4 | V3.4 rank |
| --- | ---: | ---: | ---: |
| Galley A, 41 | 88.8 s · 9.49% | 119.2 s · 13.77% | Timer · 23.06% |
| Galley A, 73 | 71.2 s · 6.74% | Timer · 27.45% | Timer · 21.66% |
| Galley B, 73 | 219 s · 17.24% | Timer · 29.70% | Timer · 28.00% |
| Office A, 41 | Timer · 13.15% | 228 s · 18.87% | Timer · 13.90% |

V3.4 reached the timer in both seed 73 Galley runs. Galley A seed 41 still ended after five successive turn requests without enough forward progress. In Office A seed 41, V3.4 requested four consecutive half-turns before the progress deadline. V3.1 reached the timer there. The rank variant's two failures were Galley A seed 73 under slip alone and delay alone.

## Additional layouts and continuous hour

[Elbow, pocket, split](new/trials.csv) · [Zigzag and pillars](extra/trials.csv) · [Hour](hour/trials.csv) · [Minutes](hour/minutes.csv)

| Method | First 6 | Other 4 | All 10 | Timers | Hour coverage | Hour peak error |
| --- | ---: | ---: | ---: | ---: | ---: | ---: |
| V3 | 30.84% | 24.02% | 28.11% | 10/10 | 54.04% | 51.57 cm |
| V3.1 | 29.84% | 22.69% | 26.98% | 10/10 | 52.99% | 1.55 cm |
| V3.4 | 31.66% | 24.10% | 28.64% | 10/10 | 51.42% | 1.24 cm |
| V3.4 rank | 32.47% | 22.84% | 28.62% | 10/10 | 52.60% | 1.44 cm |

![Coverage sampled once per minute](hour/traversal.svg)

Each additional layout used seed 97 under normal and combined conditions. In the normal pocket, V3.4 covered 33.67% with a peak position error of 0.79 cm. V3.1 reached 27.63% with 0.94 cm error. Across all 236 runs, there were no sampled contacts.

The separate one-hour run used Alcove A, seed 41, normal conditions. At five minutes V3.4 led 34.17% to 28.43%. At fifteen it trailed 37.72% to 47.68%. It turned 361 times versus 302 for V3.1. The final 51.42% of the fixed reachable reference corresponds to 37.72% of all open floor. No outer 15 cm wall-band cells were covered by the 16 cm strip in that run. [Strip measurements](hour/widths.csv)

**Next experiment.** On separate development layouts, compare alternative exits after a failed turn and measure time since the last new strip. Keep the progress deadline and clearance requirements. Recheck the two early stops and the 5–15 minute slowdown before considering a new default.

## Verification and replay

The independent reviewer checked the policy split, stop behavior, route counters and video scoring. The final PC run passed 494 Python tests, with two POSIX file-mode tests skipped on Windows. Both browser checks and the firmware host checks passed. The camera recovery test now supplies a simulated timestamp on Windows. Physical sensor code was unchanged.

The MP4 compares V3.1 and V3.4 at 20× for the five short examples and 90× for the continuous hour. Each stopped panel stays at its last measured pose. The estimated map on the right belongs to V3.4. Shading and percentages use the same reference cells.

## Reproduction

Run from `robot_control/argus_avoidance` in a fresh output directory. The four simulator policies, measured paths, planned routes and video use synthetic data only. No robot connection, deployment or powered validation was part of this work.

```bash
d=.state/v34-study
python -B ../check_offline.py
for p in v3 v31 v34 v34rank; do
  python -B -m argus_avoidance.robustness_v2 "$d/$p" --policy "$p" --delay-aware --workers 4
done
python -B -m argus_avoidance.v3.compare "$d/standard-data" --count 48 --v3 "$d/v3" --v31 "$d/v31" --v34 "$d/v34" --v34rank "$d/v34rank"
for suite in new-rooms extra hour; do
  case "$suite" in new-rooms) n=6 ;; extra) n=4 ;; hour) n=1 ;; esac
  python -B -m argus_avoidance.v3.experiments "$suite" "$d/$suite" --policies v3 v31 v34 v34rank
  python -B -m argus_avoidance.v3.compare "$d/$suite-data" --count "$n" --v3 "$d/$suite" --v31 "$d/$suite" --v34 "$d/$suite" --v34rank "$d/$suite"
done
python -B -m argus_avoidance.v3.replay "$d" --study --after v34 --scores "$d/standard-data/trials.csv" --output "$d/Argus-V3.4.mp4"
```
