# V3.5 corner recovery | 23 December 2026

Offline candidate only. Select with `--policy v35`. The default is unchanged. Repeated turns without progress trigger a bounded escape attempt. The planner temporarily avoids returning to the same failed site. Estimated motion guides recovery. Simulator truth measures results.

| Standard benchmark | V3.4 | V3.5 | Goal for V3.5 |
|---|---:|---:|---:|
| Prolonged spins | 20 | 2 | ≤5 |
| Seconds in prolonged spins | 240.2 | 32.8 | Reduce |
| Reached time limit | 46/48 | 47/48 | 48/48 |
| Mean coverage | 25.40% | 23.20% | ≥25.40% |
| Peak position error | 2.79 cm | 3.33 cm | ≤5 cm |
| Sampled contacts | 0 | 0 | 0 |
| Separate Alcove A hour coverage | 51.42% | 49.75% | ≥53% |
| Longest confinement in that hour | 1211.4 s | 80.0 s | <60 s |

A prolonged spin starts at reorientation and ends at 12 cm net displacement or shutdown. It requires at least three turns and eight seconds. Confinement means continuous time in any 75 cm square. Reaching the time limit measures endurance, not complete cleaning.

Galley A and Office A with seed 41 and combined disturbances now reach the timer. Galley B with seed 73 and combined disturbances stops incomplete at 286.6 s after a 15.6 s spin. Office B with seed 73 and slip recovers from a 17.2 s spin. Investigate the Galley B exit and lost coverage before considering promotion.

The tables include 48 standard pairs, one continuous hour pair, ten additional room pairs and three matched corner restarts. Saved V3.4 traces were rescored alongside V3.5. No contacts were sampled across the 124 traces. This is simulation evidence only.

## Reproduction

From robot_control/argus_avoidance with separate old, root and out directories, run the following in Bash. Keep raw traces outside the repository.

```bash
old=$(mktemp -d)
root=$(mktemp -d)
out=$(mktemp -d)
for policy in v34 v35; do
  folder="$old"
  if [ "$policy" = v35 ]; then folder="$root"; fi
  python -B -m argus_avoidance.robustness_v2 "$folder/$policy" --policy "$policy" --delay-aware --workers 4
  for group in hour new-rooms extra; do
    python -B -m argus_avoidance.v3.experiments "$group" "$folder/$group" --policies "$policy"
  done
done
python -B -m argus_avoidance.v3.corner_study "$old" "$root/approaches"
python -B -m argus_avoidance.v3.compare "$out/v35" --count 48 --v34 "$old/v34" --v35 "$root/v35"
python -B -m argus_avoidance.v3.compare "$out/hour" --count 1 --v34 "$old/hour" --v35 "$root/hour"
python -B -m argus_avoidance.v3.corner_video "$old" "$root" "$out"
```
