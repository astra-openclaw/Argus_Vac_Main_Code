# V2 closed-loop baseline — offline only

[December 19 half-turn fix and rerun](results/2026-12-19/README.md) · The original results below are preserved for comparison.

From robot_control/argus_avoidance with NumPy and OpenCV installed:

    python -m argus_avoidance.closed_loop_v2 doorway --seed 1 --output doorway-1.json

Repeat for lounge, doorway and dining with seeds 1, 2 and 3. Each JSON trace contains body pose (metres, radians), 72 clockwise ranges, state and nearest body gap. Render from the directory with the three seed-1 files using the optional replay script (Pillow, Lato and ffmpeg on Linux):

    python /path/to/robot_control/argus_avoidance/render_trials_v2.py

Simulation assumptions, not a drive profile: 5 Hz control, instantaneous scan with 100 ms nominal age, 360 rays, 5 mm Gaussian range noise before binning, static solids. The simulated plant delays requests by one tick, ramps velocity, and introduces yaw drift. The controller gets idealized progress, turn and standstill feedback, not the room layout. At a decision it tests forward and two quarter-turn candidates; remaining angle decreases during a turn. This is not an adaptive angle search.

A separate scorer checks body clearance every 40 ms and counts a 16 cm traversal strip on a 5 cm grid. Approximate reachable area uses a disk model. The grid is never fed back to navigation. Contacts between samples, low objects, moving obstacles, scan distortion and real actuator faults are not ruled out.

Baseline means, 300 s plus stop confirmation, identical starts and three noise seeds:

Room | Traversal | Repeat entries
---|---:|---:
Lounge | 21.32% | 64.60%
Doorway | 23.77% | 53.39%
Dining | 30.96% | 29.66%

All nine ended by timer with no sampled contact. None met 70%. The 0.16 m/s speed and strip width permit only 7.68 m² of straight-line traversal in five minutes even without pauses or overlap. Report time, area, speed and width together. Physical calibration still required.

## Recent-path experiments (opt-in)

Add --policy memory, --policy adaptive or --policy wide to the command above.
Memory integrates synthetic travel and turn increments (not the world position
or simulated yaw drift). Its last 900 travel samples expire after at most 90 s.
When forward is unavailable, recent track overlap penalizes a heading.
Adaptive also scores clearance, range and turn cost at 45, 65, 90, 115, 140
and 165 degrees per side; wide adds 25 and 180. The same scan gate independently
rejects inadmissible preferences. No clearance thresholds changed.

Three matched seeds per layout, arithmetic means including incomplete runs:

Policy | Lounge % | Doorway % | Dining % | Overall % | Repeat % | Incomplete
---|---:|---:|---:|---:|---:|---:
Baseline | 21.32 | 23.77 | 30.96 | 25.35 | 49.22 | 0/9
Memory | 21.96 | 31.00 | 26.55 | 26.50 | 40.84 | 4/9
Adaptive | 36.03 | 26.38 | 33.39 | 31.93 | 36.19 | 2/9
Wide | 38.82 | 26.38 | 27.42 | 30.88 | 33.00 | 2/9

No sampled contacts. Adaptive stopped in doorway seed 1 and lounge seed 2;
wide stopped in doorway seed 1 and dining seed 3. Early endings also reduce
opportunities for repeats. These development layouts are not a held-out test.
Keep baseline as default. Investigate approach clearance for a subsequent pivot
before changing any recovery behavior. Do not relax the current gate.

## Predictive pivot reserve (opt-in)

Use --policy predictive with --seed 1 through 6 per room. The adaptive policy
now has an optional additional forward veto. Reserve the disk traced by the
furthest body corner plus margin at every axle position up to 11.53 cm ahead:
0.16 m/s times two 0.2 s periods (next decision and queued command), plus
v²/(2a) at 0.6 m/s² and a synthetic 3 cm allowance. Midpoint spacing is at
most 1 cm; subtract half the spacing from the measured sector distance.
This assumes straight travel and static sectors. It neither guarantees an
exit after rotation nor models real braking. Existing clearance checks apply.

Seeds 1–3: all nine reached the timer, including doorway 1 and lounge 2.
Mean coverage 32.97% vs adaptive 31.93%; repeat entries 35.96% vs 36.19%.
Lounge 36.27%, doorway 34.52%, dining 28.11% (adaptive dining: 33.39%).
Seeds 4–6: seven of nine reached the timer. Lounge 5 and dining 5 ended
INCOMPLETE after repeated turns without translation at 252.6 and 270.6 s.
No sampled contacts in 18 predictive trials. These are new noise sequences
in the same layouts, not new environments. Keep opt-in. Next test: penalize
repeated headings when turns yield no translation, retaining the deadline.

## Oscillation recovery (offline, opt-in)

Run --policy recovery with each room and seeds 1–6 (paired predictive)
and 7–9 (additional noise). Store up to eight departure headings at a local
odometry anchor. Penalize returns within 22.5 degrees and consider 25 and
180 degree probes on subsequent turns. Clear on 12 cm estimated net displacement,
not rotation. No changes to clearance, braking reserve or timing limits.

Paired runs: predictive 16/18 reached timeout, recovery 18/18. Mean traversal
31.69% to 32.77%, repeat entries 35.79% to 36.83%, including incomplete runs.
Lounge 35.70 to 36.37%, doorway 33.69 to 33.06%, dining 25.69 to 28.89%.
Both previous seed 5 failures now time out normally; paths diverge before
the previous stalls, so this does not demonstrate escape from the exact poses.
Seeds 7–9: 9/9 reached timeout, mean traversal 34.21%. Zero sampled contacts
across all 27 recovery runs. New noise is not new geometry. Test unseen
layouts and less ideal motion feedback before considering promotion.

## Generalization benchmark: frozen recovery policy from 3bcfb91

Run python -m argus_avoidance.robustness_v2 NEW_DIRECTORY --workers 8.
See robustness_v2_results.csv. Three independently designed layouts (galley,
office, alcove), two starts each, seeds 41 and 73, four paired conditions.
Initial scans matched within each group. No tuning. These layouts are now
regression cases, not unseen test material for subsequent development.

- Nominal: 200 ms command delay, 0.6 m/s² and 4 rad/s² ramps.
- Slip + feedback: 80–92% forward traction, 90% turn response, 0.06 rad/m
  drift; odometry reports 103% of pre-slip travel and 104% of requested
  wheel rotation after ramping. Translation and heading feedback are biased.
- Lag: 400 ms command delay, 0.35 m/s² and 2.5 rad/s² ramps.
- Combined: both perturbations. Timer, pivot reserve, braking assumptions
  and all safety thresholds unchanged. Standstill still assumes exact wheel
  speeds and now requires an empty motion queue. Discarded the first batch
  after detecting pending turns at termination; repeated all 48.

Condition | Reached timer | Mean coverage | Re-entry | Mean elapsed s
---|---:|---:|---:|---:
Nominal | 10/12 | 22.16% | 40.52% | 271.80
Slip + feedback | 9/12 | 21.88% | 36.97% | 267.53
Lag | 3/12 | 10.93% | 35.66% | 143.08
Combined | 7/12 | 16.06% | 32.22% | 211.60

All results include incomplete runs. 29/48 reached timer; 19 INCOMPLETE.
No sampled contacts; smallest gap 5.04 cm. In 18 incomplete runs the last
18 seconds included at least four entries to REORIENT. This is a symptom,
not proof of one root cause. Prioritize measuring command response and turn
overshoot. No claim of hardware readiness or real-world safety.

## Delay-aware candidate (offline, opt-in)

The checked-in Mega sketch uses setSpeed/runSpeed plus its own 4500
microsteps/s² ramp at nominal 10 ms ticks. Run check_offline.py from the
parent directory for the simulated clock check (speed stub, not step timing).
At 35% the rate reaches 1225 in 280 ms; sign reversal takes 550 ms.
A drive zero ramps down; S requests zero immediately. ESP32 steady-state
output cadence is 100 ms. None of these is a physical stop measurement.

Run python -m argus_avoidance.robustness_v2 NEW_DIRECTORY --delay-aware.
Same profiles, seeds, starts and limits. Observe first wheel movement after
a rest request, conservatively starting with two queued ticks. Assume the
benchmark's fixed lag-to-deceleration relationship; update predicted angular
travel and enlarge the forward reserve for lag. This is not a calibrated
hardware model. No simulator dynamics were retuned to match the Mega sketch.

48 matched trials: timer 29 to 36; incomplete 19 to 12. Nominal 10 to 10,
slip 9 to 9, lag 3 to 8, combined 7 to 9 (12 per condition). Mean traversal
17.76% to 21.24%; repeats 36.34% to 38.53%. No sampled contact, smallest
gap 5.66 cm. Regression: office-b seed 73 combined now incomplete.
Confirm installed firmware and measure command receipt, step timing and
actual motion separately before attributing lag or changing acceleration.
