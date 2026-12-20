# V3.2 LiDAR study · 20 December 2026

This is a capture and offline matching experiment. The live wall gate, clearance envelope, watchdog settings, pilot, phone routes and drive permissions are unchanged. No Pi service or board was updated.

## Marked travel replay

The original private 300-sweep recording contains one null at sweep 48, sector 67. Reproduce from the package root with a local recording path.

```bash
python -m argus_avoidance.v3.travel32 move03.json
python -m argus_avoidance.v3.travel32 --study-gap --study-fit move03.json
```

Strict replay stopped after 47 accepted scans. Gap handling alone accepted 48 before losing registration. The offline gap option omits one null ray per recording and excludes the edge across it in both directions. It never fills in clearance. The experimental fit uses 25 mm keyframes, damped fine corrections and up to 25 iterations. Both options are rejected during live capture. An interrupted capture now saves previously checked rows under a separate format that tracking rejects.

Together the options accepted 293/300 with three reference changes. The endpoint was 110.85 mm forward, 21.72 mm left and −0.65° against a nominal straight 150 mm move. The front range shortened about 150 mm. A single range cannot measure lateral position or yaw. This recording informed tuning and is unsuitable as independent validation.

On sweeps 65–300 alone, strict replay accepted 209 on the Pi but lost registration after 26 accepted on the workstation. The experimental workstation run accepted 227/236 with a 2.7 mm endpoint offset. Investigate the first differing match on both platforms and test fresh measured moves before considering control.

### Cross-platform follow-up

Both hosts read identical stationary input. Nearly equal distances to adjacent segments can select different surface normals. The revised matcher breaks squared-distance ties within 1e-12 m² by segment order. The experimental fit prefers smaller absolute line residual before segment order. Neither method groups points across an inlier threshold. Sparse and dense searches use the same ranking and retain the chosen segment's measured distance.

With identical updated modules loaded in memory, Pi and Windows both accepted 227/236 on strict stationary replay and returned −2.26 mm forward, −1.50 mm left and 0.09°. Both experimental movement replays accepted 287/300 and returned 113.00 mm forward, 23.04 mm left and −0.87°. Compared with the earlier experimental result, six fewer fits passed and the reported lateral displacement grew. The forward estimate remains 37 mm short. These are tuning results on one recording. No installation or drive test occurred.

## Independent motor-off travel follow-up (move04 and move05)

These two 300-sweep recordings followed move03 tuning. The operator confirmed that motor power was off before move04. The physical distances below are operator estimates. Both strict replays returned LOST and suppressed the endpoint. move04 failed with `incomplete` at sweep 2. move05 failed with `registration` after 66 accepted sweeps.

| Recording | Reported movement | Strict accepted / recorded | Missing readings | Strict endpoint |
|---|---|---:|---:|---|
| move04 | About 15 cm manual travel | 1/300 | 57 | Unavailable |
| move05 | About 20 cm lift-and-place with shades closed | 66/300 | 2 | Unavailable |

### Missing sectors and range changes

All 57 missing move04 readings were in sector 67, which also contained the single missing reading in move03. The counts within the three planned timing windows were 27/50, 10/15 and 20/235. Actual movement timing was unverified. Comparing medians of the first and last 40 sweeps, sectors 1–3 shortened from 103.96 to 88.98 cm, 103.99 to 92.19 cm and 110.87 to 90.01 cm, respectively. The decreases were 14.98, 11.80 and 20.86 cm.

For move05 the operator estimated the window at 10–20° front-right and reported closing the shades. The chassis was lifted and placed in approximately two stages (15 cm followed by 5 cm). Both missing readings occurred in sector 67, at sweeps 86 and 90 (one-based). The table compares median ranges over the first and last 40 sweeps.

| Sector index | Final minus initial (cm) |
|---:|---:|
| 0 | −15.95 |
| 1 | −18.91 |
| 2 | −17.73 |
| 3 | −18.35 |
| 4 | −17.52 |
| 36 | +8.10 |
| 37 | −5.51 |
| 38 | −12.01 |
| 39 | −11.77 |
| 40 | −20.29 |

Median front-sector shortening was 17.73 cm. The rear-sector changes did not consistently support forward displacement. Five-second median ranges transitioned around 15–20 seconds and then remained near 86.7–87.1 cm at the front and 104.7–105.0 cm at rear sector 38 through 60 seconds. The source of the rear return is unidentified. The range changes describe observed scene geometry and may include changes in the surroundings or heading. The two trial conditions differed in movement method and other uncontrolled factors, so the reduced missing-reading count cannot establish a benefit from closing the shades.

### Separate exploratory move05 endpoint fit

An offline symmetric nearest-segment comparison used median values of the 72 sectors. It limited adjacent edges to 20 cm and minimized the robust distance loss d²/(d² + g²) with g = 2, 4 and 8 cm. Initialization was 18 cm forward, −2 cm lateral and 3° in scan coordinates. It compared zero-based sweep slices 0:40 with 260:300 and 30:55 with 120:145. The exploratory fit suggested approximately 18.6 cm forward and 3° of rotation. The fitted side line over sectors 48–64 changed by 3.24°.

This calculation used two stationary aggregate views after capture. It is conditioned on the selected windows and initial pose, so it cannot validate continuous tracking, measure the actual path or replace independently measured ground truth. Neither recording returned a strict endpoint. Both exceed the one-gap budget of the offline gap study. Further independent measured offsets, repeated stationary controls and investigation of sector 67 gaps and ESP32 link stability are required before evaluating a control integration. These recordings do not establish powered readiness.

See the [next-session handoff](https://github.com/minesoil/Argus.vac-manual/blob/docs/v31-shadow/robot_control/navigation-v31/HANDOFF-V32.md) and [full method and fit table](https://github.com/minesoil/Argus.vac-manual/blob/docs/v31-shadow/robot_control/progress/2026-12-20-v32.md).

## What the reader retains

The C1 reader decodes a clockwise angle, distance and quality for each node. It counts all decoded nodes, including invalid returns. For navigation it retains the nearest valid distance per 5° sector. Quality zero and distances outside 0.05–12 m are discarded. A sector with no valid measurement remains unknown. The phone also quantizes distance in 5 cm steps. The Pi bridge supplies the 72 minima before phone quantization.

The new capture had 496–516 nodes per revolution (median 510). The sweep sequence and completion timestamps imply 10.023 revolutions per second. The [C1 specification](https://www.slamtec.com/en/c1/spec) lists 5 kHz sampling, 10 Hz typical rotation and 0.72° angular resolution. The observed count and timing are consistent with ordinary scanning. Neither the valid point count nor the exact angles can be recovered from 72 minima.

For subsequent integration, the existing serial owner can opt into `C1Reader(..., keep_returns=True)`. Its immutable `detail` snapshot contains the original sweep and valid (degrees, metres, quality) triples for that revolution. It clears on fault or shutdown. The optional in-process recorder uses `capture(..., detailed=True)` with that same owner. Replay verifies that the detail reproduces every original minimum. No raw HTTP route was added. The currently installed bridge has no such detail stream. Do not run a second serial reader.

## Reproduce

Run from `robot_control/argus_avoidance`. Keep household data private under the ignored `.state` directory. The default recording uses the existing loopback bridge. On the Pi it requires a copy containing the new module, a stopped controller, drive power off and the profile path appropriate to that copy. It checks zero wheel commands and unchanged controller ownership during capture. It cannot sense the physical power switch.

```sh
python -B -m argus_avoidance.v3.stationary_capture .state/v32/new.json --profile ../avoidance/.state/roam.json --samples 40
```

On the workstation use the two VS Code offline study tasks or run the following. Use a private capture path of your own. The old shadow JSONL format is also accepted.

```sh
python -B -m argus_avoidance.v3.scan_study --replay .state/v32/furnished.json
python -B -m argus_avoidance.v3.scan_study --synthetic
python -B -m unittest discover -s tests -p "test_scan_study.py"
```

The recorder samples at approximately 5 Hz. Replay compares wall evidence on each sweep independently of the pilot. A missing wall fit does not terminate the diagnostic. A stream fault stops comparisons and returns exit 2. The report counts missing bins throughout the file, including the unprocessed tail. A completed study never grants motion.

## Real stationary replays

| Recording | Complete | Two-axis wall fit | Relative to first | Consecutive | Peak offset from first | Peak yaw from first |
|---|---:|---:|---:|---:|---:|---:|
| New capture | 40/40 | 0/40 | 39/39 | 38/39 | 1.74 mm | 0.059° |
| Earlier preview A | 41/41 | 41/41 | 40/40 | 39/40 | 1.20 mm | 0.107° |
| Earlier preview B | 41/41 | 41/41 | 40/40 | 40/40 | 1.23 mm | 0.116° |

These are three recordings, not necessarily three distinct rooms. The new capture had a median wall score of 16.10 but lacked a second usable axis throughout. The separate earlier low-score check in [V3.1](V31-SHADOW.md) failed at a different step. Two consecutive pairs failed convergence and yielded no estimate. Variation while stopped measures repeatability. It does not establish accuracy while driving, independent odometry, slip detection or the physical stopping distance.

## Paired synthetic movement

The experiment uses eight room layouts, seeds 37 and 97, 5 mm Gaussian ray noise, and four known local offsets per seed. The matcher sees only scans and the sensor pose. The 72-bin and 360-ray cases derive from identical simulated measurements. Errors include matched pairs only.

| Input | Matched | Median / max position error | Median / max heading error |
|---|---:|---:|---:|
| 72 sector minima | 63/64 | 1.672 / 3.189 mm | 0.035° / 0.247° |
| 360 synthetic one-degree rays | 64/64 | 0.753 / 1.656 mm | 0.021° / 0.076° |

One reverse fit failed to converge at 72 bins. The synthetic dense case is an experiment, not a measured C1 upgrade. No room coverage or safety gain follows from this small comparison alone.

## Nominal 0.72° comparison

Run `python -B -m argus_avoidance.v3.scan_study --synthetic-500` to repeat the same 64 poses at an ideal 500 equally spaced samples per turn. Sector minima are computed by angle because 500 is not evenly divisible by 72. Both arms use the same simulated returns. The values below describe the synthetic model only. Actual angles, missed returns, sensor noise, rolling distortion and Pi processing deadlines still require measurement.

| Input | Matched | Median / max position error | Median / max heading error |
|---|---:|---:|---:|
| 72 minima from 500 rays | 63/64 | 1.199 / 2.914 mm | 0.054° / 0.206° |
| 500 synthetic rays | 64/64 | 0.640 / 1.345 mm | 0.015° / 0.068° |

One sector fit did not converge. Median and maximum errors cover accepted pairs. This command changes no hardware settings.

For inputs of at least 180 points, the offline matcher limits candidate segments by bearing. A segment within the residual limit must have its midpoint within that limit plus half the segment length. A test checks the inlier mask, normals, residuals and squared distances against exhaustive search at all three gates, including angle wrap and the origin.

On the Pi, one synthetic lounge pair with a 50 mm forward shift took a median 150.0 ms per 500-ray match before this change and 23.9 ms afterward, versus 5.2 ms for 72 sectors in the latter test. Each timing used one warmup and five repeats of the same pair. This excludes acquisition, mapping and control. The 360- and 500-ray studies retained the same reported outcomes and errors. Only the diagnostic ran in memory. The installed bridge still publishes 72 minima.

## Measured offset study

Use two equal-length stationary recordings taken before and after one independently measured straight displacement. Keep the chassis heading, sensor pose and room unchanged. Record the signed forward distance between marks for the same chassis point. The example assumes a measured 50 mm forward shift.

```sh
python -B -m argus_avoidance.v3.offset_study .state/v32/before.json .state/v32/after.json --forward-mm 50
```

The estimator sees only geometry. The ruler value enters the error calculation afterward. The report compares the first scan with later scans at each stop, pairs observations by index across the two stops and counts rejected matches. Only forward error has an independent reference. Lateral and heading estimates help flag accidental turns or sideways motion. Twenty pairs from one placement change are still one physical trial. Mismatched sensor poses, overlapping sequences, bad sweeps and inconsistent detail streams invalidate the comparison. Detailed input requires the optional single-owner capture path on both sides.

As a zero-motion control, splitting the earlier 40-sweep stationary recording in half gave 19/20 matches and one convergence failure. The median forward estimate was −0.245 mm, spanning −1.329 to +1.117 mm. This does not validate physical travel.

The first motor-off forward displacement was reported as 150 mm. Two sets of 20 stationary scans bracketed the move. The reported shift exceeded the matcher's 100 mm window. All 20 pairwise fits rejected for low overlap. The median range in the forward sector shortened by 149.75 mm. This independent range observation does not establish an axle pose or the accuracy of the manual reference. The operator reported being in the rear/side field during handling. The recorder sampled the two endpoints only.

One subsequent sweep contained 992 nodes over 194 ms. The report flags node counts above 1.5 times each recording's median for review. It does not assume a cause or discard those samples. Removing that sweep from the forward range calculation changed the reduction to 149.625 mm. The comparison reports the forward sector separately and exits 2 if there are no matches. The reference never expands the search window.

For the next reported move of 50 mm, the new 20-sweep set was paired with the previous endpoint. All wheel commands remained disabled in the diagnostic. Of 20 pairs, 17 matched, two failed forward convergence and one failed reverse convergence. Accepted estimates ranged from 44.23 to 52.35 mm forward with median 48.20 mm. Median leftward displacement was 5.09 mm and heading change −1.03°. The front-sector range shortened by 50.38 mm. Removing the pair containing the 992-node sweep left 16/19 matched and 48.56 mm median forward. The reference distance was operator-reported and its precision is unknown. This is one motor-off translation, not odometry calibration.

## Individual C1 returns on the Pi

The operator authorized two brief maintenance windows with motor power reported off. The first diagnostic hit the staged two-second startup deadline. A separate bounded observer used the original reader and saw the first complete revolution after 2.19 s. This is consistent with a slow startup but does not establish a cause for prior freezes. No watchdog setting changed. During each pause only one reader owned the scanner. After each pause the original bridge was restored with the same controller identity, zero wheel commands, no pending Start and six advancing fresh sweeps.

The second window retained 20 consecutive startup revolutions locally. Run the quality report from the package directory on a private copy.

```sh
python -B -m argus_avoidance.v3.dense_audit .state/v32/dense-still-01.json
```

All 72 recorded minima per turn were reproduced from the individual returns, including unknowns. Of 8,796 decoded nodes, 7,228 had valid range and quality. Valid points per turn ranged from 273 to 472. Revolution times varied from 68 to 109 ms and median angular spacing per turn ranged from 0.656° to 1.016°. The widest gap was 5.17–7.38° and consistently centered 25.55–26.33° left of forward. Seven sweeps had an empty sector and the remaining thirteen failed the detailed matcher's missing-arc check. Exit 2 is expected and no dense pose was accepted. This brief startup recording cannot characterize steady-state performance or establish whether the gap comes from the room or the robot.

## Limits and next decision

### Motor-off tracking across reference changes

The travel study records the bridge at about 5 Hz and processes the recording after capture. It only reads the stopped controller. Replay the private file from the isolated preview directory with the following command.

```sh
../v3-test/.venv/bin/python -B -m argus_avoidance.v3.travel32 move01.json
```

Adding `--profile ../avoidance/.state/roam.json --samples 180` with a new filename records a fresh sequence before replay. A reference changes after 4 cm or 2.5° of accepted motion. Each local fit still has a 10 cm and 6° limit. The reference estimate must agree with the estimate through the previous accepted scan. Three consecutive failed comparisons end the track. A stream fault or an unconfirmed last observation suppresses the endpoint. Small errors can accumulate across reference changes. This study does not control the wheels.

The final accepted pose and the median of the last five accepted poses are separate fields. The median can lag during movement. For synthetic 25 cm straight travel the endpoint was 25.15 cm forward. A simulated 15° turn gave 14.93°. A combined 20 cm and 10° change gave 20.38 cm and 10.17°. Twelve targeted tests passed. A 180-sweep Pi recording had 177 accepted scans and no reference changes. Forward range varied by less than 5 mm. That recording cannot validate 15 cm travel.

### Rolling endpoint map

Run from the isolated preview with drive power off. Use a new private output filename for each run.

```sh
../v3-test/.venv/bin/python -B -m argus_avoidance.v3.live32 --profile ../avoidance/.state/roam.json --samples 100 --map endpoints.json
```

The map retains two seconds of observed endpoints in 5 cm cells in the initial axle frame. Each sweep contributes at most one vote per cell. The first sweep establishes the origin. Later poses must agree with the composition through the last accepted sweep within 12 mm and 0.75°. Rejections age the evidence without adding hits or advancing the reference. A missing or invalid live sweep still stops the preview. A historical hit cannot prove a current obstacle or authorize free space. Sector minima placed at sector centers can shift across cell boundaries. Cell counts are not counts of distinct objects.

The stationary Pi runs matched 39/39 and 95/99 comparisons. The longer run ended INCONCLUSIVE after four reverse fits failed. Its last ten accepted sweeps represented 92 cells, including 84 observed at least twice. Of those, 16 were absent from the last sweep. Peak result age was 265 ms. Both private map exports were verified and the controller reported stopped.

In a separate exploratory replay of the 20 warm revolutions, 72-sector alignment accepted 19 sweeps. Projecting their individual measured endpoints using those poses still left a gap between 23.25° and 28.46° left of forward. This analysis did not produce a dense pose. The earlier 50 mm manual displacement produced 17/20 usable pairs in separate two-view comparisons. The two-second window has not been tested under powered movement. The reference remains local to the first scan and does not support long routes.

### First live V3.2 stationary preview

With the drive supply off and the existing bridge online, run from a separate preview package on the Pi.

```sh
../v3-test/.venv/bin/python -B -m argus_avoidance.v3.live32 --profile ../avoidance/.state/roam.json --samples 100
```

The program checks the stopped controller and uses 72 sectors. Each result needs a match to both the first sweep and the preceding sweep. It discards pending results if controller ownership changes. Two early trials exceeded the 300 ms freshness limit. The revised sampler allows 50 ms for a newer observation when a valid input is already over 150 ms old. The final age limit remains 300 ms.

The Pi matched 37/39 comparisons in the first complete run and 97/99 in the longer trial. Two reverse fits in the longer run failed to converge. Peak accepted variation was 1.86 mm and 0.13°, and maximum result age was 244 ms. Both runs ended INCONCLUSIVE. Exit 2 indicates a fault or incomplete matching. Exit 0 is a stationary preview only. The command exits after the sample count. It has no motion output and makes no changes to startup services.

### After spin-up

During a separate approved pause the original reader observed the first complete sweep after 2.242 seconds. Recording began five seconds later. The bridge was restored with the same controller identity, stopped wheels and six fresh sweeps. All 20 revolutions had 72 populated sectors and 424–439 valid individual returns. The widest gap was 5.594–6.438° centered 25.67–26.30° left of forward. All 20 failed the detailed missing-arc check. A stationary object could account for the gap. To distinguish a room feature from a fixed obstruction on the robot, compare another orientation before attributing the gap to either.

All 432 offline Python tests passed, along with browser, ESP32 host and Mega host checks. In-memory Pi replay reproduced the workstation match counts for previews A and B, averaging 11.39 and 10.66 ms per sweep respectively for the 72-sector analysis. These are short offline averages, not worst-case real-time guarantees.

The experimental matcher fits points to nearby surface segments with robust weights in both directions. It rejects poor overlap, weakly constrained geometry, some rotational repetitions, large residuals, inconsistent inverse fits and motion outside a 10 cm / 6° search window. No poses are integrated. Tests cover repeated objects with shifted sampling, circular geometry, sparse arcs and unrelated scenes. Other symmetries and moving objects can still give convincing false fits.

Before using relative registration in a pilot, check whether the front-left gap persists after spin-up and at another orientation. Compare both resolutions on the same measured moves and characterize false accepts. Keep control disabled until separate supervised validation. Earlier operator reports of successful powered Stop on the legacy controller are retained. The new host checks also reject delayed commands after Stop and a simulated link reset, and after assisted-manual guard expiry and refresh. They do not verify flashed builds or braking.
