# V3.2 LiDAR study · 20 December 2026

This is a capture and offline matching experiment. The live wall gate, clearance envelope, watchdog settings, pilot, phone routes and drive permissions are unchanged. No Pi service or board was updated.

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

## Limits and next decision

All 432 offline Python tests passed, along with browser, ESP32 host and Mega host checks. In-memory Pi replay reproduced the workstation match counts for previews A and B, averaging 11.39 and 10.66 ms per sweep respectively for the 72-sector analysis. These are short offline averages, not worst-case real-time guarantees.

The experimental matcher fits points to nearby surface segments with robust weights in both directions. It rejects poor overlap, weakly constrained geometry, some rotational repetitions, large residuals, inconsistent inverse fits and motion outside a 10 cm / 6° search window. No poses are integrated. Tests cover repeated objects with shifted sampling, circular geometry, sparse arcs and unrelated scenes. Other symmetries and moving objects can still give convincing false fits.

Before using relative registration in a pilot, measure real displacements independently in a motor-off fixture, compare the same sweeps at both resolutions, characterize false accepts, and measure dense processing time on the Pi. Keep control disabled until separate supervised validation. Earlier operator reports of successful powered Stop on the legacy controller are retained. The new host checks also reject delayed commands after Stop and a simulated link reset, and after assisted-manual guard expiry and refresh. They do not verify flashed builds or braking.
