# Parked route advisory · 24 December 2026

The Orange Pi ran this diagnostic in memory, using its existing manual33
controller's HTTPS GET /points, without a motor client or new service.
Keep drive power physically disconnected. The tool is not a motion guard.
Run with the manual33 working directory and Python environment, supplying
tools/parked-advisory33 on standard input. Profile assumptions: sensor 80 mm
ahead of axle, centred, 7.5° heading; V2 provisional envelope, 40 mm margin,
400 mm look-ahead, no independent braking or wheel motion measurements.

With the original nearby obstacle, all 50 initial right-angle geometry checks
were blocked. After space was cleared, 48 complete scans remained blocked and
two were incomplete. In a spot check the forward sweep had 82 mm to spare
but the pivot reserve was short by 11 mm. No thresholds were reduced.

## Matched comparison in the second scene

The tool tests magnitudes in 15°, 30°, 45°, 90° order and takes the first
feasible choice. It checks the swept turn, exit path and pivot reserve.
It rescores the same complete scans at 90° only for comparison.

- 50 live samples over 12.32 seconds; 49 complete. All 49 complete scans
  had no right-angle option but admitted left 15° before timing and match checks.
- Final advisory: 43 left 15°, 7 holds (2 reference initialization, 2 reverse
  fit failures, 2 late, 1 incomplete). Consecutive samples are not independent runs.
- Separate sensitivity probe: on 12 further samples, subtracting 16° from
  configured yaw in memory changed all 12 choices from left 15° to forward.
  Adding 16° kept left 15°. This is not a calibration estimate or correction.

All probes exited. Existing controller reported stopped, both targets zero.
No arm or drive requests. No room images or raw point clouds saved here.
Before motion: square reference and lateral targets, measured body bounds,
independent motion feedback and supervised stop qualification. The actual
controller remains manual-only. Do not wire advisory labels to the wheels.
