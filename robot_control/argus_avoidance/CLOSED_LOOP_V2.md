# V2 closed-loop baseline — offline only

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
