# Camera movement study — image space only

Run python -B -m argus_avoidance.v33.camera_motion on the Pi using the existing
camera service with drive power disconnected. No raw images are written.
The program samples the lower third of 640×480 images for six seconds. It
checks forward/backward optical flow and fits a robust affine transform.
Displacement is at the crop centre: positive x right, positive y down.
Velocity uses capture timestamps. Missing estimates do not imply stillness.

24 December in-memory run: 218 tracked, 25 inconsistent, two late, one lost,
one clustered, three initial references and 12 duplicate polls in 6.01 s.
Accepted estimates: median 117 inliers; 0.038 px median shift; 26.3 ms median
age, 40.8 ms 95th percentile. Frame-pair gaps do not measure availability
through rejected intervals. Processing thresholds are experimental.

The lower third is not a verified floor mask. Moving objects, repeated
patterns, rotation, blur and camera vibration can deceive the fit. No
metric scale, chassis direction or proof of standstill. Next: calibrate
against measured ground-plane landmarks and test separate known translations
and rotations. No control integration.
