# Argus camera-to-floor diagnostic

Motor power stays disconnected. Print [the landscape A4 reference](Argus-Floor-A4.pdf)
at actual size, not fit-to-page. Use thin, flat paper on the same floor as the
wheels. Verify the 100 mm bar and measure the checkerboard itself edge to edge
(nominal 216 × 162 mm; do not include white margins). Place NEAR EDGE closest
to Argus, square with the axle. Show all 8 × 6 squares and white borders in
the native 640 × 480 image. Avoid curled edges, shadows and glare.

From the package root in a checkout with OpenCV and the existing camera
service, substitute the measured dimensions in this example:

    python -B -m argus_avoidance.v33.floor_calibration --width-mm 216 --height-mm 162

Five fresh views must agree. 18 corners fit the perspective transform,
17 check it. Output is a candidate map printed to stdout; nothing is installed.
A board fit is not a floor accuracy test. Recalibrate if the camera mount,
resolution, crop or chassis pitch changes. The timestamp is local to this boot.

FloorMap.mm takes full-frame points inside the internal corner rectangle only.
floor_shift maps individual matched features in that patch from two full images
(positive right and away from near edge), not the average pixel shift from
camera_motion. Its millimetres describe image features on a flat surface, not
wheel travel. Do not use on objects above the floor. A separate measured test
of translations and rotations is required; do not infer braking or stillness.

Regenerate with python tools/print_floor_target.py Argus-Floor-A4.pdf (ReportLab).
