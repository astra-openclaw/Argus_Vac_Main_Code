# V3.3 straight run — parked qualification only

Run from the manual33 root using the project Python environment with
python -B -m argus_avoidance.v33.parked_run. Keep motor power disconnected.
Uses only HTTPS GET /points on the Pi. No connection to a physical motor,
serial endpoint or joystick. No change to the live service or calibration.

One explicit invocation, three adjacent unanimous straight recommendations,
10/10 simulated targets only, 500 ms nonrenewable run cap, 2 s overall
deadline, 300 ms maximum scan age including transfer and processing.
The watchdog checks expiry every 10 ms; this is not a hard real-time guarantee.
A blocked path, missing input, sequence gap, readiness loss or cancellation
ends the run. Repeated polls do not renew it. No automatic retries.

24 Dec 2026: Pi in-memory trial with live sensor input, five simulated
forward updates, time_limit at sequence 45772. Separate test with a
synthetic 250 mm hit added to a copy of scan 45873 stopped immediately
after one virtual drive update. Profile checksum unchanged. Earlier
transport timeout on the second sweep led to TLS warm-up and client
QUICKACK, not a longer deadline.

The readiness event is bench-only, not a physical interlock. Heading,
coverage of low obstacles and drops, stopping under load, and actual motion
feedback are unqualified. Do not substitute the Mega for SimMotor.

## Supervised physical qualification (power isolated)

Separate local runner: v33/qualify_straight.py. Not a powered mode. No web
endpoint. A supervisor must verify motor supply physically disconnected,
wheels clear, controllers closed, manual and legacy services inactive and
no USB owners. Explicit start per trial. No automatic retry. Keep a hard
external process timeout. Use the manual33 directory and the verified
profile. The controller owns both devices only during the trial.

The qualification adapter permits one arm and maps the expected 10/10
intent to 0/0. A second check rejects nonzero frames at the Mega boundary.
A pass needs at least two acknowledged zero drive requests, the 500 ms
timeout, verified stopped identity and successful USB close. Acknowledgements
do not establish motor pin state, braking, heading or powered readiness.

24 Dec: first trial stopped at sensor readiness; second trial with the
C1's three-second startup budget confirmed stopped identity, then sweep 2
failed missing_bins before arm. Zero drive frames. USB ownership released,
profile unchanged. No complete hardware qualification. Leave manual control
stopped on failure until deliberate recovery. Next: inspect missing bins and
require a bounded disarmed period of consecutive complete sweeps before trial;
never ignore missing data during the run.
