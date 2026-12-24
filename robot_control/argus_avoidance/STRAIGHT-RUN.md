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
