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

### Disarmed readiness before qualification

After the original stopped-identity check and C1 startup, wait at most
six seconds for three adjacent, fresh revolutions with camera and USB
available, at least 100 valid returns, and all 72 sectors populated.
Missing sectors are counted for diagnosis. A repeat never advances the
streak. A gap, stale data or an incomplete sweep breaks it; a reader
fault, sequence reversal or USB loss aborts. No arm or drive requests
during this wait. Complete does not mean clear.

The last readiness sequence is the handoff boundary. The trial has a new
replay and needs three new adjacent eligible sweeps. A gap across the
boundary aborts. No startup grace during the trial. No change to the
300 ms scan limit, 500 ms run cap, clearance tests or zero-output barrier.


### Startup timing evidence

A 15-second C1-only capture on 24 December recorded 1 complete sweep out
of 10 in the first three seconds and 120/120 in the following twelve.
The first three-sweep streak ended at 3.19 s. This explains why the previous
three-second readiness window can expire despite good steady-state data.
The six-second budget applies only while disarmed. It does not change the
three-second first-revolution watchdog, accept a missing sector, or allow a
failed run to retry. The bench observer does not establish motor readiness.

A separate six-second startup produced 0/11 complete sweeps in the first
three seconds and 29/30 afterward. Its first three-sweep streak ended at
3.31 s. Both observations used C1 only; the Mega was not opened.
