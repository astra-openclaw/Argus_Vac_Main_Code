# Parked heading replay

From the argus_avoidance package directory, run the following on the workstation:

    python -B -m argus_avoidance.heading_replay < /path/to/private.jsonl

Each line must contain a JSON object with packet (one raw Direct /points
response including sequence, age_ms, front and points) and elapsed_ms (the
measured request time). Start a new process for a new recording. Keep classroom
data out of Git. This tool has no network, calibration or motor interface.

The dashboard plots raw clockwise angles (0° at top). Its visual centre is
not proof that the axle is perpendicular to the zero ray. The replay compares
0°, the +7.5° profile, and the tentative −5.74° estimate using one set of
nearest returns. The conservative column covers −7.53° through +8.50° plus
each sector's own half-width. This stress interval is not a calibration bound.

A sensitive flag means a classification changed. Even unanimous single-angle
results cannot override the continuous check. Every record reports hold and
drive_enabled=false. The geometry comparison is for straight travel only;
it does not verify braking, drift, heading, motion, terrain or timing on the Pi.

## Decision stability

Use stable_candidate for the filtered diagnostic, not the raw conservative
label. Three adjacent C1 sequence numbers must give the same positive route
under the full interval and all three individual headings. agreement_count
saturates at 3. A different valid route or a gap starts at 1; a veto,
invalid observation or disagreement drops to 0 immediately. A repeated
or decreasing sequence or changed profile ends the recording. Sparse
polling may therefore yield no stable candidate. This is not a timer,
a live watchdog, or permission to move: silence supplies no new result.
