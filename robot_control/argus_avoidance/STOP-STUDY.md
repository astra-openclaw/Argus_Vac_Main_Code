# Stopping study — offline only

Run python -B -m argus_avoidance.v33.stop_study from the package root.
The controller has no physical output. Its virtual clock requires explicit ticks;
it cannot qualify a real watchdog. The older zero-only adapter is unchanged.
The model uses the V2 speed ramp and 200/400 ms queue delays with 20 ms ticks,
not a measured conversion from PWM or step rate. A separate simulated observer
reports cumulative travel, velocity, yaw, pending commands and stop identity.

The simulated preflight refuses a missing envelope or a predicted stop at or
beyond 40 mm. Prediction includes two sample periods, specified delay and
constant-deceleration braking. 40 mm is a study budget, not validated clearance.
All six runs below *assume* 0.60 m/s² braking, 0.16 m/s and no added delay at
preflight. Actual simulated values vary to expose wrong assumptions.

Added delay | 0.60 m/s² | 0.35 m/s²
---|---:|---:
0 ms | 22.96 mm | 38.18 mm
200 ms | 54.96 mm | 65.30 mm
400 ms | 77.60 mm | 78.60 mm

Travel starts at the sample before Stop and includes motion after a fault.
A successful settled result needs sustained prior motion, new stop acknowledgement,
queue drained, independent velocity and distance agreement, and a quiet interval.
A known 200 ms lag is refused before the run. No hardware braking data has
been collected. Feedback and cutoff flags are synthetic; physical sensor
interfaces and a validated, independent stop chain remain unqualified.
