# Parked C1 corridor experiment — no motion authorization

Use only with drive power physically disconnected, a stationary robot and no
controller clients. The operator must maintain isolation throughout. This tool
reads only the existing manual33 HTTPS GET /points; it cannot check ownership,
wheel state, braking, Mega health or independent motion. No second C1 reader.
Do not start the old bridge. Stop on USB loss, C1 protection or unexpected motion.

From the Pi manual33 working directory, run python3 with the path to
tools/check-front33. Use the existing private/server.crt. Measure perpendicular
distances in mm from the C1 axis to the outermost left, right and front edges
including wheels. Verify profile front_deg matches chassis forward.

On a level open floor, keep a tall flat carton intersecting the scan plane
25 cm beyond the nose when used. Follow prompts: empty, centred, overlapping
each side by 10 cm, outside each side by 10 cm, empty. Leave the robot fixed.
60 advancing samples per scene. Abort on a contrary decision, transport or
freshness error, sequence reset, front change or more than three unknowns.

BLOCKED means at least one sampled point inside the measured width from
the scanner to 40 cm past the nose. CLEAR means no such return and all 36
forward 5-degree sectors sampled. Missing sectors without a hit are UNKNOWN.
The 40 cm depth is a test fixture, not measured stopping distance. Discrete
rays can miss hazards between beams, below the plane or behind occlusions.
This is a standalone geometry experiment, not a V3.5 planner result or guard.
