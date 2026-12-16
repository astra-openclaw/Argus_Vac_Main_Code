"""Preview one left wall and right exit through the existing indoor runner."""
import argparse
import json
import math
from pathlib import Path
import signal
import time


def settings(profile, drive=False):
    """Validate on both sides of a phone start, including after a file change."""
    if not isinstance(profile, dict):
        raise ValueError("Invalid corner profile")
    if (profile.get("corner_demo") is not True or profile.get("indoor") is not True
            or profile.get("commissioned") is not False or profile.get("continuous") is not False):
        raise ValueError("Corner demo requires a bounded indoor trial")
    for key, expected in (("radius", .23), ("sensor_x", .08), ("sensor_y", 0.),
                          ("front_deg", 7.5), ("tire_span_m", .37), ("target_gap_m", .045)):
        if type(profile.get(key)) not in (int, float) or profile[key] != expected:
            raise ValueError("Unexpected corner geometry: " + key)
    seconds = profile.get("seconds")
    if type(seconds) not in (int, float) or not math.isfinite(seconds) or not 0 < seconds <= 90:
        raise ValueError("Corner trial must be between 0 and 90 seconds")
    if drive and not all(profile.get(key) is True for key in (
            "trial_enabled", "geometry_verified", "indoor_trial_verified",
            "indoor_pivot_verified", "corner_clearance_verified")):
        raise ValueError("Close-wall trial is not enabled and verified")
    return seconds, (profile["front_deg"], profile["sensor_x"], profile["sensor_y"])


def main(argv=None):
    from .c1_bridge import BridgeC1Reader
    from .corner import CornerRoom
    from .indoor_run import run
    from .roam import RoamClient

    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--profile", required=True, type=Path)
    parser.add_argument("--drive", action="store_true")
    parser.add_argument("--expected-epoch", type=int)
    args = parser.parse_args(argv)
    try:
        seconds, pose = settings(json.loads(args.profile.read_text()), drive=args.drive)
    except (OSError, ValueError) as error:
        parser.error(str(error))
    if args.drive and (args.expected_epoch is None or not 0 <= args.expected_epoch <= 0xffffffff):
        parser.error("A fresh phone request is required")
    cancelled = [False]
    for sig in (signal.SIGINT, signal.SIGTERM):
        signal.signal(sig, lambda *_: cancelled.__setitem__(0, True))
    folder = Path(".state/corner") / str(time.time_ns())
    client = RoamClient("http://127.0.0.1:8766", timeout=.25) if args.drive else None
    return run(BridgeC1Reader(), CornerRoom(), seconds if client else min(seconds, 8.),
               pose, folder, client, args.expected_epoch, cancelled=lambda: cancelled[0])


if __name__ == "__main__":
    raise SystemExit(main())
