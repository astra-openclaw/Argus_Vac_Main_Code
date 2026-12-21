"""Audit a private V3.2 capture with V3.3. No live controller or serial access."""
import argparse
from collections import Counter
import json
import math
from pathlib import Path

from ..v3.shadow import Measurement, unpack
from ..v3.stationary_capture import FORMAT
from .navigation import Navigation


def replay(data, observations=None, reference_mm=None, coverage=None):
    rows = data["rows"]
    if data.get("format") != FORMAT or not rows or len(rows) != data["samples"]:
        raise ValueError("Expected a complete stopped capture")
    if observations is not None and len(observations) != len(rows):
        raise ValueError("One independent observation per recorded row is required")
    nav = Navigation(data["pose"])
    accepted, last, first_issue, gaps, reasons = 0, None, None, Counter(), Counter()
    for i, item in enumerate(rows):
        sweep = unpack(item.get("sweep"))
        if sweep is not None:
            gaps.update(j for j,r in enumerate(sweep.ranges) if not math.isfinite(r))
        if nav.state in ("FAULT_STOP", "CANCELLED"):
            continue
        measurement = None
        if observations is not None:
            record = observations[i]
            if sweep is None or record["sequence"] != sweep.sequence:
                raise ValueError("Observation sequence differs from recording")
            measurement = Measurement(record["metres"], record["radians"], record["stopped"])
        result = nav.tick(item["now"], sweep, measurement=measurement,
                          cancel=item.get("cancel", False), error=item.get("error"))
        reasons[result["reason"]] += 1
        if result["accepted"]:
            accepted += 1
            last = i+1
        elif first_issue is None:
            first_issue = dict(row=i+1, reason=result["reason"])
    end = None
    if last == len(rows) and nav.state == "ASSESS":
        end = [round(nav.pose[0]*1000, 2), round(nav.pose[1]*1000, 2),
               round(math.degrees(nav.pose[2]), 2)]
    if coverage:
        # An audit artifact only. A new localization frame cannot import these cells.
        import numpy as np
        from ..v3.mapping import CELL
        with Path(coverage).open("xb") as output:
            np.savez_compressed(output, verified=nav.grid.covered, cell_metres=CELL)
    return dict(state=nav.state, drive_enabled=False, accepted=accepted, recorded=len(rows),
                last_accepted_row=last, first_issue=first_issue, reasons=dict(reasons),
                missing_by_sector=dict(gaps), verified_cells=result["covered_cells"],
                endpoint_mm_left_mm_ccw_deg=end,
                forward_error_mm=None if end is None or reference_mm is None
                else round(end[0]-reference_mm, 2))


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("capture", type=Path)
    parser.add_argument("--observations", type=Path)
    parser.add_argument("--reference-mm", type=float)
    parser.add_argument("--coverage", type=Path)
    args = parser.parse_args()
    observations = json.loads(args.observations.read_text()) if args.observations else None
    report = replay(json.loads(args.capture.read_text()), observations, args.reference_mm, args.coverage)
    print(json.dumps(report, allow_nan=False, indent=2))
    return 0 if report["state"] == "ASSESS" else 2


if __name__ == "__main__":
    raise SystemExit(main())
