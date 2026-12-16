"""Bounded room exploration. Preview is the default and never opens a drive session."""
import argparse
from collections import Counter
import json
import math
from pathlib import Path
import signal
import time

from .c1_bridge import BridgeC1Reader
from .follow import ControlError
from .indoor import Lost
from .coverage_room import CoverageRoom
from .roam import RoamClient


def save_diagnostics(folder, samples, pose, reason, gap, preview):
    """Keep scans on the Pi for offline replay, including the last failed command."""
    incomplete = 0
    missing_bins = Counter()
    with (folder/"scans.jsonl").open("x") as output:
        for sample in samples:
            sweep = sample.pop("sweep")
            sample.update(sequence=sweep.sequence, started=sweep.started,
                          finished=sweep.finished, nodes=sweep.nodes,
                          ranges=[v if math.isfinite(v) else None for v in sweep.ranges])
            missing = [i for i, value in enumerate(sample["ranges"]) if value is None]
            if missing:
                incomplete += 1
                missing_bins.update(missing)
            print(json.dumps(sample, allow_nan=False), file=output)
    report = dict(preview=preview, sensor_pose=pose, reason=reason, gap=gap,
                  scans=len(samples), incomplete_sweeps=incomplete,
                  incomplete_percent=round(100 * incomplete / len(samples), 2) if samples else None,
                  missing_bin_counts=dict(missing_bins.most_common()),
                  last_sequence=samples[-1]["sequence"] if samples else None)
    (folder/"diagnostics.json").write_text(json.dumps(report, indent=2))


# A sweep may have one to MAX_PAUSE_MISSING unknown 5-degree bins and still
# pause (wheels at zero) instead of ending the run. Unknown bins are never
# mapped or treated as clear; the 1.5 s / 16-sweep limit still applies.
MAX_PAUSE_MISSING = 6

# The ESP32 drops an automatic session if no drive command is accepted for
# this long (DriveControl::TimeoutMs) and stops the wheels by itself.
ESP32_LEASE_S = .35

# In a drive run, if no wheel motion has been requested for this long and at
# least STARVED_MIN_GAPS sweeps in that time were incomplete, end the run with
# a specific reason instead of waiting silently for the time limit. Each gap
# also restarts the controller's fresh-scan confirmation, so even sparse gaps
# (every fifth sweep) can prevent any decision. The message reports what was
# seen without claiming the gaps were the only cause.
STARVED_S = 3.
STARVED_MIN_GAPS = 3


def send_wheels(client, sample, left, right, clock, link=None):
    """Send one wheel command. Returns False for a single tolerated failure.

    A failure is tolerated only when skipping it cannot change what the robot
    does. All of these must hold:

    * it is a transport failure (503: serial error or queue expiry; a full
      0.25 s no-reply timeout almost never fits the lease window at 10 Hz),
      not a rejection such as 400 (bad command) or 409 (session ended);
    * it is a repeat of the command the ESP32 is already executing, so the
      wheels keep doing exactly what the controller asked for;
    * when the failure is known, the lease started by the last confirmed
      command is certainly still running (measured from when that command
      was *sent*, the earliest the ESP32 could have accepted it);
    * the previous command did not also fail.

    The failed command is never re-sent; the next cycle sends a fresh one with
    a new sequence number. If the lease ran out meanwhile, that command gets
    409 and the run ends.
    """
    sample["requested"] = [left, right]
    sent = clock()
    try:
        client.drive(left, right)
    except ControlError as error:
        failed_at = clock()
        sample["drive_error"] = str(error)
        sample["drive_status"] = error.status
        tolerable = (link is not None and error.status == 503 and not link["failed"]
                     and (left, right) == link["last"]
                     and failed_at - link["confirmed_sent"] < ESP32_LEASE_S)
        if not tolerable:
            raise
        link["failed"] = True
        link["skipped"] = link.get("skipped", 0) + 1
        return False
    sample["ack_ms"] = round(1000*(clock()-sent), 1)
    if link is not None:
        link.update(confirmed_sent=sent, failed=False, last=(left, right))
    return True


def run(reader, room, seconds, pose, folder, client=None, epoch=None,
        clock=time.monotonic, sleep=time.sleep, cancelled=lambda: False, emit=print):
    start = clock()
    last_seq = 0
    last_fresh = start
    gaps = 0
    gap_started = None
    gap = None
    link = None
    # Start of the current no-motion window: run start for a drive run (so a
    # run that never gets going is caught too), then each nonzero command.
    # Preview runs (no client) never drive, so they are not checked.
    still_since = clock() if client else None
    window = dict(sweeps=0, gaps=0)  # sweeps since then, and how many were incomplete

    def check_starved(now):
        # Intermittent gaps keep resetting the 1.5 s pause limit and the
        # controller's fresh-scan confirmation, so the robot can sit still
        # until the deadline and the run used to end as a normal "Time limit".
        if (still_since is not None and now - still_since > STARVED_S
                and window["gaps"] >= STARVED_MIN_GAPS):
            raise Lost(f"No motion for {now - still_since:.1f} s with incomplete LiDAR sweeps "
                       f"({window['gaps']} of {window['sweeps']}; "
                       f"phase {getattr(room, 'phase', 'unknown')}, {'armed' if armed else 'not started'})")
    armed = False
    previous = None
    baseline = None
    drive_elapsed = 0.
    moving_since = None
    turning_at = None
    forward_origin = None
    reason = "Time limit"
    result = 0
    samples = []
    created = False
    try:
        if not math.isfinite(seconds) or not 0 < seconds <= 90:
            raise ValueError("Invalid trial duration")
        if client and (type(epoch) is not int or not 0 <= epoch <= 0xffffffff):
            raise ValueError("Phone start required")
        folder.mkdir(parents=True, exist_ok=False)
        created = True
        with (folder/"trace.jsonl").open("x") as log:
            while clock()-start < seconds:
                if cancelled():
                    raise Lost("Interrupted")
                read_at = clock()
                sweep = reader.latest
                now = clock()
                if now-start >= seconds:
                    break
                waiting = sweep is None or sweep.sequence == last_seq
                # Judge the deadline only when no new sweep is waiting. A slow
                # but successful drive reply must not hide a sweep that is
                # already here; its age is still checked below (0.32 s).
                if waiting and now-last_fresh > .30:
                    gap = dict(event="scan_deadline", elapsed_s=round(now-start, 4),
                               gap_s=round(now-last_fresh, 4), read_s=round(now-read_at, 4),
                               previous_sequence=last_seq,
                               current_sequence=sweep.sequence if sweep else None,
                               age_s=round(now-sweep.started, 4) if sweep else None)
                    raise Lost("No fresh sweep")
                if waiting:
                    sleep(.025)
                    continue
                if sweep.sequence < last_seq or not (0 <= now-sweep.started <= .32
                        and sweep.started <= sweep.finished <= now):
                    raise Lost("Delayed or invalid sweep")
                last_seq, last_fresh = sweep.sequence, now
                # Charge the previous command through this fresh sweep. A
                # safety pause suspends the motion budget without erasing it.
                if moving_since is not None:
                    drive_elapsed += now - moving_since
                    moving_since = None
                sample = dict(sweep=sweep, t=now-start, age_ms=round(1000*(now-sweep.started), 1))
                samples.append(sample)
                window["sweeps"] += 1
                scan = sweep.scan(*pose)
                missing = [i for i, r in enumerate(scan.ranges) if math.isnan(r)]
                if len(scan.ranges) == 72 and 1 <= len(missing) <= MAX_PAUSE_MISSING and all(
                        math.isnan(r) or .05 <= r <= 12 for r in scan.ranges):
                    # Never map partial data or reuse the previous wheel command.
                    if armed:
                        send_wheels(client, sample, 0, 0, clock, link)
                    if hasattr(room, "scan_paused"):
                        room.scan_paused(scan.received_at)
                    gaps += 1
                    if gap_started is None:
                        gap_started = now
                    record = json.dumps(dict(t=round(now-start, 3), sweep=last_seq,
                                             pose=room.pose.round(4).tolist(),
                                             state="Waiting for full scan", missing=missing,
                                             wheels=[0, 0], preview=client is None))
                    print(record, file=log, flush=True)
                    emit(record)
                    if gaps > 15 or now-gap_started > 1.5:
                        raise Lost("Incomplete scans persisted while stopped")
                    window["gaps"] += 1
                    check_starved(now)
                    continue
                if gaps and room.last is not None and scan.received_at-room.last > .35:
                    # Wheels were held at zero. Start a fresh registration
                    # keyframe after the pause rather than crossing stale scans.
                    room.last = room.reference = room.anchor = None
                if gap_started is not None and turning_at is not None:
                    # A data pause holds the wheels at zero, so it must not
                    # use up the alignment budget (as for the stall timer).
                    turning_at += now - gap_started
                gaps = 0
                gap_started = None
                room.observe(scan)
                if forward_origin is not None:
                    x, y, yaw = forward_origin
                    progress = ((room.pose[0]-x)*math.cos(yaw)
                                + (room.pose[1]-y)*math.sin(yaw))
                    if progress < -.025:
                        raise Lost("Measured reverse motion during forward drive")
                    if progress > .05 or abs(room.pose[2]-yaw) > .35:
                        forward_origin = room.pose.copy()
                try:
                    left, right, state = room.command()
                except Lost as error:
                    if client:
                        raise
                    left, right, state = 0, 0, str(error)
                if state == "No reachable new floor":
                    reason = getattr(room, "phase", state)
                    break
                if client and state == "Aligning":
                    if turning_at is None:
                        turning_at = now
                    if now-turning_at > 30:
                        raise Lost("Alignment timeout")
                else:
                    turning_at = None
                if client and (left or right):
                    if baseline is None:
                        baseline = room.pose.copy()
                    if drive_elapsed >= 3:
                        dx, dy, da = room.pose-baseline
                        if math.hypot(dx, dy) < .025 and abs(da) < .07:
                            raise Lost("No measured motion")
                        baseline = room.pose.copy()
                        drive_elapsed = 0.
                    if not armed:
                        if cancelled():
                            raise Lost("Interrupted")
                        if clock()-start >= seconds or clock()-sweep.started > .32:
                            raise Lost("Start expired")
                        arm_sent = clock()  # the ESP32 lease starts when it accepts the arm
                        client.arm(expected_epoch=epoch)
                        armed = True
                        link = dict(confirmed_sent=arm_sent, failed=False, last=(0, 0))
                if armed:
                    if max(abs(left), abs(right)) > 12:
                        raise Lost("Command exceeds indoor cap")
                    if cancelled():
                        raise Lost("Interrupted")
                    if clock()-start >= seconds or clock()-sweep.started > .32:
                        if clock()-start >= seconds:
                            reason = "Time limit"
                            break
                        raise Lost("Command expired")
                    send_wheels(client, sample, left, right, clock, link)
                    if left or right:
                        still_since = now
                        window.update(sweeps=0, gaps=0)
                    if left or right:
                        moving_since = now
                    if min(left, right) <= 0:
                        forward_origin = None
                    elif forward_origin is None:
                        forward_origin = room.pose.copy()
                details = room.telemetry() if hasattr(room, "telemetry") else {}
                record = json.dumps(dict(t=round(now-start, 3), sweep=last_seq,
                                         pose=room.pose.round(4).tolist(), state=state,
                                         wheels=[left, right], preview=client is None, **details))
                print(record, file=log, flush=True)
                if previous != state or room.frames % 10 == 0:
                    emit(record)
                previous = state
                if not (left or right):
                    # After the trace row, so the last sweep is always recorded.
                    check_starved(now)
                if getattr(room, "finished", False):
                    reason = state
                    break
                if not armed and room.frames % 20 == 0:
                    room.save(folder)
            if not room.frames:
                raise Lost("No usable scan")
            if client and not armed and reason == "Time limit":
                phase = getattr(room, "phase", "unknown")
                raise Lost(f"Time limit before the run started (phase {phase})")
    except (ControlError, OSError, ValueError) as error:
        reason, result = str(error), 1
    finally:
        if client:
            client.stop()
            client.close()
    if gap is not None:
        emit(json.dumps(gap))
    emit(("STOP " if result else "END ") + reason)
    if created:
        (folder/"end.txt").write_text(reason+"\n")
        try:
            save_diagnostics(folder, samples, pose, reason, gap, client is None)
        except (OSError, ValueError) as error:
            emit(f"Could not save scan diagnostics: {error}")
    if room.frames:
        room.save(folder)
    return result


def main(argv=None):
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--drive", action="store_true")
    parser.add_argument("--expected-epoch", type=int)
    parser.add_argument("--radius", type=float, required=True)
    parser.add_argument("--seconds", type=float, default=8)
    parser.add_argument("--front-deg", type=float, required=True)
    parser.add_argument("--sensor-x", type=float, required=True)
    parser.add_argument("--sensor-y", type=float, required=True)
    args = parser.parse_args(argv)
    pose = args.front_deg, args.sensor_x, args.sensor_y
    if not all(map(math.isfinite, pose)) or math.hypot(*pose[1:]) > args.radius:
        parser.error("Invalid sensor pose")
    room = CoverageRoom(args.radius)
    stopped = [False]
    for sig in (signal.SIGTERM, signal.SIGINT):
        signal.signal(sig, lambda *_: stopped.__setitem__(0, True))
    folder = Path(".state/indoor") / str(time.time_ns())
    print("Private map folder", folder, flush=True)
    client = RoamClient("http://127.0.0.1:8766", timeout=.25) if args.drive else None
    return run(BridgeC1Reader(), room, args.seconds, pose, folder, client,
               args.expected_epoch, cancelled=lambda: stopped[0])


if __name__ == "__main__":
    raise SystemExit(main())
