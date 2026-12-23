"""Replay synthetic V2.2/V3 traces at 25 Hz. Never imported by navigation."""
import argparse
import csv
import json
import math
from pathlib import Path

import numpy as np

from ..closed_loop_v2 import BODY, DT, SUBSTEPS, approach
from ..rooms_v2 import Room
from ..score_v2 import Scorer

WIDTHS = (16, 38, 44)


def poses(data):
    """Rebuild the substeps between recorded 5 Hz ticks using the applied queue."""
    x, y, yaw = data['room']['start']
    speed = omega = 0.
    profile = data['result']['stress']
    slip = profile in ('slip', 'combined')
    lag = profile in ('lag', 'combined')
    accel, angular = (.35, 2.5) if lag else (.6, 4.)
    h = DT / SUBSTEPS
    yield x, y, yaw
    for q in data['trace']:
        if math.dist((x, y, yaw), q['pose']) > 1e-8:
            raise ValueError('Trace disagrees with the simulated plant')
        if q is data['trace'][-1]:
            break
        applied = q['queued'][0]
        for j in range(SUBSTEPS):
            speed = approach(speed, .16 if applied == 'forward' else 0., accel*h)
            omega = approach(omega, {'left': .8, 'right': -.8}.get(applied, 0.), angular*h)
            traction = .86 + .06*math.sin(.7*(q['t'] + j*h)) if slip else 1.
            travel = speed*h*traction
            delta = (.90*omega + .06*speed)*h if slip else (omega + .02*speed)*h
            x += travel*math.cos(yaw + delta/2)
            y += travel*math.sin(yaw + delta/2)
            yaw += delta
            yield x, y, yaw


def masks(room, shape):
    y, x = np.indices(shape)*.05 + .025
    wall = np.minimum(np.minimum(x, room.width-x), np.minimum(y, room.height-y))
    gap = wall.copy()
    for left, bottom, right, top in room.boxes:
        dx = np.maximum(0, np.maximum(left-x, x-right))
        dy = np.maximum(0, np.maximum(bottom-y, y-top))
        gap = np.minimum(gap, np.hypot(dx, dy))
    for u, v, radius in room.posts:
        gap = np.minimum(gap, np.hypot(x-u, y-v) - radius)
    free = gap > 1e-10
    return free, free & (gap < .15), free & (wall < .15)


def replay(data):
    """First hit time for three ideal strips on one fixed reference grid."""
    room = Room(**data['room'])
    score = Scorer(room, BODY)
    ref = score._reachable
    rows, cols = ref.shape
    first = np.full((len(WIDTHS), rows, cols), np.inf)
    samples = np.array(list(poses(data)))
    for pose in samples:
        score.update(pose)
    # The widest strip protrudes 3 cm per side. Reject any trace where a
    # sampled body gap cannot certify that extension for ideal strip scoring.
    if score.report()['min_clearance_m'] <= .03:
        raise ValueError('Insufficient sampled gap for 44 cm replay')
    for start in range(0, len(samples), 3000):
        px, py, angle = samples[start:start+3000].T
        c, s = np.cos(angle), np.sin(angle)
        for dy in range(-5, 6):
            j = (py/.05).astype(int) + dy
            v = (j+.5)*.05 - py
            for dx in range(-5, 6):
                i = (px/.05).astype(int) + dx
                u = (i+.5)*.05 - px
                front = c*u + s*v + 1e-12
                lateral = abs(c*v-s*u)
                valid = ((i >= 0) & (j >= 0) & (i < cols) & (j < rows)
                         & (front >= -.025) & (front < .025))
                for k, width in enumerate(WIDTHS):
                    ok = valid & (lateral <= width/200 + 1e-12)
                    np.minimum.at(first[k], (j[ok], i[ok]), (np.flatnonzero(ok)+start)*DT/SUBSTEPS)
    if (set(zip(*np.where(np.isfinite(first[0]) & ref))) != score._seen
            or len(score._seen) != data['result']['covered_cells']
            or score.report()['cell_passes'] != data['result']['cell_passes']):
        raise ValueError('16 cm replay does not match original score')
    free, edge, wall = masks(room, ref.shape)
    if (np.isfinite(first[-1]) & ~free).any():
        raise ValueError('Strip intersects a solid')
    return first, dict(reference=ref, floor=free, edge=edge, wall=wall)


def pose_errors(data):
    """Compare to truth after one rigid alignment at the start, never online."""
    trace = data['trace']
    truth = np.array([q['pose'] for q in trace])
    estimate = np.array([q['estimate'] for q in trace])
    delta = truth[0, 2] - estimate[0, 2]
    c, s = math.cos(delta), math.sin(delta)
    xy = (estimate[:, :2] - estimate[0, :2]) @ np.array([[c, s], [-s, c]])
    error = np.linalg.norm(xy - (truth[:, :2] - truth[0, :2]), axis=1)
    yaw = estimate[:, 2] + delta - truth[:, 2]
    angle = np.abs(np.degrees(np.arctan2(np.sin(yaw), np.cos(yaw))))
    return error, angle


def localization(data):
    trace = data['trace']
    error, angle = pose_errors(data)
    fit = np.array([q['confidence'] for q in trace])
    row = {key: data['result'][key] for key in ('room', 'seed', 'stress', 'elapsed')}
    row.update(p95_position_m=float(np.percentile(error, 95)),
               max_position_m=float(error.max()), final_position_m=float(error[-1]),
               p95_yaw_deg=float(np.percentile(angle, 95)),
               max_yaw_deg=float(angle.max()),
               fit_at_worst_position=float(fit[error.argmax()]))
    return row


def measurements(data):
    first, areas = replay(data)
    info = data['result']
    checkpoints = [info['elapsed']]
    if info['elapsed'] >= 3600:
        checkpoints = [300, 900, 1800, 2700, 3600]
    for t in checkpoints:
        for width, times in zip(WIDTHS, first):
            row = {key: info[key] for key in ('room', 'seed', 'stress', 'policy')}
            row.update(seconds=t, width_cm=width)
            for key, mask in areas.items():
                row[key + '_pct'] = 100.*(times[mask] <= t).mean()
            yield row


def main():
    p = argparse.ArgumentParser(description=__doc__)
    p.add_argument('folder', type=Path)
    args = p.parse_args()
    paths = sorted(args.folder.glob('*.json'))
    if not paths:
        p.error('No simulation traces')
    drift = []
    with (args.folder/'widths.csv').open('x', newline='', encoding='utf8') as f:
        for i, path in enumerate(paths):
            data = json.loads(path.read_text(encoding='utf8'))
            if data['result']['policy'] in ('v3', 'v31', 'v34', 'v34rank', 'v35'):
                drift.append(localization(data))
            rows = list(measurements(data))
            if i == 0:
                writer = csv.DictWriter(f, fieldnames=list(rows[0]))
                writer.writeheader()
            writer.writerows(rows)
    if drift:
        with (args.folder/'drift.csv').open('x', newline='', encoding='utf8') as f:
            writer = csv.DictWriter(f, fieldnames=list(drift[0]))
            writer.writeheader()
            writer.writerows(drift)


if __name__ == '__main__':
    main()
