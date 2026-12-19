"""Cropped read-only diagnostic image. No video capture or control transport."""
import math
import os

import cv2
import numpy as np

from .mapping import CELL, MID
from .shadow import BODY


def draw(path, pilot, row):
    g = pilot.grid
    image = np.full((*g.evidence.shape, 3), (60, 46, 35), np.uint8)
    image[g.evidence < 0] = (177, 151, 111)
    image[g.evidence >= 2] = (246, 244, 231)
    cx, cy = g.x/CELL+MID, g.y/CELL+MID
    y, x = np.nonzero(g.evidence)
    size = max(40., np.max(abs(x-cx), initial=0)+4., np.max(abs(y-cy), initial=0)+4.)
    scale = 300/size
    frame = np.full((720, 1100, 3), (37, 25, 15), np.uint8)
    matrix = np.array([[scale, 0., 300-scale*cx], [0., -scale, 300+scale*cy]])
    frame[75:675, 28:628] = cv2.warpAffine(image, matrix, (600, 600),
                                          flags=cv2.INTER_NEAREST, borderValue=(60, 46, 35))
    def xy(u, v):
        return round(328+scale*(u-cx)), round(375-scale*(v-cy))
    def body(f, l):
        c, s = math.cos(g.yaw), math.sin(g.yaw)
        return xy(cx+(c*f-s*l)/CELL, cy+(s*f+c*l)/CELL)
    mint, orange = (164, 231, 99), (98, 192, 255)
    if pilot.fresh and pilot.path.cells:
        line = np.array([xy(*p) for p in pilot.path.cells])
        cv2.polylines(frame, [line], False, orange, 3)
        cv2.circle(frame, tuple(line[-1]), 6, orange, -1)
    hull = np.array([body(f, l) for f in (BODY.front, -BODY.rear)
                     for l in ((BODY.half_width, -BODY.half_width) if f > 0 else
                               (-BODY.half_width, BODY.half_width))])
    cv2.polylines(frame, [hull], True, mint, 2)
    cv2.arrowedLine(frame, (328, 375), body(.36, 0.), mint, 2, tipLength=.3)
    def label(x, y, value, color=(232, 238, 243), scale=.61):
        cv2.putText(frame, value, (x, y), cv2.FONT_HERSHEY_SIMPLEX, scale, color, 1, cv2.LINE_AA)
    label(28, 44, 'ARGUS   /   V3.1     READ ONLY     /     NO MOTOR OUTPUT', mint, .80)
    label(28, 706, 'Blue floor    White hits    Dark unknown    Gold route', scale=.58)
    label(660, 108, row['state'], orange, .96)
    bounds = row['bounds_m']
    gap = row['pivot_gap_m']
    stats = row.get('floor_probe', row['candidates'])
    lines = [f"Proposal   {row['proposal'] or 'none'}", f"Scan   {row['reason']}",
             f"Plan   {row['mode']}    {row['route_cells']} cells",
             'F / L / R bounds (cm)', '   '.join(f'{v*100:+.1f}' for v in bounds) or 'unavailable',
             'Pivot gap   '+('unavailable' if gap is None else f'{gap*100:+.1f} cm'),
             f"Pivot reserve   {row['reserve_m']*100:.1f} cm",
             f"Observed / buffered   {stats.get('observed', 0)} / {stats.get('free', 0)}",
             f"Strips / eligible   {stats.get('strips', 0)} / {stats.get('candidates', 0)}",
             f"Map width   {600*CELL/scale:.2f} m", 'No wheel feedback', 'Unverified body dimensions']
    for i, line in enumerate(lines):
        label(660, 154+i*43, line, orange if i >= 10 else (232, 238, 243))
    temp = path.with_suffix('.tmp.png')
    if not cv2.imwrite(str(temp), frame):
        raise OSError('Could not save diagnostic image')
    os.replace(temp, path)
