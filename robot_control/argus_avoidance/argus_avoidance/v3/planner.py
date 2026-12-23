"""Coverage targets and transit on a local grid. All output is advisory."""
from collections import deque
from dataclasses import dataclass
import math

import cv2
import numpy as np

from .mapping import CELL, pixel


@dataclass(frozen=True)
class Route:
    mode: str
    cells: tuple


def shortest_path(free, start, goals):
    """Four-connected BFS. Unknown and occupied cells cannot bridge two regions."""
    x, y = start
    if not free[y, x]:
        return ()
    queue = deque([start])
    parent = {start: None}
    while queue:
        x, y = queue.popleft()
        if goals[y, x]:
            path = []
            node = x, y
            while node is not None:
                path.append(node)
                node = parent[node]
            return tuple(reversed(path))
        for u, v in ((x+1, y), (x-1, y), (x, y+1), (x, y-1)):
            if (0 <= u < free.shape[1] and 0 <= v < free.shape[0]
                    and free[v, u] and (u, v) not in parent):
                parent[u, v] = x, y
                queue.append((u, v))
    return ()


def lanes(mask, pitch):
    """Split horizontal lanes at gaps and alternate travel direction by row."""
    ys, xs = np.nonzero(mask)
    if not len(ys):
        return
    for i, y in enumerate(range(int(ys.min()), int(ys.max()) + 1, pitch)):
        line = np.flatnonzero(mask[y])
        for span in np.split(line, np.flatnonzero(np.diff(line) > 1) + 1):
            if len(span) >= 8:
                ends = int(span[0]), int(span[-1])
                a, b = ends[::-1] if i % 2 else ends
                yield (a, y), (b, y)


def plan(grid, radius, *, revisit=False, excluded=None):
    start = pixel(grid.x, grid.y)
    distance = grid.distance * CELL
    free = (grid.evidence < 0) & (distance > radius)
    # Close tiny holes in observed floor only for generating lane preferences.
    # Route search and live clearance still use the stricter inputs.
    lane_mask = cv2.morphologyEx(free.astype('uint8'), cv2.MORPH_CLOSE,
                                 np.ones((3, 3), np.uint8)).astype(bool)
    lane_mask &= distance > radius
    unseen = grid.covered == 0
    if excluded is not None:
        # Cool only destinations. Connectors through these cells remain usable.
        unseen &= ~excluded
    border = free & unseen & (distance <= radius + .12)
    ends = {}
    for a, b in lanes(lane_mask, grid.footprint.pitch):
        lo, hi = sorted((a[0], b[0]))
        if excluded is not None and (excluded[a[1], a[0]] or excluded[b[1], b[0]]):
            continue
        if unseen[a[1], lo:hi+1].mean() >= .45:
            ends[a] = b
    targets = np.zeros_like(free)
    for x, y in ends:
        targets[y, x] = True
    ys, xs = np.ogrid[:free.shape[0], :free.shape[1]]
    away = (xs-start[0])**2 + (ys-start[1])**2 >= 8**2
    if revisit:
        # Prefer a patch of missed floor over a single hole from pose jitter.
        fresh = (free & unseen).astype(np.float32)
        density = cv2.boxFilter(fresh, -1, (9, 9))
        for threshold in (.5, .25, .1):
            goals = free & unseen & away & (density >= threshold)
            if goals.any():
                path = shortest_path(free, start, goals)
                if path:
                    return Route('return', path)
    # Alternate edge and lane opportunities as fresh strips accumulate.
    # Favor the current lane when a start is already near the axle.
    if any(math.dist(a, start) < 5 for a in ends) or grid.covered.sum() // 100 % 2:
        choices = [('lane', targets), ('perimeter', border)]
    else:
        choices = [('perimeter', border), ('lane', targets)]
    for mode, goals in choices + [('return', free & unseen)]:
        if mode == 'lane':
            for a, b in ends.items():
                if math.dist(a, start) < 5 and math.dist(b, start) >= 8:
                    lo, hi = sorted((a[0], b[0]))
                    if free[a[1], lo:hi+1].all():
                        approach = np.zeros_like(free)
                        approach[a[1], a[0]] = True
                        path = shortest_path(free, start, approach)
                        if path and len(path) <= 7:
                            step = 1 if a[0] < b[0] else -1
                            strip = tuple((x, a[1]) for x in range(a[0]+step, b[0]+step, step))
                            return Route('lane', path + strip)
        path = shortest_path(free, start, goals & away)
        if path:
            return Route(mode, path)
    return Route('explore', ())


def bearing(route, yaw):
    if len(route.cells) < 2:
        return None
    x, y = route.cells[0]
    u, v = route.cells[min(12, len(route.cells)-1)]
    return math.remainder(math.atan2(v-y, u-x) - yaw, math.tau)
