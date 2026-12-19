"""V2.1 offline route preferences. Estimated visits never authorize motion."""
import math

from .clearance_v2 import clearance
from .pivot_v2 import pivot_gap
from .recent_v2 import Trail


class VisitGrid:
    """Sparse mission-local grid in the starting odometry frame."""
    cell = .05
    # Sixteen centimetre reference strip sampled at half-cell intervals.
    offsets = tuple(i * .025 for i in range(-3, 4))

    def __init__(self):
        self.visited = set()

    def strip(self, x, y, yaw):
        c, s = math.cos(yaw), math.sin(yaw)
        return {(math.floor((x - s*d) / self.cell), math.floor((y + c*d) / self.cell))
                for d in self.offsets}

    def mark(self, x, y, yaw):
        self.visited.update(self.strip(x, y, yaw))

    def gain(self, x, y, yaw, reach):
        """Estimated metres of new strip ahead, discounted for overlap."""
        c, s = math.cos(yaw), math.sin(yaw)
        gain = 0.
        for i in range(1, int(reach / self.cell) + 1):
            d = i * self.cell
            cells = self.strip(x + c*d, y + s*d, yaw)
            gain += self.cell * len(cells - self.visited) / len(cells)
        return gain


def corridor(scan, heading, body):
    """Estimate useful straight travel from nearby returns for ranking only."""
    c, s = math.cos(heading), math.sin(heading)
    reach = 2.5
    for i, r in enumerate(scan.ranges):
        a = scan.sensor_yaw + scan.angle_min + i * scan.angle_increment
        x = scan.sensor_x + r * math.cos(a)
        y = scan.sensor_y + r * math.sin(a)
        along = x*c + y*s
        if along > 0 and abs(y*c - x*s) <= body.half_width + body.margin:
            reach = min(reach, along - body.front - body.margin)
    return max(0., reach)


class CoverageTrail(Trail):
    """One instance per trial. Uses only relative wheel travel and live scans."""

    def __init__(self):
        super().__init__()
        self.grid = VisitGrid()

    def advance(self, now, metres, radians):
        # Interpolate long updates. A stationary pivot never marks a new strip.
        steps = max(1, math.ceil(abs(metres) / (self.grid.cell / 2)))
        for _ in range(steps):
            super().advance(now, metres / steps, radians / steps)
            if metres:
                self.grid.mark(self.x, self.y, self.yaw)

    def suggest(self, now, sweep, pose, envelope, angles, pivot_travel=None, history=None):
        if sweep is None or len(sweep.ranges) != 72 or not all(
                math.isfinite(v) and .05 <= v <= 12 for v in sweep.ranges):
            return None, angles[0], angles[0]
        scan = sweep.scan(*pose)
        preserve = pivot_travel is not None and pivot_gap(scan, envelope, pivot_travel) <= 0
        if history is not None:
            history.moved(self.x, self.y)
            if history:
                angles = (*angles, 25, 180)

        def value(heading):
            reach = corridor(scan, heading, envelope)
            gain = self.grid.gain(self.x, self.y, self.yaw + heading, reach)
            # Keep some value for transit through a previously visited corridor.
            return .8 * gain + .2 * reach - .25 * self.penalty(now, heading)

        best = {}
        for i, deg in enumerate(angles):
            bounds = clearance(scan, envelope, left_deg=deg, right_deg=deg)
            if i == 0 and bounds['forward'] > 0 and not preserve:
                # After a pivot, take a verified exit before considering another
                # voluntary turn. Avoid spending the progress budget spinning.
                if history:
                    return None, angles[0], angles[0]
                best['forward'] = value(0.) + .35, 0.
            for side, sign in [('left', 1), ('right', -1)]:
                if bounds[side] <= 0:
                    continue
                heading = sign * math.radians(deg)
                score = value(heading) - .20 * abs(heading) + min(bounds[side], .3)
                if history:
                    score -= history.penalty(self.x, self.y, self.yaw + heading)
                if side not in best or score > best[side][0]:
                    best[side] = score, deg
        preferred = max(best, key=lambda route: best[route][0], default=None)
        return (preferred, best.get('left', (0, angles[0]))[1],
                best.get('right', (0, angles[0]))[1])
