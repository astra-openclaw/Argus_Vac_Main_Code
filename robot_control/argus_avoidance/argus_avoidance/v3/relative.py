"""Experimental local registration for offline comparisons only.

The estimate maps current axle-frame points into a nearby reference frame.
No global location, map update, motion estimate for control, or clearance grant.
"""
from dataclasses import dataclass
import math

import numpy as np


@dataclass(frozen=True)
class Match:
    reason: str
    pose: tuple | None = None  # forward metres, left metres, CCW radians
    support: int = 0
    median_m: float | None = None


def cloud(ranges, degrees, pose):
    """Preserve the C1's clockwise angles and the calibrated sensor offset."""
    front, x, y = pose
    r = np.asarray(ranges, dtype=float)
    a = np.asarray(degrees, dtype=float)
    if (r.ndim != 1 or not 36 <= r.size <= 1024 or a.shape != r.shape
            or not np.isfinite(a).all() or not np.isfinite(pose).all()
            or not ((r >= .05) & (r <= 12.)).all()):
        raise ValueError('Invalid or incomplete scan')
    # Reject sparse arcs rather than bridging them with fictitious surfaces.
    order = np.argsort(a % 360)
    sorted_angles = (a % 360)[order]
    if np.diff(sorted_angles, append=sorted_angles[0]+360).max() > 2.5*360/r.size:
        raise ValueError('Missing arc')
    bearings = np.radians(front-a[order])
    points = r[order, None]*np.column_stack((np.cos(bearings), np.sin(bearings)))
    return points + [x, y]


def binned(sweep, pose):
    if len(sweep.ranges) != 72:
        raise ValueError('Expected 72 bins')
    return cloud(sweep.ranges, np.arange(72)*5.+2.5, pose)


def _segments(ref):
    # Adjacent surface segments can come from furniture or walls. Break at
    # likely depth discontinuities. Reject weak geometry even with zero error.
    edge = np.roll(ref, -1, axis=0)-ref
    length = np.linalg.norm(edge, axis=1)
    step = math.tau/len(ref)
    keep = (length > .002) & (length < np.minimum(.48, .024+2.1*step*np.linalg.norm(ref, axis=1)))
    start = ref[keep]
    tangent = edge[keep]/length[keep, None]
    normal = np.column_stack((-tangent[:, 1], tangent[:, 0]))
    mid = start + .5*edge[keep]
    return mid, tangent, normal, .5*length[keep]


def _nearest(point, segments):
    mid, tangent, normal, half = segments
    delta = point[:, None, :]-mid
    line = np.einsum('ijk,jk->ij', delta, normal)
    excess = np.maximum(0., abs(np.einsum('ijk,jk->ij', delta, tangent))-half)
    dist2 = line**2 + excess**2
    j = dist2.argmin(axis=1)
    i = np.arange(len(point))
    return normal[j], line[i, j], dist2[i, j]


def _solve(segments, src):
    pose = np.zeros(3)
    for iteration in range(12):
        c, s = math.cos(pose[2]), math.sin(pose[2])
        rotated = src @ np.array([[c, s], [-s, c]])
        point = rotated + pose[:2]
        # Closest finite segment. A segment cannot explain hits far beyond its end.
        normal, residual, dist2 = _nearest(point, segments)
        inliers = dist2 < (.11 if iteration < 3 else .045)**2
        count = int(inliers.sum())
        if count < max(18, .55*len(src)):
            return Match('low_overlap', support=count)
        x, y = rotated[inliers].T
        nx, ny = normal[inliers].T
        jac = np.column_stack((nx, ny, x*ny-y*nx))
        err = residual[inliers]
        weight = 1./np.sqrt(1.+(err/.02)**2)
        # Compare yaw at the scene scale. Otherwise a distant circular wall
        # can appear to constrain yaw purely because of polygon discretization.
        scale = math.sqrt(np.mean(x*x+y*y))
        jac[:, 2] /= max(scale, .1)
        change, _, _, singular = np.linalg.lstsq(jac*weight[:, None], -err*weight, rcond=None)
        change[2] /= max(scale, .1)
        if singular[-1] < .12*singular[0]:
            return Match('ambiguous_geometry', support=count)
        if iteration >= 3 and np.linalg.norm(change) < .0003:
            # Support must span several viewing directions, not one object.
            bearings = np.arctan2(y, x)
            if len(np.unique(np.floor((bearings % math.tau)*8/math.tau))) < 5:
                return Match('narrow_view', support=count)
            median = float(np.median(abs(err)))
            if median > .018:
                return Match('large_residual', support=count)
            return Match('matched', tuple(map(float, pose)), count, median)
        pose += change
        if math.hypot(*pose[:2]) > .10 or abs(pose[2]) > math.radians(6):
            return Match('outside_window', support=count)
    return Match('no_convergence')


def align(reference, current):
    """Require agreement in both directions. Never integrate a rejected pose."""
    # A locally well-conditioned fit can still have repeated orientations.
    # Compare surfaces, not array indices, even if sampling shifted.
    ref_edges, cur_edges = _segments(reference), _segments(current)
    for points, edges in ((reference, ref_edges), (current, cur_edges)):
        if len(edges[0]) < 16:
            return Match('fragmented')
        for angle in (math.pi, math.pi/2, math.tau/3):
            c, s = math.cos(angle), math.sin(angle)
            rotated = points @ np.array([[c, s], [-s, c]])
            _, _, dist2 = _nearest(rotated, edges)
            if np.mean(dist2 < .035**2) > .85:
                return Match('rotational_alias')
    a = _solve(ref_edges, current)
    if a.pose is None:
        return a
    b = _solve(cur_edges, reference)
    if b.pose is None:
        return Match('reverse_'+b.reason)
    x, y, yaw = a.pose
    u, v, angle = b.pose
    c, s = math.cos(yaw), math.sin(yaw)
    if (math.hypot(x+c*u-s*v, y+s*u+c*v) > .012 or
            abs(yaw+angle) > math.radians(.75)):
        return Match('inconsistent')
    return a
