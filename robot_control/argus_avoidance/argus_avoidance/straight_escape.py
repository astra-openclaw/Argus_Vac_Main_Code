"""Parked diagnostic only. No drive interface, no reverse, no turns.

Coordinates in metres at C1, x forward and y left. Each component is
conservatively enclosed by the convex hull of its measured outline.
"""
from dataclasses import dataclass
import math


@dataclass(frozen=True)
class Result:
    reason: str
    swept_gap: float | None = None
    reserve_start: float | None = None
    reserve_end: float | None = None


def hull(points):
    def side(seq):
        out = []
        for x,y in seq:
            while len(out) >= 2:
                a,b = out[-2]
                c,d = out[-1]
                if (c-a)*(y-b) > (d-b)*(x-a):
                    break
                out.pop()
            out.append((x,y))
        return out[:-1]
    pts = sorted(set(points))
    return side(pts) + side(reversed(pts))


def axes(poly):
    for (a,b),(c,d) in zip(poly,poly[1:]+poly[:1]):
        n = math.hypot(c-a,d-b)
        yield (d-b)/n, (a-c)/n


def separation(poly, normals, u, v, r, h=math.pi/72):
    # The unknown region is the whole 5-degree wedge from the near
    # chord out to infinity. Strict separation on any axis suffices.
    ch,sh = math.cos(h),math.sin(h)
    def support(x,y):
        return max(x*a+y*b for a,b in poly)
    gap = max(r*ch-support(u,v),
              -support(sh*u-ch*v,sh*v+ch*u),
              -support(sh*u+ch*v,sh*v-ch*u))
    for x,y in normals:
        projection = ch*(x*u+y*v)-sh*abs(x*v-y*u)
        if projection >= 0:
            gap = max(gap, r*projection-support(x,y))
    return gap


def covers_profile(name, poly):
    """Every supporting half-plane must include the expected component."""
    if name not in ('body', 'left', 'right'):
        return True
    for (a,b),(x,y) in zip(poly, axes(poly)):
        if name == 'body':
            required = -.080*x + .150
        else:
            side = 1 if name == 'left' else -1
            required = -.080*x + .040*abs(x) + .1675*side*y + .0175*abs(y)
        if a*x + b*y < required - 1e-12:
            return False
    return True


def heading_sector(yaw):
    """Include observed normals and nominal mount plus 1 degree study buffer.

    This is a stress interval, not a calibrated confidence bound. Include
    the supplied scan heading even if it lies outside the reference range.
    """
    yaw = math.remainder(yaw, math.tau)
    lo = min(math.radians(-6.53), yaw) - math.radians(1)
    hi = max(math.radians(7.5), yaw) + math.radians(1)
    return (lo+hi)/2, math.pi/72 + (hi-lo)/2


def finite(v):
    return type(v) in (int, float) and -math.inf < v < math.inf


def analyze(scan, parts, axle, *, now, travel=.40, margin=.04):
    """Single offline comparison, never motion authorization.

    Caller must independently validate physical measurements, scan sequence
    and provenance. travel includes the full stopping horizon.
    """
    if not isinstance(parts, dict) or set(parts) != {'body','left','right','caster','extras'}:
        return Result('missing_outline')
    if (not all(finite(v) for v in (now,scan.received_at,scan.angle_min,
            scan.angle_increment,scan.sensor_yaw,scan.sensor_x,scan.sensor_y,
            travel,margin)) or not 0 <= now-scan.received_at <= .30
            or not isinstance(scan.ranges,(tuple,list)) or len(scan.ranges)!=72 or not all(finite(r) and .05<=r<=12 for r in scan.ranges)
            or abs(scan.angle_min+math.pi/72)>1e-12
            or abs(scan.angle_increment+math.pi/36)>1e-12
            or travel < .40 or margin < .04):
        return Result('invalid_scan_or_limits')
    if (not isinstance(axle,(tuple,list)) or len(axle)!=2 or not all(finite(v) for v in axle)
            or not math.isclose(axle[0],-scan.sensor_x,abs_tol=1e-9)
            or not math.isclose(axle[1],-scan.sensor_y,abs_tol=1e-9)):
        return Result('pose_mismatch')
    if not (abs(axle[0]+.08) <= 1e-9 and abs(axle[1]) <= 1e-9):
        return Result('pose_mismatch')
    yaw, half = heading_sector(scan.sensor_yaw)
    if half >= math.pi/2:
        return Result('heading_uncertain')
    return _geometry(scan, parts, axle, travel, margin, yaw, half)


def _geometry(scan, parts, axle, travel, margin, yaw, half):
    shapes = []
    for name,points in parts.items():
        if name=='extras' and points==[]:
            continue
        if not isinstance(points,(list,tuple)) or not points or not all(isinstance(p,(list,tuple)) and len(p)==2 and all(finite(v) and abs(v)<1 for v in p)
                                 for p in points):
            return Result('invalid_outline')
        poly = hull(tuple(p) for p in points)
        if len(poly)<3:
            return Result('invalid_outline')
        if not covers_profile(name, poly):
            return Result('undersized_outline')
        if poly not in shapes:
            shapes.append(poly)
    all_points = sum(shapes,[])
    if (max(x for x,y in all_points)<.070 or
            max(y for x,y in parts['left'])-min(y for x,y in parts['right'])<.370):
        return Result('undersized_outline')
    # Exact continuous translation of each convex component, including
    # the starting position. No filtering of rear or side hits.
    swept = [hull(poly+[(x+travel,y) for x,y in poly]) for poly in shapes]
    prepared = [(p,list(axes(p))) for p in swept]
    radius = max(math.dist(p,axle) for p in all_points)
    gap = start = end = math.inf
    # The radial chord term alone bounds separation from below.
    # Visit close sectors first; skip only tests unable to lower a minimum.
    reach = max(math.hypot(*point) for poly in swept for point in poly)
    chord = math.cos(half)
    for i,r in sorted(enumerate(scan.ranges), key=lambda pair: pair[1]):
        a = yaw+scan.angle_min+i*scan.angle_increment
        u,v = math.cos(a),math.sin(a)
        if r*chord - reach <= gap + 1e-12:
            for poly,normals in prepared:
                gap = min(gap,separation(poly,normals,u,v,r,half))
        for offset in (0,travel):
            center = [(axle[0]+offset,axle[1])]
            reserve = separation(center,[],u,v,r,half)-radius-margin
            if offset:
                end = min(end,reserve)
            else:
                start = min(start,reserve)
    gap -= margin
    reason = ('body_or_margin_conflict' if gap<=1e-9 else
              'no_exit_reserve' if end<=1e-9 else
              'straight_escape_candidate' if start<=1e-9 else 'ordinary_forward_candidate')
    return Result(reason,gap,start,end)


def argus_study_outline():
    """Provisional axle-centred 300 mm deck. NOT a commissioned profile.

    The C1 is assumed 80 mm forward of the axle; the resulting 70 mm nose
    matches Justin's measurement. Assume caster and extras inside the deck
    for this comparison only. Return a fresh shape for each experiment.
    """
    # Circumscribe rather than inscribe: never shave material off the disk.
    step = math.tau / 32
    radius = .150 / math.cos(step/2) + 1e-12  # Round outward.
    deck = [(-.08 + radius*math.cos((i+.5)*step),
             radius*math.sin((i+.5)*step)) for i in range(32)]

    def tire(side):
        # 80 mm diameter centred on axle, 35 mm wide, 370 mm outside span.
        return [(x, side*y) for x in (-.120,-.040) for y in (.150,.185)]

    # No invented caster dimensions: account for its entire assumed
    # containment region. Replace with actual swivel envelope when known.
    return dict(body=deck, left=tire(1), right=tire(-1),
                caster=deck.copy(), extras=[])


def reviewed_candidate(scan, parts, axle, *, now, measured_outline=False,
                       verified_heading=False, fresh_sequence=False,
                       observed_bins=None, travel=.40, margin=.04):
    """Strict advisory entry. Unknown evidence is not an empty scene.

    The caller supplies independent measurement checks and pre-imputation
    per-bin return counts. No result here authorizes powered operation.
    """
    if measured_outline is not True:
        return Result('outline_unverified')
    if verified_heading is not True:
        return Result('heading_unverified')
    if (fresh_sequence is not True or not isinstance(observed_bins, (list,tuple))
            or len(observed_bins) != 72
            or not all(type(n) is int and n > 0 for n in observed_bins)
            or sum(observed_bins) < 100):
        return Result('scan_unverified')
    return analyze(scan, parts, axle, now=now, travel=travel, margin=margin)
