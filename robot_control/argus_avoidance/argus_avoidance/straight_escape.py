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


def separation(poly, normals, u, v, r):
    # The unknown region is the whole 5-degree wedge from the near
    # chord out to infinity. Strict separation on any axis suffices.
    h = math.pi/72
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


def analyze(scan, parts, axle, *, now, travel=.40, margin=.04):
    """Single offline comparison, never motion authorization.

    Caller must independently validate physical measurements, scan sequence
    and provenance. travel includes the full stopping horizon.
    """
    if not parts or set(parts) != {'body','left','right','caster','extras'}:
        return Result('missing_outline')
    finite = lambda v: type(v) in (int,float) and math.isfinite(v)
    if (not all(finite(v) for v in (now,scan.received_at,scan.angle_min,
            scan.angle_increment,scan.sensor_yaw,scan.sensor_x,scan.sensor_y,
            travel,margin)) or not 0 <= now-scan.received_at <= .30
            or len(scan.ranges)!=72 or not all(finite(r) and .05<=r<=12 for r in scan.ranges)
            or abs(scan.angle_min+math.pi/72)>1e-12
            or abs(scan.angle_increment+math.pi/36)>1e-12
            or travel < .40 or margin < .04):
        return Result('invalid_scan_or_limits')
    if (len(axle)!=2 or not all(finite(v) for v in axle)
            or not math.isclose(axle[0],-scan.sensor_x,abs_tol=1e-9)
            or not math.isclose(axle[1],-scan.sensor_y,abs_tol=1e-9)):
        return Result('pose_mismatch')
    shapes = []
    for name,points in parts.items():
        if name=='extras' and points==[]:
            continue
        if not points or not all(len(p)==2 and all(finite(v) and abs(v)<1 for v in p)
                                 for p in points):
            return Result('invalid_outline')
        poly = hull(tuple(p) for p in points)
        if len(poly)<3:
            return Result('invalid_outline')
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
    for i,r in enumerate(scan.ranges):
        a = scan.sensor_yaw+scan.angle_min+i*scan.angle_increment
        u,v = math.cos(a),math.sin(a)
        for poly,normals in prepared:
            gap = min(gap,separation(poly,normals,u,v,r))
        for offset in (0,travel):
            center = [(axle[0]+offset,axle[1])]
            reserve = separation(center,[],u,v,r)-radius-margin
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
