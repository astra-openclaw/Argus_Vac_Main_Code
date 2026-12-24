"""Motor-off, image-space motion diagnostic. Does not estimate wheel speed."""
from collections import Counter
from dataclasses import dataclass
import json
import math
import time

import cv2
import numpy as np

from ..line_preview import SnapshotReader, raw_clock


@dataclass(frozen=True)
class Flow:
    reason: str
    dx_px: float | None = None
    dy_px: float | None = None
    dt_s: float | None = None
    inliers: int = 0
    residual_px: float | None = None


def estimate(a, b, dt):
    """Local affine fit at the centre of the lower image strip, right/down positive."""
    h, w = a.shape
    p = cv2.goodFeaturesToTrack(a, 120, .01, 9)
    if p is None or len(p) < 16:
        return Flow('texture')
    q, f, err = cv2.calcOpticalFlowPyrLK(a, b, p, None)
    if q is None:
        return Flow('lost')
    back, rev, _ = cv2.calcOpticalFlowPyrLK(b, a, q, None)
    if back is None:
        return Flow('lost')
    x, y = p.reshape(-1,2), q.reshape(-1,2)
    good = ((f.ravel()==1) & (rev.ravel()==1) & (err.ravel()<20)
            & (np.linalg.norm(back.reshape(-1,2)-x,axis=1)<.75)
            & (y[:,0]>=0) & (y[:,0]<w) & (y[:,1]>=0) & (y[:,1]<h))
    if good.sum() < max(16, .60*len(x)):
        return Flow('lost')
    src, dst = x[good], y[good]
    matrix, mask = cv2.estimateAffine2D(src, dst, method=cv2.RANSAC,
                                       ransacReprojThreshold=1.25, maxIters=300)
    if matrix is None or not np.isfinite(matrix).all():
        return Flow('fit')
    ok = mask.ravel().astype(bool)
    n = int(ok.sum())
    if n < max(16, .75*len(src), .55*len(x)):
        return Flow('disagreement')
    support = src[ok]
    if cv2.contourArea(cv2.convexHull(support)) < .22*w*h:
        return Flow('clustered')
    if np.linalg.norm(matrix[:,:2]-np.eye(2)) > .20:
        return Flow('distortion')
    residual = support @ matrix[:,:2].T + matrix[:,2] - dst[ok]
    error = float(np.median(np.linalg.norm(residual, axis=1)))
    if error > .65:
        return Flow('residual')
    centre = np.array([w/2,h/2])
    dx,dy = matrix[:,:2] @ centre + matrix[:,2] - centre
    return Flow('tracked', float(dx), float(dy), dt, n, error)


class Tracker:
    def __init__(self, clock=raw_clock):
        self.clock = clock
        self.previous = None
        self.last = -math.inf
        self.repeats = 0

    def reject(self, reason):
        self.previous = None
        return Flow(reason)

    def update(self, frame, stamp):
        if type(stamp) not in (float,int) or not math.isfinite(stamp) or stamp <= self.last:
            return self.reject('sequence')
        gap = stamp - self.last
        if not 0 <= self.clock()-stamp <= .050:
            return self.reject('stale')
        self.last = stamp
        if (not isinstance(frame,np.ndarray) or frame.dtype != np.uint8
                or frame.shape != (480,640,3)):
            return self.reject('format')
        previous = self.previous
        self.previous = None
        crop = cv2.cvtColor(frame[320:], cv2.COLOR_BGR2GRAY)
        if previous is None or gap > .060:
            self.previous = crop
            self.repeats = 0
            return Flow('gap' if previous is not None else 'initial')
        self.repeats = self.repeats+1 if np.array_equal(previous,crop) else 0
        if self.repeats >= 2:
            self.previous = crop
            return Flow('possible_freeze')
        try:
            flow = estimate(previous,crop,gap)
        except cv2.error:
            return Flow('opencv')
        if not 0 <= self.clock()-stamp <= .050:
            return Flow('late')
        self.previous = crop
        return flow


def main():
    cv2.setNumThreads(1)
    source = SnapshotReader(max_age_s=.05)
    tracker = Tracker()
    counts, shifts, ages, supports, gaps = Counter(), [], [], [], []
    vx, vy = [], []
    start = time.monotonic()
    while time.monotonic()-start < 6:
        try:
            frame = source.read(timeout=.25)
        except (OSError, ValueError, cv2.error) as err:
            if 'repeated' in str(err):
                counts['duplicate_poll'] += 1
            else:
                tracker.reject('capture')
                counts['capture'] += 1
        else:
            flow = tracker.update(frame,source.last_grab)
            counts[flow.reason] += 1
            if flow.reason == 'tracked':
                vx.append(flow.dx_px/flow.dt_s)
                vy.append(flow.dy_px/flow.dt_s)
                shifts.append(math.hypot(flow.dx_px,flow.dy_px))
                ages.append(1000*source.age_s())
                supports.append(flow.inliers)
                gaps.append(1000*flow.dt_s)
        time.sleep(.011)
    def stats(values):
        return np.round(np.percentile(values,[50,95]),3).tolist() if values else None
    print(json.dumps(dict(counts=counts, seconds=round(time.monotonic()-start,2),
                          median_p95_px=stats(shifts), median_p95_vx_px_s=stats(vx),
                          median_p95_vy_px_s=stats(vy), median_p95_age_ms=stats(ages),
                          median_p95_inliers=stats(supports), median_p95_gap_ms=stats(gaps))))


if __name__ == '__main__':
    main()
