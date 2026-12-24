"""Camera-only local planar mapping. No pose, odometry or motor authority."""
import argparse
from dataclasses import dataclass
import json
import time

import cv2
import numpy as np

from ..line_preview import SnapshotReader

GRID = np.array([((x-3)*27., (4-y)*27.) for y in range(5) for x in range(7)])
TRAIN = np.array([(x+y)%2 == 0 for y in range(5) for x in range(7)])


def detect(frame):
    if frame.dtype != np.uint8 or frame.shape != (480,640,3):
        raise ValueError('Expected native 640x480 BGR')
    gray = cv2.cvtColor(frame, cv2.COLOR_BGR2GRAY)
    ok, pts = cv2.findChessboardCornersSB(gray, (7,5))
    if not ok:
        raise ValueError('Show all 8 by 6 squares with a white border')
    return orient(pts)


def orient(points):
    p = np.asarray(points, dtype=np.float64).reshape(5,7,2).copy()
    if not np.isfinite(p).all() or (p < 0).any() or (p >= [640,480]).any():
        raise ValueError('Invalid reference points')
    if p[-1,:,1].mean() < p[0,:,1].mean():
        p = p[::-1]
    if p[:,-1,0].mean() < p[:,0,0].mean():
        p = p[:,::-1]
    if (np.diff(p[:,:,0],axis=1).min()<6 or np.diff(p[:,:,1],axis=0).min()<4
            or abs(p[:,-1,1].mean()-p[:,0,1].mean()) > .20*(p[:,-1,0]-p[:,0,0]).mean()):
        raise ValueError('Board too small, tilted or misordered')
    return p.reshape(-1,2).copy()


def project(H, pixels):
    raw = np.column_stack((pixels,np.ones(len(pixels)))) @ H.T
    if not np.isfinite(raw).all() or abs(raw[:,2]).min()<1e-8 or np.ptp(np.sign(raw[:,2])):
        raise ValueError('Degenerate projection')
    return raw[:,:2]/raw[:,2:]


@dataclass(frozen=True)
class FloorMap:
    matrix: np.ndarray
    boundary: np.ndarray
    board_fit_peak_mm: float

    def mm(self, pixels):
        p = np.asarray(pixels,dtype=float).reshape(-1,2)
        if not np.isfinite(p).all() or any(cv2.pointPolygonTest(
                self.boundary,tuple(map(float,pt)),False)<0 for pt in p):
            raise ValueError('Outside measured floor patch')
        return project(self.matrix,p)

    def displacement(self, before, after):
        """Feature shift, not robot travel. Use full-frame pixel coordinates."""
        a,b = self.mm(before),self.mm(after)
        if a.shape != b.shape:
            raise ValueError('Unpaired observations')
        return b-a


def calibrate(samples, width_mm=216., height_mm=162.):
    if not (180 <= width_mm <= 235 and 135 <= height_mm <= 177):
        raise ValueError('Check measured outer grid dimensions')
    grid = GRID * [width_mm/216., height_mm/162.]
    if len(samples)<5:
        raise ValueError('Need five distinct captures')
    p = np.stack([orient(s) for s in samples])
    ref = np.median(p,axis=0)
    if np.linalg.norm(p-ref,axis=2).max()>1.5:
        raise ValueError('Camera or target moved')
    H,_ = cv2.findHomography(ref[TRAIN],grid[TRAIN],0)
    if H is None or not np.isfinite(H).all() or np.linalg.matrix_rank(H)<3:
        raise ValueError('Invalid fit')
    # Include all frames and all 17 withheld corners, not just fit residuals.
    error = np.linalg.norm(project(H,p.reshape(-1,2)).reshape(p.shape)-grid,axis=2)
    peak = float(error.max())
    if peak>3 or np.sqrt(np.mean(error[:,~TRAIN]**2))>1.5:
        raise ValueError('Excessive projection error')
    boundary = ref[[0,6,34,28]].astype(np.float32)
    if not cv2.isContourConvex(boundary) or cv2.contourArea(boundary)<5000:
        raise ValueError('Insufficient floor area')
    return FloorMap(H,boundary,peak)


def floor_shift(mapping, before, after, dt_s):
    """Median motion of the visible floor in target axes, not axle travel."""
    if not 0 < dt_s <= .060:
        raise ValueError('Frame gap')
    if any(im.shape != (480,640,3) or im.dtype != np.uint8 for im in (before,after)):
        raise ValueError('Native frame required')
    a,b = [cv2.GaussianBlur(cv2.cvtColor(im,cv2.COLOR_BGR2GRAY),(5,5),1.) for im in (before,after)]
    if np.array_equal(a,b):
        raise ValueError('Possibly frozen')
    mask = np.zeros_like(a)
    cv2.fillConvexPoly(mask,np.int32(mapping.boundary),255)
    mask = cv2.erode(mask,np.ones((13,13),np.uint8))
    src = cv2.goodFeaturesToTrack(a,160,.01,6,mask=mask)
    if src is None or len(src)<16:
        raise ValueError('Insufficient texture')
    dst,ok,err = cv2.calcOpticalFlowPyrLK(a,b,src,None)
    if dst is None:
        raise ValueError('Lost features')
    back,reverse,_ = cv2.calcOpticalFlowPyrLK(b,a,dst,None)
    if back is None:
        raise ValueError('Lost reverse match')
    keep = ((ok.ravel()==1) & (reverse.ravel()==1) & (err.ravel()<20)
            & (np.linalg.norm((back-src).reshape(-1,2),axis=1)<.75))
    for i in np.flatnonzero(keep):
        keep[i] = cv2.pointPolygonTest(mapping.boundary,tuple(map(float,dst[i,0])),False)>=0
    if keep.sum()<max(16,.6*len(src)):
        raise ValueError('Insufficient support')
    delta = mapping.displacement(src[keep],dst[keep])
    good = np.linalg.norm(delta-np.median(delta,axis=0),axis=1)<1.5
    region = cv2.convexHull(src[keep][good]) if good.any() else None
    if (good.sum()<max(16,.8*len(delta)) or
            cv2.contourArea(region)<.25*cv2.contourArea(mapping.boundary)):
        raise ValueError('Rotation, parallax or inconsistent flow')
    return np.median(delta[good],axis=0)


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('--width-mm', type=float, required=True)
    parser.add_argument('--height-mm', type=float, required=True)
    args = parser.parse_args()
    cv2.setNumThreads(1)
    reader = SnapshotReader()
    samples = []
    for _ in range(5):
        samples.append(detect(reader.read(timeout=.5)))
        time.sleep(.1)
    result = calibrate(samples,args.width_mm,args.height_mm)
    print(json.dumps(dict(matrix=result.matrix.tolist(),boundary=result.boundary.tolist(),
                          board_fit_peak_mm=result.board_fit_peak_mm,diagnostic_only=True,
                          size_px=[640,480], axes="board right, away from near edge",
                          square_mm=[args.width_mm/8,args.height_mm/6],
                          capture_raw_s=reader.last_grab)))


if __name__ == '__main__':
    main()
