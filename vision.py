"""Image-only observations. Camera coordinates: right, down, forward; metres."""
from dataclasses import dataclass
from itertools import combinations
import math
import cv2 as cv
import numpy as np


@dataclass
class Target:
    state: str
    points: np.ndarray
    pose: tuple | None = None

    @property
    def center(self):
        return self.points.mean(axis=0)


def detect(bgr, side="blue"):
    # The signal needs high chroma, but may change brightness with exposure.
    b, g, r = cv.split(bgr)
    primary, other = (b, r) if side == 'blue' else (r, b)
    mask = (primary > 115) & (cv.subtract(primary, other) > 75)
    mask &= cv.subtract(primary, g) > 25
    bars = []
    for contour in cv.findContours(mask.astype('uint8'), cv.RETR_EXTERNAL,
                                   cv.CHAIN_APPROX_SIMPLE)[0]:
        center, size, angle = cv.minAreaRect(contour)
        short, long = sorted(size)
        if short < 3 or not 1.35 < long / short < 3.2:
            continue
        if cv.contourArea(contour) < .64 * long * short:
            continue
        a = math.radians(angle + (90 if size[0] < size[1] else 0))
        bars.append((np.array(center), long, np.array([math.cos(a), math.sin(a)])))
    pairs = []
    for i, j in combinations(range(len(bars)), 2):
        x, a, u = bars[i]
        y, b, v = bars[j]
        delta = y-x
        d = np.linalg.norm(delta)
        if min(a,b) < .70*max(a,b) or not 1.85 < 2*d/(a+b) < 2.95:
            continue
        if min(abs(u@delta),abs(v@delta)) > .93*d:
            pairs.append(({i,j}, (x+y)/2, delta/d, d))
    out, used = [], set()
    for (ij, c, u, d), (kl, e, v, f) in combinations(pairs, 2):
        ids = ij | kl
        if len(ids)!=4 or used & ids or abs(u@v) > .27:
            continue
        if np.linalg.norm(c-e) > .11*d or min(d,f) < .75*max(d,f):
            continue
        pts = np.array([bars[i][0] for i in sorted(ids)])
        pts = pts[np.argsort(np.arctan2(*(pts-pts.mean(0)).T[::-1]))]
        out.append(Target('PENDING', pts))
        used.update(ids)
    for ids, c, u, d in pairs:
        if not used & ids and not any(.27*d < np.linalg.norm(x-c) < .7*d
                                     for k,(x,_,_) in enumerate(bars) if k not in ids):
            out.append(Target('ACTIVE', np.array([bars[i][0] for i in sorted(ids)])))
            used.update(ids)
    return out


def solve(target, K, dist=None, span=.095):
    """IPPE on four bar centres. In-plane orientation is modulo 90 degrees."""
    if target.state != 'PENDING' or span <= 0:
        return None
    obj = np.array([[1,0,0],[0,1,0],[-1,0,0],[0,-1,0]],float)*span/2
    n, rs, ts, _ = cv.solvePnPGeneric(obj,target.points,K,dist,flags=cv.SOLVEPNP_IPPE)
    valid = []
    for r,t in zip(rs,ts):
        if t[2,0] <= 0:
            continue
        proj = cv.projectPoints(obj,r,t,K,dist)[0].reshape(-1,2)
        err = np.sqrt(np.mean(np.sum((proj-target.points)**2,axis=1)))
        if err < 2:
            valid.append((t.ravel(),r.ravel(),float(err)))
    return min(valid,key=lambda a:a[2],default=None)


def turns(t, offset=(0.,.036,.075)):
    """Relative line of sight assuming parallel mounting; angles in radians."""
    x,y,z = t
    right,forward,up = np.array([x,z,-y])+offset
    return math.atan2(-right,forward), math.atan2(up,math.hypot(right,forward))


def analyze(frame,K,dist=None,side='blue',span=.095,offset=(0.,.036,.075)):
    found = detect(frame,side)
    hud = frame.copy()
    for target in found:
        x,y = np.rint(target.center).astype(int)
        radius = int(np.linalg.norm(target.points[0]-target.center)*1.65)
        color = (110,255,60) if target.state=='PENDING' else (0,210,255)
        cv.rectangle(hud,(x-radius,y-radius),(x+radius,y+radius),color,2)
        cv.putText(hud,target.state,(max(0,x-radius),max(21,y-radius-6)),0,.53,color,2,cv.LINE_AA)
        cv.drawMarker(hud,(x,y),color,cv.MARKER_CROSS,14,2)
        if K is None:
            continue
        target.pose = solve(target,K,dist,span)
        if target.pose:
            t,r,err = target.pose
            yaw,pitch = np.degrees(turns(t,offset))
            line = (f'XYZ(m) {t[0]:+.3f} {t[1]:+.3f} {t[2]:.3f}    RMS {err:.2f}px'
                    f'    dYaw {yaw:+.2f}   dPitch {pitch:+.2f} deg')
            cv.rectangle(hud,(0,frame.shape[0]-42),(frame.shape[1],frame.shape[0]),(32,26,19),-1)
            cv.putText(hud,line,(14,frame.shape[0]-14),0,min(.68,frame.shape[1]/1700),
                       (255,255,255),1,cv.LINE_AA)
    return found,hud
