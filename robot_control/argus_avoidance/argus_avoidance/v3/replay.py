"""Render two simulation JSON files with OpenCV and an external FFmpeg."""
import argparse
import json
import math
import subprocess
from pathlib import Path

import cv2
import numpy as np

from .mapping import CELL, MID, SIZE, pixel
from .metrics import pose_errors, replay

INK = (248, 242, 234)
SOFT = (206, 186, 155)
BLUE = (255, 188, 102)
MINT = (182, 229, 89)
GOLD = (105, 191, 255)
DARK = (34, 21, 10)
FPS = 20
LABELS = {'loops': 'V2.2', 'v3': 'V3 alpha', 'v31': 'V3.1'}


def text(image, x, y, line, color=INK, scale=.65, weight=1):
    cv2.putText(image, line, (x, y), cv2.FONT_HERSHEY_SIMPLEX,
                scale, color, weight, cv2.LINE_AA)


def robot(image, center, yaw, color):
    def point(forward, left):
        return (round(center[0]+forward*math.cos(yaw)-left*math.sin(yaw)),
                round(center[1]-forward*math.sin(yaw)-left*math.cos(yaw)))
    cv2.circle(image, center, 15, DARK, -1, cv2.LINE_AA)
    cv2.circle(image, center, 15, color, 2, cv2.LINE_AA)
    shape = np.array([point(12, 0), point(-8, 8), point(-5, 0), point(-8, -8)])
    cv2.fillPoly(image, [shape], INK, cv2.LINE_AA)


class Track:
    def __init__(self, path, color):
        self.data = json.loads(path.read_text(encoding='utf8'))
        self.trace = self.data['trace']
        first, areas = replay(self.data)
        self.first = first[0]
        self.areas = areas
        self.color = color
        self.peak = None
        if 'estimate' in self.trace[0]:
            error, _ = pose_errors(self.data)
            self.peak = np.maximum.accumulate(error)*100

    def frame(self, image, x, label, seconds):
        t = min(seconds, self.trace[-1]['t'])
        i = min(int(t*5), len(self.trace)-1)
        q = self.trace[i]
        text(image, x, 179, label, self.color, .85, 2)
        if self.peak is not None:
            text(image, x+152, 179, f'Peak error {self.peak[i]:.1f} cm', SOFT, .64)
        hit = self.first <= t + 1e-8
        pct = hit[self.areas['reference']].mean()*100
        floor = np.full((*hit.shape, 3), (62, 44, 26), dtype=np.uint8)
        floor[~self.areas['floor']] = (119, 95, 78)
        floor[hit] = np.array(self.color)*.68
        h, w = hit.shape
        scale = min(450/w, 450/h)
        width, height = round(w*scale), round(h*scale)
        left, top = x+(450-width)//2, 435-height//2
        image[top:top+height, left:left+width] = cv2.resize(
            floor[::-1], (width, height), interpolation=cv2.INTER_NEAREST)
        cv2.rectangle(image, (left, top), (left+width, top+height), SOFT, 1)
        def projected(p):
            return round(left+p[0]*scale/CELL), round(top+height-p[1]*scale/CELL)
        pts = np.array([projected(a['pose']) for a in self.trace[max(0, i-25):i+1]])
        cv2.polylines(image, [pts], False, INK, 2, cv2.LINE_AA)
        robot(image, projected(q['pose']), q['pose'][2], self.color)
        text(image, x, 708, f'{pct:.2f}% traversal', self.color, .82, 2)
        text(image, x, 748, f"{q['state']}   {t:.1f} s", SOFT)
        return i


class Estimate:
    """Replot logged range rays in the estimated frame. Never consult room geometry."""
    def __init__(self, trace):
        self.trace = trace
        self.index = 0
        self.map = np.zeros((SIZE, SIZE), np.int16)
        self.points = []
        self.turns = 0
        self.holds = 0
        self.previous = None
        xy = np.array([q['estimate'][:2] for q in trace])
        self.center = pixel(*((xy.max(axis=0)+xy.min(axis=0))/2))
        self.side = max(110, int(np.ptp(xy, axis=0).max()/CELL)+50)

    def frame(self, image, index):
        for q in self.trace[self.index:index+1]:
            x, y, yaw = q['estimate']
            self.points.append(pixel(x, y))
            if self.previous != q['state']:
                self.turns += q['state'] == 'REORIENT'
                self.holds += q['state'] == 'HOLD'
                self.previous = q['state']
            if not q['ranges']:
                continue
            ox = x + .08*math.cos(yaw)
            oy = y + .08*math.sin(yaw)
            origin = pixel(ox, oy)
            rays = np.zeros_like(self.map, dtype=np.uint8)
            ends = []
            for j, depth in enumerate(q['ranges']):
                a = yaw + math.radians(5 - j*5)
                end = pixel(ox + depth*math.cos(a), oy + depth*math.sin(a))
                cv2.line(rays, origin, end, 1)
                if all(0 <= z < SIZE for z in end):
                    ends.append(end)
            self.map -= rays
            for u, v in ends:
                self.map[v, u] += 5
            np.clip(self.map, -12, 24, out=self.map)
        self.index = index+1
        q = self.trace[index]
        crop = np.full((SIZE, SIZE, 3), DARK, np.uint8)
        crop[self.map < 0] = (70, 53, 34)
        crop[self.map >= 2] = SOFT
        cx, cy = self.center
        factor = 450/self.side
        transform = np.array([[factor, 0, 225-factor*cx], [0, -factor, 225+factor*cy]])
        inset = cv2.warpAffine(crop, transform, (450, 450), flags=cv2.INTER_NEAREST,
                               borderValue=DARK)
        def xy(p):
            return round(225+factor*(p[0]-cx)), round(225-factor*(p[1]-cy))
        if len(self.points) > 1:
            pts = np.array([xy(p) for p in self.points[-200:]])
            cv2.polylines(inset, [pts], False, MINT, 2, cv2.LINE_AA)
        if q['route']:
            path = np.array([xy(p) for p in q['route']])
            cv2.polylines(inset, [path], False, GOLD, 3, cv2.LINE_AA)
            cv2.circle(inset, tuple(path[-1]), 5, GOLD, -1)
        robot(inset, xy(self.points[-1]), q['estimate'][2], MINT)
        image[210:660, 1088:1538] = inset
        text(image, 1088, 179, 'Estimated map', GOLD, .85, 2)
        if 'ambiguous' in q:
            status = 'registered' if q['confidence'] else 'withheld'
        else:
            status = f"Fit {q['confidence']:.0%}"
        text(image, 1088, 708, f"{q['mode'].upper()}   {status}", GOLD, .76, 2)
        text(image, 1088, 748, f'{self.turns} turns   {self.holds} holds', SOFT)


def render(pairs, output, speed):
    cmd = ['ffmpeg', '-nostdin', '-v', 'error', '-n', '-f', 'rawvideo',
           '-pix_fmt', 'bgr24', '-s', '1600x900', '-r', str(FPS), '-i', '-',
           '-c:v', 'libx264', '-crf', '18', '-preset', 'veryfast', '-pix_fmt',
           'yuv420p', '-movflags', '+faststart', str(output)]
    with subprocess.Popen(cmd, stdin=subprocess.PIPE) as p:
        for before, after in pairs:
            a, b = Track(before, BLUE), Track(after, MINT)
            if (a.data['room'] != b.data['room'] or any(
                    a.data['result'][key] != b.data['result'][key]
                    for key in ('seed', 'stress', 'delay_aware', 'noise_m')) or
                    a.trace[0]['ranges'] != b.trace[0]['ranges']):
                raise ValueError('Expected matched rooms and initial sweeps')
            est = Estimate(b.trace)
            info = b.data['result']
            end = max(a.trace[-1]['t'], b.trace[-1]['t'])
            for k in range(math.ceil(FPS*(end/speed + 2))):
                t = min(end, k*speed/FPS)
                frame = np.full((900, 1600, 3), DARK, np.uint8)
                text(frame, 48, 52, 'ARGUS   /   OFFLINE NAVIGATION     +     SIMULATION', MINT, .66, 2)
                title = f"{info['room'].upper()}    /    SEED {info['seed']}    /    {info['stress'].upper()}"
                text(frame, 48, 111, title, INK, 1.03, 2)
                text(frame, 1310, 103, f'{speed}x playback', SOFT)
                a.frame(frame, 48, LABELS[a.data['result']['policy']], t)
                i = b.frame(frame, 568, LABELS[info['policy']], t)
                est.frame(frame, i)
                text(frame, 48, 815, 'Shading shows the 16 cm strip.   Gold shows the proposed route.   Peak error compares position to simulation truth.', SOFT, .66)
                cv2.line(frame, (48, 856), (1538, 856), (66, 48, 29), 6)
                cv2.line(frame, (48, 856), (48+round(1490*t/end), 856), MINT, 6)
                p.stdin.write(frame.tobytes())
        p.stdin.close()
        if p.wait():
            raise RuntimeError('FFmpeg failed. Use a fresh output filename.')


if __name__ == '__main__':
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('folder', type=Path)
    parser.add_argument('--before', choices=LABELS, default='loops')
    parser.add_argument('--after', choices=('v3', 'v31'), default='v3')
    parser.add_argument('--speed', type=int, choices=(5, 10, 20, 90), default=10)
    args = parser.parse_args()
    pairs = [(file, file.with_name(file.name.replace(f'-{args.before}-', f'-{args.after}-')))
             for file in sorted(args.folder.glob(f'*-{args.before}-*.json'))]
    if not pairs:
        parser.error('Run v3.experiments first')
    render(pairs, args.folder/'comparison.mp4', args.speed)
