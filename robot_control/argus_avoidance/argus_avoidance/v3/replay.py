"""Render two simulation JSON files with OpenCV and an external FFmpeg."""
import argparse
import csv
import json
import math
import subprocess
from pathlib import Path
from statistics import mean

import cv2
import numpy as np

from .mapping import CELL, MID, SIZE, pixel
from .compare import validate
from .metrics import pose_errors, replay

INK = (248, 242, 234)
SOFT = (206, 186, 155)
BLUE = (255, 188, 102)
MINT = (182, 229, 89)
GOLD = (105, 191, 255)
DARK = (34, 21, 10)
FPS = 20
LABELS = {'loops': 'V2.2', 'v3': 'V3 alpha', 'v31': 'V3.1',
          'v34': 'V3.4', 'v34rank': 'V3.4 R', 'v35': 'V3.5'}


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

    def frame(self, image, x, label, seconds, *, pose=None):
        t = min(seconds, self.trace[-1]['t'])
        i = min(int(t*5 + 1e-8), len(self.trace)-1)
        q = self.trace[i]
        text(image, x, 179, label, self.color, .85, 2)
        if self.peak is not None:
            text(image, x+152, 179, f'Peak error {self.peak[i]:.1f} cm', SOFT, .64)
        hit = (self.first <= t + 1e-8) & self.areas['reference']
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
        position = q['pose'] if pose is None else pose
        robot(image, projected(position), position[2], self.color)
        text(image, x, 708, f'{pct:.2f}% covered', self.color, .87, 2)
        state = {'TIMEOUT': 'Time limit', 'INCOMPLETE': 'Stopped early',
                 'REORIENT': 'Turning', 'EXPLORE': 'Forward', 'ASSESS': 'Assessing',
                 'HOLD': 'Holding'}.get(q['state'], q['state'])
        text(image, x, 748, f'{state}    {int(t//60):02d}:{t%60:04.1f}', SOFT)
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

    def frame(self, image, index, label):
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
        text(image, 1088, 179, f'{label} estimated map', GOLD, .85, 2)
        if 'ambiguous' in q:
            status = 'registered' if q['confidence'] else 'withheld'
        else:
            status = f"Fit {q['confidence']:.0%}"
        mode = 'Stopped' if q['state'] in ('INCOMPLETE', 'TIMEOUT', 'FAULT_STOP') else q['mode'].title()
        text(image, 1088, 708, f"{mode}   /   {status}", GOLD, .76, 2)
        text(image, 1088, 748, f'{self.turns} turns   {self.holds} holds', SOFT)


def study_pairs(root, policy):
    """Fixed selection from the standard suite and the continuous hour."""
    for case in ('alcove-a-41-nominal', 'galley-a-73-combined',
                 'galley-a-41-combined', 'galley-b-73-combined',
                 'office-a-41-combined'):
        yield root/'v31'/f'{case}.json', root/policy/f'{case}.json'
    hour = root/'hour'
    yield hour/'alcove-a-v31-nominal.json', hour/f'alcove-a-{policy}-nominal.json'


def scorecard(path, candidate, hour):
    """Summarize all paired standard trials, including the ones that stopped early."""
    policies = ('v31', candidate)
    groups = {key: {} for key in policies}
    with path.open(encoding='utf8', newline='') as stream:
        for row in csv.DictReader(stream):
            if row['policy'] not in groups:
                continue
            group = groups[row['policy']]
            key = row['room'], row['seed'], row['stress']
            if key in group or float(row['duration_s']) != 300:
                raise ValueError('Duplicate or nonstandard trial')
            group[key] = row
    if len(groups['v31']) != 48 or groups['v31'].keys() != groups[candidate].keys():
        raise ValueError('Expected 48 matched standard trials')
    image = np.full((900, 1600, 3), DARK, np.uint8)
    text(image, 85, 90, 'ARGUS     /     NAVIGATION SIMULATION', MINT, .78, 2)
    text(image, 85, 180, 'Results across 48 five-minute trials', INK, 1.55, 3)
    labels = ('Average coverage', 'Repeat entries', 'Reached the time limit',
              'Peak position error', 'Runs with contact', 'One hour in Alcove A')
    for i, label in enumerate(labels):
        y = 345 + i*80
        cv2.line(image, (85, y-53), (1505, y-53), (66, 48, 29), 1)
        text(image, 85, y, label, SOFT, .95, 2)
    for policy, result, x, color in zip(policies, hour, (810, 1180), (BLUE, MINT)):
        rows = groups[policy].values()
        if result['policy'] != policy or result['duration_s'] != 3600:
            raise ValueError('Expected matching hour trials')
        text(image, x, 267, LABELS[policy], color, 1.1, 2)
        values = (f"{mean(float(r['coverage_pct']) for r in rows):.2f}%",
                  f"{mean(float(r['repeat_pct']) for r in rows):.2f}%",
                  f"{sum(r['outcome'] == 'TIMEOUT' for r in rows)} / 48",
                  f"{100*max(float(r['max_position_m']) for r in rows if r['max_position_m']):.2f} cm",
                  str(sum(int(r['contacts']) for r in rows)),
                  f"{result['coverage_pct']:.2f}%")
        for i, value in enumerate(values):
            text(image, x, 345 + i*80, value, color, 1.03, 2)
    text(image, 85, 834, 'The separate hour run uses seed 41 under normal conditions. All coverage uses a 16 cm strip.', SOFT, .72)
    return image


def render(pairs, output, speed, *, study=False, scores=None):
    cmd = ['ffmpeg', '-nostdin', '-v', 'error', '-n', '-f', 'rawvideo',
           '-pix_fmt', 'bgr24', '-s', '1600x900', '-r', str(FPS), '-i', '-',
           '-c:v', 'libx264', '-crf', '18', '-preset', 'veryfast', '-pix_fmt',
           'yuv420p', '-movflags', '+faststart', str(output)]
    with subprocess.Popen(cmd, stdin=subprocess.PIPE) as p:
        for chapter, (before, after) in enumerate(pairs, 1):
            a, b = Track(before, BLUE), Track(after, MINT)
            validate(b.data, a.data, benchmark=study)
            est = Estimate(b.trace)
            info = b.data['result']
            if study:
                speed = 90 if info['duration_s'] == 3600 else 20
            end = max(a.trace[-1]['t'], b.trace[-1]['t'])
            for k in range(math.ceil(FPS*(end/speed + 2))):
                t = min(end, k*speed/FPS)
                frame = np.full((900, 1600, 3), DARK, np.uint8)
                text(frame, 48, 52, 'ARGUS     /     NAVIGATION SIMULATION', MINT, .68, 2)
                room = info['room'].replace('-', ' ').title()
                condition = {'combined': 'Slip + delay', 'nominal': 'Normal',
                             'slip': 'Slip', 'lag': 'Delay'}[info['stress']]
                duration = info.get('duration_s')
                mission = f"    /    {int(duration/60)} min" if duration and duration >= 60 else ''
                title = f"{room}    /    {condition}{mission}"
                text(frame, 48, 111, title, INK, 1.10, 2)
                text(frame, 1140, 106, f"Seed {info['seed']}    /    {speed}x playback", SOFT, .7)
                if study:
                    text(frame, 1390, 52, f'{chapter:02d}  /  {len(pairs):02d}', MINT, .68, 2)
                cv2.line(frame, (48, 137), (1538, 137), (66, 48, 29), 1)
                a.frame(frame, 48, LABELS[a.data['result']['policy']], t)
                i = b.frame(frame, 568, LABELS[info['policy']], t)
                est.frame(frame, i, LABELS[info['policy']])
                text(frame, 48, 815, 'Shading shows the 16 cm strip on the reference floor.    Peak error is measured against simulated position.', SOFT, .64)
                text(frame, 1245, 815, 'Gold = planned route', GOLD, .68, 2)
                cv2.line(frame, (48, 856), (1538, 856), (66, 48, 29), 6)
                cv2.line(frame, (48, 856), (48+round(1490*t/end if end else 1490), 856), MINT, 6)
                p.stdin.write(frame.tobytes())
        if scores:
            card = scorecard(scores, info['policy'], (a.data['result'], info)).tobytes()
            for _ in range(8*FPS):
                p.stdin.write(card)
        p.stdin.close()
        if p.wait():
            raise RuntimeError('FFmpeg failed. Use a fresh output filename.')


if __name__ == '__main__':
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('folder', type=Path)
    parser.add_argument('--before', choices=LABELS, default='loops')
    parser.add_argument('--after', choices=('v3', 'v31', 'v34', 'v34rank', 'v35'), default='v3')
    parser.add_argument('--speed', type=int, choices=(5, 10, 20, 90), default=10)
    parser.add_argument('--study', action='store_true', help='Render the V3.4 study against V3.1')
    parser.add_argument('--output', type=Path)
    parser.add_argument('--scores', type=Path, help='Append study totals from matched standard trials.csv')
    args = parser.parse_args()
    pairs = [(file, file.with_name(file.name.replace(f'-{args.before}-', f'-{args.after}-')))
             for file in sorted(args.folder.glob(f'*-{args.before}-*.json'))]
    if args.scores and not args.study:
        parser.error('--scores requires --study')
    if args.study:
        if args.after not in ('v34', 'v34rank'):
            parser.error('Select --after v34 or v34rank for the study')
        pairs = list(study_pairs(args.folder, args.after))
    if not pairs:
        parser.error('Run v3.experiments first')
    render(pairs, args.output or args.folder/'comparison.mp4', args.speed, study=args.study,
           scores=args.scores)
