"""Render V3.4 and V3.5 using matched simulation traces and scored trials."""
import argparse
import csv
import math
from pathlib import Path
from statistics import mean
import subprocess

import cv2
import numpy as np

from .compare import validate
from .corner_study import pairs
from .metrics import poses
from .replay import Track, Estimate, text, BLUE, MINT, INK, SOFT, DARK, GOLD, FPS


def scenes(old, new):
    galley, office, hour = pairs(old, new)
    start = tuple(new/'approaches'/f'galley-a-{p}.json' for p in ('v34','v35'))
    yield start, 'Galley A   /   Same starting position', 3, 17, .75, 'Fresh missions at the same corner. Watch the number of turns before departure.'
    yield galley, 'Galley A   /   Slip + delay', 95, 129, 2, 'Original five-minute trials. A stopped panel stays at its final position.'
    yield office, 'Office A   /   Slip + delay', 203, 235, 2, 'V3.4 repeatedly requests half-turns. Both runs use the same progress deadline.'
    yield (old/'v34/galley-b-73-combined.json', new/'v35/galley-b-73-combined.json'), 'Galley B   /   Remaining failure', 263, 301, 3, 'Seed 73 under slip and delay. V3.5 stops early in this run.'
    yield hour, 'Alcove A   /   One continuous hour', 0, 3601, 90, 'Watch the upper right corner of the blue panel. The gold line shows the proposed V3.5 route.'


def totals(scores):
    card = np.full((900, 1600, 3), DARK, np.uint8)
    text(card, 80, 85, 'ARGUS     /     CORNER RECOVERY     +     SIMULATION', MINT, .82, 2)
    text(card, 80, 175, '48 matched trials and one hour in Alcove A', INK, 1.35, 3)
    labels = ['Prolonged spins', 'Time spent in those spins', 'Reached the time limit',
              'Average coverage', 'Runs with contact', 'Hour coverage', 'Longest confinement in the hour']
    for i, label in enumerate(labels):
        y = 329 + 70*i
        cv2.line(card, (80,y-48), (1510,y-48), (66,48,29))
        text(card, 80, y, label, SOFT, .92, 2)
    for policy, x, color in [('v34',860,BLUE), ('v35',1200,MINT)]:
        def rows(folder):
            with (scores/folder/'trials.csv').open(encoding='utf8') as stream:
                return [r for r in csv.DictReader(stream) if r['policy']==policy]
        runs = rows('v35')
        hour, = rows('hour')
        if len(runs) != 48:
            raise ValueError('Expected 48 trials per policy')
        text(card,x,250,'V3.'+policy[-1],color,1.08,2)
        values = [str(sum(int(r['long_spins']) for r in runs)),
                  f"{sum(float(r['spin_seconds']) for r in runs):.1f} s",
                  f"{sum(r['outcome']=='TIMEOUT' for r in runs)} / 48",
                  f"{mean(float(r['coverage_pct']) for r in runs):.2f}%",
                  str(sum(int(r['contacts']) for r in runs)),
                  f"{float(hour['coverage_pct']):.2f}%", f"{float(hour['confined_s']):.1f} s"]
        for i,value in enumerate(values):
            text(card,x,329+70*i,value,color,1.,2)
    text(card,80,838,'Spin: 3+ turns over 8+ s before moving 12 cm.    Confinement: time inside any 75 cm square.', SOFT,.75)
    return card


def render(old, new, folder):
    output = folder/'Argus-V3.5.mp4'
    cmd = ['ffmpeg','-nostdin','-loglevel','error','-n','-f','rawvideo','-pix_fmt','bgr24',
           '-s','1600x900','-r',str(FPS),'-i','-','-c:v','libx264','-preset','veryfast',
           '-crf','18','-pix_fmt','yuv420p','-movflags','+faststart',str(output)]
    card = totals(folder)
    with subprocess.Popen(cmd, stdin=subprocess.PIPE) as stream:
        for chapter, (paths, title, start, end, speed, note) in enumerate(scenes(old,new),1):
            tracks = [Track(p,c) for p,c in zip(paths,(BLUE,MINT))]
            validate(tracks[1].data, tracks[0].data)
            est = Estimate(tracks[1].trace)
            for track in tracks:
                track.counts = np.cumsum([q['state']=='REORIENT' and
                    (not i or track.trace[i-1]['state']!='REORIENT') for i,q in enumerate(track.trace)])
                if speed < 1:
                    track.samples = list(poses(track.data))
            blank = np.full((900,1600,3),DARK,np.uint8)
            text(blank,48,55,'ARGUS     /     CORNER RECOVERY     +     SIMULATION',MINT,.69,2)
            text(blank,48,111,title,INK,1.05,2)
            text(blank,1190,106,f'{chapter} / 5      {speed:g}x playback',SOFT,.75)
            text(blank,48,836,note,SOFT,.72)
            for k in range(math.ceil(FPS*((end-start)/speed+1.5))):
                frame = blank.copy()
                t = min(end,start+k*speed/FPS)
                for track,x,label in zip(tracks,(48,568),('V3.4','V3.5')):
                    samples = getattr(track,'samples',None)
                    pose = samples[min(round(t*25),len(samples)-1)] if samples else None
                    i = track.frame(frame,x,label,t,pose=pose)
                    text(frame,x,786,f'{track.counts[i]} turns',track.color,.7,2)
                est.frame(frame,i,'V3.5')
                q = tracks[1].trace[i]
                mode = 'Escape' if q['escape'] else 'Avoiding repeat goals' if q['cooling'] else 'Normal'
                if q['state'] in ('INCOMPLETE','TIMEOUT','FAULT_STOP'):
                    mode = 'Stopped'
                text(frame,1088,786,'Mode   /   '+mode,GOLD,.7,2)
                cv2.line(frame,(48,870),(1540,870),(66,48,29),5)
                cv2.line(frame,(48,870),(48+round(1492*(t-start)/(end-start)),870),MINT,5)
                stream.stdin.write(frame.tobytes())
            print(title,flush=True)
        for _ in range(9*FPS):
            stream.stdin.write(card.tobytes())
        stream.stdin.close()
        if stream.wait():
            raise RuntimeError('Encoding failed')


if __name__ == '__main__':
    parser = argparse.ArgumentParser(description=__doc__)
    for name in ('baseline','candidate','scores'):
        parser.add_argument(name,type=Path)
    args = parser.parse_args()
    render(args.baseline,args.candidate,args.scores)
