"""Pi-local Ethernet/Stop rehearsal. Only GETs existing loopback endpoints."""
import argparse
import json
from pathlib import Path
import subprocess
import time
import urllib.request

from ..c1_bridge import BridgeC1Reader
from .floor_check import STATE, stationary
from .shadow import reject


def bridge_id():
    pid = int(subprocess.check_output(
        ['systemctl', 'show', 'argus-bridge', '-p', 'MainPID', '--value'],
        timeout=2, text=True))
    if pid <= 0:
        raise ValueError('Bridge inactive')
    return pid


class Rehearsal:
    def __init__(self):
        self.last = 0
        self.finish = -float('inf')
        self.previous = self.identity = self.down = self.stop = self.up = None
        self.samples = self.offline = self.after = 0
        self.max_age = 0.
        self.events = []

    def observe(self, t, connected, sweep, state):
        problem = reject(sweep, t, self.last, self.finish)
        if problem or (self.previous is not None and t-self.previous > .50):
            raise ValueError(problem or 'Monitoring gap')
        self.previous = t
        self.last, self.finish = sweep.sequence, sweep.finished
        self.max_age = max(self.max_age, t-sweep.started)
        self.samples += 1
        identity = stationary(state)
        if self.identity is None:
            if not connected:
                raise ValueError('Start with Ethernet connected')
            self.events.append(('baseline', t))
            self.identity = identity
        boot, epoch = self.identity
        if identity[0] != boot:
            raise ValueError('Controller restarted')
        if identity[1] != epoch:
            # A Stop already present on the first unplugged sample does
            # not demonstrate delivery during a known carrier outage.
            if (connected or self.down is None or self.stop is not None
                    or identity[1] != (epoch+1) % 2**32
                    or state.get('reason') != 'Operator stop; select control again'):
                raise ValueError('Unexpected controller epoch or Stop timing')
            self.identity = identity
            self.stop = t
            self.events.append(('operator_stop', t))
        if not connected:
            if self.up is not None:
                raise ValueError('Carrier dropped again')
            if self.down is None:
                self.down = t
                self.events.append(('ethernet_down', t))
            self.offline += 1
        elif self.down is not None:
            if self.up is None:
                if self.stop is None or t-self.down < 5 or self.offline < 20 or t-self.stop < 1:
                    raise ValueError('Need a Stop during the outage and more offline samples')
                self.up = t
                self.events.append(('ethernet_up', t))
            self.after += 1
        return self.after >= 6

    def summary(self, result):
        return dict(result=result, drive_enabled=False, samples=self.samples,
                    offline_samples=self.offline, max_age_ms=round(1000*self.max_age),
                    events=[(name, round(t-self.events[0][1], 2)) for name, t in self.events])


def carrier():
    value = Path('/sys/class/net/eth0/carrier').read_text().strip()
    if value not in ('0', '1'):
        raise ValueError('Unknown Ethernet state')
    return value == '1'


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('output', type=Path)
    args = parser.parse_args()
    # A fresh file prevents a previous successful result surviving a failed run.
    run = Rehearsal()
    with args.output.open('x') as log:
        def save(status):
            print(json.dumps(run.summary(status)), file=log, flush=True)
        try:
            pid = bridge_id()
            reader = BridgeC1Reader(timeout=.12)
            start = time.monotonic()
            while time.monotonic()-start < 180:
                before = time.monotonic()
                # This serial-backed status read is separate from the camera
                # publisher's tighter image deadline. No retry or drive lease.
                with urllib.request.urlopen(STATE, timeout=.25) as reply:
                    state = json.load(reply)
                sweep = reader.latest
                prior = len(run.events)
                done = run.observe(time.monotonic(), carrier(), sweep, state)
                if prior != len(run.events):
                    save('OBSERVING')
                if done:
                    if bridge_id() != pid:
                        raise ValueError('Bridge restarted')
                    save('LINK_CHECK_ONLY')
                    return 0
                time.sleep(max(0., before+.20-time.monotonic()))
            save('INCOMPLETE: 180 second limit')
        except (OSError, ValueError, TypeError, KeyError, subprocess.SubprocessError) as exc:
            save('INCOMPLETE: '+str(exc))
    return 2


if __name__ == '__main__':
    raise SystemExit(main())
