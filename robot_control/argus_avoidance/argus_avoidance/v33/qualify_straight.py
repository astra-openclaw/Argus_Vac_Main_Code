"""One local, motor-supply-disconnected trial. No powered mode or web route."""
import argparse
from collections import Counter
import os
import json
from pathlib import Path
import subprocess
import time

from ..heading_replay import Replay
from .control import Control
from .manual import ManualMega, RawSensors
from .mega import MegaError
from .sensors import points_packet
from .straight_run import StraightRun

DEVICE = '/dev/serial/by-id/usb-1a86_USB_Serial-if00-port0'


class ZeroMega(ManualMega):
    """Final transport barrier; S/Q/A/D all carry exactly two integer zeros."""
    def _request(self, command, boot, epoch, sequence, left=0, right=0):
        if command not in ('S', 'Q', 'A', 'D') or any(
                type(v) is not int or v != 0 for v in (left, right)):
            raise MegaError('Nonzero or invalid qualification frame')
        reply = super()._request(command, boot, epoch, sequence, 0, 0)
        if reply[4:] != (0, 0):
            raise MegaError('Nonzero acknowledgement')
        self.last_ack = reply
        return reply


class IsolatedAuthority:
    def __init__(self, motor, healthy):
        if type(motor) is not ZeroMega:
            raise TypeError('Zero-only transport required')
        self.motor, self.healthy = motor, healthy
        self.armed = self.used = False
        self.wheels = (0, 0)
        self.acks = 0
        self.boot = None
        self.stop()

    def verify(self):
        if not self.motor.link_current():
            raise MegaError('USB ownership lost')
        identity = self.motor.stopped_identity()
        if identity != self.motor.confirmed_stop or identity[0] != self.boot:
            raise MegaError('Stopped identity changed')

    def arm(self):
        if self.used or not self.healthy():
            raise MegaError('Qualification not ready')
        self.used = True
        self.verify()
        if self.motor.arm()[0] != self.boot:
            raise MegaError('Boot changed while arming')
        self.armed = True

    def drive(self, left, right):
        if not self.armed or (left,right) != (10,10) or not self.healthy():
            raise MegaError('Unexpected intent or guard lost')
        self.motor.drive(0, 0)
        self.acks += 1

    def stop(self):
        self.armed = False
        self.motor.stop()
        if self.boot is None:
            self.boot = self.motor.confirmed_stop[0]
        self.verify()


class Qualification(StraightRun):
    """Use the actual USB protocol in place of SimMotor, always at zero."""
    def __init__(self, motor, healthy):
        super().__init__()
        self._motor = IsolatedAuthority(motor, healthy)
        self._control = Control(self._motor, lambda mode: mode == 'auto', self._clock)
        self._epoch = self._control.epoch

    def status(self):
        state = super().status()
        state.pop('simulated_wheels')
        state['last_ack'] = self._motor.motor.last_ack[0]
        state['targets'] = self._motor.motor.last_ack[4:]
        state.update(simulation=False, zero_only=True, acks=self._motor.acks)
        return state


def inactive(unit):
    return subprocess.check_output(
        ['systemctl','show',unit,'-p','ActiveState','--value'], text=True,
        timeout=1).strip() == 'inactive'


# Separate from the C1 first-revolution watchdog and all motion deadlines.
DISARMED_READY_SECONDS = 6.0


def wait_disarmed(sensors, motor, *, clock=time.monotonic, sleep=time.sleep):
    """Require three adjacent complete revolutions before creating a trial."""
    if motor.session is not None or motor.confirmed_stop is None:
        raise MegaError('Disarmed Stop required')
    started = clock()
    deadline = started + DISARMED_READY_SECONDS
    checked = 0
    last = count = 0
    missing = Counter()
    issue = 'waiting for first sweep'
    while clock() < deadline:
        if not motor.link_current() or motor.session is not None or motor.confirmed_stop is None:
            raise MegaError('Disarmed USB ownership lost')
        if sensors.reader.error:
            raise RuntimeError(sensors.reader.error)
        detail = sensors.reader.detail
        try:
            sensors.jpeg()
            packet = points_packet(detail, 7.5, clock())
        except OSError as error:
            count, issue = 0, str(error)
        else:
            seq = packet['sequence']
            if type(seq) is not int or seq <= 0 or seq < last:
                raise RuntimeError('Invalid or reset sweep sequence')
            if seq != last:
                if seq != last + 1:
                    count = 0
                last = seq
                checked += 1
                # Discard all advisory votes. Only input validity matters here:
                # detecting an obstacle is not a sensor failure.
                result = Replay().compare(packet, 0.)
                issue = result['reason']
                missing.update(result.get('missing', ()))
                if ('conservative' not in result or detail.sweep.nodes < 100
                        or clock() - detail.sweep.started > .300):
                    count = 0
                else:
                    count += 1
                    issue = f'{count}/3 consecutive complete'
                    if count == 3 and clock() < deadline:
                        print('disarmed ready', last, 'checked', checked,
                              'seconds', round(clock()-started, 3), 'missing bins', dict(missing))
                        return last
        sleep(.005)
    raise RuntimeError(f'Disarmed readiness timeout: {issue}; checked {checked}; missing bins: {dict(missing)}')


def run():
    if not all(inactive(x) for x in ('argus-manual33.service','argus-bridge.service')):
        raise RuntimeError('Release manual and legacy ownership first')
    profile = json.loads(Path('../avoidance/.state/roam.json').read_text())
    if tuple(profile[k] for k in ('front_deg','sensor_x','sensor_y')) != (7.5,.08,0.):
        raise RuntimeError('Profile mismatch')
    if os.path.realpath(profile['lidar']) == os.path.realpath(DEVICE):
        raise RuntimeError('USB identity conflict')
    sensors = RawSensors(profile)
    motor = ZeroMega(DEVICE, timeout=.10)
    trial = None
    try:
        time.sleep(3)
        motor.stop()
        if motor.stopped_identity() != motor.confirmed_stop:
            raise MegaError('Startup identity mismatch')
        sensors.start()
        def condition():
            if not motor.link_current():
                return 'Mega USB disconnected'
            if sensors.reader.error:
                return sensors.reader.error
            try:
                sensors.jpeg()
            except OSError:
                return 'camera offline or stale'
            try:
                points_packet(sensors.reader.detail, 7.5, time.monotonic())
            except OSError:
                return 'missing or stale revolution'
            return None
        def healthy():
            return condition() is None
        last = wait_disarmed(sensors, motor)
        if not healthy():
            raise RuntimeError('Sensor lost during handoff')
        trial = Qualification(motor, healthy)
        print('preflight stopped',trial.status())
        first = time.monotonic()
        trial.readiness(healthy(),first)
        trial.start()
        while time.monotonic()-first < 2.1:
            if trial.status()['phase'] not in ('forward','assessing'):
                break
            if not healthy():
                trial.stop('sensor_or_link_lost')
                break
            t = time.monotonic()
            packet = points_packet(sensors.reader.detail, 7.5, t)
            if packet['sequence'] != last:
                if packet['sequence'] != last + 1:
                    trial.stop('sequence_gap')
                    break
                last = packet['sequence']
                trial.readiness(True,t)
                trial.observe(packet,t)
                print('sweep',last,trial.status())
            time.sleep(.005)
        trial.close()
        trial._motor.verify()
        state = trial.status()
        print('terminal',state)
        if (state['reason']!='time_limit' or state['phase']!='stopped'
                or state['acks']<2 or state['acks']!=state['commands']):
            raise RuntimeError('No complete qualification')
    finally:
        try:
            if trial is not None:
                trial.close()
        finally:
            try:
                motor.close()
            finally:
                sensors.close()
    print('PASS zero only; USB closed')


if __name__ == '__main__':
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('--supervised-power-disconnected',action='store_true',required=True)
    parser.parse_args()
    run()
