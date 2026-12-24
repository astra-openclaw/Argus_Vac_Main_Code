"""Read-only on the Pi. Exercise StraightRun with a simulated motor ONLY."""
import http.client
import json
import socket
import ssl
import threading
import time

from .straight_run import StraightRun


def main():
    ctx = ssl.create_default_context(cafile='private/server.crt')
    running = threading.Event()
    running.set()
    trial = StraightRun()
    start = time.monotonic()
    last = None
    con = http.client.HTTPSConnection('10.42.0.1', 8833, context=ctx, timeout=.20)
    try:
        trial.readiness(running.is_set(),start)
        trial.start()
        while time.monotonic()-start < 2.1:
            if trial.status()['phase'] not in ('assessing', 'forward'):
                break
            t = time.monotonic()
            con.request('GET','/points',headers={'X-Argus-Direct':'1'})
            response = con.getresponse()
            if response.status != 200:
                trial.stop('sensor_unavailable')
                break
            if con.sock and hasattr(socket, 'TCP_QUICKACK'):
                con.sock.setsockopt(socket.IPPROTO_TCP, socket.TCP_QUICKACK, 1)
            packet = json.loads(response.read(262145))
            # A repeated read of the same revolution never renews a deadline.
            if type(packet.get('sequence')) is not int:
                trial.stop('invalid_sequence')
                break
            if last is None:
                last = packet['sequence']  # Warm TLS; no consensus credit.
            elif packet['sequence'] != last:
                last = packet['sequence']
                trial.readiness(running.is_set(),t)
                received = time.monotonic()
                trial.observe(packet,t)
                print(last, packet['age_ms'], round(1000*(received-t)), round(1000*(time.monotonic()-received)), trial.status())
            time.sleep(.01)
    except (ValueError, TypeError, KeyError, OSError, http.client.HTTPException):
        trial.stop('sensor_fault')
    finally:
        trial.close()
        con.close()
        running.clear()
        print('closed',trial.status())


if __name__ == '__main__':
    main()
