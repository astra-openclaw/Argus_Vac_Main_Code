"""Post-run metrics. Only the evaluator sees true simulated axle poses."""
from collections import deque
import math


def turn_episodes(trace):
    """Start on a turn edge. End at 12 cm net displacement or termination."""
    start, turns, previous = None, 0, None
    for q in trace:
        if start is not None and math.dist(start['pose'][:2], q['pose'][:2]) >= .12:
            yield start['t'], q['t'], turns, True
            start, turns = None, 0
        if q['state'] == 'REORIENT' and previous != 'REORIENT':
            if start is None:
                start = q
            turns += 1
        previous = q['state']
    if start is not None:
        yield start['t'], trace[-1]['t'], turns, False


def confined(trace, side=.75):
    """Longest contiguous period inside any axis-aligned square of this size."""
    # Moving min/max queues let each sample enter and leave only once.
    extrema = [(deque(), deque()) for _ in range(2)]
    left = 0
    best = (0., 0.)
    for i, q in enumerate(trace):
        for axis, (low, high) in enumerate(extrema):
            value = q['pose'][axis]
            while low and low[-1][1] >= value:
                low.pop()
            while high and high[-1][1] <= value:
                high.pop()
            low.append((i, value))
            high.append((i, value))
        while any(high[0][1]-low[0][1] > side for low, high in extrema):
            for low, high in extrema:
                for queue in (low, high):
                    if queue[0][0] == left:
                        queue.popleft()
            left += 1
        if q['t']-trace[left]['t'] > best[1]-best[0]:
            best = (trace[left]['t'], q['t'])
    return best


def corner_stats(trace):
    episodes = list(turn_episodes(trace))
    spins = [round(end-start, 6) for start, end, n, _ in episodes
             if n >= 3 and end-start >= 8.-1e-8]
    begin, end = confined(trace)
    return dict(long_spins=len(spins), spin_seconds=round(sum(spins), 3),
                longest_spin_s=max(spins, default=0.), confined_start_s=begin,
                confined_s=round(end-begin, 3),
                escape_entries=sum(q.get('escape', False) and
                                   (i == 0 or not trace[i-1].get('escape', False))
                                   for i, q in enumerate(trace)),
                shuttles_detected=next((q['shuttle_count'] for q in reversed(trace)
                                        if 'shuttle_count' in q), None))
