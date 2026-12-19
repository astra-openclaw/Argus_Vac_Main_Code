"""Frozen offline evaluation layouts, in metres and CCW radians."""

from dataclasses import replace
import math

from .rooms_v2 import Room


_GALLEY = Room(
    'galley-a', 4.80, 3.65,
    ((0., 0., 3.85, .64),          # long counter
     (1.05, 1.44, 3.32, 2.24),     # island; 80 cm working aisle to the south
     (4.08, 1.75, 4.80, 2.48),     # fridge offset from the end of the island
     (1.93, 3.21, 4.80, 3.65)),    # shallow pantry units
    ((.78, 3.11, .13),),           # bin
    (.52, 1.13, -.07))

_OFFICE = Room(
    'office-a', 4.25, 4.90,
    ((0., 1.25, .72, 3.20),        # opposing, staggered workstations
     (3.50, .45, 4.25, 2.30),
     (1.55, 2., 2.38, 3.54),       # freestanding filing bank
     (0., 4.46, 1.45, 4.90)),      # bookcase
    ((3.17, 3.12, .04), (3.90, 3.12, .04),  # high table legs
     (3.17, 4.06, .04), (3.90, 4.06, .04)),
    (1.13, 3.78, -1.48))

_ALCOVE = Room(
    'alcove-a', 5., 4.35,
    ((1.04, 3.87, 3.38, 4.35),     # U-shaped storage, unequal returns
     (1.04, 1.97, 1.50, 3.87),
     (2.72, 2.28, 3.38, 3.87),
     (4.29, .84, 5., 2.92),        # bench
     (.55, 0., 1.95, .84)),        # loveseat
    ((3.15, 1.14, .175),),         # round planter
    (2.07, 3.29, -1.45))


CASES = {
    'galley-a': _GALLEY,
    'galley-b': replace(_GALLEY, name='galley-b', start=(3.72, 2.83, math.pi - .04)),
    'office-a': _OFFICE,
    'office-b': replace(_OFFICE, name='office-b', start=(2.84, .74, 1.78)),
    'alcove-a': _ALCOVE,
    'alcove-b': replace(_ALCOVE, name='alcove-b', start=(4.14, .46, 2.12)),
}
