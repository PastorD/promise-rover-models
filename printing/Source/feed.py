"""Sliding TRIDENT display drill. Local +X feeds forward, then down after a 90° lift."""

import moving
from common import box, cyl, poly_yz, union
from structure import DRILL

# Offset of the bit axis from the rail print face. The bit is part 10.
BIT_HEIGHT = 23.12
TOP = 29.65
STROKE = DRILL[2] - (13.2 + 24.2)
LOCK = -20


def guide():
    inner, bore = moving.captive()
    # Fixed male dovetail. The lead clears the hex insert on the outer face.
    track = poly_yz(
        [
            (-3.23, 12.15),
            (3.23, 12.15),
            (3.23, 13.65),
            (5.08, 15.54),
            (5.08, 16.36),
            (-5.08, 16.36),
            (-5.08, 15.54),
            (-3.23, 13.65),
        ],
        -98,
        8.9,
    )
    beam = union(
        cyl(0, 0, 0, 12.4, 9.82, 80),
        box(-54, 0, 6.2, 97, 10.46, 12.4),
        box(-98, 0, 6.2, 10, 11.8, 12.4),
        track,
    )
    # No dovetail over the central spindle.
    beam -= box(0, 0, 15, 19, 14, 5.2)
    beam -= cyl(LOCK, 0, 3.9, 18, 2.29, 48)
    for x in (-78, -52, -34):
        beam -= box(x, 0, 5.5, 11, 4.48, 13.2)
    return [inner, beam - bore]


def slide():
    g = moving.GAP
    # Bed is the outboard face. The channel is open at both ends.
    w = 3.23 + g
    v = 5.08 + g
    z = 13.65 - g * 0.43
    track = poly_yz(
        [
            (-w, 11.5),
            (w, 11.5),
            (w, z),
            (v, z + 1.89),
            (v, 16.36 + g),
            (-v, 16.36 + g),
            (-v, z + 1.89),
            (-w, z),
        ],
        -106,
        16,
    )
    base = 12.4 + g
    beam = box(-44.4, 0, (TOP + base) / 2, 115.2, 14.5, TOP - base) - track
    for x in [LOCK, LOCK - STROKE]:
        beam -= cyl(x, 0, 11, 31, 2.32, 48)
    for x in (-76, -57, -38):
        beam -= box(x, 0, 27.4, 11.5, 5.2, 6.9)
    # Seat the outer ring on the front face, leaving the central spindle free.
    beam -= cyl(0, 0, 11, 15, 3.55, 56).rotate((0, 90, 0)).translate((0, 0, BIT_HEIGHT))
    return beam


def key():
    return union(
        cyl(LOCK, 0, TOP, TOP + 3.6, 5.55, 8),
        cyl(LOCK, 0, 5.15, TOP + 0.4, 2.12, 48),
        cyl(LOCK, 0, 4.7, 5.2, 1.71, 48, 2.12),
    )


def pose(t):
    return t.rotate((-90, 0, 0)).translate(DRILL)
