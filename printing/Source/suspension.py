"""A split hull, two crank shafts and a forked differential. +X is forward.
The suspension arms share the same 60-70.4 mm lateral band as the steering kit.
All mechanisms are in the assembled pose here. Mirroring preserves handedness.
"""

from functools import lru_cache
from math import asin, degrees, radians, sin

import moving
from common import box, cyl, hull, poly_xz, poly_yz, union
from steering import FRONT, REAR
from structure import AXLES, PADS, R, chassis

Z = 75.5
CENTER = (18, 0, Z)
KNEE = (-44, 0, 63.5)
BEAM = (-12, 0, Z)
SEAM = 89.9
PITCH = 36.5
JOURNAL = 5.80
LAP = 4.95
KEY = 7.04


def along_y(x, z, a, b, r, n=72, r2=None):
    return cyl(0, 0, a, b, r, n, r2).rotate((-90, 0, 0)).translate((x, 0, z))


def along_x(y, z, a, b, r):
    return cyl(0, 0, a, b, r, 72).rotate((0, 90, 0)).translate((0, y, z))


def handed(a, s):
    return a if s == 1 else a.mirror((0, 1, 0))


@lru_cache(None)
def case():
    shell = chassis()[0]
    for s in (1, -1):
        for x, z in PADS:
            shell = union(shell, box(x, s * 55, z, 7.1, 10, 7.1))
    # A small axial relief around the two crankshafts. Each crank seats on
    # the inside face of the tub. The cover can be dry fitted for inspection.
    shell = shell ^ box(0, 0, 105, 200, 119, 180)
    cover = shell.trim_by_plane((0, 0, 1), SEAM)
    tub = shell.trim_by_plane((0, 0, -1), -SEAM) - box(0, 0, 76, 76, 84, 34)
    # Fork journal, rear support. Relieve only the top 45 degrees of each bore.
    tub = union(tub, box(-23.7, 0, 70.9, 14.2, 19, 24.6))
    d = JOURNAL * 2**0.5
    tub = (
        tub
        - along_x(0, Z, -32, -15, JOURNAL)
        - poly_yz([(-d / 2, Z + d / 2), (0, Z + d), (d / 2, Z + d / 2)], -32, -15)
    )
    tub = (
        tub
        - along_y(18, Z, -63, 63, JOURNAL)
        - poly_xz(
            [(18 - d / 2, Z + d / 2), (18, Z + d), (18 + d / 2, Z + d / 2)], -64, 64
        )
    )
    # Square mortise for the front keeper. The 1 mm floor remains intact.
    tub -= box(-3.2, 0, 59, 6.5, 10.3, 5.8)
    return tub, cover


def crank(s):
    # The crown localizes contact between the two tines of the balance beam.
    a = union(
        hull(along_y(-12, Z, 31.4, 41.6, 3.22), along_y(18, Z, 31.4, 41.6, 6.8)),
        along_y(-12, Z, 31.4, 35.2, 3.85, 56, 5),
        along_y(-12, Z, 35.1, 37.9, 5),
        along_y(-12, Z, 37.8, 41.6, 5, 56, 3.85),
        along_y(18, Z, 31.4, 41.6, 8.35),
    ) - box(18, 36.5, Z, KEY + 0.30, 14, KEY + 0.30)
    return handed(a, s)


def equalizer():
    h = 5 + moving.GAP + 0.13
    # Thread the crowned ends into the slots before lowering the set.
    a = union(
        box(-12, 0, Z, 8.5, 80.4, 16.7),
        along_x(0, Z, -26.0, -15.9, JOURNAL - moving.GAP),
    )
    for s in [-1, 1]:
        a -= box(-12, 35 * s, Z, 11, 22, 2 * h)
        a -= along_x(15 * s, Z, -18, -5, 3.8)
    return a


def keeper():
    return union(
        box(-3.2, 0, 57.9, 6.18, 9.98, 2.6), box(-3.2, 0, 70.25, 8.4, 13.0, 22.5)
    )


def angle(q):
    # A rocker angle q lifts its aft crank follower by 30 sin(q).
    return degrees(asin(30 * sin(radians(q)) / PITCH))


def boss(p, r, lo, hi):
    return along_y(*p, lo, hi, r, 56)


def strut(p, q, r, lo, hi):
    return hull(boss(p, r, lo, hi), boss(q, r, lo, hi))


def end(x):
    return union(
        hull(
            *(
                along_y(x + i, 66.4 + j, 60, 70.4, 3.3, 36)
                for i in (-5.9, 5.9)
                for j in (-5.35, 5.35)
            )
        ),
        along_y(x, 66.4, 60, 70.4, 10),
    )


def cut(x):
    return box(x, 65, 66.4, 9.48, 15, 8.48)


def rocker(s):
    # Outer face down. Rear half-lap rotates over the inboard bogie boss.
    a, b = PADS
    f = (FRONT, 66.4)
    bar = union(
        boss(a, 10.35, 60, 70.4),
        boss(b, 10.35, 65.45, 70.4),
        strut(a, f, 4.57, 61.4, 70.4),
        end(FRONT),
        strut(a, b, 5.9, 65.45, 70.4),
        strut(a, (-16, 68.92), 5.24, 61.4, 70.4),
        strut((29, 74.1), (78, 68), 1.65, 60, 64.4),
    )
    bar -= cut(FRONT)
    # The integral stub enters the bearing from OUTSIDE after the coupled
    # cranks have been installed. Only its square end is bonded.
    bar = union(
        bar,
        along_y(18, Z, 41.65, 61, JOURNAL - moving.GAP),
        box(18, 36.88, Z, KEY, 10.12, KEY),
        hull(
            box(18, 31.85, Z, KEY, 0.14, KEY),
            box(18, 31.54, Z, KEY - 0.64, 0.08, KEY - 0.64),
        ),
    )
    bar -= boss(b, 5.55, 55, 74)
    return handed(bar, s)


@lru_cache(None)
def bogie(s):
    # Inboard face down. The existing wheel insert takes the same hex post.
    b = PADS[1]
    x = AXLES[1][0]
    c = (x, 34.8)
    rear = (REAR, 66.4)
    arm = union(
        end(REAR),
        boss(b, 10.35, 60, 60 + LAP),
        strut(b, rear, 5.36, 60, 60 + LAP),
        strut(b, c, 5.36, 60, 60 + LAP),
        strut((-69, 64.87), rear, 4.36, 60, 69.7),
        strut((-25, 48.6), c, 4.7, 60, 69.7),
        strut(c, (x, R), 4.4, 60, 69.5),
        boss(c, 5.5, 60, 70.6),
        along_y(x, R, 60, 73.15, 6.83),
        along_y(x, R, 60, 70, 7.30),
        along_y(x, R, 72.95, 74.6, 4.93),
        moving.keypost(72.61, 87).rotate((-90, 0, 0)).translate((x, 0, R)),
    )
    arm = arm - cut(REAR) - box(b[0], 65, b[1], 6.68, 15, 6.68)
    return handed(arm, s)


def axle(s):
    # Cap down. The small square tip bonds only to 22. The shoulder retains 21.
    x, z = PADS[1]
    pin = union(
        along_y(x, z, 70.8, 73.25, 8.25, 12),
        along_y(x, z, 64.95, 71.3, 5.55 - moving.GAP),
        box(x, 62.6, z, 6.38, 5.2, 6.38),
    )
    return handed(pin, s)
