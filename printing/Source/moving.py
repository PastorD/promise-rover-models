"""Moving components in their print orientations. Dimensions are in millimeters."""

import itertools
from math import cos, pi, radians, sin, sqrt

import numpy as np
from common import CS, M, annulus, box, cyl, extr, hull, union, zpoly


# Local prints occupy +Z. A pair of nested 45 degree shoulders captures each rotor.
def keypost(z0, z1, af=7.10):
    return union(
        cyl(0, 0, z0, z1 - 0.33, af / sqrt(3), 6),
        cyl(0, 0, z1 - 0.34, z1, af / sqrt(3), 6, (af - 0.58) / sqrt(3)),
    )


GAP = 0.30


def captive(r=5.65, h=12.4, d=1.42, hexkey=True, *, wheel_hub=False):
    # Running clearance on the cylindrical lands. Allow extra wall-normal clearance on the slopes.
    gap = GAP
    b = h / 2
    z1 = b - d - 0.74
    z2 = b - 0.74
    z3 = b + 0.74
    z4 = b + d + 0.74
    inner = zpoly(
        [
            (0, 0),
            (r - 0.32, 0),
            (r, 0.38),
            (r, z1),
            (r + d, z2),
            (r + d, z3),
            (r, z4),
            (r, h - 0.38),
            (r - 0.32, h),
            (0, h),
        ],
        80,
    )
    R = r + gap
    # Extra axial space at the shoulders protects adjacent sliced layers.
    e = 0.15 if gap < 0.2 else gap * 0.5
    # Keep at least 1 mm between the tire and the axle shoulder by
    # flaring the entry bevel below the cylindrical bearing surface.
    flare, lead = (0.51, 0.54) if wheel_hub and gap < 0.35 else (0.37, 0.40)
    if wheel_hub and gap < 0.15:
        flare, lead = 0.64, 0.67
    bore = zpoly(
        [
            (0, -1),
            (R + flare, -1),
            (R + flare, 0),
            (R, lead),
            (R, z1 - e),
            (R + d, z2 - e),
            (R + d, z3 + e),
            (R, z4 + e),
            (R, h - 0.38),
            (R + 0.35, h),
            (R + 0.35, h + 1),
            (0, h + 1),
        ],
        80,
    )
    if hexkey:
        hole = union(
            cyl(0, 0, -0.5, 0.5, 4.86, 6, 7.4 / sqrt(3)),
            cyl(0, 0, 0, h + 0.1, 7.4 / sqrt(3), 6),
        )
        inner = inner - hole
    return inner, bore


def wheel():
    pin, bore = captive(wheel_hub=True)
    h = 27.6
    shell = annulus(
        [
            (z, 20.1 + 0.45 * sin(pi * z / h), 1.33, 2.0 * sin(z / h * 2 * pi))
            for z in [0, 2, 5, 9, 13.8, 18.6, 22.6, 25.6, 27.6]
        ]
        + [
            (27.6, 17.64, 0, 0),
            (26.7, 17.64, 0, 0),
            (26, 18.18, 0, 0),
            (14, 18.18, 0, 0),
            (0, 17.97, 0, 0),
        ],
        36,
        [(-0.375, 0), (-0.254, 0), (-0.161, 1), (0.161, 1), (0.254, 0), (0.375, 0)],
    )
    hub = cyl(0, 0, 0, 12.4, 9.52, 80)
    rib = []
    for j in range(6):
        t = j / 5
        q = radians(t * 24 - 8 * sin(pi * t))
        R = 8.5 + t * 10.6
        rib.append(
            cyl(
                R * cos(q),
                R * sin(q),
                0,
                10 + 10 * t - 2.45 * sin(t * pi),
                1.37 if j in [0, 5] else 1.11,
                20,
            )
        )
    spoke = union(*[hull(a, b) for a, b in itertools.pairwise(rib)])
    head = cyl(8.13, 0, 11, 13.2, 0.83, 8)
    rotor = (
        union(
            hub,
            shell,
            *[spoke.rotate((0, 0, 60 * i + 10)) for i in range(6)],
            *[head.rotate((0, 0, 60 * i + 40)) for i in range(6)],
        )
        - bore
    )
    return [pin, rotor]


def coupon():
    pin, bore = captive(wheel_hub=True)
    tab = union(cyl(0, 0, 0, 12.4, 9.52, 80), box(11, 0, 2, 8, 7, 4)) - bore
    return [pin, tab]


def testkey():
    return [union(cyl(0, 0, 0, 2.4, 7.2, 8), keypost(2.35, 14.8))]


def mast():
    inner, bore = captive(hexkey=False)
    foot = (
        union(
            cyl(0, 0, 0, 5, 11.2, 80),
            cyl(0, 0, 4.92, 9, 11.2, 80, 9.54),
            cyl(0, 0, 8.5, 12.4, 9.54, 80),
        )
        - bore
    )
    stem = union(
        inner,
        cyl(0, 0, 11.6, 15.9, 4.93, 64),
        cyl(0, 0, 15, 16.4, 4.94, 64, 6.2),
        cyl(0, 0, 16.39, 20, 6.2, 64, 4.4),
        cyl(0, 0, 19.8, 61.9, 4.4, 64),
        cyl(0, 0, 55.8, 58.6, 4.4, 64, 6.86),
        cyl(0, 0, 58.56, 64, 6.86, 64),
        box(0, 0, 66.1, 6.14, 6.14, 5),
    )
    return [foot, stem]


# In common coordinates the two lenses face the front at +X.
def camera():
    # assembled local origin at bottom of head, with the square dowel below
    p = [(-6.9, -13), (0.6, -20.6), (6.6, -20.6), (6.6, 20.6), (0.6, 20.6), (-6.9, 13)]
    a = extr(p, 0, 12.2)
    a = a - box(6.1, 0, 5.9, 3.3, 12, 6)
    a = union(a, cyl(2.98, 0, 2.7, 9.1, 3.04, 40), cyl(2.98, 0, 5.1, 6.3, 3.5, 40))
    for s in [1, -1]:
        lens = zpoly(
            [
                (0, 2.7),
                (3.7, 2.7),
                (3.7, 8.2),
                (3.1, 8.8),
                (3.1, 10.5),
                (3.5, 10.95),
                (3.5, 12.1),
                (2.4, 12.1),
                (2.4, 11.1),
                (0, 11.1),
            ],
            48,
        )
        a = union(a, lens.rotate((0, 90, 0)).translate((0, 16.2 * s, 6.05)))
        a = a - box(6.7, s * 10, 6, 1.6, 1.6, 7.9)
    a = a - box(0, 0, 2.07, 6.42, 6.42, 5.6)
    return [a]


# Swing boom lies in its print plane, x is the length and -y is up on the built rover.
def boom():
    pin, bore = captive()
    root = cyl(0, 0, 0, 12.4, 9.82, 80)
    rail = box(-65.4, 0, 4.50, 117.2, 10.5, 9)
    top = box(-65, -4.04, 9.85, 116, 2.35, 3.1)
    lower = box(-65, 4.04, 9.85, 116, 2.35, 3.1)
    drive = box(-109, -0.65, 6.5, 24, 13.7, 13)
    a = union(
        root,
        rail,
        top,
        lower,
        drive,
        box(-123, -0.7, 5.75, 6, 11.9, 11.5),
        box(10, 0, 6.2, 6.4, 12.4, 12.4),
    )
    for x in [-92, -66, -30, -9]:
        a = union(a, box(x, 0, 6, 3, 11.5, 12))
    for x in [-84, -48, -19]:
        a = a - extr(
            [(x - 6, -2.42), (x + 5, -2.42), (x + 8, 2.42), (x - 3, 2.42)], -1, 14
        )
    for i in range(6):
        a = union(a, box(-118 + i * 3.5, -0.65, 13.3, 1.5, 10, 1.2))
    # Rear-facing flat in the end block, with relief under the moving core of the bit
    a = a - cyl(0, 0, 11.6, 14, 3.45, 48).rotate((0, 90, 0)).translate((0, 0, 6.2))
    return [pin, a - bore]


def bit():
    inner, bore = captive(2.85, 8.4, 0.96, False)
    shell = cyl(0, 0, 0, 8.4, 5.96, 48) - bore
    # Two shallow helical flights wrap the solid shaft.
    shaft = union(
        inner,
        cyl(0, 0, 8, 10.4, 2.60, 48),
        cyl(0, 0, 10.35, 11.5, 2.59, 48, 3.58),
        cyl(0, 0, 11.45, 13.4, 3.58, 48),
        cyl(0, 0, 13.34, 22.5, 2.27, 48),
        cyl(0, 0, 22.49, 24.2, 2.27, 24, 1.05),
    )
    fin = M.extrude(
        CS(np.array([[1.87, -1.1], [2.96, -0.71], [2.96, 0.71], [1.87, 1.1]])),
        8.9,
        80,
        405.0,
    ).translate((0, 0, 13.28))
    shaft = union(shaft, fin, fin.rotate((0, 0, 180)))
    return [shell, shaft]


# Stanchion prints flat. Its tenon enters the socket just behind the nose of the chassis.
def bracket():
    a = union(
        extr(
            [
                (-32, 12.5),
                (-32, 4.5),
                (-15, -4),
                (-2, -6.8),
                (3, -6.8),
                (6, 4),
                (-16, 12.5),
            ],
            0,
            7.4,
        ),
        cyl(0, 0, 0, 7.4, 7.75, 56),
        cyl(0, 0, 7.1, 8.7, 4.93, 48),
        keypost(7.3, 21.1),
        box(-23.5, 15.68, 3.70, 12.16, 7.58, 7.40),
    )
    a = a - extr([(-26, 6), (-14, 0.8), (-10, 3.6), (-21, 8.2), (-26, 8.2)], -1, 8.5)
    return [a]
