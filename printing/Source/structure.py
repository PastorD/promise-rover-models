"""Rover body, side frames and attachment points, in millimeters."""

from math import cos, radians, sin

import numpy as np
from common import box, cyl, extr, hull, poly_yz, union
from moving import keypost

# z = height above ground in model mm
AXLES = [(91.2, 74.6), (-7.4, 74.6), (-97, 74.6)]
PADS = [(18, 75.5), (-44, 63.5)]
MAST = (56.5, -14.5, 93.0)
DRILL = (93, 10.50, 107.5)
R = 21.871362357355185


def rch(x, y, w, d, z0, z1, c):
    w /= 2
    d /= 2
    return extr(
        [
            (x + a, y + b)
            for a, b in [
                (w - c, d),
                (-w + c, d),
                (-w, d - c),
                (-w, -d + c),
                (-w + c, -d),
                (w - c, -d),
                (w, -d + c),
                (w, d - c),
            ]
        ],
        z0,
        z1,
    )


def arm(s):
    # Plane normal equals the printed post axis. Mirroring before placement maintains handedness.
    def disk(x, z, r, h, z0=0, n=48):
        return cyl(x, -s * z, z0, h, r, n)

    def beam(a, b, w, h):
        return hull(disk(*a, w / 2, h), disk(*b, w / 2, h))

    mid, back = PADS
    fw = (91.2, 58)
    rw = (-97, 58)
    arr = [
        beam(mid, fw, 8.7, 8.7),
        beam(mid, back, 8.5, 7.9),
        beam(back, rw, 7.8, 8.7),
        beam(back, (-7.4, 34.8), 7.7, 9.3),
        beam((-7.4, 34.8), (-7.4, R), 8.2, 9.5),
        disk(-7.4, 34.8, 5.25, 10.6),
        disk(-7.4, 34.8, 3.8, 11.6, 9.1),
    ]
    for x, z in [fw, rw]:
        arr.extend(
            [
                beam((x, R), (x, z), 8.4, 8.6),
                disk(x, z, 8, 10.5),
                disk(x, z, 6.45, 11.6, 9.8),
                disk(x, z, 4.95, 12.4, 11.3, 12),
                box(x, -s * (z + 8.5), 3.3, 6.44, 10, 6.6),
                box(x, -s * (z + 12.3), 3.7, 5.3, 3.9, 7.4),
                box(x, -s * (z - 10), 5, 10.9, 6, 10),
            ]
        )
    for x, track in AXLES:
        stop = track - 60 - 1.45
        arr.extend(
            [
                disk(x, R, 6.83, stop),
                disk(x, R, 7.30, min(stop - 2.3, 10)),
                disk(x, R, 4.93, stop + 1.45, stop - 0.2),
                keypost(stop - 0.54, stop + 13.85).translate((x, -s * R, 0)),
            ]
        )
    for x, z in PADS:
        arr.extend([disk(x, z, 8.24, 9.94), disk(x, z, 7.41, 11.2, 9.06)])
        for i in range(4):
            ang = radians(45 + 90 * i)
            arr.append(disk(x + 6 * cos(ang), z + 6 * sin(ang), 0.95, 11.8, 10.7, 8))
    for a, b in [(mid, fw), (mid, back), (back, rw), (back, (-7.4, 34.8))]:
        arr.append(
            beam(
                tuple(0.80 * np.array(a) + 0.20 * np.array(b)),
                tuple(0.24 * np.array(a) + 0.76 * np.array(b)),
                2.45,
                9.78,
            )
        )
    a = union(*arr)
    for x, z in PADS:
        a = a - box(x, -s * z, 5.5, 6.44, 6.44, 15)
    return [a]


def framekey():
    # 11.20 mm through the frame, 9.70 into the 10 mm blind recess.
    post = hull(box(0, 0, -0.86, 5.44, 5.44, 0.08), box(0, 0, -0.53, 6.16, 6.16, 0.06))
    return [
        union(post, box(0, 0, 9.77, 6.16, 6.16, 20.66), cyl(0, 0, 20, 22.14, 4.9, 8))
    ]


def generator():
    # Sloping pod. Aft face lies on bed. The end keys grow upwards.
    def slice_at(x, zc, w, h, c, dx):
        y = w / 2
        z = h / 2
        contour = [
            (a, b + zc)
            for a, b in [
                (-y + c, -z),
                (y - c, -z),
                (y, -z + c),
                (y, z - c),
                (y - c, z),
                (-y + c, z),
                (-y, z - c),
                (-y, -z + c),
            ]
        ]
        return poly_yz(contour, x, x + dx)

    a = hull(
        slice_at(-137.6, 109.5, 61, 39, 6, 0.1), slice_at(-86.1, 79.2, 61, 39, 6, 0.1)
    )
    # heat shield side rails + central spine
    for s in [-1, 1]:
        for z in [-9.4, 0, 9.4]:
            a = union(
                a,
                hull(
                    box(-137.1, 30.86 * s, 109.5 + z, 1.0, 2.95, 2.05),
                    box(-88, 30.86 * s, 80.7 + z, 1.9, 2.95, 2.05),
                ),
            )
        for y in [7.1, 14.2, 21.3]:
            a = union(
                a,
                hull(
                    box(-137.5, s * y, 129.3, 0.2, 2.15, 4.1),
                    box(-87.35, s * y, 99.8, 0.5, 2.15, 4.1),
                ),
            )
        a = union(a, box(-81.24, 19 * s, 78, 10.42, 6.18, 6.20))
    a = a - cyl(0, 0, -138, -134.3, 8.96, 48, 6.67).rotate((0, 90, 0)).translate(
        (0, 0, 109.5)
    )
    a = union(
        a,
        cyl(0, 0, -137.6, -133.7, 5.3, 36).rotate((0, 90, 0)).translate((0, 0, 109.5)),
    )
    return [a]


def chassis():
    a = [rch(-3, 0, 166, 96, 55, 95, 4)]
    for s in [-1, 1]:
        for x, z in PADS:
            a += [rch(x, s * 52.1, 17.4, 15.8, 55, z + 7.52, 1.6)]
        # Side and front service panels and ribs
        for x, w, top in [(-65, 19, 89), (-12, 40, 73), (54, 22, 89)]:
            a.append(rch(x, s * 50.3, w, 10.6, 55, top, 1.65))
        for i in range(6):
            a.append(box(-28.8 + i * 3, s * 55.5, 64.15, 1.4, 1.8, 13.6))
        for x in [-80, -55, -32, -8, 8, 29, 43, 68, 75]:
            a += [box(x, 48.6 * s, 76.3, 1.9, 2.2, 33.4)]
        a.append(rch(76, s * 39.8, 10.8, 12.6, 55, 94, 1.1))
        a.append(rch(80.7, s * 39.8, 3.6, 11.3, 55, 75, 1.05))
        for i in [-1, 0, 1]:
            for j in [-1, 0, 1]:
                a += [
                    box(82.68, 39.8 * s + i * 3, 69.0 + 3 * j, 1.72, 2.24, 2.24),
                    box(-65 + 3 * i, 55.76 * s, 82.9 + 3 * j, 2.24, 1.76, 2.24),
                ]
        a += [
            box(-81, s * 41.1, 104.5, 9, 10, 22),
            cyl(-81, 41.1 * s, 115, 118, 4.5, 40),
            cyl(-81, 41.1 * s, 117, 119, 4.5, 40, 5.9),
            cyl(-81, 41.1 * s, 118.9, 121, 5.9, 40),
            cyl(-81, 41.1 * s, 120, 123.6, 3.5, 28),
        ]
        a += [rch(-74.3, s * 40.7, 15.4, 10, 94, 106.7, 1)]
        # light deck bands
        a += [
            rch(-15, s * 45.6, 94, 2.5, 94, 96.4, 0.8),
            rch(75, s * 27.7, 5.8, 28, 94, 96, 1),
        ]
    a += [rch(79.75, 0, 3.5, 65.4, 55, 94, 1.14), rch(81.4, -20, 2.2, 15, 55, 81, 0.8)]
    for y in [-24, -16]:
        a.append(
            cyl(0, 0, 81.6, 83.2, 2.7, 16).rotate((0, 90, 0)).translate((0, y, 73.5))
        )
    # deck thermal housing and fine raised ribs
    a += [
        rch(-41, -30.4, 31, 23.6, 93.9, 109.1, 1.2),
        rch(-41, -30.4, 30.7, 23.4, 108.9, 110.6, 2.1),
    ]
    for i in range(7):
        a.append(rch(-52 + 3.6 * i, -30.4, 1.31, 20.8, 110.26, 111.54, 0.35))
    a += [
        rch(17, -29, 27, 17, 94.5, 97.35, 2),
        rch(-9, -31.3, 18, 13.3, 94.3, 96.35, 1.8),
    ]
    for x, y in [(10, -29), (22, -29), (-9, -31.3)]:
        a.append(cyl(x, y, 96, 98, 4.54, 12))
        a.append(cyl(x, y, 97.9, 98.8, 3.4, 12))
    # communication dish seated on a sloping support skirt
    a += [
        rch(-41, 34.6, 14, 16.5, 94, 101, 1),
        cyl(-41, 34.6, 100, 111, 6.1, 36),
        cyl(-41, 34.6, 110.7, 114, 6.1, 36, 8.9),
        cyl(-41, 34.6, 113.9, 116.2, 8.9, 36),
    ]
    a += [
        cyl(-23.4, 36, 93.7, 101, 5.5, 20),
        cyl(-23.4, 36, 101, 109, 5.46, 20),
        cyl(-23.4, 36, 108.99, 116.3, 5.46, 6, 12.64),
        cyl(-23.4, 36, 116.21, 118, 12.64, 6),
        cyl(-23.4, 36, 117.9, 118.62, 11.15, 6),
    ]
    for x in [-64, 31, 63]:
        for y in [-37, 39]:
            a += [cyl(x, y, 94, 96.4, 2.49, 12), cyl(x, y, 96.2, 97.35, 1.57, 6)]
    # two stops for drill in horizontal position
    a += [
        rch(-17, 16, 8, 11, 94.3, 101.18, 1),
        rch(45, 15.7, 5.04, 10, 94, 102.17, 1.1),
    ]
    # Wheel guard rails on the front bulkhead and unit divider on top.
    for y in [-30.4, 29.5, -8, 8]:
        a += [box(81.72, y, 75, 1.44, 1.7, 37)]
    a += [rch(-10, -2.6, 4.7, 78, 94, 97.32, 0.8)]
    # keep the foot surrounding the mast flat
    a = union(*a)
    for s in [-1, 1]:
        for x, z in PADS:
            a = a - box(x, 56 * s, z, 6.46, 12, 6.46)
        a = a - box(-81.5, 19 * s, 78, 11.54, 6.48, 6.5)
    # square pivot shoe socket, mast recess and relief below the free spindle
    a = a - box(69.5, 5.5, 92.28, 12.46, 7.86, 9.1)
    a = a - cyl(56.5, -14.5, 93, 99, 11.48, 80) - cyl(56.5, -14.5, 91.4, 94, 7.15, 64)
    # front cover relief / grooves
    for y in [-27.7, 26.8, -10.3, 10.4]:
        a = a - box(81.33, y, 76, 1.98, 1.22, 31.5)
    return [a]
