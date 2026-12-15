"""PROMISE 1:12 four-corner steering, in mm. X points forward, Y left, Z up.
Part 03 prints inside face down, 11 cap down, 12 inside face down.
Each corner uses identical parts 11 and 12. The side frames are handed.
"""

from math import cos, radians, sin, sqrt

import moving
import numpy as np
from common import box, cyl, extr, hull, union
from marks import mark
from moving import captive, keypost
from structure import AXLES, PADS, R

PIVOT = AXLES[0][1] + 27.6 / 2
# Tongue upper surface bears against the roof of the 8.48 mm high slot.
CAP = 66.4 + 8.48 / 2
HEIGHT = 14.4
ARM_TOP = 54.0
ARM_INNER = 62.0
FRONT, REAR = AXLES[0][0], AXLES[2][0]
STATIONS = {"FL": (FRONT, 1), "FR": (FRONT, -1), "RL": (REAR, 1), "RR": (REAR, -1)}


def arm_socket(x, y):
    return box(x, y, 5, 9.48, 8.48, 14)


def steering_frame(side):
    """Print as a flat mirrored frame with one center axle and two open sockets."""

    def disk(x, z, r, h, start=0, n=56):
        return cyl(x, -side * z, start, h, r, n)

    def beam(a, b, w, h):
        return hull(disk(*a, w / 2, h), disk(*b, w / 2, h))

    a, b = PADS
    c = (AXLES[1][0], 34.8)
    front, back = (FRONT, 66.4), (REAR, 66.4)
    ribs = [
        (a, front, 8.7, 8.7),
        (a, b, 8.5, 7.9),
        (b, back, 8.15, 8.7),
        (b, c, 7.7, 9.3),
    ]
    parts = [beam(*q) for q in ribs]
    for p, q, _, _ in ribs:
        parts.append(
            beam(
                0.8 * np.array(p) + 0.2 * np.array(q),
                0.24 * np.array(p) + 0.76 * np.array(q),
                2.45,
                9.78,
            )
        )
    parts.extend(
        [beam(c, (c[0], R), 8.2, 9.5), disk(*c, 5.25, 10.6), disk(*c, 3.8, 11.6, 9.1)]
    )
    x, track = AXLES[1]
    stop = track - 60 - 1.45
    parts.extend(
        [
            disk(x, R, 6.83, stop),
            disk(x, R, 7.3, 10),
            disk(x, R, 4.93, stop + 1.45, stop - 0.2),
            keypost(stop - 0.54, stop + 13.85).translate((x, -side * R, 0)),
        ]
    )
    for x, z in PADS:
        parts.extend([disk(x, z, 8.24, 9.94), disk(x, z, 7.41, 11.2, 9.06)])
        for i in range(4):
            t = radians(45 + 90 * i)
            parts.append(disk(x + 6 * cos(t), z + 6 * sin(t), 0.95, 11.8, 10.7, 8))
    # Rounded rectangular sockets. A 10.4 mm flat land sets the wheel track.
    for x, z in [front, back]:
        parts.append(
            hull(
                *[
                    disk(x + i, z + j, 3.3, 10.4)
                    for i in (-5.9, 5.9)
                    for j in (-5.35, 5.35)
                ]
            )
        )
        parts.append(disk(x, z, 10.0, 8.3))
    frame = union(*parts)
    for x, z in PADS:
        frame -= box(x, -side * z, 5.5, 6.44, 6.44, 15)
    for x, z in [front, back]:
        frame -= arm_socket(x, -side * z)
    return [frame]


def swivel():
    """Print in place. The neck is fixed, and the captive spindle carries part 12."""
    inner, bore = captive(r=6.35, h=HEIGHT, d=1.5, hexkey=False)
    # The axis is above the middle of the tire. Positive print Y is inboard.
    # 10.40 mm of engagement from the shoulder to the far face.
    tongue = extr(
        [
            (-4.6, 17.8),
            (4.6, 17.8),
            (4.6, 28.0),
            (4.20, 28.40),
            (-4.20, 28.40),
            (-4.6, 28.0),
        ],
        0,
        8.20,
    )
    neck = extr(
        [(-6.95, 18), (6.95, 18), (8.6, 6), (8.6, 0), (-8.6, 0), (-8.6, 6)], 0, 11.9
    )
    ring = union(
        cyl(0, 0, 0, HEIGHT, 10.5, 80),
        cyl(0, 0, 0, 2.15, 11, 80),
        cyl(0, 0, 11.75, 12.4, 10.5, 80, 11),
        cyl(0, 0, 12.35, HEIGHT, 11, 80),
    )
    # Coplanar land and pin collar are printed on the same layer. Wheel
    # load goes from the carrier directly into the housing via the land.
    shoulder = CAP - ARM_TOP
    land = cyl(0, 0, HEIGHT - 0.15, shoulder, 9.6, 96) - cyl(
        0, 0, HEIGHT - 0.30, shoulder + 0.2, 7.6, 96
    )
    label = mark(round(10 * moving.GAP)).translate((0, 14.45, 11.9))
    housing = union(ring, tongue, neck, land, label) - bore
    d = 7.02 / sqrt(2)
    spindle = union(
        inner,
        cyl(0, 0, HEIGHT - 0.88, shoulder, 6.10, 80),
        cyl(0, 0, shoulder - 0.25, shoulder + 7.87, d, 4),
        cyl(0, 0, shoulder + 7.86, shoulder + 8.20, d, 4, d - 0.40),
    )
    return [housing, spindle]


def carrier():
    """L-shaped knuckle. Bed +Z is outboard. Diamond roof prints at 45 degrees."""
    depth = PIVOT - ARM_INNER
    mount = AXLES[0][1] - ARM_INNER
    stop = mount - 1.45
    # The main web lies on the bed. The gusset grows inside the tire gap.
    lug = cyl(0, -R, 0, 9.3, 7.4, 64)
    web = hull(cyl(0, -R, 0, 8.5, 5.45, 56), box(0, -48, 4.25, 12.6, 9, 8.5))
    beam = extr(
        [
            (-6.3, -45.8),
            (6.3, -45.8),
            (7.45, -47.15),
            (7.45, -52.65),
            (6.1, -54),
            (-6.1, -54),
            (-7.45, -52.65),
            (-7.45, -47.15),
        ],
        0,
        depth + 8.25,
    )
    gusset = hull(box(0, -45.94, 5.65, 10.3, 1, 10.8), box(0, -41.2, 5.65, 10, 1, 6.7))
    part = union(
        lug,
        web,
        beam,
        gusset,
        cyl(0, -R, 8.2, stop, 6.83, 56),
        cyl(0, -R, stop - 0.2, mount, 4.93, 56),
        keypost(stop - 0.54, stop + 13.85).translate((0, -R, 0)),
    )
    # Through cut so there is no trapped support. Small mouth chamfer guides the key.
    opening = 7.3 / sqrt(2)
    hole = union(
        cyl(0, 0, 44.2, 55.4, opening, 4),
        cyl(0, 0, 53.56, 54.1, opening, 4, opening + 0.55),
    )
    part -= hole.rotate((90, 0, 0)).translate((0, 0, depth))
    return [part]


def test_socket():
    """Same cross-section as the frame end. Use either face for the tab."""
    return [
        hull(*[cyl(i, j, 0, 10.4, 3.3, 32) for i in (-5.9, 5.9) for j in (-5.35, 5.35)])
        - arm_socket(0, 0)
    ]


def pose(obj, name, corner, steering=0, roll=0):
    """World placement for one corner. Turn about the global vertical after roll."""
    x, s = STATIONS[corner]
    if name in ("case", "pin"):
        m = obj.rotate((180, 0, 0)).translate((0, 0, CAP))
    elif name == "carrier":
        m = obj.rotate((-90, 0, 0)).translate((0, ARM_INNER - PIVOT, 0))
    else:
        m = (
            obj.rotate((-90, 0, 0))
            .rotate((0, roll if name == "tire" else 0, 0))
            .translate((0, AXLES[0][1] - PIVOT, R))
        )
    yaw = 0 if name == "case" else steering
    return m.rotate((0, 0, (180 if s < 0 else 0) + yaw)).translate((x, s * PIVOT, 0))
