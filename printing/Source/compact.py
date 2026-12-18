"""Fixed and roll-only bodies. All dimensions are assembled mm at 1:12."""

from functools import lru_cache

from common import box, cyl, hull, poly_xz, union
from structure import AXLES, MAST, PADS, R, arm, chassis, rch


def lug(x, z, s, g=0):
    # Flat shoulders clock the frame. The lower point prints without scaffolding.
    pts = [
        (x + dx, z + dy)
        for dx, dy in [
            (-4 - g, 3.6 + g),
            (4 + g, 3.6 + g),
            (4 + g, -1.6 - g),
            (0, -5.6 - 1.42 * g),
            (-4 - g, -1.6 - g),
        ]
    ]
    return poly_xz(pts, 58, 67.6 if not g else 74).scale((1, s, 1))


@lru_cache(None)
def body():
    """Short shrouded generator and fixed instrument package share the hull footprint."""
    fill = [
        chassis()[0],
        box(69.5, 5.5, 91, 13.4, 8.1, 8),
        cyl(*MAST[:2], 90, 98, 12, 40),
    ]
    for s in [-1, 1]:
        fill.append(box(-81, s * 19, 78, 12, 7, 7))
        for x, z in PADS:
            fill.extend([box(x, s * 55, z, 7, 10, 7), lug(x, z, s)])

    # Rise at ~45 degrees at the underside. Wide ridges survive reduction.
    def panel(x, z):
        return rch(x, 0, 3, 60, z, z + 33, 1)

    fill.append(hull(panel(-85.4, 56), panel(-126.5, 98)))
    for i in range(-3, 4):
        fill.append(
            hull(
                box(-126.4, 8 * i, 132, 3.2, 3.8, 6), box(-84.8, 8 * i, 89, 3.2, 3.8, 6)
            )
        )
    for s in (-1, 1):
        for j in (0, 10, 20):
            fill.append(
                hull(
                    box(-84.85, s * 29.9, 66 + j, 3.5, 4.5, 3.4),
                    box(-126.33, s * 29.9, 108 + j, 3.3, 4.5, 3.4),
                )
            )
    # Instrument mast and camera. Tapered skirt supports the wide head.
    x, y = MAST[:2]
    fill.extend(
        [
            cyl(x, y, 96, 106, 11, 40, 7),
            cyl(x, y, 105, 153, 5.4, 40),
            hull(rch(x, y, 9, 10, 141, 142, 2), rch(x, y, 16, 41, 158, 159, 3)),
            rch(x, y, 16, 41, 157.8, 169.2, 2),
        ]
    )
    for d in [-14.7, 14.7]:
        fill.append(
            cyl(0, 0, 6.6, 11.6, 4.65, 32)
            .rotate((0, 90, 0))
            .translate((x, y + d, 163.5))
        )
    # Fixed drill in the transport position. Front overhang is braced from below.
    fill.extend(
        [
            rch(-6, 15, 28, 12, 94.5, 115, 1.5),
            rch(26, 15, 61, 12, 94, 105, 2),
            rch(37, 15, 107, 12, 101, 112.4, 1),
            poly_xz([(55, 94), (76, 94), (90, 105), (90, 111), (55, 111)], 8, 22),
            cyl(0, 0, 86, 97, 6.5, 32).rotate((0, 90, 0)).translate((0, 15, 106.5)),
            cyl(0, 0, 96, 113, 3.7, 28).rotate((0, 90, 0)).translate((0, 15, 106.5)),
        ]
    )
    for i in range(3):
        fill.append(
            cyl(0, 0, 98 + i * 4.8, 100.2 + i * 4.8, 4.95, 24)
            .rotate((0, 90, 0))
            .translate((0, 15, 106.5))
        )
    for i in range(4):
        fill.append(box(-15 + i * 6.1, 15, 115, 3.2, 11, 3.8))
    # Taper the hanging end of the tool back to the nose.
    fill.append(poly_xz([(80, 71), (112.7, 105), (97, 107), (80, 103)], 10.3, 19.7))
    return union(*fill)


@lru_cache(None)
def runner(s):
    a = arm(s)[0].rotate((-90 * s, 0, 0)).translate((0, 60 * s, 0))
    for x, z in PADS:
        a = union(a, box(x, 65.6 * s, z, 8.4, 11.2, 8.4)) - lug(x, z, s, 0.16)
    return a


def tire():
    """Closed tread with six proud spokes. A flat chord puts all wheels on the bed."""
    b = [
        cyl(0, 0, 0, 27.6, 20.0, 72),
        cyl(0, 0, 23, 27.6, R, 72),
        cyl(0, 0, 0, 4, R, 72),
    ]
    for i in range(24):
        b.append(box(20, 0, 14, 3.74, 3.75, 23).rotate((0, 0, 15 * i)))
    a = union(*b) - cyl(0, 0, 23.4, 30, 16.6, 60)
    return union(
        a,
        cyl(0, 0, 21.4, 28.8, 7.45, 32),
        cyl(0, 0, 25, 29.8, 4.9, 6),
        *(box(11.5, 0, 24.4, 14, 4, 5.3).rotate((0, 0, 60 * i + 15)) for i in range(6))
    )


@lru_cache(None)
def display():
    solids = [body()]
    for s in (1, -1):
        # Extra thickness at the fixed joints eliminates concealed sockets.
        for x, z in PADS:
            solids.append(
                cyl(0, 0, 56, 71.2, 6.8, 32)
                .rotate((-90 * s, 0, 0))
                .translate((x, 0, z))
            )
        solids.append(runner(s))
        for x, y in AXLES:
            solids.append(
                cyl(0, 0, 63, 78, 8.4, 36).rotate((-90 * s, 0, 0)).translate((x, 0, R))
            )
            solids.append(tire().rotate((-90 * s, 0, 0)).translate((x, y * s, R)))
    return union(*solids).trim_by_plane((0, 0, 1), 1.92).translate((0, 0, -1.92))
