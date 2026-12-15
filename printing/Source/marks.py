"""Emboss the bearing clearance in millimeters. Strokes are 0.9 mm wide."""

from common import box, union


def mark(tenths):
    """10.2 x 5.4 mm. Place the origin on the surface to emboss."""

    def line(x, y, w, h):
        return box(x, y, 0.24, w, h, 0.80)

    zero = line(-3.27, 0, 3.66, 5.4) - box(-3.27, 0, 0, 1.86, 3.6, 2)
    point = line(0, -2.12, 1.08, 1.16)
    strokes = {
        "t": (3.27, 2.25, 3.66, 0.90),
        "m": (3.27, 0, 3.66, 0.90),
        "b": (3.27, -2.25, 3.66, 0.90),
        "L": (1.89, 1.125, 0.90, 2.47),
        "R": (4.65, 1.125, 0.90, 2.47),
        "l": (1.89, -1.125, 0.90, 2.47),
        "r": (4.65, -1.125, 0.90, 2.47),
    }
    pattern = {1: "", 2: "tRmlb", 3: "tRmrb", 4: "LmRr", 5: "tLmrb"}[tenths]
    digit = (
        line(3.0, 0, 1.0, 5.4)
        if tenths == 1
        else union(*(line(*strokes[k]) for k in pattern))
    )
    return union(zero, point, digit)
