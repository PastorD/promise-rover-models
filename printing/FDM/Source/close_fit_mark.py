"""Raised 0.2 and 0.3 marks, in mm. The strokes fit two 0.4 mm extrusion lines."""

from common import box, union


def mark(tenths):
    """10.2 x 5.4 mm face. Place the origin on the surface to emboss."""
    if tenths not in (2, 3):
        raise ValueError(tenths)

    def line(x, y, w, h):
        return box(x, y, 0.24, w, h, 0.80)

    zero = line(-3.27, 0, 3.66, 5.4) - box(-3.27, 0, 0, 1.86, 3.6, 2)
    point = line(0, -2.12, 1.08, 1.16)
    digit = union(
        *[line(3.27, y, 3.66, 0.90) for y in (-2.25, 0, 2.25)],
        line(4.65, 1.125, 0.90, 2.47),
        line(1.89 if tenths == 2 else 4.65, -1.125, 0.90, 2.47),
    )
    return union(zero, point, digit)
