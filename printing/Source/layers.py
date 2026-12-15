"""Sample layers at 0.16 mm to find disconnected starts and possible bridges."""

from shapely.geometry import Polygon
from shapely.ops import unary_union


def cross_section(p, z):
    rings = p.slice(z).to_polygons()
    positive = []
    negative = []
    for r in rings:
        if len(r) < 3:
            continue
        pg = Polygon(r)
        if pg.area < 1e-6:
            continue
        (positive if pg.exterior.is_ccw else negative).append(
            pg.buffer(0) if not pg.is_valid else pg
        )
    if not positive:
        return Polygon()
    return (
        unary_union(positive).difference(unary_union(negative))
        if negative
        else unary_union(positive)
    )
