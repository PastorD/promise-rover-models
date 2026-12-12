"""Sample layers at 0.16 mm to find disconnected starts and possible bridges."""

import numpy as np
import shapely as sh
from assembly import build, kitparts
from common import floor, to_t
from meshlib import mrmeshnumpy as mn
from meshlib import mrmeshpy as mr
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


def test(p, n, h=0.16):
    p = floor(p)
    t = to_t(p)
    m = mn.meshFromFacesVerts(
        np.asarray(t.faces, dtype="i"), np.asarray(t.vertices, dtype="f")
    )
    print(
        n,
        np.round(t.extents, 2),
        "vol",
        int(t.volume),
        "wt",
        t.is_volume,
        "bad",
        mr.findSelfCollidingTrianglesBS(m).count(),
        "degenerate",
        sum(t.area_faces < 1e-9),
        flush=True,
    )
    prev = None
    bridges = []
    islands = []
    for i, z in enumerate(np.arange(h / 2, p.bounding_box()[5], h)):
        u = cross_section(p, z)
        if prev is not None:
            for shape in sh.get_parts(u):
                if not shape.intersects(prev) and shape.area > 0.005:
                    islands.append(
                        (
                            round(z, 2),
                            round(shape.area, 2),
                            np.round(shape.bounds, 2).tolist(),
                        )
                    )
            if not u.is_empty:
                d = u.difference(prev.buffer(0.216, quad_segs=3))
                if d.area > 1.0:
                    bridges.append(
                        (
                            round(float(z), 2),
                            round(d.area, 2),
                            np.round(d.bounds, 2).tolist(),
                        )
                    )
        prev = u
    print(
        "active",
        i + 1,
        "islands",
        len(islands),
        islands[:4],
        "overhangs",
        len(bridges),
        sorted(bridges, key=lambda i: -i[1])[:6],
        flush=True,
    )


if __name__ == "__main__":
    build()
    for n, p in kitparts.items():
        for t in p:
            test(t, n)
