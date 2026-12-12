"""Solid primitives and conversion between manifold3d and trimesh."""

from math import pi

import manifold3d as md
import numpy as np
import trimesh as tm

M = md.Manifold
CS = md.CrossSection


def union(*parts):
    parts = [p for p in parts if p is not None]
    return M.batch_boolean(parts, md.OpType.Add)


def hull(*a):
    return M.batch_hull(a)


def cube(x, y, z, dx, dy, dz):
    return M.cube((dx, dy, dz)).translate((x, y, z))


def box(x, y, z, dx, dy, dz):
    return M.cube((dx, dy, dz), center=True).translate((x, y, z))


def cyl(x, y, z0, z1, r, n=64, r2=None):
    return M.cylinder(z1 - z0, r, r if r2 is None else r2, n).translate((x, y, z0))


def extr(pts, z0, z1):
    cs = CS([np.array(pts, dtype=float)])
    if cs.is_empty():
        cs = CS([np.array(pts[::-1], dtype=float)])
    return M.extrude(cs, z1 - z0).translate((0, 0, z0))


def poly_xz(pts, y1, y2):
    return extr(pts, -y2, -y1).rotate((90, 0, 0))


def poly_yz(pts, x1, x2):
    return extr(pts, x1, x2).rotate((90, 0, 90))


def zpoly(p, n=96):
    return M.revolve(CS(np.array(p, dtype=float)), n)


def to_m(m, dbg=True):
    v = np.array(m.vertices, dtype=np.float64, order="C")
    f = np.array(m.faces, dtype=np.uint64, order="C")
    a = M(md.Mesh64(v, f))
    if dbg:
        assert a.status() == md.Error.NoError, (a.status(), len(f))
    return a


def to_t(a):
    assert a.status() == md.Error.NoError and not a.is_empty(), a.status()
    m = a.to_mesh64()
    return tm.Trimesh(
        np.asarray(m.vert_properties[:, :3]), np.asarray(m.tri_verts), process=False
    )


def floor(a):
    lo = np.array(a.bounding_box()[:3])
    hi = np.array(a.bounding_box()[3:])
    mid = (hi + lo) / 2
    mid[2] = lo[2]
    return a.translate(-mid)


def annulus(levels, count=48, shape=None):
    # levels ordered round the profile (z,r exterior, rib height, phase in degrees).
    # Parametric closed annulus with the same number of points on every row
    if shape is None:
        shape = [
            (-0.36, 0.0),
            (-0.222, 0.0),
            (-0.15, 1.0),
            (0.15, 1.0),
            (0.222, 0.0),
            (0.36, 0.0),
        ]
    phase = np.array([i + k for i in range(count) for k, v in shape]) * 2 * pi / count
    mult = np.tile([v for k, v in shape], count)
    vv = []
    for z, r, h, phi in levels:
        p = phase + np.deg2rad(phi)
        rr = r + h * mult
        vv.extend(np.column_stack((rr * np.cos(p), rr * np.sin(p), np.full(len(p), z))))
    n = len(phase)
    a = np.arange(len(vv))
    b = (a // n) * n + ((a + 1) % n)
    c = (b + n) % len(vv)
    d = (a + n) % len(vv)
    ff = np.vstack([np.column_stack((a, b, c)), np.column_stack((a, c, d))])
    m = tm.Trimesh(vv, ff, process=False)
    if m.volume < 0:
        m.invert()
    return to_m(m)
