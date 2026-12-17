"""Check the 37 plates, individual solids, layers and rigid-frame wheel geometry."""

import argparse
from itertools import combinations
from math import hypot
from pathlib import Path

import lib3mf
import numpy as np
import samples
import levels
import shapely
import steering as s
import trimesh as tm
from build_steering import corner_parts, models, straight, turn
from common import cyl, floor, to_t
from generate import (
    COMMON_PLATES,
    GAP_PLATES,
    GAPS,
    PARTS,
    TEST,
    common,
    fit,
    fit_plate,
)
from layers import cross_section
from meshlib import mrmeshnumpy as mn
from meshlib import mrmeshpy as mr
from package_fdm import bed


def solids(t, count):
    assert (
        t.body_count == count
        and t.is_volume
        and t.is_watertight
        and t.is_winding_consistent
    )
    assert min(t.area_faces) > 1e-10
    mesh = mn.meshFromFacesVerts(
        np.asarray(t.faces, dtype="i"), np.asarray(t.vertices, dtype="f")
    )
    assert not len(mesh.topology.findHoleRepresentiveEdges())
    assert not mr.findSelfCollidingTrianglesBS(mesh).count()


def layers(label, solid):
    p = floor(solid)
    # Halfway through a 0.20 mm first layer, then centers of subsequent 0.16 mm layers.
    heights = np.r_[0.10, np.arange(0.28, p.bounding_box()[5], 0.16)]
    prior = None
    max_extension = 0
    for z in heights:
        section = cross_section(p, z)
        if prior is not None:
            for shape in shapely.get_parts(section):
                if shape.area > 0.005 and not shape.intersects(prior):
                    raise ValueError(f"Island at {z:.3f} on {label}")
            if not section.is_empty:
                max_extension = max(
                    max_extension,
                    section.difference(prior.buffer(0.216, quad_segs=4)).area,
                )
        prior = section
    print(
        label,
        len(heights),
        "layers, no free starts. Peak area beyond 0.216 mm offset",
        round(max_extension, 4),
        "mm^2.",
    )


def collisions(nodes):
    for (a, _, t, *_), (b, _, u, *_) in combinations(nodes, 2):
        v = np.array([t.bounding_box(), u.bounding_box()])
        if (v[:, :3].max(axis=0) >= v[:, 3:].min(axis=0)).any():
            continue
        assert (t ^ u).volume() < 1e-6, (a, b)


def sweep():
    # Bound the entire carrier and rolling wheel by a vertical cylinder with an
    # inradius above 28 mm. This tests all headings against the surroundings.
    nodes = list(models())
    obstacles = [
        (key, obj)
        for key, _, obj, kind, _ in nodes
        if kind not in ("insert", "tire", "carrier", "pin")
    ]
    group = corner_parts()
    verts = to_t(group["tire"]).vertices
    tire_radius = np.linalg.norm(verts[:, :2], axis=1).max()
    track_half = 13.8
    assert hypot(tire_radius, track_half) < 28 and s.R + tire_radius < 54
    for name in ("carrier", "insert"):
        pts = to_t(s.pose(group[name], name, "FL")).vertices
        assert np.linalg.norm(pts[:, :2] - [s.FRONT, s.PIVOT], axis=1).max() < 28
        assert pts[:, 2].max() <= 54.0001
    mins = []
    for pos, (x, side) in s.STATIONS.items():
        swept = cyl(x, side * s.PIVOT, -0.10, 54.1, 28.1, 128)
        for key, t in obstacles:
            # The mating thrust face at Z=54 may touch, but cannot
            # intersect the carrier. Its housing starts exactly at Z=54.
            if key == "11-case-" + pos:
                assert abs(t.bounding_box()[2] - 54) < 1e-6
                continue
            gap = t.min_gap(swept, 4.0)
            assert gap > 0, (key, pos)
            mins.append(gap)
    assert (
        min(
            hypot(x1 - x2, (s1 - s2) * s.PIVOT)
            for (x1, s1), (x2, s2) in combinations(s.STATIONS.values(), 2)
        )
        > 56.2
    )
    print(
        "Full sweep excluding the mating face. Minimum cylinder margin",
        round(min(mins), 3),
        "mm.",
    )
    carrier = s.pose(group["carrier"], "carrier", "FR")
    gaps = [
        carrier.min_gap(s.pose(group["tire"], "tire", "FR", 0, r), 3)
        for r in range(0, 360, 5)
    ]
    assert min(gaps) > 1
    print("Tire to carrier minimum over 72 roll angles", round(min(gaps), 3), "mm.")


def verify_plate(path, data):
    m = lib3mf.get_wrapper().CreateModel()
    reader = m.QueryReader("3mf")
    reader.ReadFromFile(str(path.resolve()))
    assert reader.GetWarningCount() == 0 and m.GetBuildItems().Count() == len(data)
    layout = tm.load(path, force="scene", process=False)
    assert layout.units == "millimeter" and len(layout.graph.nodes_geometry) == len(
        data
    )
    assert np.all(layout.bounds[0] >= -1e-6) and np.all(layout.bounds[1] <= 256)
    expected = {(k, x, y) for k, t, x, y in data}
    actual = set()
    boxes = []
    for n in layout.graph.nodes_geometry:
        transform, key = layout.graph[n]
        assert np.allclose(transform[:3, :3], np.eye(3))
        actual.add((key, *transform[:2, 3]))
        part = layout.geometry[key].copy().apply_transform(transform)
        assert abs(part.bounds[0, 2]) < 1e-6
        boxes.append(part.bounds[:, :2])
    assert expected == actual
    for a, b in combinations(boxes, 2):
        assert max(np.maximum(a[0], b[0]) - np.minimum(a[1], b[1])) > 2.8
    for key, mesh in layout.geometry.items():
        target = next(t for k, t, x, y in data if k == key)
        assert np.allclose(mesh.triangles, target.triangles, atol=1e-6, rtol=0)
        solids(mesh, 2 if key in PARTS or key == "24-Guide" or "-0." in key else 1)
    print(
        path.name,
        len(data),
        "items, 0 warnings. Plate extents",
        np.round(layout.extents, 2),
    )


def verify_group(directory, pieces, layouts):
    meshes = {k: bed(v) for k, v in pieces.items()}
    for name, mesh in meshes.items():
        stl = tm.load(directory / (name + ".stl"), process=False)
        assert np.allclose(mesh.triangles, stl.triangles, rtol=0, atol=1e-5)
        stl.merge_vertices()
        solids(stl, len(pieces[name]))
        if name == "13-Display":
            continue  # slicer-generated supports under the hull
        for j, part in enumerate(pieces[name]):
            layers(f"{name}/{j}", part)
    for name, layout in layouts.items():
        verify_plate(
            directory / (name + ".3mf"), [(k, meshes[k], x, y) for k, x, y in layout]
        )


def alignment(nodes):
    # In the centered bearing pose every tread has the same ground plane
    # and all three tire midplanes on each side share the same coordinate.
    tires = [to_t(t) for _, _, t, kind, _ in nodes if kind in ("tire", "wheel")]
    assert len(tires) == 6
    for side in (-1, 1):
        row = sorted(
            (t for t in tires if t.centroid[1] * side > 0), key=lambda t: t.centroid[0]
        )
        assert len(row) == 3
        for t, (x, _) in zip(row, reversed(s.AXLES), strict=True):
            assert abs(t.bounds[0, 2]) < 1e-5
            assert abs(t.bounds[:, 1].mean() - side * s.PIVOT) < 1e-5
            assert abs(t.bounds[:, 0].mean() - x) < 0.03
    print("Treads at Z=0.000 mm. Tire midplanes at Y=+/-88.400 mm.")


def test_gauges():
    # Align the printed rail with the three bare hex posts. It must
    # seat against their shoulders, with the arrow pointing to +X.
    for build in (straight, models):
        nodes = list(build())
        for side in (-1, 1):
            rail = (
                samples.axle_guide()[0]
                .rotate((-90 * side, 0, 0))
                .translate((0, 74.6 * side, s.R))
            )
            for k, _, obj, kind, _ in nodes:
                if kind in ("tire", "insert", "wheel") or k.startswith("05"):
                    continue
                assert (rail ^ obj).volume() < 1e-6, k


def verify_gap(root, i):
    print(f"\n0.{i}0 mm")
    parts = {k: f() for k, f in PARTS.items()}
    verify_group(
        root / f"0.{i}0mm", parts | levels.variable(), GAP_PLATES | levels.FIT_PLATES
    )
    tests = samples.row(i)
    for k in ("Mast", "Hub", "Auger"):
        for j, part in enumerate(tests[k]):
            layers(f"Test {k}/{j}", part)
    # The short grip changes only geometry above the working mast shaft.
    zone = cyl(0, 0, -1, 15.9, 12)
    for a, b in zip(parts["06-Mast"], tests["Mast"], strict=True):
        assert ((a - b) ^ zone).volume() + ((b - a) ^ zone).volume() < 1e-6
    for name, (a, b) in parts.items():
        distances = [
            a.min_gap(b.rotate((0, 0, r)), 1) for r in [*range(0, 360, 5), 2.25]
        ]
        assert i / 10 - 0.009 < min(distances) <= i / 10 + 1e-5
        print(name, "minimum over 73 angles", round(min(distances), 4), "mm")
    fixed = list(straight())
    collisions(fixed)
    alignment(fixed)
    poses = [
        {},
        turn(0),
        turn(164),
        turn(-164),
        {k: 90 for k in s.STATIONS},
        {k: 180 for k in s.STATIONS},
    ]
    for angles in poses:
        nodes = list(models(angles))
        collisions(nodes)
        if not angles:
            alignment(nodes)
    print("No solid intersections at six steering poses and in the straight build.")
    sweep()
    case, pin = parts["11-Swivel"]
    mate = s.pose(s.carrier()[0], "carrier", "FR")
    housing = s.pose(case, "case", "FR")
    spindle = s.pose(pin, "pin", "FR")
    assert abs(mate.bounding_box()[5] - housing.bounding_box()[2]) < 1e-6
    assert abs(spindle.bounding_box()[2] - 45.8) < 1e-6
    # Measure the flat bearing area on the top of the carrier, independent
    # of the pin. Positive area at the shared plane sets the loaded height.
    top = cross_section(mate, 53.9999)
    ring = cross_section(housing, 54.0001)
    area = top.intersection(ring).area
    assert area > 35
    print("Pin end Z=45.80, thrust land Z=54.00. Contact area", round(area, 2), "mm^2.")
    test_gauges()


def run(root):
    assert len(list(root.rglob("*.3mf"))) == 37
    assert len(list(root.rglob("*.stl"))) == 76
    verify_plate(root / TEST, list(fit_plate()))
    for name, components in samples.gauges().items():
        layers(name, components[0])
    verify_group(
        root / "Common", common() | levels.fixed(), COMMON_PLATES | levels.FIXED_PLATES
    )
    for i in GAPS:
        with fit(i):
            verify_gap(root, i)
    print(
        "37 plates and 76 STLs passed. Geometric tests only. Check your actual print."
    )


if __name__ == "__main__":
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("directory", type=Path)
    run(parser.parse_args().directory)
