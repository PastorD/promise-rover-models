"""Check the 1:12 steering kit. Run with the same environment used to export it."""

import argparse
from collections import Counter
from io import BytesIO
from itertools import combinations
from math import hypot
from pathlib import Path
from zipfile import ZipFile

import lib3mf
import moving
import numpy as np
import shapely
import steering as s
import trimesh as tm
from build_steering import (
    KNUCKLE,
    PLATE,
    POD,
    SIDE,
    TEST,
    UPGRADE,
    WHEEL,
    WHEELS,
    corner_parts,
    models,
    parts,
    turn,
)
from common import cyl, floor, to_t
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


def files(root):
    wrapper = lib3mf.get_wrapper()
    full = Counter({WHEEL: 6, KNUCKLE: 4, POD: 4, SIDE[1]: 1, SIDE[-1]: 1})
    counts = {
        PLATE: full,
        UPGRADE: full - Counter({WHEEL: 6}),
        WHEELS: Counter({WHEEL: 6}),
        TEST: Counter({"00-Socket": 1, POD + "-040": 1, POD + "-050": 1, KNUCKLE: 1}),
    }
    assert len(list(root.glob("**/*.3mf"))) == 7
    for file in sorted(root.glob("**/*.3mf")):
        doc = wrapper.CreateModel()
        reader = doc.QueryReader("3mf")
        reader.ReadFromFile(str(file.resolve()))
        assert (
            reader.GetWarningCount() == 0
            and doc.GetBuildItems().Count() == counts[file.stem].total()
        )
        scene = tm.load(file, force="scene", process=False)
        assert (
            Counter(scene.graph[n][1] for n in scene.graph.nodes_geometry)
            == counts[file.stem]
        )
        assert np.all(scene.bounds[0] >= -1e-6) and np.all(scene.bounds[1] <= 256)
        boxes = []
        for node in scene.graph.nodes_geometry:
            m, key = scene.graph[node]
            a = scene.geometry[key].copy().apply_transform(m)
            assert abs(a.bounds[0, 2]) < 1e-5
            boxes.append(a.bounds[:, :2])
        for a, b in combinations(boxes, 2):
            assert np.max(np.maximum(a[0], b[0]) - np.minimum(a[1], b[1])) > 2.8
        for name, t in scene.geometry.items():
            solids(t, 2 if name.startswith(("11-", "05-")) else 1)
        print(
            file.relative_to(root),
            len(boxes),
            "items. Plate extents",
            np.round(scene.extents, 2).tolist(),
            "mm. lib3mf warnings 0.",
        )
    assert len(list(root.glob("**/*.stl"))) == 5
    for file in sorted(root.glob("**/*.stl")):
        solids(tm.load(file), 2 if file.stem == POD else 1)
    print(
        "All STLs and 3MF objects have closed, oriented shells and no detected self-intersections."
    )
    with ZipFile(root / "PROMISE-Steering-reference.glb.zip") as archive:
        glb = tm.load(
            BytesIO(archive.read("PROMISE-Steering-reference.glb")),
            file_type="glb",
            force="scene",
            process=False,
        )
    assert len(glb.geometry) == 40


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


def checks(choices):
    for where in choices:
        nodes = list(models(where))
        assert len(nodes) == 40
        by_id = {name: obj for name, _, obj, *_ in nodes}
        for (a, t), (b, u) in combinations(by_id.items(), 2):
            v = np.array([t.bounding_box(), u.bounding_box()])
            if (v[:, :3].max(axis=0) >= v[:, 3:].min(axis=0)).any():
                continue
            assert (t ^ u).volume() < 1e-6, (a, b)
    print(len(choices), "complete poses with no positive-volume collisions.")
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
        "Full corner sweep against fixed neighbors and other corners. Minimum cylinder margin",
        round(min(mins), 3),
        "mm.",
    )
    # Above the cylinder the only rotating element is the captive spindle.
    # Check each angular sample at the modeled seat height and at print height.
    tests = [
        ("pivot as printed", group["case"], group["pin"]),
        (
            "pivot seated",
            group["case"],
            group["pin"].translate((0, 0, -s.axial_offset())),
        ),
        ("wheel bearing", group["insert"], group["tire"]),
    ]
    for name, a, b in tests:
        gaps = [a.min_gap(b.rotate((0, 0, i)), 2) for i in range(0, 360, 5)]
        assert min(gaps) > 0
        print(name, "minimum over 72 angles", round(min(gaps), 4), "mm")
    carrier = s.pose(group["carrier"], "carrier", "FR")
    gaps = [
        carrier.min_gap(s.pose(group["tire"], "tire", "FR", 0, r), 3)
        for r in range(0, 360, 5)
    ]
    assert min(gaps) > 1
    print("Tire to carrier minimum over 72 roll angles", round(min(gaps), 3), "mm.")


def run(folder):
    files(folder)
    presets = [
        {},
        turn(0),
        turn(164),
        turn(-164),
        {k: 180 for k in s.STATIONS},
        {k: 90 for k in s.STATIONS},
    ]
    for loose in (False, True):
        moving.EXTRA_GAP = 0.1 if loose else 0
        print("Checking", "Loose-fit" if loose else "Standard", flush=True)
        sub = folder / ("Loose-fit" if loose else "Standard")
        scene = tm.load(sub / f"{PLATE}.3mf", force="scene", process=False)
        for name, components in parts().items():
            ref = bed(components)
            artifact = scene.geometry[name]
            assert np.array_equal(ref.faces, artifact.faces)
            assert np.allclose(ref.vertices, artifact.vertices, atol=2e-5, rtol=0)
            if name != WHEEL:
                path = sub if name == POD else folder / "STL"
                mesh = tm.load(path / f"{name}.stl", process=False)
                assert np.allclose(mesh.triangles, ref.triangles, rtol=0, atol=2e-5)
            if not loose or name in (POD, WHEEL):
                for i, p in enumerate(components):
                    layers(f"{name}/{i}", p)
        checks(presets)
    moving.EXTRA_GAP = 0
    layers("00-Socket", s.test_socket()[0])
    print(
        "Geometry checks only. Fit, free motion under load and adhesion require physical tests."
    )


if __name__ == "__main__":
    cli = argparse.ArgumentParser(description=__doc__)
    cli.add_argument("output", type=Path)
    run(cli.parse_args().output)
