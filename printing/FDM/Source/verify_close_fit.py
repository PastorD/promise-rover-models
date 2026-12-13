"""Validate the two sets of bearings, their test pieces and all plate exports."""

import argparse
from collections import Counter
from itertools import combinations
from pathlib import Path

import lib3mf
import numpy as np
import trimesh as tm

import assembly
import steering
from build_close_fit import (
    FDM,
    GAPS,
    LAYOUTS,
    MAST,
    PARTS,
    clearance,
    hub_sample,
    mast_sample,
)
from build_steering import turn
from common import cyl
from package_fdm import bed
from verify_steering import checks, layers, solids


def verify_plate(file, expected, root):
    model = lib3mf.get_wrapper().CreateModel()
    reader = model.QueryReader("3mf")
    reader.ReadFromFile(str(file.resolve()))
    assert reader.GetWarningCount() == 0 and model.GetBuildItems().Count() == expected
    plate = tm.load(file, force="scene", process=False)
    assert plate.units in ("millimeter", "mm", "millimeters")
    assert len(plate.graph.nodes_geometry) == expected
    boxes = []
    for node in plate.graph.nodes_geometry:
        transform, key = plate.graph[node]
        placed = plate.geometry[key].copy().apply_transform(transform)
        assert abs(placed.bounds[0, 2]) < 1e-5
        boxes.append(placed.bounds[:, :2])
    for a, b in combinations(boxes, 2):
        assert max(np.maximum(a[0], b[0]) - np.minimum(a[1], b[1])) > 2.8
    assert np.all(plate.bounds[0] >= -0.00001) and np.all(plate.bounds[1] <= 256)
    for key, t in plate.geometry.items():
        two = key in PARTS or key.startswith(
            ("00-Mast-", "00-Hub-", "11-Swivel-", "06-Mast-")
        )
        solids(t, 2 if two else 1)
    print(
        file.relative_to(root),
        expected,
        "units, 0 warnings, extents",
        np.round(plate.extents, 2),
        "mm",
    )
    return plate


def layout(plate):
    return Counter(
        (plate.graph[n][1], *plate.graph[n][0].ravel())
        for n in plate.graph.nodes_geometry
    )


def sample(joint, name, gap):
    a, b = joint
    for i, item in enumerate(joint):
        layers(f"{name}/{i}", item)
    # Sample in 5 degree increments and include half a facet of the bearing.
    distances = [a.min_gap(b.rotate((0, 0, r)), 1.0) for r in [*range(0, 360, 5), 2.25]]
    assert gap - 0.009 < min(distances) <= gap + 1e-5, (name, min(distances))
    print(name, "minimum over 73 relative angles", round(min(distances), 4), "mm")


def run(root, base=FDM):
    assert len(list(root.rglob("*.3mf"))) == 15 and len(list(root.rglob("*.stl"))) == 10
    tests = {}
    for test, n in (("Mast", 2), ("Hub", 3), ("Swivel", 4)):
        file = root / "Tests" / f"00-{test}-fit.3mf"
        tests[test] = verify_plate(file, n, root)
    for gap in GAPS:
        tag = f"0{gap}0"
        folder = root / f"0.{gap}0mm"
        print(folder.name, "nominal radial clearance")
        with clearance(gap):
            parts = {name: fn() for name, fn in PARTS.items()}
            reference = {name: bed(items) for name, items in parts.items()}
            for name, mesh in reference.items():
                stl = tm.load(folder / f"{name}.stl", process=False)
                assert np.allclose(stl.triangles, mesh.triangles, rtol=0, atol=1e-5)
                stl.merge_vertices()
                solids(stl, 2)
            single = verify_plate(folder / "06-Mast.3mf", 1, root)
            assert np.allclose(
                single.geometry["06-Mast-" + tag].triangles,
                reference[MAST].triangles,
                rtol=0,
                atol=1e-6,
            )
            for path in LAYOUTS:
                original = tm.load(base / path, force="scene", process=False)
                plate = verify_plate(
                    folder / Path(path).name, len(original.graph.nodes_geometry), root
                )
                assert layout(plate) == layout(original)
                for key, mesh in plate.geometry.items():
                    expected = reference.get(key, original.geometry[key])
                    assert np.allclose(
                        mesh.triangles, expected.triangles, rtol=0, atol=1e-6
                    )
            # Match test and production bearings below the grip. The complete
            # mast and sample use the very same foot, lower shaft and detent.
            small = mast_sample(gap)
            for real, test in zip(parts[MAST], small, strict=True):
                zone = cyl(0, 0, -1, 15.9, 12)
                a, b = real ^ zone, test ^ zone
                assert (a - b).volume() + (b - a).volume() < 1e-6
            hub = hub_sample(gap)
            for key, test, name in [
                ("Mast", small, "00-Mast-"),
                ("Hub", hub, "00-Hub-"),
                ("Swivel", parts["11-Swivel"], "11-Swivel-"),
            ]:
                artifact = tests[key].geometry[name + tag]
                assert np.allclose(
                    artifact.triangles, bed(test).triangles, rtol=0, atol=1e-6
                )
            print("Matching mast bearing and sample through Z=15.9 mm.")
            for name, joint in {"Mast-test": small, "Hub-test": hub, **parts}.items():
                sample(joint, name, gap / 10)
            assembly.build()
            assembly.collision_report()
            # The spindle and camera move about the same vertical axis.
            chassis, foot = (
                assembly.objs["01-Chassis_1_0"],
                assembly.objs["06-Mast_1_0"],
            )
            moving_mast = [assembly.objs["06-Mast_1_1"], assembly.objs["07-Camera_1_0"]]
            assert abs((chassis ^ foot).volume()) < 1e-6
            for angle in range(0, 360, 5):
                for m in moving_mast:
                    rotated = assembly.move(m, assembly.MAST, (0, 0, angle))
                    assert rotated.min_gap(chassis, 2) > 0.1
            print("Mast clears the original deck over 72 angles.")
            checks(
                [
                    {},
                    turn(0),
                    turn(164),
                    turn(-164),
                    {k: 90 for k in steering.STATIONS},
                    {k: 180 for k in steering.STATIONS},
                ]
            )
    print(
        "All 15 plates and 10 STLs passed mesh and placement checks. Physical testing is still required."
    )


if __name__ == "__main__":
    cli = argparse.ArgumentParser(description=__doc__)
    cli.add_argument("output", type=Path)
    cli.add_argument("--base", type=Path, default=FDM)
    args = cli.parse_args()
    run(args.output, args.base)
