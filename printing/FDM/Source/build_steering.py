"""Write just the steering variants. The original plates remain unchanged."""

import argparse
import base64
import itertools
import json
import zipfile
from math import atan, degrees
from pathlib import Path

import assembly as base
import moving
import numpy as np
import steering as s
import trimesh as tm
from common import to_t
from package_fdm import bed, write_3mf

TEST = "00-Steering-fit"
POD = "11-Swivel"
KNUCKLE = "12-Carrier"
WHEEL = "05-Wheel"
SIDE = {1: "03-Steering-L", -1: "03-Steering-R"}
PLATE = "B-Steering"
UPGRADE = "Retrofit"
WHEELS = "Wheels-only"
SHADES = {
    "case": (0.82, 0.211, 0.027),
    "pin": (0.96, 0.42, 0.095),
    "carrier": (0.375, 0.464, 0.54),
    "insert": (0.735, 0.80, 0.83),
    "tire": (0.045, 0.061, 0.085),
}


def corner_parts():
    return dict(zip(SHADES, s.swivel() + s.carrier() + moving.wheel(), strict=True))


def parts():
    return {
        **{name: s.steering_frame(side) for side, name in SIDE.items()},
        KNUCKLE: s.carrier(),
        POD: s.swivel(),
        WHEEL: moving.wheel(),
    }


def models(angles=None, roll=0):
    """Yield part IDs, colors, manifolds, motion groups and explosion offsets."""
    angles = angles or {}
    base.build()
    for item in base.scene:
        group = item["group"]
        key = item["key"]
        if key.startswith("03") or group in {
            "WheelL0",
            "WheelL2",
            "WheelR0",
            "WheelR2",
        }:
            continue
        rgb = item["color"]
        if key.startswith("05"):
            rgb = SHADES["tire" if item["joints"] else "insert"]
        if key.startswith("09") and item["joints"]:
            rgb = (0.22, 0.30, 0.39)
        if key.startswith("06") and item["joints"]:
            rgb = (0.1, 0.145, 0.19)
        yield key, rgb, base.objs[key], item["joints"], item["explode"]
    for side, name in SIDE.items():
        piece = (
            s.steering_frame(side)[0]
            .rotate((-90 * side, 0, 0))
            .translate((0, 60 * side, 0))
        )
        yield name, (0.135, 0.192, 0.248), piece, "", (0, 28 * side, 0)
    nodes = corner_parts()
    for corner, (_, side) in s.STATIONS.items():
        for name, t in nodes.items():
            geom = s.pose(t, name, corner, angles.get(corner, 0), roll)
            label = {
                "case": "11",
                "pin": "11",
                "carrier": "12",
                "insert": "05",
                "tire": "05",
            }[name]
            dy = {"case": 48, "pin": 48, "carrier": 48, "insert": 87, "tire": 87}[name]
            dz = -22 if name in ("carrier", "insert", "tire") else 0
            yield (
                f"{label}-{name}-{corner}",
                SHADES[name],
                geom,
                name,
                (0, side * dy, dz),
            )


def turn(center):
    """Steering angles tangent to a circle about a point on the center axle."""
    return {
        name: degrees(atan((x - s.AXLES[1][0]) / (center - side * s.PIVOT)))
        for name, (x, side) in s.STATIONS.items()
    }


def glb(nodes, file):
    scene = tm.Scene()
    for name, color, geom, *_ in nodes:
        t = to_t(geom)
        t.vertices = t.vertices[:, [0, 2, 1]] * [0.001, 0.001, -0.001]
        rgb = np.round(np.array(color) ** 0.47 * 255).astype("uint8")
        t.visual.face_colors = np.r_[rgb, 255].astype("uint8")
        scene.add_geometry(t, node_name=name, geom_name=name)
    scene.export(str(file))


def viewer(nodes, destination):
    """Use the same WebGL geometry format as the original FDM guide."""
    records = []
    for name, rgb, obj, joint, explode in nodes:
        t = to_t(obj)
        center = [0, 0, 0]
        corner = ""
        if joint == "mast":
            center = [56.5, -14.5, 93]
        elif joint in ("drill", "rail"):
            center = [93, 16.7, 107.5]
        elif joint in ("pin", "carrier", "insert", "tire"):
            corner = name[-2:]
            x, side = s.STATIONS[corner]
            center = [x, side * s.PIVOT, s.R]
            if joint == "tire":
                joint = "wheel"
        elif joint == "wheel":
            center = t.bounds.mean(axis=0).tolist()
            center[2] = s.R
        assert t.faces.max() < 65536 and abs(t.vertices).max() < 327
        records.append(
            {
                "v": base64.b64encode(
                    np.round(t.vertices * 100).astype("<i2").tobytes()
                ).decode(),
                "f": base64.b64encode(t.faces.astype("<u2").tobytes()).decode(),
                "p": center,
                "c": rgb,
                "id": name[:2],
                "e": explode,
                "j": joint,
                "corner": corner,
            }
        )
    destination.write_text(
        "const promiseParts = " + json.dumps(records, separators=(",", ":")) + ";\n",
        encoding="ascii",
    )


def export(output):
    common = output / "STL"
    common.mkdir(parents=True, exist_ok=True)
    coupons = []
    for loose in (False, True):
        moving.EXTRA_GAP = 0.10 if loose else 0
        dest = output / ("Loose-fit" if loose else "Standard")
        dest.mkdir(exist_ok=True)
        pieces = {name: bed(elements) for name, elements in parts().items()}
        for name, piece in pieces.items():
            if name == POD:
                piece.export(dest / f"{name}.stl")
            elif not loose and name != WHEEL:
                piece.export(common / f"{name}.stl")

        def unit(name, x, y, table=pieces):
            return name, table[name], x, y

        frames = [unit(SIDE[1], 128, 42), unit(SIDE[-1], 128, 116.5)]
        wheels = [
            unit(WHEEL, x, y) for x, y in itertools.product((30, 128, 226), (178, 227))
        ]
        pivots = [unit(POD, x, y) for x, y in itertools.product((69, 167), (178, 227))]
        links = [
            unit(KNUCKLE, x, y) for x, y in itertools.product((93, 191), (178, 227))
        ]
        swap = [
            unit(name, x, 189)
            for name, cols in [
                (POD, (39, 91, 143, 195)),
                (KNUCKLE, (63, 115, 167, 219)),
            ]
            for x in cols
        ]
        for name, plate in [
            (PLATE, frames + wheels + pivots + links),
            (UPGRADE, frames + swap),
            (
                WHEELS,
                [
                    unit(WHEEL, x, y)
                    for x, y in itertools.product((71, 128, 185), (100, 156))
                ],
            ),
        ]:
            write_3mf(str(dest / f"{name}.3mf"), plate)
        coupons.append(
            (
                POD + ("-050" if loose else "-040"),
                pieces[POD],
                174 if loose else 82,
                129,
            )
        )
    coupons.extend(
        [
            (KNUCKLE, pieces[KNUCKLE], 112, 129),
            ("00-Socket", bed(s.test_socket()), 141, 129),
        ]
    )
    write_3mf(str(output / f"{TEST}.3mf"), coupons)
    moving.EXTRA_GAP = 0
    viewer(models(), output / "parts.js")
    file = output / "PROMISE-Steering-reference.glb"
    glb(models(turn(0)), file)
    with zipfile.ZipFile(file.with_suffix(".glb.zip"), "w", zipfile.ZIP_DEFLATED) as z:
        z.write(file, file.name)


if __name__ == "__main__":
    cli = argparse.ArgumentParser(description=__doc__)
    cli.add_argument("output", type=Path)
    export(cli.parse_args().output)
