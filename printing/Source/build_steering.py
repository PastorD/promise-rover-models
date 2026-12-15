"""Assemble the two chassis configurations and export the guide geometry."""

import base64
import json
from math import atan, degrees

import assembly as base
import moving
import numpy as np
import steering as s
import trimesh as tm
from common import to_t

POD = "11-Swivel"
KNUCKLE = "12-Carrier"
WHEEL = "05-Wheel"
SIDE = {1: "03-Steering-L", -1: "03-Steering-R"}
SHADES = {
    "case": base.silver,
    "pin": base.silver,
    "carrier": base.silver,
    "insert": base.dark,
    "tire": base.dark,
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
        yield key, rgb, base.objs[key], item["joints"], item["explode"]
    for side, name in SIDE.items():
        piece = (
            s.steering_frame(side)[0]
            .rotate((-90 * side, 0, 0))
            .translate((0, 60 * side, 0))
        )
        yield name, base.silver, piece, "", (0, 28 * side, 0)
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


def glb(nodes):
    scene = tm.Scene()
    for name, color, geom, *_ in nodes:
        t = to_t(geom)
        t.vertices = t.vertices[:, [0, 2, 1]] * [0.001, 0.001, -0.001]
        rgb = np.round(np.array(color) ** 0.47 * 255).astype("uint8")
        t.visual.face_colors = np.r_[rgb, 255].astype("uint8")
        scene.add_geometry(t, node_name=name, geom_name=name)
    return scene.export(file_type="glb")


def viewer(nodes, destination):
    """Pack each component once. Filter by frame type in the viewer."""
    records = []
    for (name, rgb, obj, joint, explode), frame in nodes:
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
                "frame": frame,
            }
        )
    destination.write_text(
        "const promiseParts = " + json.dumps(records, separators=(",", ":")) + ";\n",
        encoding="ascii",
    )


def straight():
    base.build()
    for item in base.scene:
        name = item["key"]
        yield name, item["color"], base.objs[name], item["joints"], item["explode"]


def combined():
    steer = list(models())
    fixed = list(straight())
    shared = {row[0] for row in steer} & {row[0] for row in fixed}
    yield from ((p, "both" if p[0] in shared else "steer") for p in steer)
    yield from ((p, "straight") for p in fixed if p[0] not in shared)
