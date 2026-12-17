"""Build the print library, reference GLBs and interactive viewer data."""

import argparse
from contextlib import contextmanager
from pathlib import Path
from zipfile import ZIP_DEFLATED, ZipFile

import assembly as base
import build_steering as steer
import moving
import samples
import levels
import steering
from package_fdm import bed, write_3mf

GAPS = range(1, 6)
TEST = "00-Fit-tests.3mf"
PARTS = {
    "05-Wheel": moving.wheel,
    "06-Mast": moving.mast,
    "09-Drill-rail": moving.boom,
    "10-Auger": moving.bit,
    "11-Swivel": steering.swivel,
}
COMMON_PLATES = {
    "White": [("01-Chassis", 105, 128), ("07-Camera", 216, 128)],
    "Orange": [("04-Frame-key", 96 + i * 21, 105) for i in range(4)]
    + [("08-Drill-seat", 128, 146)],
    "Gray-steering": [
        ("03-Steering-L", 128, 45),
        ("03-Steering-R", 128, 121),
        ("02-Power-pod", 70, 206),
    ]
    + [("12-Carrier", 134 + 24 * i, 206) for i in range(4)],
    "Gray-straight": [
        ("03-Frame-L", 128, 45),
        ("03-Frame-R", 128, 121),
        ("02-Power-pod", 128, 206),
    ],
}
GAP_PLATES = {
    "05-Matte-black": [("05-Wheel", x, y) for y in (100, 156) for x in (71, 128, 185)],
    "06-09-Gray": [("06-Mast", 128, 149), ("09-Drill-rail", 128, 109)],
    "11-Gray": [("11-Swivel", x, 128) for x in (77, 111, 145, 179)],
}


@contextmanager
def fit(i):
    if i not in GAPS:
        raise ValueError(i)
    previous = moving.GAP
    try:
        moving.GAP = i / 10
        yield
    finally:
        moving.GAP = previous


def common():
    base.build()
    parts = {k: p for k, p in base.kitparts.items() if k not in PARTS}
    parts.update(
        {name: steering.steering_frame(side) for side, name in steer.SIDE.items()}
    )
    parts["12-Carrier"] = steering.carrier()
    return parts


def fit_plate():
    for i in GAPS:
        with fit(i):
            for (name, items), y in zip(
                samples.row(i).items(), (29, 66, 107, 147), strict=True
            ):
                yield f"{name}-0.{i}0mm", bed(items), 38 + 45 * (i - 1), y
    coords = {
        "Key": (28, 184),
        "Through": (55, 184),
        "Blind": (83, 184),
        "Hex": (112, 184),
        "Carrier": (151, 184),
        "Socket": (188, 184),
        "Axles": (128, 217),
    }
    for k, p in samples.gauges().items():
        yield k, bed(p), *coords[k]
    for i in GAPS:
        with fit(i):
            male, female = levels.slide_samples()
            yield f"Track-{i}", bed(male), 29 + 45 * (i - 1), 240
            yield f"Channel-{i}", bed(female), 47 + 45 * (i - 1), 240


def group(path, parts, layouts):
    path.mkdir(exist_ok=True, parents=True)
    meshes = {name: bed(models) for name, models in parts.items()}
    for name, mesh in meshes.items():
        mesh.export(path / (name + ".stl"))
    for name, layout in layouts.items():
        write_3mf(
            str(path / (name + ".3mf")), [(k, meshes[k], x, y) for k, x, y in layout]
        )


def export(folder):
    fdm = folder / "FDM"
    group(
        fdm / "Common",
        {**common(), **levels.fixed()},
        COMMON_PLATES | levels.FIXED_PLATES,
    )
    write_3mf(str(fdm / TEST), list(fit_plate()))
    for i in GAPS:
        with fit(i):
            group(
                fdm / f"0.{i}0mm",
                {k: f() for k, f in PARTS.items()} | levels.variable(),
                GAP_PLATES | levels.FIT_PLATES,
            )
    assets = folder / "assets"
    assets.mkdir(exist_ok=True, parents=True)
    with fit(3):
        steer.viewer(steer.combined(), assets / "parts.js")
        for name, parts in [
            ("Steering", steer.models(steer.turn(0))),
            ("Straight", steer.straight()),
        ]:
            data = steer.glb(parts)
            ref = f"PROMISE-{name}.glb"
            with ZipFile(assets / (ref + ".zip"), "w", ZIP_DEFLATED) as z:
                z.writestr(ref, data)


if __name__ == "__main__":
    cl = argparse.ArgumentParser(description=__doc__)
    cl.add_argument("target", type=Path)
    export(cl.parse_args().target)
