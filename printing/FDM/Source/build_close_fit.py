"""Export 0.20/0.30 mm PROMISE rotating joints. Reuse the existing print layouts."""

import argparse
import xml.etree.ElementTree as ET
from contextlib import contextmanager
from pathlib import Path
from zipfile import ZipFile

import trimesh as tm

import moving
import steering
from close_fit_mark import mark
from common import box, cyl, union
from package_fdm import bed, write_3mf

FDM = Path(__file__).resolve().parents[1]
GAPS = (2, 3)
MAST = "06-Mast"
PARTS = {
    "05-Wheel": moving.wheel,
    MAST: moving.mast,
    "09-Drill-rail": moving.boom,
    "10-Auger": moving.bit,
    "11-Swivel": steering.swivel,
}
LAYOUTS = [
    "Plates/A-Chassis.3mf",
    "Plates/B-Running-gear.3mf",
    "Steering/Standard/B-Steering.3mf",
    "Steering/Standard/Retrofit.3mf",
    "Steering/Standard/Wheels-only.3mf",
]


@contextmanager
def clearance(tenths):
    if tenths not in GAPS:
        raise ValueError(tenths)
    previous = moving.EXTRA_GAP
    try:
        moving.EXTRA_GAP = (tenths - 4) / 10
        yield
    finally:
        moving.EXTRA_GAP = previous


def mast_sample(tenths):
    # Keep the actual foot and the entire spindle below the upper collar.
    foot, stem = moving.mast()
    post = stem ^ cyl(0, 0, -1, 16.4, 10)
    grip = union(
        post,
        cyl(0, 0, 16.25, 17.1, 5.96, 12, 6.6),
        cyl(0, 0, 17, 23.65, 6.6, 12),
        cyl(0, 0, 23.6, 24.2, 6.6, 12, 6.0),
        mark(tenths).translate((0, 0, 24.2)),
    )
    return [foot, grip]


def hub_sample(tenths):
    # The same hex insert as 00-Check-fit with a longer tab for the number.
    pin, tab = moving.coupon()
    return [
        pin,
        union(tab, box(16, 0, 2, 12, 7, 4), mark(tenths).translate((15.92, 0, 4))),
    ]


def relayout(source, target, variants):
    """Keep all original fixed meshes and XY transforms, including repeated wheels."""
    original = tm.load(source, force="scene", process=False)
    with ZipFile(source) as f:
        root = ET.fromstring(f.read("3D/3dmodel.model"))
    names = {o.get("id"): o.get("name") for o in root.findall("{*}resources/{*}object")}
    items = []
    for i in root.findall("{*}build/{*}item"):
        transform = list(map(float, i.attrib["transform"].split()))
        if transform[:9] != [1, 0, 0, 0, 1, 0, 0, 0, 1] or transform[11] != 0:
            raise ValueError(f"Expected a flat, translation-only layout in {source}")
        name = names[i.attrib["objectid"]]
        items.append(
            (name, variants.get(name, original.geometry[name]), *transform[9:11])
        )
    write_3mf(str(target), items)


def export(dest, base=FDM):
    tests = dest / "Tests"
    tests.mkdir(parents=True, exist_ok=True)
    masts, hubs, pivots = [], [], []
    for gap, sign in zip(GAPS, (-1, 1), strict=True):
        folder = dest / f"0.{gap}0mm"
        folder.mkdir(exist_ok=True)
        with clearance(gap):
            tag = f"0{gap}0"
            parts = {name: bed(fn()) for name, fn in PARTS.items()}
            for name, mesh in parts.items():
                mesh.export(folder / (name + ".stl"))
            write_3mf(
                str(folder / "06-Mast.3mf"), [(f"06-Mast-{tag}", parts[MAST], 128, 128)]
            )
            for path in LAYOUTS:
                relayout(base / path, folder / Path(path).name, parts)
            masts.append(
                (f"00-Mast-{tag}", bed(mast_sample(gap)), 128 + sign * 17, 128)
            )
            hubs.append((f"00-Hub-{tag}", bed(hub_sample(gap)), 128 + sign * 30, 128))
            pivots.append(
                (f"11-Swivel-{tag}", parts["11-Swivel"], 128 + sign * 46, 128)
            )
    hubs.append(("00-Hex-test", bed(moving.testkey()), 128, 128))
    pivots.extend(
        [
            ("12-Carrier", bed(steering.carrier()), 112, 128),
            ("00-Socket", bed(steering.test_socket()), 141, 128),
        ]
    )
    for name, layout in [
        ("00-Mast-fit", masts),
        ("00-Hub-fit", hubs),
        ("00-Swivel-fit", pivots),
    ]:
        write_3mf(str(tests / (name + ".3mf")), layout)


if __name__ == "__main__":
    cli = argparse.ArgumentParser(description=__doc__)
    cli.add_argument("output", type=Path)
    cli.add_argument(
        "--base", type=Path, default=FDM, help="Original printing/FDM directory"
    )
    args = cli.parse_args()
    export(args.output, args.base)
