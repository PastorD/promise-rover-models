"""Export and check the standard and loose-fit STL files and 3MF plates."""

import itertools
import os
import zipfile

import lib3mf
import moving
import numpy as np
import trimesh as tm
from assembly import build, collision_report, kitparts, save_model
from common import box, to_t, union
from meshlib import mrmeshpy as mr
from moving import bit, boom, coupon, mast, testkey, wheel

BASE = "kit/FDM/"


def fmt(n):
    return f"{float(n):.7f}".rstrip("0").rstrip(".")


def write_3mf(path, parts):
    with zipfile.ZipFile(
        path, "w", compression=zipfile.ZIP_DEFLATED, compresslevel=6
    ) as z:
        z.writestr(
            "[Content_Types].xml",
            '<?xml version="1.0" encoding="UTF-8"?><Types xmlns="http://schemas.openxmlformats.org/package/2006/content-types"><Default Extension="rels" ContentType="application/vnd.openxmlformats-package.relationships+xml"/><Default Extension="model" ContentType="application/vnd.ms-package.3dmanufacturing-3dmodel+xml"/></Types>',
        )
        z.writestr(
            "_rels/.rels",
            '<?xml version="1.0" encoding="UTF-8"?><Relationships xmlns="http://schemas.openxmlformats.org/package/2006/relationships"><Relationship Target="/3D/3dmodel.model" Id="rel0" Type="http://schemas.microsoft.com/3dmanufacturing/2013/01/3dmodel"/></Relationships>',
        )
        xml = [
            '<?xml version="1.0" encoding="UTF-8"?>',
            '<model unit="millimeter" xml:lang="en-US" xmlns="http://schemas.microsoft.com/3dmanufacturing/core/2015/02"><metadata name="Title">PROMISE | '
            + os.path.basename(path)
            + "</metadata><resources>",
        ]
        build = ["<build>"]
        keys = {}
        for i, (key, part, x, y) in enumerate(parts):
            if key not in keys:
                keys[key] = str(len(keys) + 1)
                xml.append(
                    '<object id="'
                    + keys[key]
                    + '" type="model" name="'
                    + key
                    + '"><mesh><vertices>'
                )
                xml.extend(
                    '<vertex x="{}" y="{}" z="{}"/>'.format(*tuple(fmt(a) for a in row))
                    for row in part.vertices
                )
                xml.append("</vertices><triangles>")
                xml.extend(
                    f'<triangle v1="{a}" v2="{b}" v3="{c}"/>' for a, b, c in part.faces
                )
                xml.append("</triangles></mesh></object>")
            build.append(
                '<item objectid="'
                + keys[key]
                + '" transform="1 0 0 0 1 0 0 0 1 '
                + fmt(x)
                + " "
                + fmt(y)
                + ' 0"/>'
            )
        xml += ["</resources>"] + build + ["</build></model>"]
        z.writestr("3D/3dmodel.model", "".join(xml))
    w = lib3mf.get_wrapper()
    m = w.CreateModel()
    r = m.QueryReader("3mf")
    r.ReadFromFile(os.path.abspath(path))
    print(
        os.path.basename(path),
        r.GetWarningCount(),
        "warnings, objects",
        m.GetBuildItems().Count(),
        flush=True,
    )
    assert r.GetWarningCount() == 0
    s = tm.load(path, force="scene", process=False)
    assert len(s.graph.nodes_geometry) == len(parts)
    print("bounds", np.round(s.bounds, 2))
    assert (s.bounds[0] >= -1e-5).all() and (s.bounds[1] < 256).all()
    for a in s.geometry.values():
        assert a.is_volume and a.is_watertight and a.area_faces.min() > 1e-12
    for (k, t, x, y), (n, p, x2, y2) in itertools.combinations(parts, 2):
        gap = np.abs([x - x2, y - y2]) - (t.extents[:2] + p.extents[:2]) / 2
        assert max(gap) > 2.8, (k, n, gap)


def bed(models):
    t = tm.util.concatenate([to_t(m) for m in models])
    t.apply_translation(
        [-t.bounds[:, 0].mean(), -t.bounds[:, 1].mean(), -t.bounds[0, 2]]
    )
    return t


def run():
    moving.EXTRA_GAP = 0.0
    for folder in ["STL", "Plates", "Loose-fit"]:
        os.makedirs(BASE + folder, exist_ok=True)
    build()
    collision_report()
    save_model()
    kitparts["00-Bearing-test"] = coupon()
    kitparts["00-Hex-test"] = testkey()
    pieces = {}
    for k, p in kitparts.items():
        t = bed(p)
        path = BASE + "STL/" + k + ".stl"
        t.export(path)
        q = tm.load(path)
        z = mr.loadMesh(path)
        print(
            k,
            "shells",
            q.body_count,
            "faces",
            len(q.faces),
            "zero",
            sum(q.area_faces < 1e-10),
            "valid",
            q.is_volume,
            "bad",
            mr.findSelfCollidingTrianglesBS(z).count(),
            flush=True,
        )
        assert (
            q.is_volume
            and q.body_count == len(p)
            and q.area_faces.min() > 1e-10
            and not mr.findSelfCollidingTrianglesBS(z).count()
        )
        pieces[k] = t

    def item(k, x, y):
        key = next(n for n in pieces if n.startswith(k))
        return key, pieces[key], x, y

    def writeplates(suffix):
        A = [
            item("01", 94, 78),
            item("02", 216, 58),
            item("06", 211, 122),
            item("07", 232, 124),
            item("08", 186, 179),
            item("09", 88, 178),
            item("10", 226, 175),
        ] + [item("04", 85 + i * 21, 212) for i in range(4)]
        B = [item("03-Frame-L", 128, 42), item("03-Frame-R", 128, 117)] + [
            item("05", 60 + x * 68, 179 + y * 49) for x in range(3) for y in range(2)
        ]
        for L, plate in [("A-Chassis", A), ("B-Running-gear", B)]:
            write_3mf(BASE + suffix + "/" + L + ".3mf", plate)

    writeplates("Plates")
    c = [item("00-B", 102, 124), item("00-H", 127, 124)]
    moving.EXTRA_GAP = 0.1
    kitparts["00-Loose-test"] = coupon()
    # Add a raised pad on the tab to distinguish the 0.50 mm test, with the free-running rim unchanged.
    p = kitparts["00-Loose-test"]
    p[1] = union(p[1], box(13, 0, 4.66, 2.3, 4.8, 1.72))
    pieces["00-Loose-test"] = bed(p)
    c.append(item("00-L", 152, 124))
    write_3mf(BASE + "Plates/00-Check-fit.3mf", c)
    for k, fun in [("05", wheel), ("06", mast), ("09", boom), ("10", bit)]:
        key = next(n for n in pieces if n.startswith(k))
        t = bed(fun())
        pieces[key] = t
        path = BASE + "Loose-fit/" + key + ".stl"
        t.export(path)
        q = tm.load(path)
        z = mr.loadMesh(path)
        print(
            key,
            "loose",
            q.is_volume,
            q.body_count,
            mr.findSelfCollidingTrianglesBS(z).count(),
            q.area_faces.min(),
        )
        assert (
            q.is_volume
            and q.body_count == 2
            and not mr.findSelfCollidingTrianglesBS(z).count()
        )
    writeplates("Loose-fit")


if __name__ == "__main__":
    run()
