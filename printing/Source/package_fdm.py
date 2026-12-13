"""3MF writer and bed orientation. Keep nested shells in one build object."""

import itertools
import os
import zipfile

import lib3mf
import numpy as np
import trimesh as tm
from common import to_t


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
