"""Build the static printing guide and slicer downloads with stock Python 3.10+."""

import lzma
import math
import shutil
import struct
import xml.etree.ElementTree as ET
from html.parser import HTMLParser
from pathlib import Path
from zipfile import ZIP_DEFLATED, ZipFile

ROOT = Path(__file__).resolve().parent
SITE = ROOT.parent / ".build-printing"
VERTEX = struct.Struct("<3f")
FACE = struct.Struct("<B3i")
TRIANGLE = struct.Struct("<12fH")


def export_stl(source, destination):
    """Expand our indexed, millimeter PLY meshes without rounding or simplifying."""
    with lzma.open(source, "rb") as stream:
        header = []
        for line in stream:
            if line == b"end_header\n":
                break
            if not line.startswith(b"comment "):
                header.append(line.strip())
        # This reader intentionally accepts only the exact layout in Resin/meshes.
        if (
            len(header) != 8
            or header[:2] != [b"ply", b"format binary_little_endian 1.0"]
            or (
                header[3:6]
                != [b"property float x", b"property float y", b"property float z"]
                or header[7] != b"property list uchar int vertex_indices"
            )
        ):
            raise ValueError(f"Unsupported PLY layout in {source}")
        count = int(header[2].removeprefix(b"element vertex "))
        faces = int(header[6].removeprefix(b"element face "))
        points = list(VERTEX.iter_unpack(stream.read(VERTEX.size * count)))
        data = stream.read()
    if len(points) != count or len(data) != faces * FACE.size or not faces:
        raise ValueError(f"Invalid mesh size in {source}")

    with destination.open("wb") as out:
        out.write(
            struct.pack("<80sI", b"PROMISE | NASA/JPL-Caltech derivative | mm", faces)
        )
        for n, i, j, k in FACE.iter_unpack(data):
            if n != 3 or min(i, j, k) < 0:
                raise ValueError(f"Invalid triangle in {source}")
            a, b, c = points[i], points[j], points[k]
            ux, uy, uz = b[0] - a[0], b[1] - a[1], b[2] - a[2]
            vx, vy, vz = c[0] - a[0], c[1] - a[1], c[2] - a[2]
            x, y, z = uy * vz - uz * vy, uz * vx - ux * vz, ux * vy - uy * vx
            length = math.hypot(x, y, z)
            if not math.isfinite(length) or length == 0:
                raise ValueError(f"Invalid normal in {source}")
            out.write(TRIANGLE.pack(x / length, y / length, z / length, *a, *b, *c, 0))
    print(f"{destination.name}: {faces:,} triangles")


def check_plate(path):
    with ZipFile(path) as plate:
        model = ET.fromstring(plate.read("3D/3dmodel.model"))
    count = len(model.findall("{*}build/{*}item"))
    expected = {
        "00-Check-fit": 3,
        "A-Chassis": 11,
        "B-Running-gear": 8,
        "PROMISE-Ornament-Right": 1,
    }
    if model.get("unit") != "millimeter" or count != expected[path.stem]:
        raise ValueError(f"Incorrect units or number of parts in {path}")
    print(f"{path.relative_to(ROOT)}: {count} build items")


class Links(HTMLParser):
    def __init__(self):
        super().__init__()
        self.anchors = set()
        self.links = set()

    def handle_starttag(self, tag, attrs):
        for attr, value in attrs:
            if attr == "id":
                if value in self.anchors:
                    raise ValueError(f"Duplicate HTML ID: {value}")
                self.anchors.add(value)
            if attr in ("href", "src") and not value.startswith("https://"):
                self.links.add(value)

    def check(self, root):
        for link in self.links:
            if link.startswith("#"):
                if link[1:] not in self.anchors:
                    raise ValueError(f"Missing section {link}")
            elif not (root / link).is_file():
                raise FileNotFoundError(root / link)


def build():
    # Keep the site separate from the simulation tree, local caches and source files.
    SITE.mkdir(exist_ok=True)
    for folder in ("FDM", "Resin", "Ornament", "assets"):
        (SITE / folder).mkdir(exist_ok=True)
    for path in (ROOT / "assets").iterdir():
        if path.suffix in {".css", ".js", ".jpg", ".svg"}:
            shutil.copyfile(path, SITE / "assets" / path.name)

    for path in sorted((ROOT / "Resin/meshes").glob("*.ply.xz")):
        export_stl(path, SITE / "Resin" / path.name.replace(".ply.xz", ".stl"))
    for path in sorted(ROOT.glob("*/*.glb.zip")):
        with ZipFile(path) as archive:
            name = path.stem
            glb = archive.read(name)
            if glb[:4] != b"glTF":
                raise ValueError(path)
            (SITE / path.parent.name / name).write_bytes(glb)
    for path in ROOT.glob("**/*.3mf"):
        # Use only the production plates and test plate, never local regeneration outputs.
        if path.parent.relative_to(ROOT).as_posix() in {
            "FDM/Plates",
            "FDM/Loose-fit",
            "Ornament",
        }:
            check_plate(path)
            dest = SITE / path.relative_to(ROOT)
            dest.parent.mkdir(exist_ok=True)
            shutil.copyfile(path, dest)
    for path in (ROOT / "Ornament").glob("*.stl"):
        shutil.copyfile(path, SITE / "Ornament" / path.name)
    with ZipFile(SITE / "PROMISE-FDM.zip", "w", ZIP_DEFLATED) as kit:
        for directory in ("STL", "Loose-fit", "Plates"):
            for path in sorted((ROOT / "FDM" / directory).iterdir()):
                if path.suffix in {".3mf", ".stl"}:
                    kit.write(path, path.relative_to(ROOT / "FDM"))
        kit.write(ROOT / "FDM/README.md", "README.md")
        for name in ("NOTICE.md", "LICENSE"):
            kit.write(ROOT.parent / name, name)
        for path in (SITE / "FDM").glob("*.glb"):
            kit.write(path, path.name)

    html = (ROOT / "index.html").read_text(encoding="utf-8")
    source = Links()
    source.feed(html)
    source.check(ROOT)
    # In a checkout the same page offers compressed source meshes. On Pages it
    # links directly to slicer inputs, with no browser-side decompression.
    html = (
        html.replace("Resin/meshes/", "Resin/")
        .replace(".ply.xz", ".stl")
        .replace("PLY.XZ", "STL")
        .replace(".glb.zip", ".glb")
        .replace("GLB ZIP", "GLB")
        .replace(
            "<!-- kit -->",
            '<a class="action" href="PROMISE-FDM.zip" download>Download FDM kit · ZIP</a>',
        )
    )
    start = html.index("<!-- source-only -->")
    end = html.index("<!-- end-source -->", start) + len("<!-- end-source -->")
    html = html[:start] + html[end:]
    links = Links()
    links.feed(html)
    links.check(SITE)
    if "PROMISE-FDM.zip" not in links.links:
        raise ValueError("Missing FDM kit link")
    (SITE / "index.html").write_text(html, encoding="utf-8")
    print(f"Checked {len(links.links)} local links. Open {SITE / 'index.html'}")


if __name__ == "__main__":
    build()
