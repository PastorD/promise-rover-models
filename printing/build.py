"""Build the static printing guide and slicer downloads with stock Python 3.10+."""

import json
import lzma
import math
import shutil
import struct
import xml.etree.ElementTree as ET
from base64 import b64encode
from html.parser import HTMLParser
from pathlib import Path
from zipfile import ZIP_DEFLATED, ZipFile

ROOT = Path(__file__).resolve().parent
DEFAULT_SITE = ROOT.parent / ".build-printing"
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


def check_plate(path):
    expected = {
        "00-Fit-tests": 37,
        "Display": 1,
        "Rolling-white": 1,
        "Rolling-gray": 2,
        "Tub-white": 1,
        "Deck-white": 2,
        "Terrain-gray": 7,
        "Terrain-orange": 5,
        "Feed-gray": 4,
        "Linkage-orange": 3,
        "White": 2,
        "Orange": 5,
        "Gray-steering": 7,
        "Gray-straight": 3,
        "05-Matte-black": 6,
        "06-09-Gray": 2,
        "11-Gray": 4,
        "PROMISE-Ornament-Right": 1,
    }
    with ZipFile(path) as plate:
        model = ET.fromstring(plate.read("3D/3dmodel.model"))
    count = len(model.findall("{*}build/{*}item"))
    if model.get("unit") != "millimeter" or count != expected[path.stem]:
        raise ValueError(f"Incorrect units or number of parts in {path}")


def check_stl(path):
    with path.open("rb") as source:
        source.seek(80)
        (count,) = struct.unpack("<I", source.read(4))
    if not count or path.stat().st_size != 84 + TRIANGLE.size * count:
        raise ValueError(f"Invalid triangle count in {path}")


def fdm_files():
    """Return an explicit manifest for the shared and selectable files."""
    files = ["README.md", "00-Fit-tests.3mf"]
    for name in (
        "White",
        "Orange",
        "Gray-steering",
        "Gray-straight",
        "Display",
        "Rolling-white",
        "Rolling-gray",
        "Tub-white",
        "Deck-white",
        "Terrain-gray",
        "Terrain-orange",
    ):
        files.append(f"Common/{name}.3mf")
    for name in (
        "01-Chassis",
        "02-Power-pod",
        "03-Frame-L",
        "03-Frame-R",
        "03-Steering-L",
        "03-Steering-R",
        "04-Frame-key",
        "07-Camera",
        "08-Drill-seat",
        "12-Carrier",
        "13-Display",
        "14-Body",
        "15-Runner-L",
        "15-Runner-R",
        "16-Tub",
        "17-Deck",
        "18-Crank",
        "20-Keeper",
        "22-Bogie-L",
        "22-Bogie-R",
        "26-Lock-pin",
    ):
        files.append(f"Common/{name}.stl")
    for i in range(1, 6):
        folder = f"0.{i}0mm"
        for name in (
            "05-Matte-black",
            "06-09-Gray",
            "11-Gray",
            "Feed-gray",
            "Linkage-orange",
        ):
            files.append(f"{folder}/{name}.3mf")
        for name in (
            "05-Wheel",
            "06-Mast",
            "09-Drill-rail",
            "10-Auger",
            "11-Swivel",
            "19-Equalizer",
            "21-Rocker-L",
            "21-Rocker-R",
            "23-Bogie-pin",
            "24-Guide",
            "25-Slide",
        ):
            files.append(f"{folder}/{name}.stl")
    builds = json.loads(
        (ROOT / "assets/builds.js")
        .read_text()
        .removeprefix("const buildPlans = ")
        .strip()
        .removesuffix(";")
    )
    if len(builds) != 5:
        raise ValueError("Missing FDM build")
    for build in builds.values():
        files.append("Manuals/" + build["pdf"])
        pieces, joints, colors = build["counts"]
        if (
            sum(r["qty"] for r in build["rows"]) != pieces
            or len(set(r["color"] for r in build["rows"])) != colors
            or sum(len(step["new"]) for step in build["steps"]) != pieces
        ):
            raise ValueError("Inventory mismatch in " + build["name"])
        for row in build["rows"]:
            dirs = (
                [f"0.{n}0mm" for n in range(1, 6)]
                if row["folder"] == "Gap"
                else ["Common"]
            )
            for folder in dirs:
                if folder + "/" + row["file"] not in files:
                    raise ValueError("Missing file " + row["file"])
    return files


def data_url(path, kind="application/octet-stream"):
    return f"data:{kind};base64," + b64encode(path.read_bytes()).decode("ascii")


def offline_guide(html, files):
    """Keep the viewer, illustrations and plate selector usable without a server."""
    assets = ROOT / "assets"
    body = html.split("<!-- fdm-start -->")[1].split("<!-- fdm-end -->")[0]
    page = (
        """<!doctype html>
<html lang="en">
<head>
  <meta charset="utf-8">
  <meta name="viewport" content="width=device-width,initial-scale=1">
  <title>PROMISE • FDM print and assembly guide</title>
  <style>"""
        + (assets / "guide.css").read_text(encoding="utf-8")
        + """</style>
</head>
<body id="top">
  <nav class="guide-nav" aria-label="Guide">
    <a class="guide-brand" href="#top">PROMISE</a>
    <a href="#fdm">Builds &amp; fits</a><a href="#colors">Print by color</a>
    <a href="#view">3D view</a><a href="#build">Assembly</a>
  </nav>
  <main>
    <header><h1>Print the PROMISE rover</h1></header>
"""
        + body
        + """
  </main>
  <footer><a href="#top">Back to top ↑</a>
  <p>Based on NASA/JPL-Caltech visualization assets. No NASA endorsement is implied.</p></footer>"""
    )
    page = page.replace("<!-- fdm-kit -->", "")
    previews = {
        name: data_url(assets / f"{name}.jpg", "image/jpeg")
        for name in ("display", "straight", "steer", "roll", "terrain")
    }
    for name in ("tests", "exploded", "bar", "steer", "rover"):
        path = assets / f"{name}.jpg"
        page = page.replace(f"assets/{name}.jpg", data_url(path, "image/jpeg"))
    # Generate the selection table from the same set of files as the web downloads.
    downloads = {}
    for name in files:
        if name.endswith(".pdf"):
            page = page.replace(
                "FDM/" + name, data_url(ROOT / "FDM" / name, "application/pdf")
            )
        if name.endswith((".3mf", "10-Auger.stl", "06-Mast.stl")):
            if name == "00-Fit-tests.3mf":
                page = page.replace("FDM/" + name, data_url(ROOT / "FDM" / name))
            else:
                downloads[name] = data_url(ROOT / "FDM" / name)
                page = page.replace(f'href="FDM/{name}"', f'href="{name}"')
    if len(downloads) != 46 or 'src="assets/' in page or 'href="FDM/' in page:
        raise ValueError("Offline guide is incomplete")
    page += "<script>window.plateFiles=" + json.dumps(downloads) + ";</script>\n"
    page += "<script>window.previews=" + json.dumps(previews) + ";</script>\n"
    for script in ("parts.js", "builds.js", "extra.js", "viewer.js"):
        page += (
            "<script>" + (assets / script).read_text(encoding="utf-8") + "</script>\n"
        )
    return page + "</body></html>\n"


def kit(html, site):
    files = fdm_files()
    folder = ROOT / "FDM"
    actual = {
        p.relative_to(folder).as_posix()
        for p in folder.rglob("*")
        if p.suffix in {".stl", ".3mf", ".pdf"}
    }
    if diff := actual.symmetric_difference(set(files) - {"README.md"}):
        raise ValueError(f"FDM manifest mismatch: {sorted(diff)}")
    for name in files:
        source = folder / name
        if source.suffix == ".3mf":
            check_plate(source)
        elif source.suffix == ".stl":
            check_stl(source)
        dest = site / "FDM" / name
        dest.parent.mkdir(exist_ok=True, parents=True)
        shutil.copyfile(source, dest)
    guide = site / "FDM/Guide.html"
    guide.write_text(offline_guide(html, files), encoding="utf-8")
    target = site / "PROMISE-FDM.zip"
    with ZipFile(target, "w", ZIP_DEFLATED) as archive:
        for name in files + ["Guide.html"]:
            archive.write(site / "FDM" / name, name)
        for name in ("NOTICE.md", "LICENSE"):
            archive.write(ROOT.parent / name, name)
    with ZipFile(target) as archive:
        if archive.testzip() or len(set(archive.namelist())) != len(files) + 3:
            raise ValueError("Incomplete PROMISE-FDM.zip")
    print(
        "Verified 37 FDM plates, 76 STLs, five illustrated manuals and the offline kit"
    )


def check_links(html, directory):
    parser = Links()
    parser.feed(html)
    parser.check(directory)
    print(f"Checked {len(parser.links)} links in {directory.name}")
    return parser.links


def build(site=DEFAULT_SITE):
    """Export a complete guide to a standalone folder or the project site."""
    for folder in ("FDM", "Resin", "Ornament", "assets"):
        (site / folder).mkdir(exist_ok=True, parents=True)
    for path in (ROOT / "assets").iterdir():
        if path.suffix in {".css", ".js", ".jpg"}:
            shutil.copyfile(path, site / "assets" / path.name)
    for path in sorted((ROOT / "Resin/meshes").glob("*.ply.xz")):
        export_stl(path, site / "Resin" / path.name.replace(".ply.xz", ".stl"))
    for folder in ("Resin", "assets"):
        for path in (ROOT / folder).glob("*.glb.zip"):
            with ZipFile(path) as archive:
                glb = archive.read(path.stem)
                if glb[:4] != b"glTF":
                    raise ValueError(path)
                (site / folder / path.stem).write_bytes(glb)
    for ext, check in ((".3mf", check_plate), (".stl", check_stl)):
        path = ROOT / "Ornament" / ("PROMISE-Ornament-Right" + ext)
        check(path)
        shutil.copyfile(path, site / "Ornament" / path.name)
    html = (ROOT / "index.html").read_text(encoding="utf-8")
    check_links(html, ROOT)
    kit(html, site)
    html = (
        html.replace("Resin/meshes/", "Resin/")
        .replace(".ply.xz", ".stl")
        .replace("PLY.XZ", "STL")
        .replace(".glb.zip", ".glb")
        .replace("GLB ZIP", "GLB")
        .replace(
            "<!-- fdm-kit -->",
            '<a href="PROMISE-FDM.zip" download>Full FDM kit · ZIP</a>'
            '<a href="FDM/Guide.html" download>Offline guide · HTML</a>',
        )
    )
    start = html.index("<!-- source-only -->")
    end = html.index("<!-- end-source -->", start) + len("<!-- end-source -->")
    html = html[:start] + html[end:]
    links = check_links(html, site)
    if not {"PROMISE-FDM.zip", "FDM/Guide.html", "FDM/00-Fit-tests.3mf"} <= links:
        raise ValueError("Missing FDM download")
    (site / "index.html").write_text(html, encoding="utf-8")
    print(f"Open {site / 'index.html'}")


if __name__ == "__main__":
    build()
