"""Build the static printing guide and slicer downloads with stock Python 3.10+."""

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
        "00-Mast-fit": 2,
        "00-Hub-fit": 3,
        "00-Swivel-fit": 4,
        "06-Mast": 1,
        "00-Check-fit": 3,
        "A-Chassis": 11,
        "B-Running-gear": 8,
        "PROMISE-Ornament-Right": 1,
        "00-Steering-fit": 4,
        "B-Steering": 16,
        "Retrofit": 10,
        "Wheels-only": 6,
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


def steering_downloads():
    """Package the alternate running gear without duplicating the common files in Git."""
    variant = ROOT / "FDM/Steering"
    dest = SITE / "FDM/Steering"
    dest.mkdir(parents=True, exist_ok=True)
    plates = sorted(variant.glob("**/*.3mf"))
    if len(plates) != 7:
        raise ValueError("Expected one steering test and three plates per clearance")
    for plate in plates:
        check_plate(plate)
    for name in ("00-Steering-fit.3mf", "pivot.jpg"):
        shutil.copyfile(variant / name, dest / name)

    # A single local HTML file works offline, even when browsers block file:// fetch.
    page = (variant / "index.html").read_text(encoding="utf-8")
    links = Links()
    links.feed(page)
    links.check(variant)
    styles = (ROOT / "assets/guide.css").read_text(encoding="utf-8")
    page = page.replace(
        '<link rel="stylesheet" href="../../assets/guide.css" />',
        f"<style>{styles}</style>",
    )
    for image in ("pivot.jpg", "exploded.jpg", "corner.jpg"):
        encoded = b64encode((variant / image).read_bytes()).decode("ascii")
        page = page.replace(f'src="{image}"', f'src="data:image/jpeg;base64,{encoded}"')
    for script in ("parts.js", "../../assets/viewer.js"):
        page = page.replace(f'<script src="{script}" defer></script>', "")
        js = (variant / script).read_text(encoding="utf-8")
        page = page.replace("</body>", f"<script>{js}</script>\n</body>")
    if (
        "<link " in page
        or "<script src=" in page
        or page.count('src="data:image/jpeg;') != 3
    ):
        raise ValueError("Incomplete offline steering guide")
    (dest / "index.html").write_text(page, encoding="utf-8")

    # Each fit choice is self-contained. Keep alternative plates clearly separated.
    fdm = ROOT / "FDM"
    for full, archive in [
        (True, "PROMISE-Steering-Kit.zip"),
        (False, "PROMISE-Steering-Retrofit.zip"),
    ]:
        with ZipFile(SITE / archive, "w", ZIP_DEFLATED) as kit:
            kit.writestr("PROMISE-Steering.html", page)
            for name in ("LICENSE", "NOTICE.md"):
                kit.write(ROOT.parent / name, name)
            kit.write(variant / "Checks.txt", "Checks.txt")
            kit.write(variant / "00-Steering-fit.3mf", "Test/00-Steering-fit.3mf")
            kit.write(variant / "README.md", "START-HERE.md")
            for part in sorted((variant / "STL").glob("*.stl")):
                kit.write(part, "STL/" + part.name)
            for fit in ("Standard", "Loose-fit"):
                kit.write(
                    variant / fit / "Retrofit.3mf",
                    f"Separate/{fit}/Retrofit.3mf" if full else f"{fit}/Retrofit.3mf",
                )
                kit.write(variant / fit / "11-Swivel.stl", f"STL/{fit}/11-Swivel.stl")
                if full:
                    original = fdm / ("Plates" if fit == "Standard" else fit)
                    kit.write(original / "A-Chassis.3mf", f"{fit}/A-Chassis.3mf")
                    kit.write(variant / fit / "B-Steering.3mf", f"{fit}/B-Steering.3mf")
                    kit.write(
                        variant / fit / "Wheels-only.3mf",
                        f"Separate/{fit}/Wheels-only.3mf",
                    )
                    for part in sorted(
                        (fdm / ("STL" if fit == "Standard" else fit)).glob("*.stl")
                    ):
                        if part.name.startswith(("00-", "03-")):
                            continue
                        folder = (
                            f"STL/{fit}/"
                            if part.name[:2] in {"05", "06", "09", "10"}
                            else "STL/"
                        )
                        kit.write(part, folder + part.name)
            if full:
                kit.write(fdm / "Plates/00-Check-fit.3mf", "Test/00-Check-fit.3mf")
                name = "PROMISE-Steering-reference.glb"
                with ZipFile(variant / (name + ".zip")) as glb:
                    data = glb.read(name)
                    if data[:4] != b"glTF":
                        raise ValueError(name)
                    kit.writestr("Reference/" + name, data)
                for source in sorted((fdm / "Source").iterdir()):
                    if source.suffix in {".py", ".txt", ".md"}:
                        kit.write(source, "Source/" + source.name)
        with ZipFile(SITE / archive) as kit:
            files = kit.namelist()
            if kit.testzip() or len(set(files)) != len(files):
                raise ValueError(f"Damaged or duplicate file in {archive}")
            stls = [name for name in files if name.endswith(".stl")]
            if len(stls) != (18 if full else 5):
                raise ValueError(f"Unexpected STL list in {archive}")
        print(f"{archive} ready")


def close_fit_downloads():
    """Publish the mast samples and replacements individually and bundle both builds."""
    fdm = ROOT / "FDM"
    src = fdm / "Close-fit"
    out = SITE / "FDM/Close-fit"
    (out / "Tests").mkdir(parents=True, exist_ok=True)
    files = [src / name for name in ("README.md", "test.jpg", "Checks.txt")]
    shutil.copyfile(src / "test.jpg", out / "test.jpg")
    for name in ("00-Mast-fit", "00-Hub-fit", "00-Swivel-fit"):
        files.append(src / "Tests" / f"{name}.3mf")
    for gap in ("0.20mm", "0.30mm"):
        files.extend(
            src / gap / f"{p}.3mf"
            for p in (
                "06-Mast",
                "A-Chassis",
                "B-Running-gear",
                "B-Steering",
                "Retrofit",
                "Wheels-only",
            )
        )
        files.extend(
            src / gap / f"{p}.stl"
            for p in ("05-Wheel", "06-Mast", "09-Drill-rail", "10-Auger", "11-Swivel")
        )
    target = SITE / "PROMISE-FDM-020-030.zip"
    with ZipFile(target, "w", ZIP_DEFLATED) as kit:
        for f in files:
            rel = f.relative_to(src)
            if f.suffix == ".3mf":
                check_plate(f)
                (out / rel).parent.mkdir(parents=True, exist_ok=True)
                shutil.copyfile(f, out / rel)
            kit.write(f, rel)
        for name in (
            "01-Chassis",
            "02-Power-pod",
            "03-Frame-L",
            "03-Frame-R",
            "04-Frame-key",
            "07-Camera",
            "08-Drill-seat",
        ):
            kit.write(fdm / "STL" / f"{name}.stl", f"STL-common/{name}.stl")
        for name in ("03-Steering-L", "03-Steering-R", "12-Carrier"):
            kit.write(fdm / "Steering/STL" / f"{name}.stl", f"STL-common/{name}.stl")
        kit.write(SITE / "FDM/Steering/index.html", "Assembly-Steering.html")
        for name in ("NOTICE.md", "LICENSE"):
            kit.write(ROOT.parent / name, name)
    with ZipFile(target) as kit:
        if kit.testzip() or len(kit.namelist()) != len(set(kit.namelist())):
            raise ValueError(f"Invalid archive: {target}")
    print(f"{target.name} ready")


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

    steering_downloads()
    close_fit_downloads()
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
            "<!-- steering-downloads -->",
            '<a class="action" download href="PROMISE-Steering-Kit.zip">Steering kit · ZIP</a>'
            '<a download href="PROMISE-Steering-Retrofit.zip">Retrofit only · ZIP</a>',
        )
        .replace(
            "<!-- close-fit-download -->",
            '<a download href="PROMISE-FDM-020-030.zip">Both fits · Full builds and STLs</a>',
        )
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
    if not {
        "PROMISE-FDM-020-030.zip",
        "PROMISE-FDM.zip",
        "PROMISE-Steering-Kit.zip",
        "PROMISE-Steering-Retrofit.zip",
    }.issubset(links.links):
        raise ValueError("Missing FDM kit link")
    (SITE / "index.html").write_text(html, encoding="utf-8")
    print(f"Checked {len(links.links)} local links. Open {SITE / 'index.html'}")


if __name__ == "__main__":
    build()
