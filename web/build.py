"""Build the standalone explorer from the ROS package, README and simulator exports."""
import hashlib
import html
import json
import math
import os
from pathlib import Path
import re
import shutil
import subprocess
import sys
from tempfile import TemporaryDirectory
from unittest.mock import patch
from urllib.parse import urlsplit
from xml.etree import ElementTree as ET

import collada
from markdown_it import MarkdownIt
import numpy as np
import trimesh
import xacro.substitution_args

import playground
import terrain

WEB = Path(__file__).resolve().parent
ROOT = WEB.parent
ROS = ROOT / "ros2/promise_description"
OUT = ROOT / ".build-pages"
MODULES = WEB / "node_modules"
SHA = os.getenv("GITHUB_SHA") or subprocess.check_output(
    ["git", "rev-parse", "HEAD"], cwd=ROOT, text=True).strip()
REPO = "https://github.com/" + os.getenv("GITHUB_REPOSITORY", "PastorD/promise-rover-models")
sys.path[:0] = [str(ROOT), str(ROOT / "scripts")]
from printing.build import build as build_printing
from kinematics import CENTERS, STEER_ORDER, WHEEL_ORDER, wheel_commands
from sensor_rays import head_visibility, ray_directions


def expand():
    """Use the same xacro processor as ROS, resolving the local package without ament."""
    def find(name):
        if name != "promise_description":
            raise ValueError(f"Unknown package {name}")
        return str(ROS)

    with patch.object(xacro.substitution_args, "_eval_find", find):
        doc = xacro.process_file(str(ROS / "urdf/promise.gazebo.urdf.xacro"))
    robot = ET.fromstring(doc.toxml().replace(str(ROS), "package://promise_description"))
    ET.indent(robot)
    ET.ElementTree(robot).write(OUT / "promise.urdf", encoding="utf-8", xml_declaration=True)
    return robot


def pack(source, name):
    # Preserve named link pivots even when two neighboring pieces share a material.
    # Use the same pivots and animation for browsers without WebGL 2.
    for file, options in [(name, []), ("lite-" + name, ["-sp", "-si", "0.12", "-se", "0.01"])]:
        subprocess.run([MODULES / ".bin/gltfpack", "-i", source, "-o", OUT / file,
                        "-cc", "-ce", "ext", "-kn", "-vp", "16", "-vn", "12", *options], check=True)
        print(file, (OUT / file).stat().st_size, "bytes", flush=True)


def geometry(robot):
    """Pack the referenced Z-up DAEs once. The browser applies URDF origins and scales."""
    scene = trimesh.Scene()
    nodes = {}
    glass = robot.find("link[@name='base_link']/visual[@name='base_link_011']")
    if glass is None or glass.find("geometry/mesh") is None:
        raise ValueError("Missing the base_link_011 lamp glass visual")
    glass_uri = glass.find("geometry/mesh").attrib["filename"]
    lenses = []
    for mesh in robot.findall("link/visual/geometry/mesh"):
        uri = mesh.attrib["filename"]
        if uri in nodes:
            continue
        path = (ROS / uri.removeprefix("package://promise_description/")).resolve()
        if not path.is_relative_to(ROS) or path.suffix != ".dae":
            raise ValueError(f"Expected a package-local DAE, got {uri}")
        doc = collada.Collada(str(path))
        if doc.assetInfo.upaxis != "Z_UP" or doc.assetInfo.unitmeter != 1:
            raise ValueError(f"{uri} must be Z up and in metres")
        if uri == glass_uri:
            lenses = front_lenses(glass, doc)
        nodes[uri] = []
        for geometry in doc.scene.objects("geometry"):
            for part in geometry.primitives():
                if not isinstance(part, collada.triangleset.BoundTriangleSet):
                    raise ValueError(f"Expected triangles in {uri}")
                # Collada indexes corners by both position and normal. Keep sharp edges.
                idx = part.vertex_index
                rgba = part.material.effect.diffuse
                mat = trimesh.visual.material.PBRMaterial(
                    baseColorFactor=np.rint(np.array(rgba[:3]) * 255).astype(np.uint8),
                    metallicFactor=.14, roughnessFactor=.62, doubleSided=True)
                item = trimesh.Trimesh(vertices=part.vertex[idx].reshape(-1, 3),
                    faces=np.arange(idx.size).reshape(-1, 3),
                    vertex_normals=part.normal[part.normal_index].reshape(-1, 3),
                    visual=trimesh.visual.TextureVisuals(material=mat), process=False)
                name = f"part_{len(scene.geometry)}"
                nodes[uri].append(name)
                scene.add_geometry(item, node_name=name, geom_name=name)
        if not nodes[uri]:
            raise ValueError(f"Empty visual {uri}")
    with TemporaryDirectory() as folder:
        raw = Path(folder) / "parts.glb"
        scene.export(raw)
        pack(raw, "parts.glb")
    return nodes, lenses


def front_lenses(visual, doc):
    """Extract both 3×3 front arrays before mesh compression or decimation."""
    # The cyan glass mesh also contains the side and rear arrays. Retain
    # the actual triangular facets so all eighteen windows light up in place.
    triangles = np.concatenate([part.vertex[part.vertex_index] for g in doc.scene.objects("geometry")
                                for part in g.primitives()])
    x, y, z = triangles.mean(axis=1).T
    scale = np.fromstring(visual.find("geometry/mesh").get("scale", "1 1 1"), sep=" ")
    origin = visual.find("origin")
    pose = origin.attrib if origin is not None else {}
    rotation = trimesh.transformations.euler_matrix(*np.fromstring(pose.get("rpy", "0 0 0"), sep=" "))
    offset = np.fromstring(pose.get("xyz", "0 0 0"), sep=" ")
    lenses = []
    for side in (1, -1):
        panels = triangles[(x > .8) & (side*y > .35) & (z < -.08)]
        if len(panels) != 18:
            raise ValueError("Expected nine two-triangle windows per front lamp")
        panels = (panels * scale) @ rotation[:3, :3].T + offset
        # Follow the normal of the centre window in the existing housing.
        centre = panels.mean(axis=(0, 1))
        closest = np.linalg.norm(panels.mean(axis=1) - centre, axis=1).argmin()
        a, b, c = panels[closest]
        axis = np.cross(b-a, c-a)
        if np.linalg.norm(axis) < 1e-12:
            raise ValueError("Degenerate front lamp window")
        axis /= np.linalg.norm(axis)
        lenses.append(dict(vertices=panels.round(6).flatten().tolist(),
                           origin=centre.round(6).tolist(), aim=axis.round(6).tolist()))
    return lenses


def presets():
    """Use the project's drive adapter. Labels refer to the inside front wheel."""
    poses = []
    for label, angle in [("Default", 0), ("Left 30°", 30), ("Right 30°", -30),
                         ("Left 45°", 45), ("Right 45°", -45), ("In place", None)]:
        speed, yaw = .10, 0.
        if angle is None:
            speed, yaw = 0., .10
        elif angle:
            x, y = CENTERS["front_left" if angle > 0 else "front_right"]
            yaw = speed / (y + x / math.tan(math.radians(angle)))
        wheels, steer = wheel_commands(speed, yaw)
        poses.append(dict(label=label, angle=angle, steering=dict(zip(STEER_ORDER, steer)),
                          wheels=dict(zip(WHEEL_ORDER, wheels))))
    return poses


def lidar():
    """Use the same optical grid and enclosure aperture as the native OS1 scanner."""
    config = json.loads((ROOT / "data/os1_rev8_profile.json").read_text())
    rays = ray_directions(config)[head_visibility(config)]
    rays.astype("<f4").tofile(OUT / "os1.bin")
    return {key: config[key] for key in ("frame", "rate_hz", "min_range_m", "max_range_m")}


def physics():
    """Replace render-only assets with the shared Three.js visuals. Preserve dynamics."""
    tree = ET.parse(ROOT / "mujoco/promise.xml")
    root = tree.getroot()
    for body in root.iter("body"):
        for geom in body.findall("geom[@mesh]"):
            if not all(geom.get(k) == "0" for k in ("contype", "conaffinity", "density")):
                raise ValueError("Contact mesh needs to be bundled for MuJoCo")
            body.remove(geom)
    asset = root.find("asset")
    for mesh in asset.findall("mesh"):
        asset.remove(mesh)
    # The 131072-value user sensor is filled only by the separate Python scanner.
    for user in root.findall("sensor/user[@name='os1_ranges']"):
        root.find("sensor").remove(user)
    # Position the ramp relative to the leading contact patch.
    world = root.find("worldbody")
    base = world.find("body[@name='base_link']")
    rocker = base.find("body[@name='rocker_left']")
    steer = rocker.find("body[@name='front_left_steer']")
    wheel = steer.find("body[@name='front_left_wheel']")
    radius = float(wheel.find("geom[@type='cylinder']").get("size").split()[0])
    front = sum(float(body.get("pos").split()[0]) for body in (base, rocker, steer, wheel))

    def obstacle(name, profile, sides, paint):
        return dict(name=name, profile=profile, sides=sides, paint=paint)

    height, run = .46, 1.45
    toe = front + 2.0 + radius * math.tan(math.atan2(height, run) / 2)
    ramp = obstacle("left_ramp", [(toe, 0), (toe+run, height), (toe+run+1, height),
                                  (toe+2*run+1, 0)], [.48, 1.85], 0xbc7540)
    bridge = [
        obstacle("ascent", [(3, 0), (5.2, .56), (5.6, .56), (5.6, 0)], [-1.85, 1.85], 0xb06d3a),
        obstacle("left_plank", [(5.6, .40), (5.6, .56), (9.6, .56), (9.6, .40)], [.47, 1.78], 0x6a919e),
        obstacle("right_plank", [(5.6, .40), (5.6, .56), (9.6, .56), (9.6, .40)], [-1.78, -.47], 0x6a919e),
        obstacle("descent", [(9.6, 0), (9.6, .56), (10, .56), (12.6, 0)], [-1.85, 1.85], 0xb06d3a),
        obstacle("right_hump", [(14, 0), (15.1, .27), (15.6, .27), (16.6, 0)], [-2, -.35], 0xc88b44),
        obstacle("left_hump", [(15.9, 0), (17.2, .34), (17.6, .34), (19.2, 0)], [.35, 2], 0xc88b44)
    ]

    def numbers(values):
        return " ".join(str(v) for v in values)

    for filename, parts in [("dynamics.xml", [ramp]), ("bridge.xml", bridge)]:
        for part in parts:
            name = part["name"]
            coords = numbers(v for y in part["sides"] for x, z in part["profile"] for v in (x, y, z))
            ET.SubElement(asset, "mesh", name=name, vertex=coords)
            ET.SubElement(world, "geom", name=name, type="mesh", mesh=name)
        tree.write(OUT / filename, encoding="utf-8")
        for part in parts:
            name = part["name"]
            asset.remove(asset.find(f"mesh[@name='{name}']"))
            world.remove(world.find(f"geom[@name='{name}']"))

    world.remove(world.find("geom[@name='ground']"))

    def surface(name, field):
        data = ET.SubElement(asset, "hfield", name=name, nrow=str(field["n"]), ncol=str(field["n"]),
                             size=numbers([field["half"], field["half"], field["span"], 1]))
        ground = ET.SubElement(world, "geom", name="ground", type="hfield", hfield=name, group="4",
                               pos=numbers([0, 0, field["low"]]))
        return data, ground

    field = playground.generate(OUT, radius, CENTERS)
    asset_count, world_count = len(asset), len(world)
    surface("playground", field)
    for i, stone in enumerate(field["pile"]["stones"]):
        name = f"cobble_{i}"
        ET.SubElement(asset, "mesh", name=name, vertex=numbers(stone["vertices"]))
        parent, pos = world, numbers(stone["position"])
        r = stone["radius"]
        if r:
            parent = ET.SubElement(world, "body", name=name, pos=pos)
            ET.SubElement(parent, "freejoint", name=name)
            # Equivalent ellipsoid, 2300 kg/m³. The rover disables inertiafromgeom.
            mass = 4/3*math.pi*r**3*.79*2300
            inertia = mass*r*r/5
            ET.SubElement(parent, "inertial", pos="0 0 0", mass=str(mass),
                          diaginertia=numbers([inertia*(1+.79**2)]*2+[2*inertia]))
            pos = "0 0 0"
        ET.SubElement(parent, "geom", name=name, type="mesh", mesh=name, pos=pos)
    tree.write(OUT / "playground.xml", encoding="utf-8")
    del asset[asset_count:]
    del world[world_count:]
    moon = terrain.generate(OUT)
    surface("regolith", moon)
    block = trimesh.creation.icosphere(subdivisions=1)
    block.vertices *= [1., .73, .78]
    block.vertices[:, 0] += .24 * block.vertices[:, 2]
    block.vertices[:, 2] = np.minimum(block.vertices[:, 2], .62 + .15*block.vertices[:, 1])
    for i, (x, y, z, r, angle) in enumerate(moon["rocks"]):
        name = f"rock_{i}"
        ET.SubElement(asset, "mesh", name=name, vertex=numbers((block.vertices*r).ravel()))
        ET.SubElement(world, "geom", name=name, type="mesh", mesh=name, pos=numbers([x, y, z]),
                      euler=numbers([0, 0, angle]))
    tree.write(OUT / "moon.xml", encoding="utf-8")
    return dict(ramp=[ramp], bridge=bridge, moon=moon, playground=field)


def dependencies():
    sources = {
        "@fontsource-variable/space-grotesk/files/space-grotesk-latin-wght-normal.woff2": "sans.woff2",
        "@fontsource-variable/space-grotesk/LICENSE": "sans-license.txt",
        "@fontsource/ibm-plex-mono/files/ibm-plex-mono-latin-400-normal.woff2": "mono.woff2",
        "@fontsource/ibm-plex-mono/LICENSE": "mono-license.txt",
        "three/build/three.core.min.js": "three.core.min.js",
        "three/build/three.module.min.js": "three.module.min.js",
        "three/examples/jsm/controls/OrbitControls.js": "controls/OrbitControls.js",
        "three/examples/jsm/environments/RoomEnvironment.js": "environments/RoomEnvironment.js",
        "three/examples/jsm/loaders/GLTFLoader.js": "loaders/GLTFLoader.js",
        "three/examples/jsm/utils/BufferGeometryUtils.js": "utils/BufferGeometryUtils.js",
        "three/LICENSE": "three-license.txt",
        "meshoptimizer/meshopt_decoder.mjs": "meshopt_decoder.js",
        "meshoptimizer/LICENSE.md": "meshoptimizer-license.txt",
        "@mujoco/mujoco/mujoco.js": "mujoco.js",
        "@mujoco/mujoco/mujoco.wasm": "mujoco.wasm",
    }
    for source, name in sources.items():
        dest = OUT / "vendor" / name
        dest.parent.mkdir(exist_ok=True, parents=True)
        shutil.copyfile(MODULES / source, dest)
    shutil.copyfile("/usr/share/common-licenses/Apache-2.0", OUT / "vendor/mujoco-license.txt")
    for name in ("NOTICE.md", "LICENSE"):
        shutil.copyfile(ROOT / name, OUT / (name + ".txt"))


def readme():
    """Render Markdown statically. Ship referenced images and pin other local links."""
    md = MarkdownIt("commonmark", {"html": False}).enable(["table", "strikethrough"])
    tokens = md.parse((ROOT / "README.md").read_text())
    contents = []
    for i, token in enumerate(tokens):
        if token.type == "heading_open":
            label = tokens[i + 1].content
            anchor = re.sub(r"[^\w -]", "", label.lower()).replace(" ", "-")
            token.attrSet("id", anchor)
            if token.tag == "h2":
                contents.append(f'<a href="#{anchor}">{html.escape(label)}</a>')
        for child in token.children or []:
            if child.type not in ("link_open", "image"):
                continue
            attr = "src" if child.type == "image" else "href"
            url = child.attrGet(attr)
            public = "https://pastord.github.io/promise-rover-models/"
            if url.startswith(public):
                child.attrSet(attr, "./" + url.removeprefix(public))
                continue
            parts = urlsplit(url)
            if parts.scheme or parts.netloc or not parts.path:
                continue
            source = (ROOT / parts.path).resolve()
            if not source.is_relative_to(ROOT) or not source.exists():
                raise ValueError(f"Broken README link {url}")
            if attr == "src":
                dest = OUT / source.relative_to(ROOT)
                dest.parent.mkdir(parents=True, exist_ok=True)
                shutil.copyfile(source, dest)
                child.attrSet("loading", "lazy")
            else:
                kind = "tree" if source.is_dir() else "blob"
                child.attrSet("href", f"{REPO}/{kind}/{SHA}/{url}")
    return md.renderer.render(tokens, md.options, {}), "\n".join(contents)


def main():
    with (ROOT / "glb/promise.glb").open("rb") as source:
        magic = source.read(4)
    if magic != b"glTF":
        raise SystemExit("Missing GLB. Install Git LFS and run git lfs pull.")
    if OUT.exists():
        shutil.rmtree(OUT)
    shutil.copytree(WEB / "site", OUT)
    dependencies()
    robot = expand()
    meshes, lenses = geometry(robot)
    manifest = dict(meshes=meshes, presets=presets(), courses=physics(), lidar=lidar())
    manifest["courses"]["moon"]["lenses"] = lenses
    pack(ROOT / "glb/promise.glb", "wheels.glb")
    revision = hashlib.sha256((OUT / "promise.urdf").read_bytes() + SHA.encode()).hexdigest()[:12]
    manifest["revision"] = revision
    (OUT / "model.json").write_text(json.dumps(manifest))
    (OUT / "version.txt").write_text(revision)
    # Keep an open tab from combining a new entry point with cached local modules.
    for module in OUT.glob("*.js"):
        module.write_text(re.sub(r"from '(\./[\w-]+\.js)'", rf"from '\1?v={revision}'", module.read_text()))
    build_printing(OUT / "printing")
    render_pages(revision)


def render_pages(revision):
    """Use project-relative navigation at both the site root and /printing/."""
    body, toc = readme()
    template = (WEB / "header.html").read_text()
    for path, active in [("index.html", None), ("readme.html", "docs"), ("printing/index.html", "printing")]:
        page = OUT / path
        prefix = "../" if active == "printing" else "./"
        header = template.replace("@ROOT@", prefix)
        # The interactive viewer sets its current tab from the URL query.
        if active:
            tab = f'data-view="{active}"'
            header = header.replace(tab, tab + ' aria-current="page"')
        document = page.read_text()
        if active == "printing":
            styles = '\n    '.join(
                f'<link rel="stylesheet" media="screen" href="../{name}.css?v={revision}">'
                for name in ("site", "printing"))
            document = document.replace("<!-- site-styles -->", styles)
            # Keep the embedded viewer data and the rendering code at the same revision.
            document = re.sub(r'((?:src|href)="assets/[^"]+\.(?:css|js))"', rf'\1?v={revision}"', document)
        document = (document.replace("<!-- site-header -->", header)
                    .replace("@REPO@", REPO).replace("@SHA@", SHA).replace("@SHORT@", SHA[:7])
                    .replace("@VERSION@", revision).replace("@TOC@", toc).replace("@README@", body))
        page.write_text(document)


if __name__ == "__main__":
    main()
