"""Render recorded climbs with the MuJoCo meshes on the SCM soil surface. Needs EGL and ffmpeg.

    MUJOCO_GL=egl python -m lunar_rl.render rollout.npz --lanes 0 1 2 3 --output climb.mp4

Each tile replays one lane. The soil heightfield shows ruts as the wheels make them. Joint
coordinates come straight from the Newton state, so only visuals are added here.
"""

import argparse
import json
import os
import subprocess
from pathlib import Path

os.environ.setdefault("MUJOCO_GL", "egl")

import mujoco  # noqa: E402
import numpy as np  # noqa: E402
import torch  # noqa: E402

from .env import GOAL  # noqa: E402
from .soil import CELL, NX, NY, X0, Y0, spectral_terrain, terrain  # noqa: E402

MJCF = Path(__file__).resolve().parent.parent / "mujoco" / "promise.xml"
# The heightfield extends the soil patch uphill so the camera never sees its edge.
EXTRA_X = 6.0
BASE = 0.6  # hfield depth below the lowest point [m]
LANE = 1.2


def lane_surface(bed, phases, slope, roughness, spectrum=None, height=None):
    """Soil bed on the recorded patch, extended analytically past the patch edges.

    spectrum holds the (waves, 3) wavenumber, direction and phase of a spectral_terrain lane.
    """
    x = torch.as_tensor(X0 + CELL * np.arange(NX + int(round(EXTRA_X / CELL))), dtype=torch.float32)[None, :, None]
    y = torch.as_tensor(Y0 + CELL * np.arange(NY), dtype=torch.float32)[None, None, :]
    if spectrum is not None:
        k, theta, phi = (torch.as_tensor(spectrum[None, :, c], dtype=torch.float32) for c in range(3))
        full = spectral_terrain(x, y, torch.tensor([slope]), torch.tensor([height]), k, theta, phi)[0].numpy()
    else:
        full = terrain(
            x, y, torch.tensor([slope])[:, None, None], torch.tensor([roughness])[:, None, None],
            torch.as_tensor(phases, dtype=torch.float32)[None, :, None, None],
        )[0].numpy()
    # The recorded bed must match the analytic surface, or the phases are wrong.
    if np.abs(full[:NX] - bed).max() > 1.0e-3:
        raise ValueError("Recorded soil does not match the terrain function. Check phases.")
    return full


def build_model(width, height, surface):
    """Compile the rover with one lane's soil. MuJoCo fixes the heightfield size at compile time."""
    spec = mujoco.MjSpec.from_file(str(MJCF))
    spec.visual.global_.offwidth = width
    spec.visual.global_.offheight = height
    spec.visual.quality.shadowsize = 4096
    spec.visual.headlight.ambient = [0.12, 0.12, 0.12]
    spec.visual.headlight.diffuse = [0.25, 0.25, 0.25]
    spec.visual.headlight.specular = [0.0, 0.0, 0.0]
    spec.visual.rgba.haze = [0.02, 0.02, 0.03, 1.0]
    for geom in list(spec.worldbody.geoms):
        if geom.name == "ground":
            spec.delete(geom)
    for light in list(spec.worldbody.lights):
        spec.delete(light)
    # Low sun from behind the rover and to the side, as on the lunar surface.
    sun = spec.worldbody.add_light()
    sun.type = mujoco.mjtLightType.mjLIGHT_DIRECTIONAL
    sun.dir = [0.55, 0.55, -0.62]
    sun.pos = [0.0, 0.0, 10.0]
    sun.diffuse = [0.95, 0.93, 0.88]
    sun.specular = [0.1, 0.1, 0.1]
    sun.castshadow = True
    tex = spec.add_texture()
    tex.name = "regolith"
    tex.type = mujoco.mjtTexture.mjTEXTURE_2D
    tex.builtin = mujoco.mjtBuiltin.mjBUILTIN_FLAT
    tex.rgb1 = [0.52, 0.51, 0.49]
    tex.rgb2 = [0.44, 0.43, 0.41]
    tex.mark = mujoco.mjtMark.mjMARK_RANDOM
    tex.random = 0.25
    tex.markrgb = [0.36, 0.35, 0.34]
    tex.width = tex.height = 512
    mat = spec.add_material()
    mat.name = "regolith"
    mat.textures[mujoco.mjtTextureRole.mjTEXROLE_RGB] = "regolith"
    mat.texrepeat = [8, 8]
    mat.specular = 0.0
    mat.shininess = 0.0
    mat.reflectance = 0.0
    # Leave headroom above the initial surface so the per-frame heights can only drop.
    low, high = float(surface.min()) - 0.2, float(surface.max())
    ncol, nrow = surface.shape  # x then y
    field = spec.add_hfield()
    field.name = "soil"
    field.nrow, field.ncol = nrow, ncol
    field.size = [0.5 * CELL * (ncol - 1), 0.5 * CELL * (nrow - 1), high - low, BASE]
    field.userdata = normalized(surface, low, high).tolist()
    geom = spec.worldbody.add_geom()
    geom.name = "soil"
    geom.type = mujoco.mjtGeom.mjGEOM_HFIELD
    geom.hfieldname = "soil"
    geom.pos = [X0 + field.size[0], Y0 + field.size[1], low]
    geom.material = "regolith"
    geom.contype = geom.conaffinity = 0
    return spec.compile(), (low, high)


def normalized(surface, low, high):
    """MuJoCo heightfield rows run along y and columns along x, scaled to [0, 1]."""
    return np.clip((surface.T - low) / (high - low), 0.0, 1.0).ravel()


def draw_lines(scene, surface, goal):
    """Lane edges and the goal line, draped on the soil surface."""
    def add_segment(p0, p1, rgba, width):
        if scene.ngeom >= scene.maxgeom:
            return
        g = scene.geoms[scene.ngeom]
        mujoco.mjv_initGeom(g, mujoco.mjtGeom.mjGEOM_CAPSULE, np.zeros(3), np.zeros(3), np.zeros(9), rgba)
        mujoco.mjv_connector(g, mujoco.mjtGeom.mjGEOM_CAPSULE, width, p0, p1)
        scene.ngeom += 1

    def z_at(x, y):
        i = int(np.clip(round((x - X0) / CELL), 0, surface.shape[0] - 1))
        j = int(np.clip(round((y - Y0) / CELL), 0, surface.shape[1] - 1))
        return float(surface[i, j]) + 0.02

    xs = np.arange(-1.0, goal + 2.5, 0.25)
    amber = np.array([0.95, 0.72, 0.22, 0.9], dtype=np.float32)
    green = np.array([0.35, 0.9, 0.5, 0.95], dtype=np.float32)
    for y in (LANE, -LANE):
        for a, b in zip(xs[:-1], xs[1:], strict=True):
            add_segment(np.array([a, y, z_at(a, y)]), np.array([b, y, z_at(b, y)]), amber, 0.012)
    ys = np.arange(-LANE, LANE + 1e-6, 0.2)
    for a, b in zip(ys[:-1], ys[1:], strict=True):
        add_segment(np.array([goal, a, z_at(goal, a)]), np.array([goal, b, z_at(goal, b)]), green, 0.02)


def overlay(frame, lines, scale):
    """Burn a small caption into the frame with PIL."""
    from PIL import Image, ImageDraw, ImageFont

    image = Image.fromarray(frame)
    draw = ImageDraw.Draw(image, "RGBA")
    try:
        font = ImageFont.truetype("/usr/share/fonts/truetype/dejavu/DejaVuSans.ttf", int(15 * scale))
        bold = ImageFont.truetype("/usr/share/fonts/truetype/dejavu/DejaVuSans-Bold.ttf", int(16 * scale))
    except OSError:
        font = bold = ImageFont.load_default()
    pad = int(8 * scale)
    heights = [int(21 * scale)] * len(lines)
    box_w = int(max(draw.textlength(t, font=bold if i == 0 else font) for i, (t, _) in enumerate(lines)) + 2 * pad)
    draw.rectangle([0, 0, box_w, sum(heights) + 2 * pad], fill=(10, 10, 12, 170))
    y = pad
    for i, (text, color) in enumerate(lines):
        draw.text((pad, y), text, font=bold if i == 0 else font, fill=color)
        y += heights[i]
    return np.asarray(image)


class Lane:
    """One lane's renderer. Each lane compiles its own heightfield at the right size."""

    def __init__(self, rec, meta, lane, width, height):
        spectrum = rec["spectrum"][lane] if "spectrum" in rec.files else None
        self.surface = lane_surface(rec["bed"][lane], rec["phases"][lane], meta["slope"], meta["roughness"],
                                    spectrum, meta.get("height"))
        self.first = rec["first_rut"][lane]
        self.rut = rec["bed"][lane] - rec["rutted"][lane]
        self.model, self.range = build_model(width, height, self.surface)
        self.data = mujoco.MjData(self.model)
        self.renderer = mujoco.Renderer(self.model, height, width)
        self.option = mujoco.MjvOption()
        self.option.geomgroup[:] = [1, 1, 1, 0, 0, 0]  # visuals only, no collision boxes
        self.field = self.model.hfield("soil")
        self.coords = []
        for name, c in json.loads(str(rec["joint_coord"])).items():
            joint = self.model.joint(name)
            self.coords.append((self.model.jnt_qposadr[joint.id], c, self.model.jnt_type[joint.id]))
        self.camera = None

    def frame(self, state, step):
        live = self.surface.copy()
        live[:NX] -= np.where(self.first <= step, self.rut, 0.0)
        start, size = self.field.adr[0], self.field.nrow[0] * self.field.ncol[0]
        self.model.hfield_data[start:start + size] = normalized(live, *self.range)
        # Renderer has no public hook for edited heightfields. Upload in its GL context.
        self.renderer._gl_context.make_current()
        mujoco.mjr_uploadHField(self.model, self.renderer._mjr_context, self.field.id)
        for adr, c, kind in self.coords:
            if kind == mujoco.mjtJoint.mjJNT_FREE:
                self.data.qpos[adr:adr + 3] = state[c:c + 3]
                x, y, z, w = state[c + 3:c + 7]  # Newton stores xyzw
                self.data.qpos[adr + 3:adr + 7] = [w, x, y, z]
            else:
                self.data.qpos[adr] = state[c]
        mujoco.mj_kinematics(self.model, self.data)
        mujoco.mj_comPos(self.model, self.data)
        mujoco.mj_camlight(self.model, self.data)  # world light directions for the sun
        base = self.data.qpos[:3].copy()
        target = base + np.array([0.6, 0.0, 0.0])
        self.camera = target if self.camera is None else 0.85 * self.camera + 0.15 * target
        cam = mujoco.MjvCamera()
        cam.type = mujoco.mjtCamera.mjCAMERA_FREE
        cam.lookat[:] = self.camera
        cam.distance = 7.0
        # Azimuth 0 looks along +X. 62 degrees views uphill from behind and to the right,
        # so the grade shows in profile.
        cam.azimuth = 62.0
        cam.elevation = -14.0
        self.renderer.update_scene(self.data, camera=cam, scene_option=self.option)
        draw_lines(self.renderer.scene, live, GOAL)
        return self.renderer.render(), base

    def close(self):
        self.renderer.close()


FAILURE_TEXT = {
    "lane": "left the lane",
    "stall": "stalled, no progress for 5 s",
    "tilt": "tipped past 55°",
    "clearance": "chassis grounded",
    "rollback": "rolled back",
    "numerical": "numerical failure",
}


def caption(rec, meta, lane, step, base, finished, title):
    # command[k] is applied during step k, which moves q[k] to q[k + 1].
    applied = rec["command"][lane, max(step - 1, 0)]
    outcome, color = " ", (235, 235, 235, 255)
    if finished:
        if rec["final_success"][lane] > 0:
            outcome, color = f"reached 8 m in {rec['final_elapsed_s'][lane]:.1f} s", (120, 225, 140, 255)
        else:
            causes = [k[len("final_fail_"):] for k in rec.files if k.startswith("final_fail_") and rec[k][lane] > 0]
            words = [FAILURE_TEXT.get(c, c) for c in causes] or ["timed out at 30 s"]
            outcome, color = "failed: " + ", ".join(words), (255, 140, 125, 255)
    return [
        (f"{title}  lane {lane}" if title else f"lane {lane}", (240, 240, 240, 255)),
        (f"t {step * meta['step_dt']:5.1f} s   x {base[0]:5.2f} m   y {base[1]:+.2f} m", (220, 220, 220, 255)),
        (f"steer {applied[6]:+.3f} rad", (220, 220, 220, 255)),
        (outcome, color),
    ]


# Wheel order is front, middle, rear on the left, then the right. Seen from above with the
# rover facing up the tile, the left wheels are drawn on the left.
GAUGE_ROWS = ("front", "middle", "rear")
SLOW = 0.875  # a wheel is drawn as slowed below this fraction of the limit (3.5 of 4 rad/s)


def wheel_gauge(frame, command, speed, scale, limit=4.0):
    """Six bars laid out like the rover from above: fill is the measured wheel speed, tick is the command."""
    from PIL import Image, ImageDraw, ImageFont

    image = Image.fromarray(frame)
    draw = ImageDraw.Draw(image, "RGBA")
    try:
        font = ImageFont.truetype("/usr/share/fonts/truetype/dejavu/DejaVuSans.ttf", int(12 * scale))
    except OSError:
        font = ImageFont.load_default()
    bar_w, bar_h, gap = int(64 * scale), int(9 * scale), int(7 * scale)
    pad, label_w = int(8 * scale), int(44 * scale)
    width = 2 * bar_w + label_w + 4 * pad
    height = 3 * (bar_h + gap) + int(22 * scale) + pad
    x0 = frame.shape[1] - width
    draw.rectangle([x0, 0, frame.shape[1], height], fill=(10, 10, 12, 170))
    draw.text((x0 + pad, pad // 2), f"wheel rad/s, 0-{limit:g}", font=font, fill=(200, 200, 200, 255))
    draw.text((x0 + pad + bar_w // 2 - int(6 * scale), pad // 2 + int(13 * scale)), "L", font=font, fill=(200, 200, 200, 255))
    draw.text((x0 + 3 * pad + bar_w + label_w + bar_w // 2 - int(4 * scale), pad // 2 + int(13 * scale)), "R",
              font=font, fill=(200, 200, 200, 255))
    top = int(32 * scale)
    for row, name in enumerate(GAUGE_ROWS):
        y = top + row * (bar_h + gap)
        draw.text((x0 + 2 * pad + bar_w + int(2 * scale), y - int(3 * scale)), name, font=font, fill=(200, 200, 200, 255))
        for side in range(2):
            i = row + 3 * side
            bx = x0 + pad if side == 0 else x0 + 3 * pad + bar_w + label_w
            draw.rectangle([bx, y, bx + bar_w, y + bar_h], fill=(70, 70, 74, 255))
            fill = max(0.0, min(1.0, float(speed[i]) / limit))
            slow = command[i] < SLOW * limit
            color = (244, 160, 60, 255) if slow else (120, 175, 240, 255)
            if fill > 0:
                draw.rectangle([bx, y, bx + int(bar_w * fill), y + bar_h], fill=color)
            tick = bx + int(bar_w * max(0.0, min(1.0, float(command[i]) / limit)))
            draw.rectangle([tick - 1, y - 2, tick + 1, y + bar_h + 2], fill=(245, 245, 245, 255))
    return np.asarray(image)


def render(path, lanes, output, width=640, height=400, fps=20, title=""):
    rec = np.load(path)
    meta = json.loads(str(rec["meta"]))
    q, end = rec["q"], rec["end"]
    steps = int(end[lanes].max()) + fps  # hold the final pose for one second
    cols = 2 if len(lanes) > 1 else 1
    rows = (len(lanes) + cols - 1) // cols
    canvas = np.zeros((steps, rows * height, cols * width, 3), dtype=np.uint8)
    for k, lane in enumerate(lanes):
        view = Lane(rec, meta, lane, width, height)
        try:
            r, c = divmod(k, cols)
            for t in range(steps):
                step = min(t, int(end[lane]) - 1)
                img, base = view.frame(q[lane, step], step)
                lines = caption(rec, meta, lane, step, base, t >= int(end[lane]) - 1, title)
                img = overlay(img, lines, width / 640)
                if "wheel_speed" in rec.files:
                    applied = rec["command"][lane, max(step - 1, 0)]
                    img = wheel_gauge(img, applied[:6], rec["wheel_speed"][lane, step], width / 640,
                                      meta.get("max_wheel_speed", 4.0))
                canvas[t, r * height:(r + 1) * height, c * width:(c + 1) * width] = img
        finally:
            view.close()
    output.parent.mkdir(parents=True, exist_ok=True)
    subprocess.run(
        [
            "ffmpeg", "-y", "-loglevel", "error", "-f", "rawvideo", "-pix_fmt", "rgb24",
            "-s", f"{cols * width}x{rows * height}", "-r", str(fps), "-i", "-",
            "-c:v", "libx264", "-pix_fmt", "yuv420p", "-crf", "24", "-preset", "slow",
            "-movflags", "+faststart", str(output),
        ],
        input=canvas.tobytes(),
        check=True,
    )


def main():
    parser = argparse.ArgumentParser(description="Render recorded PROMISE climbs to MP4")
    parser.add_argument("recording", type=Path)
    parser.add_argument("--lanes", type=int, nargs="+", default=[0])
    parser.add_argument("--output", type=Path, required=True)
    parser.add_argument("--width", type=int, default=640)
    parser.add_argument("--height", type=int, default=400)
    parser.add_argument("--title", default="")
    parser.add_argument("--poster", type=Path, help="Also save the last frame as PNG")
    args = parser.parse_args()
    render(args.recording, args.lanes, args.output, args.width, args.height, title=args.title)
    if args.poster:
        subprocess.run(
            ["ffmpeg", "-y", "-loglevel", "error", "-sseof", "-0.2", "-i", str(args.output),
             "-frames:v", "1", str(args.poster)],
            check=True,
        )


if __name__ == "__main__":
    main()
