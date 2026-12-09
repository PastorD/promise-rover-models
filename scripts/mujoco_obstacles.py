#!/usr/bin/env python3
"""Drive the MJCF rover in MuJoCo 4.0 over a ramp, past a block, showing the OS1 lidar and one camera.

Adds the same obstacles as the Newton flat-ground run to ``mujoco/promise.xml``
without editing it: a 0.12 m ramp across the path (x = 2.2-6.2 m) and a 0.6 m
block beside it. The rover drives forward 9 m. At 10 Hz the OS1 scan is cast
with native ``mj_multiRay`` and drawn as points in the 3D view, and one turret
camera is shown in the corner.

Run from the repository root:
    uv run --python 3.12 --with mujoco==4.0.0 scripts/mujoco_obstacles.py
    uv run --python 3.12 --with mujoco==4.0.0 scripts/mujoco_obstacles.py --camera dashcam_left
    MUJOCO_GL=egl uv run --python 3.12 --with mujoco==4.0.0 --with pillow \\
        scripts/mujoco_obstacles.py --headless --screenshot previews/mujoco_obstacles.png
"""
import argparse
import pathlib
import time
from concurrent.futures import ThreadPoolExecutor

import mujoco
import mujoco.viewer
import numpy as np

from kinematics import STEER_ORDER, WHEEL_ORDER, wheel_commands
from mujoco_sensors import OS1Scanner

ROOT = pathlib.Path(__file__).resolve().parents[1]
CAMERAS = ("stereo_left", "stereo_right", "dashcam_left", "dashcam_right")
# Same layout as newton_sim/drive.py (RAMP, BLOCK): 4.6 deg up to a 0.12 m deck, then down; block off the path.
RAMP = {"start_x": 2.2, "length": 1.5, "top_length": 1.0, "height": 0.12, "half_width": 1.6}
BLOCK = {"center": (8.0, -2.4), "size": 0.6, "yaw": 0.35}
DISTANCE = 9.0
POINT_EVERY = 4
"""Draw every 4th lidar return; a full scan has about 35,000 and the viewer redraws them each frame."""


def build_model(gravity: float) -> mujoco.MjModel:
    spec = mujoco.MjSpec.from_file(str(ROOT / "mujoco/promise.xml"))
    r = RAMP
    x0, x1 = r["start_x"], r["start_x"] + r["length"]
    x2, x3 = x1 + r["top_length"], x1 + r["top_length"] + r["length"]
    profile = [(x0, 0.0), (x1, r["height"]), (x2, r["height"]), (x3, 0.0)]
    mesh = spec.add_mesh()
    mesh.name = "ramp"
    # MuJoCo builds the convex hull of these 8 vertices: a trapezoidal prism across both wheel tracks.
    mesh.uservert = [c for y in (-r["half_width"], r["half_width"]) for x, z in profile for c in (x, y, z)]
    ramp = spec.worldbody.add_geom()
    ramp.name, ramp.type, ramp.meshname, ramp.rgba = "ramp", mujoco.mjtGeom.mjGEOM_MESH, "ramp", [0.55, 0.53, 0.5, 1]
    (bx, by), size, yaw = BLOCK["center"], BLOCK["size"], BLOCK["yaw"]
    block = spec.worldbody.add_geom()
    block.name, block.type, block.rgba = "block", mujoco.mjtGeom.mjGEOM_BOX, [0.85, 0.45, 0.2, 1]
    block.size, block.pos = [size / 2] * 3, [bx, by, size / 2]
    block.quat = [np.cos(yaw / 2), 0, 0, np.sin(yaw / 2)]
    model = spec.compile()
    model.opt.gravity[2] = -gravity
    return model


class ThreadedScanner(OS1Scanner):
    """OS1Scanner whose 131,072 rays are cast in parallel chunks; results are identical."""

    def __init__(self, model, workers: int = 8):
        super().__init__(model)
        self.pool = ThreadPoolExecutor(workers)
        self.bounds = np.linspace(0, self.count, workers + 1).astype(int)

    def update(self, data, force=False):
        due = force or data.time + 1e-9 >= self.next_time
        if due:
            mujoco.mj_fwdPosition(self.model, data)
            self.origin = data.site_xpos[self.site].copy()
            self.rotation = data.site_xmat[self.site].reshape(3, 3).copy()
            directions = np.ascontiguousarray(self.rays @ self.rotation.T)
            dist = np.empty(self.count)
            body = int(self.model.site_bodyid[self.site])

            def cast(i):
                lo, hi = self.bounds[i], self.bounds[i + 1]
                mujoco.mj_multiRay(
                    self.model, data, self.origin, np.ascontiguousarray(directions[lo:hi]).ravel(), self.groups,
                    True, body, self.ids[lo:hi], dist[lo:hi], None, int(hi - lo), self.config["max_range_m"],
                )

            list(self.pool.map(cast, range(len(self.bounds) - 1)))
            c = self.config
            dist[(dist < c["min_range_m"]) | (dist > c["max_range_m"]) | (~self.visible)] = np.nan
            self.ranges, self.last_time, self.next_time = dist, float(data.time), float(data.time) + 1 / c["rate_hz"]
        data.sensordata[self.address:self.address + self.count] = self.ranges
        return due

    def points_world(self) -> np.ndarray:
        ok = np.isfinite(self.ranges)
        return (self.rays[ok] * self.ranges[ok, None]) @ self.rotation.T + self.origin


def draw_points(scene: mujoco.MjvScene, points: np.ndarray, rgba=(1.0, 0.25, 0.1, 1.0), radius=0.015) -> None:
    """Replace the user geoms of ``scene`` with one small sphere per lidar point."""
    n = min(len(points), scene.maxgeom)
    size = np.array([radius, 0.0, 0.0])
    eye = np.eye(3).ravel()
    color = np.array(rgba, dtype=np.float32)
    for i in range(n):
        mujoco.mjv_initGeom(scene.geoms[i], mujoco.mjtGeom.mjGEOM_SPHERE, size, points[i], eye, color)
    scene.ngeom = n


def set_view(cam, base_x: float) -> None:
    """Free camera behind and left of the rover, looking ahead along the path toward the block."""
    cam.lookat[:] = [base_x + 2.4, -1.0, 0.4]
    cam.distance, cam.azimuth, cam.elevation = 9.5, -62.0, -24.0


def drive(model, data, speeds, steers, head_pitch: float, ramp_time: float = 2.0, settle: float = 2.0):
    ramp = min(1.0, max(0.0, (data.time - settle) / ramp_time))
    for n, v in zip(WHEEL_ORDER, speeds):
        data.ctrl[model.actuator(n + "_wheel_drive").id] = v * ramp
    for n, v in zip(STEER_ORDER, steers):
        data.ctrl[model.actuator(n + "_steer_joint_servo").id] = v * ramp
    data.ctrl[model.actuator("head_pitch_joint_servo").id] = head_pitch


def main():
    p = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    p.add_argument("--speed", type=float, default=0.20, help="Commanded speed [m/s].")
    p.add_argument("--distance", type=float, default=DISTANCE, help="Forward distance before stopping [m].")
    p.add_argument("--camera", choices=CAMERAS, default="stereo_left", help="Turret camera shown in the corner.")
    p.add_argument("--head-pitch", type=float, default=0.35, help="Head pitch [rad]; + looks down at the ground ahead.")
    p.add_argument("--gravity", type=float, default=1.62)
    p.add_argument("--headless", action="store_true", help="No window; use with --screenshot.")
    p.add_argument("--screenshot", type=pathlib.Path, help="Save a view with lidar and camera inset when the base reaches --shot-at.")
    p.add_argument("--shot-at", type=float, default=3.0, help="Base x [m] for --screenshot (3.0 is on the ramp incline).")
    a = p.parse_args()

    model = build_model(a.gravity)
    data = mujoco.MjData(model)
    scanner = ThreadedScanner(model)
    speeds, steers = wheel_commands(a.speed, 0.0)
    inset_w, inset_h = 480, 270
    cam_renderer = mujoco.Renderer(model, inset_h, inset_w)
    x_start = None

    def step():
        nonlocal x_start
        drive(model, data, speeds, steers, a.head_pitch)
        mujoco.mj_step(model, data)
        new_scan = scanner.update(data)
        if x_start is None and data.time >= 2.0:
            x_start = float(data.qpos[0])
        return new_scan

    def camera_image():
        cam_renderer.update_scene(data, camera=a.camera)
        return cam_renderer.render()

    def traveled():
        return 0.0 if x_start is None else float(data.qpos[0]) - x_start

    if a.headless:
        run_headless(a, model, data, scanner, step, camera_image, traveled)
        return

    with mujoco.viewer.launch_passive(model, data, show_left_ui=False, show_right_ui=False) as viewer:
        set_view(viewer.cam, float(data.qpos[0]))
        image = None
        while viewer.is_running() and traveled() < a.distance:
            t0 = time.monotonic()
            if step():
                image = camera_image()
                with viewer.lock():
                    draw_points(viewer.user_scn, scanner.points_world()[::POINT_EVERY])
            if image is not None:
                viewer.set_images((mujoco.MjrRect(viewer.viewport.width - inset_w - 10, 10, inset_w, inset_h), image))
            viewer.sync()
            time.sleep(max(0.0, model.opt.timestep - (time.monotonic() - t0)))
        print(f"traveled {traveled():.2f} m in {data.time:.1f} s simulated")


def run_headless(a, model, data, scanner, step, camera_image, traveled):
    """Step to the screenshot pose, then render the overview, lidar points and camera inset to a PNG."""
    from PIL import Image

    target = a.shot_at if a.screenshot else a.distance
    while float(data.qpos[0]) < target and data.time < 600:
        step()
    scanner.update(data, force=True)
    width, height = 1600, 900
    model.vis.global_.offwidth, model.vis.global_.offheight = max(width, 1280), max(height, 960)
    view = mujoco.Renderer(model, height, width, max_geom=60000)
    cam = mujoco.MjvCamera()
    set_view(cam, float(data.qpos[0]))
    view.update_scene(data, camera=cam)
    scn = view.scene
    pts = scanner.points_world()[::POINT_EVERY]
    start, room = scn.ngeom, scn.maxgeom - scn.ngeom
    color = np.array((1.0, 0.25, 0.1, 1.0), dtype=np.float32)
    for i, pnt in enumerate(pts[:room]):
        mujoco.mjv_initGeom(scn.geoms[start + i], mujoco.mjtGeom.mjGEOM_SPHERE, np.array([0.015, 0, 0]), pnt, np.eye(3).ravel(), color)
    scn.ngeom = start + min(len(pts), room)
    frame = view.render().copy()
    inset = camera_image()
    h, w = inset.shape[:2]
    pad = 16
    frame[pad - 3:pad + h + 3, width - w - pad - 3:width - pad + 3] = 255  # white border
    frame[pad:pad + h, width - w - pad:width - pad] = inset
    if a.screenshot:
        a.screenshot.parent.mkdir(parents=True, exist_ok=True)
        Image.fromarray(frame).save(a.screenshot)
    pitch = np.degrees(np.arcsin(np.clip(2 * (data.qpos[3] * data.qpos[5] - data.qpos[6] * data.qpos[4]), -1, 1)))
    print(
        f"base x={data.qpos[0]:.2f} m z={data.qpos[2]:.3f} m pitch={pitch:+.2f} deg, "
        f"{int(np.isfinite(scanner.ranges).sum())} lidar returns, wrote {a.screenshot}"
    )


if __name__ == "__main__":
    main()
