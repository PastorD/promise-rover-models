"""PROMISE cameras and Ouster OS1 lidar, rendered with Newton's ray-traced camera sensor.

The four cameras and the lidar match the Gazebo xacro
(``ros2/promise_description/urdf/promise.gazebo.urdf.xacro``): 1280 x 720,
70 deg horizontal FOV, intrinsics from the package calibration files, and an
OS1 with 128 x 1024 rays over a 44 deg vertical fan, a 0.5-170 m range and
the head-aperture visibility mask from ``os1_rev8_profile.json``. Both
sensors ray-trace the rover meshes and the regolith particles.
"""

from __future__ import annotations

from pathlib import Path

import numpy as np
import warp as wp

import newton
from newton.sensors import SensorCamera
from rover import CAMERAS, RoverHandles, camera_calibration, frame_world, head_visibility, os1_profile, ray_directions, save_scan

# Camera link frames are ROS FLU (+X forward); Newton cameras look along -Z with +Y up.
_FLU_FROM_GL = wp.quat_from_matrix(wp.mat33(0.0, 0.0, -1.0, -1.0, 0.0, 0.0, 0.0, 1.0, 0.0))

REGOLITH_RGB = (1.0, 1.0, 1.0)
"""Display color of regolith. Newton's camera shades particles with a fixed white albedo, so the far-field
terrain and viewer points use the same color. Images therefore show relative, not absolute, brightness."""
SUN_DIRECTION = (-0.55, 0.35, -0.76)
"""Direction sunlight travels, about 50 deg elevation."""


class PromiseSensors:
    def __init__(
        self,
        model: newton.Model,
        handles: RoverHandles,
        scale: float = 1.0,
        lidar: bool = True,
        cameras: tuple[str, ...] = CAMERAS,
        world_count: int = 1,
        bodies_per_world: int = 0,
    ):
        """Sensors for one rover, or for ``world_count`` replicated rovers.

        With replicated worlds (``ModelBuilder.replicate``), world ``w``'s copy of body ``b``
        is body ``b + w * bodies_per_world``, and each world's sensors see only that world.
        """
        self.model = model
        self.handles = handles
        self.world_count = int(world_count)
        self.bodies_per_world = int(bodies_per_world)
        unknown = set(cameras) - set(CAMERAS)
        if unknown:
            raise ValueError(f"Unknown cameras {sorted(unknown)}; choose from {CAMERAS}")
        self.cameras = tuple(cameras)
        self.calibration = {name: camera_calibration(name) for name in CAMERAS}
        self.camera_frames = [handles.frames[f"{name}_frame"] for name in self.cameras]
        self.lidar_frame = handles.frames[os1_profile()["frame"]]
        self.profile = os1_profile()

        config = SensorCamera.RenderConfig(enable_shadows=True, enable_textures=False, max_distance=float(self.profile["max_range_m"]))
        clear = SensorCamera.ClearData(clear_color=0xFF000000, clear_depth=-1.0)
        self.sensor = SensorCamera(model, default_render_config=config, default_clear_data=clear, load_textures=False)
        self.sensor.create_default_light(enable_shadows=True, direction=wp.vec3(*np.array(SUN_DIRECTION) / np.linalg.norm(SUN_DIRECTION)))
        # Earthshine and regolith inter-reflection only; the lunar sky is black.
        self.sensor.set_ambient_light((0.03, 0.03, 0.035), (0.06, 0.055, 0.05))

        # Cameras: one view per camera, sharing intrinsics.
        cal = self.calibration[CAMERAS[0]]
        k = np.array(cal["camera_matrix"]["data"]).reshape(3, 3)
        self.width = int(round(cal["image_width"] * scale))
        self.height = int(round(cal["image_height"] * scale))
        self.camera_rays = SensorCamera.compute_camera_rays_pinhole_opencv(
            self.width,
            self.height,
            float(k[0, 0]),
            float(k[1, 1]),
            float(k[0, 2]),
            float(k[1, 2]),
            image_width=float(cal["image_width"]),
            image_height=float(cal["image_height"]),
            device=model.device,
        )
        # One view per (world, camera), world-major.
        n = max(1, len(self.cameras) * self.world_count)
        self.color = self.sensor.allocate_image_color(n, self.width, self.height)
        self.depth = self.sensor.allocate_image_depth(n, self.width, self.height)
        self.camera_xforms = wp.zeros(n, dtype=wp.transformf, device=model.device)
        worlds = np.repeat(np.arange(self.world_count, dtype=np.int32), max(1, len(self.cameras)))
        self.camera_worlds = wp.array(worlds, dtype=wp.int32, device=model.device)

        # Lidar: the 128 x 1024 OS1 grid is one view of a (channels x columns) "image".
        self.lidar = lidar
        if lidar:
            c = self.profile
            dirs = ray_directions(c).reshape(c["channels"], c["columns"], 3)
            # Rows top-down, so the range image reads like a picture; rays in the GL frame.
            dirs_gl = np.stack([-dirs[..., 1], dirs[..., 2], -dirs[..., 0]], axis=-1)[::-1]
            rays = np.zeros((c["channels"], c["columns"], 1, 2, 3), dtype=np.float32)
            rays[:, :, 0, 1] = dirs_gl
            self.lidar_rays = wp.array(rays, dtype=wp.vec3f, device=model.device)
            self.lidar_depth = self.sensor.allocate_image_depth(self.world_count, c["columns"], c["channels"])
            self.lidar_xform = wp.zeros(self.world_count, dtype=wp.transformf, device=model.device)
            self.lidar_worlds = wp.array(np.arange(self.world_count, dtype=np.int32), dtype=wp.int32, device=model.device)
            self.lidar_visible = head_visibility(c).reshape(c["channels"], c["columns"])
            self._lidar_config = SensorCamera.RenderConfig(enable_shadows=False, max_distance=float(c["max_range_m"]))

    def _frame(self, frame, world: int):
        body, xf = frame
        return body + world * self.bodies_per_world, xf

    def _gl_pose(self, body_q: np.ndarray, frame) -> wp.transformf:
        p = frame_world(body_q, frame)
        q = wp.mul(wp.quat(*p[3:]), _FLU_FROM_GL)
        return wp.transformf(wp.vec3f(*p[:3]), q)

    def update(self, state: newton.State, cameras: bool = True, lidar: bool = True) -> None:
        self.model.bvh_refit_shapes(state)
        if self.model.particle_count:
            self.model.bvh_refit_particles(state)
        body_q = state.body_q.numpy()
        if cameras and self.cameras:
            self.camera_xforms.assign(
                [self._gl_pose(body_q, self._frame(f, w)) for w in range(self.world_count) for f in self.camera_frames]
            )
            self.sensor.update(
                state,
                self.camera_xforms,
                self.camera_rays,
                color_image=self.color,
                depth_image=self.depth,
                world_indices=self.camera_worlds,
            )
        if lidar and self.lidar:
            frames = [self._frame(self.lidar_frame, w) for w in range(self.world_count)]
            self.lidar_xform.assign([self._gl_pose(body_q, f) for f in frames])
            self.sensor.update(
                state,
                self.lidar_xform,
                self.lidar_rays,
                depth_image=self.lidar_depth,
                world_indices=self.lidar_worlds,
                render_config=self._lidar_config,
                sync_deformables=False,
            )
            self._lidar_poses = [frame_world(body_q, f) for f in frames]
            self._lidar_pose = self._lidar_poses[0]

    # ---- outputs -------------------------------------------------------------------------------
    def images(self, world: int = 0) -> dict[str, np.ndarray]:
        """RGB ``uint8`` images of one world, keyed by camera name."""
        if not self.cameras:
            return {}
        n = len(self.cameras)
        rgba = self.color[world * n : (world + 1) * n].numpy().view(np.uint8).reshape(n, self.height, self.width, 4)
        return {name: rgba[i, :, :, :3] for i, name in enumerate(self.cameras)}

    def lidar_ranges(self, world: int = 0) -> np.ndarray:
        """Ranges [m] in the profile's flat ray order (channel-major, bottom channel first); NaN for no return."""
        c = self.profile
        r = self.lidar_depth[world].numpy()[::-1].astype(np.float64)
        valid = (r >= c["min_range_m"]) & (r <= c["max_range_m"]) & self.lidar_visible
        return np.where(valid, r, np.nan).reshape(-1)

    def lidar_points_world(self) -> np.ndarray:
        """Valid lidar returns in world coordinates, shape ``(N, 3)``."""
        r = self.lidar_ranges()
        ok = np.isfinite(r)
        local = ray_directions(self.profile)[ok] * r[ok, None]
        p = self._lidar_pose
        rot = np.array(wp.quat_to_matrix(wp.quat(*p[3:]))).reshape(3, 3)
        return local @ rot.T + p[:3]

    def save(self, out: Path, frame: int, time_s: float) -> None:
        from PIL import Image  # noqa: PLC0415

        for name, img in self.images().items():
            d = out / name
            d.mkdir(parents=True, exist_ok=True)
            Image.fromarray(img).save(d / f"{frame:05d}.png")
        if self.lidar:
            d = out / "os1"
            d.mkdir(parents=True, exist_ok=True)
            p = self._lidar_pose
            rot = np.array(wp.quat_to_matrix(wp.quat(*p[3:]))).reshape(3, 3)
            save_scan(d / f"{frame:05d}.npz", self.profile, self.lidar_ranges(), p[:3], rot, time_s)

    def camera_info(self) -> dict:
        return {name: self.calibration[name] for name in self.cameras}
