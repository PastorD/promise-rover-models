"""Scenes shared by the benchmarks: regolith drive and rigid-ground drive, with optional sensors.

A rigid scene can hold ``worlds`` independent rovers in one batched model
(``ModelBuilder.replicate``), each with its own sensors. A regolith scene is
the single-world ``drive.py`` scene. Parallel regolith runs use separate
processes. GPU memory scales with particle count either way, so batching
regolith worlds would not let more runs fit.
"""

from __future__ import annotations

import time
import warnings
from dataclasses import dataclass, field

import numpy as np
import warp as wp

import newton
from rover import CAMERAS, STEER_ORDER, WHEEL_ORDER, add_promise, initial_base_height, wheel_commands

warnings.filterwarnings("ignore")

FRAME_DT = 0.01
SENSOR_RATE_HZ = 10.0


@dataclass
class SensorSet:
    """Which sensors to render. All are rendered and read back to host memory but never written to disk."""

    name: str
    cameras: tuple[str, ...] = ()
    lidar: bool = False

    @property
    def any(self) -> bool:
        return bool(self.cameras) or self.lidar


SENSOR_SETS = {
    "none": SensorSet("none"),
    "lidar": SensorSet("lidar", lidar=True),
    "1cam": SensorSet("1cam", cameras=CAMERAS[:1]),
    "2cam": SensorSet("2cam", cameras=CAMERAS[:2]),
    "4cam": SensorSet("4cam", cameras=CAMERAS),
    "all": SensorSet("all", cameras=CAMERAS, lidar=True),
}


@dataclass
class RigidScene:
    """``worlds`` rovers on rigid ground, MuJoCo Warp with each frame captured in a CUDA graph.

    ``mujoco_cpu=True`` steps MuJoCo's C implementation instead, with MuJoCo's own collision
    detection and no CUDA graph.
    """

    worlds: int = 1
    substeps: int = 4
    graph: bool = True
    mujoco_cpu: bool = False
    model: newton.Model = field(init=False)

    def __post_init__(self):
        from newton.solvers import SolverMuJoCo  # noqa: PLC0415
        from regolith import LunarRegolith  # noqa: PLC0415

        soil = LunarRegolith()
        gravity = (0.0, 0.0, -soil.gravity)
        single = newton.ModelBuilder(up_axis=newton.Axis.Z, gravity=gravity)
        start = wp.transform(wp.vec3(0.0, 0.0, initial_base_height(0.0)), wp.quat_identity())
        self.rover = add_promise(single, start, soil.wheel_soil_friction)
        self.bodies_per_world = single.body_count
        builder = newton.ModelBuilder(up_axis=newton.Axis.Z, gravity=gravity)
        builder.replicate(single, self.worlds)
        builder.add_ground_plane(cfg=newton.ModelBuilder.ShapeConfig(mu=soil.wheel_soil_friction))
        self.model = builder.finalize()

        cpu = self.mujoco_cpu
        self.solver = SolverMuJoCo(self.model, use_mujoco_cpu=cpu, use_mujoco_contacts=cpu, njmax=400, nconmax=200)
        self.collision = None if cpu else newton.CollisionPipeline(self.model)
        self.contacts = None if cpu else self.collision.contacts()
        self.graph = self.graph and not cpu
        self.state_0, self.state_1 = self.model.state(), self.model.state()
        newton.eval_fk(self.model, self.model.joint_q, self.model.joint_qd, self.state_0)
        self.control = self.model.control()
        _set_drive_targets(self.control, self.rover, self.worlds, single.joint_coord_count, single.joint_dof_count)

        self._graph = None
        if self.graph:
            self._simulate()  # warm-up outside the capture
            with wp.ScopedCapture() as capture:
                self._simulate()
            self._graph = capture.graph

    def _simulate(self):
        for i in range(self.substeps):
            if i == 0 and self.collision is not None:
                self.collision.collide(self.state_0, self.contacts)
            self.state_0.clear_forces()
            self.solver.step(self.state_0, self.state_1, self.control, self.contacts, FRAME_DT / self.substeps)
            self.state_0, self.state_1 = self.state_1, self.state_0
        if self.substeps % 2:
            # Leave the result in the same buffer each frame so a captured graph replays correctly.
            for name in ("body_q", "body_qd", "joint_q", "joint_qd"):
                wp.copy(getattr(self.state_1, name), getattr(self.state_0, name))
            self.state_0, self.state_1 = self.state_1, self.state_0

    def step(self):
        if self._graph is not None:
            wp.capture_launch(self._graph)
        else:
            self._simulate()

    @property
    def state(self) -> newton.State:
        return self.state_0

    def base_x(self) -> np.ndarray:
        q = self.state_0.body_q.numpy()
        return q[[self.rover.base + w * self.bodies_per_world for w in range(self.worlds)], 0]


class RegolithScene:
    """The full ``drive.py`` scene (rover two-way coupled to MPM regolith), stepped headless."""

    worlds = 1
    bodies_per_world = 0

    def __init__(self, voxel: float = 0.04, distance: float = 4.0, bed_depth: float = 0.30, mpm_iterations: int = 60):
        from drive import Example  # noqa: PLC0415

        argv = ["--distance", str(distance), "--voxel", str(voxel), "--bed-depth", str(bed_depth)]
        argv += ["--settle", "0.3", "--ramp", "0.3", "--mpm-iterations", str(mpm_iterations), "--no-sensors"]
        args = Example.create_parser().parse_args(argv)
        self.example = Example(newton.viewer.ViewerNull(num_frames=1_000_000), args)
        self.model = self.example.model
        self.rover = self.example.rover

    def step(self):
        self.example.step()

    @property
    def state(self) -> newton.State:
        return self.example.state

    def base_x(self) -> np.ndarray:
        return self.example.state.body_q.numpy()[[self.rover.base], 0]


def _set_drive_targets(control, rover, worlds: int, coords_per_world: int, dofs_per_world: int) -> None:
    speeds, steers = wheel_commands(0.10, 0.0)
    qd = control.joint_target_qd.numpy()
    q = control.joint_target_q.numpy()
    for w in range(worlds):
        for wheel, s in zip(WHEEL_ORDER, speeds):
            qd[rover.joint_dof[f"{wheel}_wheel_joint"] + w * dofs_per_world] = s
        for corner, a in zip(STEER_ORDER, steers):
            q[rover.joint_coord[f"{corner}_steer_joint"] + w * coords_per_world] = a
    control.joint_target_qd.assign(qd)
    control.joint_target_q.assign(q)


def gpu_pool_peak_gb() -> float | None:
    """Peak Warp memory-pool use on the current device [GB]; ``None`` on CPU."""
    device = wp.get_device()
    if not device.is_cuda:
        return None
    return wp.get_mempool_used_mem_high(device) / 1e9


def make_sensors(scene, sensor_set: SensorSet):
    if not sensor_set.any:
        return None
    from sensors import PromiseSensors  # noqa: PLC0415

    return PromiseSensors(
        scene.model,
        scene.rover,
        lidar=sensor_set.lidar,
        cameras=sensor_set.cameras,
        world_count=scene.worlds,
        bodies_per_world=scene.bodies_per_world,
    )


def read_sensors(sensors, worlds: int) -> None:
    """Render, then copy every image and lidar scan to host memory, as a consumer would. Nothing is written."""
    for w in range(worlds):
        sensors.images(w)
        if sensors.lidar:
            sensors.lidar_ranges(w)


def time_scene(scene, sensors, sim_seconds: float, warmup_frames: int) -> dict:
    """Run ``sim_seconds`` of simulation with sensors at 10 Hz; return wall times and the real-time factor."""
    for _ in range(warmup_frames):
        scene.step()
    if sensors is not None:
        sensors.update(scene.state)  # compile and warm up the render kernels
        read_sensors(sensors, scene.worlds)
    wp.synchronize()

    frames = int(round(sim_seconds / FRAME_DT))
    every = int(round(1.0 / (SENSOR_RATE_HZ * FRAME_DT)))
    physics = sensing = 0.0
    x0 = scene.base_x()
    start = time.perf_counter()
    for i in range(frames):
        t = time.perf_counter()
        scene.step()
        wp.synchronize()
        physics += time.perf_counter() - t
        if sensors is not None and i % every == 0:
            t = time.perf_counter()
            sensors.update(scene.state)
            read_sensors(sensors, scene.worlds)
            wp.synchronize()
            sensing += time.perf_counter() - t
    wall = time.perf_counter() - start
    sim = frames * FRAME_DT
    return {
        "sim_s": sim,
        "wall_s": wall,
        "physics_s": physics,
        "sensors_s": sensing,
        "sensor_updates": (frames + every - 1) // every if sensors is not None else 0,
        "real_time_factor": sim / wall,
        "real_time_factor_physics_only": sim / physics,
        "speed_m_s": float(np.mean((scene.base_x() - x0) / sim)),
        "gpu_mem_peak_GB": gpu_pool_peak_gb(),
    }


def run_window(scene, sensors, start_at: float, duration: float) -> dict:
    """Step from wall-clock ``start_at`` (``time.time()``) for ``duration`` s; sensors at 10 Hz.

    Used for parallel runs, so every process is measured over the same wall-clock window.
    """
    every = int(round(1.0 / (SENSOR_RATE_HZ * FRAME_DT)))
    while time.time() < start_at:
        time.sleep(0.005)
    frames = 0
    physics = sensing = 0.0
    x0 = scene.base_x()
    end = start_at + duration
    while time.time() < end:
        t = time.perf_counter()
        scene.step()
        wp.synchronize()
        physics += time.perf_counter() - t
        if sensors is not None and frames % every == 0:
            t = time.perf_counter()
            sensors.update(scene.state)
            read_sensors(sensors, scene.worlds)
            wp.synchronize()
            sensing += time.perf_counter() - t
        frames += 1
    wall = time.time() - start_at
    sim = frames * FRAME_DT
    return {
        "sim_s": sim,
        "wall_s": wall,
        "frames": frames,
        "physics_s": physics,
        "sensors_s": sensing,
        "real_time_factor": sim / wall,
        "speed_m_s": float(np.mean((scene.base_x() - x0) / sim)) if sim else 0.0,
        "gpu_mem_peak_GB": gpu_pool_peak_gb(),
    }
