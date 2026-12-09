"""PROMISE rover driving 4 m forward over lunar regolith in Newton.

The rover (articulated, MuJoCo solver) is two-way coupled to a granular
regolith bed (implicit MPM). The bed is deep enough that the wheels never
reach the rigid floor beneath it. Four turret cameras and the Ouster OS1
lidar are rendered from the simulation state, as in the Gazebo model.

With ``--flat-ground`` there is no regolith: the rover drives on a rigid
plane, MuJoCo steps it on its own, and each frame replays a CUDA graph. A low
ramp lies across its path and a block stands beside it (``--no-obstacles``
removes both).

Examples:
    uv run drive.py                              # interactive OpenGL viewer
    uv run drive.py --flat-ground                # rigid ground: drive 9 m over a ramp, past a block
    uv run drive.py --viewer null --output output/run   # headless, saves sensors + summary
    uv run drive.py --viewer null --no-sensors --distance 1   # quick dynamics check
"""

from __future__ import annotations

import json
import math
import time
import warnings
from pathlib import Path

import numpy as np
import warp as wp

import newton
import newton.examples
from newton.solvers import SolverImplicitMPM
from regolith import (
    DEFAULT_VOXEL,
    LunarRegolith,
    add_regolith_particles,
    finalize_with_regolith,
    make_coupled_solver,
    make_mpm_config,
)
from rover import STEER_ORDER, WHEEL_ORDER, add_promise, initial_base_height, pitch_of, wheel_commands, yaw_of

warnings.filterwarnings("ignore", module="resolve_robotics_uri_py")

WHEELBASE_REAR, WHEELBASE_FRONT = -1.17, 1.10
"""Rear and front wheel x positions in base_link [m] (kinematics.CENTERS)."""
TRACK_HALF_WIDTH = 1.20
"""Outer wheel center |y| [m]."""


def add_far_field(builder: newton.ModelBuilder, bed: dict, extent: float) -> None:
    """Static terrain around the MPM bed, flush with its surface, so the sensors see an unbroken plain.

    The four boxes also wall in the bed like a soil bin. The rover never reaches them, so
    they collide with particles only.
    """
    from sensors import REGOLITH_RGB  # noqa: PLC0415

    (x0, y0, _), (x1, y1, top) = bed["lo"], bed["hi"]
    cfg = newton.ModelBuilder.ShapeConfig(has_shape_collision=False, has_particle_collision=True, density=0.0)
    for lo, hi in (
        ((x1, -extent), (x1 + extent, extent)),
        ((x0 - extent, -extent), (x0, extent)),
        ((x0, y1), (x1, extent)),
        ((x0, -extent), (x1, y0)),
    ):
        cx, cy = 0.5 * (lo[0] + hi[0]), 0.5 * (lo[1] + hi[1])
        builder.add_shape_box(
            -1,
            xform=wp.transform(wp.vec3(cx, cy, 0.5 * top), wp.quat_identity()),
            hx=0.5 * (hi[0] - lo[0]),
            hy=0.5 * (hi[1] - lo[1]),
            hz=0.5 * top,
            cfg=cfg,
            color=REGOLITH_RGB,
            label="far_field",
        )


RAMP = {"start_x": 2.2, "length": 1.5, "top_length": 1.0, "height": 0.12, "half_width": 1.6}
"""Ramp ahead of the rover on flat ground [m]: 1.5 m up at 4.6 deg to a 0.12 m high, 1.0 m deck, then 1.5 m
down. It spans both wheel tracks and is lower than the 0.18 m belly clearance under the bogies, so only the
wheels touch it. It ends at x = 6.2 m; the rear wheels are off it once the base passes x = 7.7 m."""
BLOCK = {"center": (8.0, -2.4), "size": (0.6, 0.6, 0.6)}
"""Static block beside the end of the path, outside the right wheel track, where the cameras and OS1 see it [m]."""
FLAT_DISTANCE = 9.0
"""Default drive distance with --flat-ground [m]: far enough for all six wheels to cross the ramp."""


def add_obstacles(builder: newton.ModelBuilder) -> dict[str, int]:
    """Static ramp and block for the flat-ground run. Returns their shape indices."""
    r = RAMP
    x0, x1 = r["start_x"], r["start_x"] + r["length"]
    x2, x3 = x1 + r["top_length"], x1 + r["top_length"] + r["length"]
    h, w = r["height"], r["half_width"]
    # Trapezoidal prism, extruded along y: incline, deck, decline. Convex, so one convex-hull shape.
    profile = [(x0, 0.0), (x1, h), (x2, h), (x3, 0.0)]
    vertices = np.array([(x, y, z) for y in (-w, w) for x, z in profile], dtype=np.float32)
    faces = [
        (0, 1, 5), (0, 5, 4),  # incline
        (1, 2, 6), (1, 6, 5),  # deck
        (2, 3, 7), (2, 7, 6),  # decline
        (0, 4, 7), (0, 7, 3),  # bottom
        (0, 3, 2), (0, 2, 1),  # side y = -w
        (4, 5, 6), (4, 6, 7),  # side y = +w
    ]
    ramp_mesh = newton.Mesh(vertices, np.array(faces, dtype=np.int32).ravel(), compute_inertia=False)
    cfg = newton.ModelBuilder.ShapeConfig(density=0.0, mu=builder.default_shape_cfg.mu)
    ramp = builder.add_shape_convex_hull(-1, mesh=ramp_mesh, cfg=cfg, color=(0.55, 0.53, 0.5), label="ramp")
    (bx, by), (sx, sy, sz) = BLOCK["center"], BLOCK["size"]
    block = builder.add_shape_box(
        -1,
        xform=wp.transform(wp.vec3(bx, by, 0.5 * sz), wp.quat_rpy(0.0, 0.0, 0.35)),
        hx=0.5 * sx,
        hy=0.5 * sy,
        hz=0.5 * sz,
        cfg=cfg,
        color=(0.85, 0.45, 0.2),
        label="block",
    )
    return {"ramp": ramp, "block": block}


class Example:
    def __init__(self, viewer, args):
        self.viewer = viewer
        self.args = args
        self.soil = LunarRegolith()
        self.fps = 100
        self.frame_dt = 1.0 / self.fps
        self.sim_time = 0.0
        self.frame = 0

        self.flat = args.flat_ground
        # Height of the driving surface: the top of the regolith bed, or the rigid plane itself.
        self.surface_z = 0.0 if self.flat else args.bed_depth

        builder = newton.ModelBuilder(up_axis=newton.Axis.Z, gravity=(0.0, 0.0, -self.soil.gravity))
        if not self.flat:
            SolverImplicitMPM.register_custom_attributes(builder)
        start = wp.transform(wp.vec3(0.0, 0.0, initial_base_height(self.surface_z)), wp.quat_identity())
        self.rover = add_promise(builder, start, self.soil.wheel_soil_friction)
        ground = newton.ModelBuilder.ShapeConfig(mu=self.soil.wheel_soil_friction)
        if self.flat:
            from sensors import REGOLITH_RGB  # noqa: PLC0415

            # The plane is the terrain here, so it takes the regolith display color the cameras see on the bed.
            builder.add_ground_plane(cfg=ground, color=REGOLITH_RGB)
            self.floor_shape = builder.shape_count - 1
            self.obstacles = {} if args.no_obstacles else add_obstacles(builder)
            self._init_flat_ground(builder)
        else:
            builder.add_ground_plane(cfg=ground)
            self.floor_shape = builder.shape_count - 1
            self._init_regolith(builder, args)
        self.control = self.model.control()

        self.wheel_dofs = [self.rover.joint_dof[f"{w}_wheel_joint"] for w in WHEEL_ORDER]
        self.steer_coords = [self.rover.joint_coord[f"{c}_steer_joint"] for c in STEER_ORDER]
        self.mast_targets = {
            self.rover.joint_coord["mast_yaw_joint"]: args.mast_yaw,
            self.rover.joint_coord["head_pitch_joint"]: args.head_pitch,
        }
        self.wheel_bodies = [self.rover.body[f"{w}_wheel"] for w in WHEEL_ORDER]
        self.wheel_speeds, self.steer_angles = wheel_commands(args.speed, 0.0)
        self.start_xy = None
        self.done = False
        self.stop_time = None
        self.log = []
        self.min_wheel_floor_gap = math.inf
        self.max_floor_contacts = 0

        self.sensors = None
        if not args.no_sensors:
            from rover import CAMERAS  # noqa: PLC0415
            from sensors import PromiseSensors  # noqa: PLC0415

            cameras = tuple(c for c in args.cameras.split(",") if c) if args.cameras != "all" else CAMERAS
            self.sensors = PromiseSensors(self.model, self.rover, scale=args.camera_scale, lidar=not args.no_lidar, cameras=cameras)
        self.output = Path(args.output) if args.output else None
        self.sensor_period = 1.0 / args.sensor_rate
        self.next_sensor_time = 0.0

        self.sensor_times: list[float] = []

        if not self.flat:
            from sensors import REGOLITH_RGB  # noqa: PLC0415

            self.particle_colors = wp.full(self.model.particle_count, wp.vec3(*REGOLITH_RGB), dtype=wp.vec3)
        self.viewer.set_model(self.model)
        self.viewer.show_particles = False
        self.viewer.set_camera(wp.vec3(-4.5, -5.0, 3.2), pitch=-22.0, yaw=50.0)

    def _init_regolith(self, builder: newton.ModelBuilder, args) -> None:
        """Regolith bed (implicit MPM) two-way coupled to the rover (MuJoCo)."""
        voxel, depth = args.voxel, args.bed_depth
        # Bed: rover footprint plus margins over the full 4 m path, deep enough for the wheels.
        x_lo = WHEELBASE_REAR - 0.27 - args.margin
        x_hi = args.distance + WHEELBASE_FRONT + 0.27 + args.margin
        y_half = TRACK_HALF_WIDTH + 0.17 + args.margin
        self.bed = {"lo": [x_lo, -y_half, 0.0], "hi": [x_hi, y_half, depth]}
        add_far_field(builder, self.bed, args.far_field)
        self.rigid_model = builder.finalize()
        n = add_regolith_particles(builder, self.soil, self.bed["lo"], self.bed["hi"], voxel, args.ppc)
        print(f"regolith: {n:,} particles, voxel {voxel} m, bed {x_hi - x_lo:.2f} x {2 * y_half:.2f} x {depth:.2f} m")
        self.model = finalize_with_regolith(builder)

        mpm_config = make_mpm_config(voxel, max_iterations=args.mpm_iterations)
        self.solver, self.mpm_state = make_coupled_solver(
            self.model, self.rover.body_ids, mpm_config, rigid_substeps=args.rigid_substeps, njmax=400, nconmax=200
        )

        self.state = self.model.state()
        newton.eval_fk(self.model, self.model.joint_q, self.model.joint_qd, self.state)
        self.soil.initialize_state(self.model, self.mpm_state)
        # Rigid contacts (rover vs. floor) come from a particle-free copy of the model with identical
        # body and shape indices. MPM resolves rover-regolith contact itself, and a pipeline on the full
        # model would allocate a soft-contact candidate for every particle-shape pair (~2 GB here).
        self.collision = newton.CollisionPipeline(self.rigid_model, soft_contact_max=0)
        self.contacts = self.collision.contacts()

    def _init_flat_ground(self, builder: newton.ModelBuilder) -> None:
        """Rigid plane only: MuJoCo steps the rover directly, with no MPM and no coupling."""
        from newton.solvers import SolverMuJoCo  # noqa: PLC0415

        self.bed = None
        self.model = builder.finalize()
        # Without CUDA, use MuJoCo's C implementation and its own collision detection.
        cpu = not self.model.device.is_cuda
        self.solver = SolverMuJoCo(self.model, use_mujoco_cpu=cpu, use_mujoco_contacts=cpu, njmax=400, nconmax=200)
        self.collision = None if cpu else newton.CollisionPipeline(self.model, soft_contact_max=0)
        self.contacts = None if cpu else self.collision.contacts()
        self.state, self._state_next = self.model.state(), self.model.state()
        newton.eval_fk(self.model, self.model.joint_q, self.model.joint_qd, self.state)
        self._graph = None
        self._use_graph = not cpu and wp.is_mempool_enabled(self.model.device)
        print(f"terrain: flat rigid ground, no regolith ({'MuJoCo C, CPU' if cpu else 'MuJoCo Warp, GPU'})")

    # ---- simulation ----------------------------------------------------------------------------
    def drive_ramp(self) -> float:
        """0 while settling, then a linear ramp to full speed, then 0 after the target distance."""
        if self.stop_time is not None:
            return 0.0
        return min(1.0, max(0.0, (self.sim_time - self.args.settle) / self.args.ramp))

    def apply_control(self) -> None:
        ramp = self.drive_ramp()
        qd = self.control.joint_target_qd.numpy()
        q = self.control.joint_target_q.numpy()
        for dof, speed in zip(self.wheel_dofs, self.wheel_speeds):
            qd[dof] = speed * ramp
        for coord, angle in zip(self.steer_coords, self.steer_angles):
            q[coord] = angle
        for coord, angle in self.mast_targets.items():
            q[coord] = angle
        self.control.joint_target_qd.assign(qd)
        self.control.joint_target_q.assign(q)

    def simulate(self) -> None:
        if self.flat:
            self._simulate_flat()
            return
        self.state.clear_forces()
        self.collision.collide(self.state, self.contacts)
        self.solver.step(self.state, self.state, self.control, self.contacts, self.frame_dt)

    def _simulate_flat(self) -> None:
        if self._graph is not None:
            wp.capture_launch(self._graph)
            return
        self._step_flat()
        if self._use_graph:
            # The first frame ran normally and loaded every kernel. Record the next frame (recording does not
            # step the simulation) and replay it from now on. Control targets are read from the same buffers.
            with wp.ScopedCapture() as capture:
                self._step_flat()
            self._graph = capture.graph

    def _step_flat(self) -> None:
        substeps = self.args.rigid_substeps
        if self.collision is not None:
            self.collision.collide(self.state, self.contacts)
        for _ in range(substeps):
            self.state.clear_forces()
            self.solver.step(self.state, self._state_next, self.control, self.contacts, self.frame_dt / substeps)
            self.state, self._state_next = self._state_next, self.state
        if substeps % 2:
            # Leave the result in the same buffer every frame, so the captured graph replays from it.
            for name in ("body_q", "body_qd", "joint_q", "joint_qd"):
                wp.copy(getattr(self._state_next, name), getattr(self.state, name))
            self.state, self._state_next = self._state_next, self.state

    def step(self) -> None:
        self.apply_control()
        self.simulate()
        self.sim_time += self.frame_dt
        self.frame += 1
        self.monitor()

    def monitor(self) -> None:
        body_q = self.state.body_q.numpy()
        base = body_q[self.rover.base]
        if self.start_xy is None and self.sim_time >= self.args.settle:
            self.start_xy = base[:2].copy()
        traveled = 0.0 if self.start_xy is None else float(base[0] - self.start_xy[0])
        if self.start_xy is not None and self.stop_time is None and traveled >= self.args.distance:
            self.stop_time = self.sim_time

        # Lowest point of each wheel rim above the rigid floor at z = 0 (under the regolith, or the flat ground itself).
        radius = np.array([self.rover.wheel_radius[f"{w}_wheel"] for w in WHEEL_ORDER])
        gap = float(np.min(body_q[self.wheel_bodies, 2] - radius))
        self.min_wheel_floor_gap = min(self.min_wheel_floor_gap, gap)
        count = 0 if self.flat else int(self.contacts.rigid_contact_count.numpy()[0])
        if count:
            s0 = self.contacts.rigid_contact_shape0.numpy()[:count]
            s1 = self.contacts.rigid_contact_shape1.numpy()[:count]
            floor = int(np.sum((s0 == self.floor_shape) | (s1 == self.floor_shape)))
            self.max_floor_contacts = max(self.max_floor_contacts, floor)

        if self.frame % 10 == 0:
            joint_q = self.state.joint_q.numpy()
            wheel_angle = [float(joint_q[self.rover.joint_coord[f"{w}_wheel_joint"]]) for w in WHEEL_ORDER]
            sink = [float(self.surface_z - (body_q[b, 2] - r)) for b, r in zip(self.wheel_bodies, radius)]
            rocker = [float(joint_q[self.rover.joint_coord[f"rocker_{s}_joint"]]) for s in ("left", "right")]
            self.log.append(
                {
                    "t": round(self.sim_time, 3),
                    "base_xyz": [round(float(v), 4) for v in base[:3]],
                    "yaw_deg": round(math.degrees(yaw_of(base[3:])), 3),
                    "pitch_deg": round(math.degrees(pitch_of(base[3:])), 3),
                    "traveled_m": round(traveled, 4),
                    "wheel_angle_rad": [round(a, 3) for a in wheel_angle],
                    "wheel_sinkage_cm": [round(100.0 * s, 2) for s in sink],
                    "rocker_rad": [round(r, 4) for r in rocker],
                    "min_wheel_floor_gap_m": round(gap, 4),
                }
            )
            joint_qd = self.state.joint_qd.numpy()
            omega = np.array([joint_qd[d] for d in self.wheel_dofs])
            vx = float(self.state.body_qd.numpy()[self.rover.base, 0])
            rim = float(np.mean(omega * radius))
            self.log[-1]["wheel_rate_rad_s"] = [round(float(w), 3) for w in omega]
            self.log[-1]["base_vx_m_s"] = round(vx, 4)
            self.log[-1]["slip"] = round(1.0 - vx / rim, 3) if rim > 1e-3 else None
            if self.frame % 100 == 0:
                e = self.log[-1]
                terrain = f"  pitch={e['pitch_deg']:+.2f} deg" if self.flat else f"  sinkage cm={e['wheel_sinkage_cm']}  floor gap={gap:.3f} m"
                print(
                    f"t={e['t']:6.2f}s traveled={e['traveled_m']:6.3f} m  vx={vx:.3f} rim={rim:.3f} m/s  slip={e['slip']}  "
                    f"base z={e['base_xyz'][2]:.3f}{terrain}",
                    flush=True,
                )

        if self.stop_time is not None and self.sim_time >= self.stop_time + self.args.coast:
            self.done = True

    # ---- rendering -----------------------------------------------------------------------------
    def render(self) -> None:
        sensors_due = self.sensors is not None and self.sim_time + 1e-9 >= self.next_sensor_time
        if sensors_due:
            self.next_sensor_time += self.sensor_period
            self.sensors.update(self.state)
            if self.output is not None:
                self.sensors.save(self.output / "sensors", len(self.sensor_times), self.sim_time)
            self.sensor_times.append(round(self.sim_time, 3))

        self.viewer.begin_frame(self.sim_time)
        self.viewer.log_state(self.state)
        if not self.flat:
            self.viewer.log_points("/regolith", self.state.particle_q, self.model.particle_radius, self.particle_colors)
        if self.sensors is not None:
            if sensors_due:
                for name, img in self.sensors.images().items():
                    self.viewer.log_image(f"camera/{name}", img)
                pts = self.sensors.lidar_points_world() if self.sensors.lidar else np.zeros((0, 3))
                if len(pts):
                    # ViewerGL needs per-point color arrays; a single RGB tuple is not accepted.
                    colors = wp.full(len(pts), wp.vec3(1.0, 0.25, 0.1), dtype=wp.vec3)
                    self.viewer.log_points("/os1", wp.array(pts.astype(np.float32), dtype=wp.vec3), 0.01, colors)
        self.viewer.end_frame()

    # ---- results -------------------------------------------------------------------------------
    def summary(self) -> dict:
        last = self.log[-1] if self.log else {}
        result = {
            "terrain": "flat" if self.flat else "regolith",
            "target_distance_m": self.args.distance,
            "traveled_m": last.get("traveled_m"),
            "reached_target": self.stop_time is not None,
            "time_to_target_s": None if self.stop_time is None else round(self.stop_time - self.args.settle, 3),
            "final_yaw_deg": last.get("yaw_deg"),
            "final_lateral_drift_m": None if self.start_xy is None else round(float(last["base_xyz"][1] - self.start_xy[1]), 4),
            "commanded_speed_m_s": self.args.speed,
            "rover_finite": bool(np.isfinite(self.state.body_q.numpy()).all()),
            "sensor_frames": len(self.sensor_times),
        }
        if self.flat:
            pitches = [e["pitch_deg"] for e in self.log]
            result["obstacles"] = sorted(self.obstacles)
            result["max_abs_pitch_deg"] = round(max(map(abs, pitches)), 3) if pitches else None
            result["max_base_z_m"] = round(max(e["base_xyz"][2] for e in self.log), 4) if self.log else None
            return result
        sinkages = np.array([e["wheel_sinkage_cm"] for e in self.log if e["t"] >= self.args.settle]) if self.log else np.zeros((0, 6))
        pq = self.state.particle_q.numpy()
        result.update(
            {
                "mean_wheel_sinkage_cm": None if not len(sinkages) else np.round(sinkages.mean(axis=0), 2).tolist(),
                "max_wheel_sinkage_cm": None if not len(sinkages) else round(float(sinkages.max()), 2),
                "min_wheel_floor_gap_m": round(self.min_wheel_floor_gap, 4),
                "rover_floor_contacts_max": self.max_floor_contacts,
                "rover_touched_floor": self.max_floor_contacts > 0 or self.min_wheel_floor_gap <= 0.0,
                "particles": int(self.model.particle_count),
                "particles_finite": bool(np.isfinite(pq).all()),
                "particles_min_z_m": round(float(pq[:, 2].min()), 4),
                "voxel_m": self.args.voxel,
                "bed": self.bed,
                "regolith": self.soil.summary(self.args.bed_depth),
            }
        )
        return result

    def test_final(self) -> None:
        s = self.summary()
        assert s["rover_finite"], "rover state became non-finite"
        assert s["reached_target"], f"rover traveled {s['traveled_m']} m of {s['target_distance_m']} m"
        if not self.flat:
            assert s["particles_finite"], "regolith particles became non-finite"
            assert not s["rover_touched_floor"], "rover reached the rigid floor beneath the regolith"

    @staticmethod
    def create_parser():
        parser = newton.examples.create_parser()
        parser.set_defaults(num_frames=1_000_000)
        parser.add_argument(
            "--distance",
            type=float,
            default=None,
            help=f"Forward distance to drive [m]. Default 4.0, or {FLAT_DISTANCE:g} with --flat-ground (crosses the ramp).",
        )
        parser.add_argument(
            "--speed", type=float, default=0.20, help="Commanded speed [m/s]. The Gazebo/MuJoCo demos and the benchmarks use 0.10."
        )
        parser.add_argument("--settle", type=float, default=2.0, help="Settling time before driving [s].")
        parser.add_argument("--ramp", type=float, default=2.0, help="Speed ramp duration [s].")
        parser.add_argument("--coast", type=float, default=1.0, help="Time simulated after stopping [s].")
        parser.add_argument(
            "--flat-ground",
            action="store_true",
            help="Drive on a rigid plane with no regolith (no MPM); the regolith options below are ignored.",
        )
        parser.add_argument(
            "--no-obstacles",
            action="store_true",
            help="With --flat-ground: leave out the ramp ahead of the rover and the block beside it.",
        )
        parser.add_argument("--voxel", type=float, default=DEFAULT_VOXEL, help="MPM voxel size [m].")
        parser.add_argument("--ppc", type=int, default=2, help="Particles per voxel edge.")
        parser.add_argument("--bed-depth", type=float, default=0.30, help="Regolith depth [m].")
        parser.add_argument("--margin", type=float, default=0.5, help="Bed margin around the wheel path [m].")
        parser.add_argument("--far-field", type=float, default=150.0, help="Extent of static terrain around the bed [m].")
        parser.add_argument("--mpm-iterations", type=int, default=60)
        parser.add_argument("--rigid-substeps", type=int, default=4)
        parser.add_argument("--mast-yaw", type=float, default=0.0, help="Mast yaw target [rad] (Gazebo default 0).")
        parser.add_argument("--head-pitch", type=float, default=0.0, help="Head pitch target [rad], + looks down (Gazebo default 0).")
        parser.add_argument("--no-sensors", action="store_true", help="Skip camera and lidar rendering.")
        parser.add_argument("--sensor-rate", type=float, default=10.0, help="Camera/lidar rate [Hz] (Gazebo: 10).")
        parser.add_argument(
            "--cameras",
            default="all",
            help="Comma-separated cameras to render, 'all', or '' for none "
            "(stereo_left, stereo_right, dashcam_left, dashcam_right).",
        )
        parser.add_argument("--no-lidar", action="store_true", help="Skip the OS1 lidar.")
        parser.add_argument("--camera-scale", type=float, default=1.0, help="Image scale; 1.0 = 1280 x 720.")
        parser.add_argument("--output", type=str, default=None, help="Directory for sensor frames and summary.json.")
        return parser


def main():
    parser = Example.create_parser()
    viewer, args = newton.examples.init(parser)
    if args.distance is None:
        args.distance = FLAT_DISTANCE if args.flat_ground and not args.no_obstacles else 4.0
    example = Example(viewer, args)
    # newton.examples.init() shows a "Loading..." splash on the OpenGL viewer; newton.examples.run() would
    # hide it, but this script runs its own loop, so hide it here once the scene is built.
    if hasattr(viewer, "hide_loading_splash"):
        viewer.hide_loading_splash()
    started = time.time()
    while viewer.is_running() and not example.done:
        if viewer.should_step():
            example.step()
        example.render()
    summary = example.summary()
    summary["wall_time_s"] = round(time.time() - started, 1)
    print(json.dumps({k: v for k, v in summary.items() if k not in ("regolith", "bed")}, indent=2))
    if example.output is not None:
        example.output.mkdir(parents=True, exist_ok=True)
        (example.output / "summary.json").write_text(json.dumps(summary, indent=2))
        (example.output / "trajectory.json").write_text(json.dumps(example.log))
        if example.sensors is not None:
            (example.output / "sensors" / "camera_info.json").write_text(json.dumps(example.sensors.camera_info(), indent=2))
    if args.test:
        example.test_final()
    viewer.close()


if __name__ == "__main__":
    main()
