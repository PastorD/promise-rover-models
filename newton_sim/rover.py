"""Load the PROMISE rover description into a Newton model builder.

The URDF, meshes, camera calibrations and OS1 profile are read from the
existing ROS 2 package so this simulation stays in sync with Gazebo.
"""

from __future__ import annotations

import importlib.util
import json
import math
import sys
import xml.etree.ElementTree as ET
from dataclasses import dataclass, field
from pathlib import Path

import numpy as np
import warp as wp

import newton

REPO = Path(__file__).resolve().parent.parent
DESCRIPTION = REPO / "ros2" / "promise_description"
URDF = DESCRIPTION / "urdf" / "promise.urdf"
CONFIG = DESCRIPTION / "config"


def _load_ros_helper(name: str):
    """Import a pure-Python helper from the ROS package by file path.

    The package's ``scripts/`` folder also holds ROS nodes (one is called ``drive.py``),
    so it must not go on ``sys.path``: ``import drive`` would then load the ROS node.
    """
    path = DESCRIPTION / "scripts" / f"{name}.py"
    spec = importlib.util.spec_from_file_location(f"promise_description_{name}", path)
    module = importlib.util.module_from_spec(spec)
    sys.modules[spec.name] = module
    spec.loader.exec_module(module)
    return module


# Shared pure-Python helpers from the ROS package (rover kinematics and OS1 ray grid).
_kinematics = _load_ros_helper("kinematics")
_sensor_rays = _load_ros_helper("sensor_rays")
STEER_ORDER, WHEEL_ORDER, wheel_commands = _kinematics.STEER_ORDER, _kinematics.WHEEL_ORDER, _kinematics.wheel_commands
head_visibility, ray_directions, save_scan = _sensor_rays.head_visibility, _sensor_rays.ray_directions, _sensor_rays.save_scan

CAMERAS = ("stereo_left", "stereo_right", "dashcam_left", "dashcam_right")
NOMINAL_BASE_HEIGHT = 0.90
"""Height of ``base_link`` above the wheel contact plane in the nominal pose [m] (README)."""

# Drive gains and limits. Effort limits are the URDF values; servo gains follow mujoco/promise.xml
# except the wheel velocity gain. kv = 30 (MJCF) yields at most ~11 N m at full speed error, which
# cannot overcome regolith rolling resistance; 400 N m s/rad tracks speed within ~0.2 rad/s at the
# 80 N m effort limit. MuJoCo's implicitfast integrator treats this gain implicitly.
WHEEL_KV, WHEEL_EFFORT = 400.0, 80.0
SERVO_KP, SERVO_KD, SERVO_EFFORT = 350.0, 45.0, 150.0


def _origin(el) -> wp.transform:
    o = el.find("origin")
    xyz = [float(v) for v in (o.get("xyz", "0 0 0") if o is not None else "0 0 0").split()]
    rpy = [float(v) for v in (o.get("rpy", "0 0 0") if o is not None else "0 0 0").split()]
    return wp.transform(wp.vec3(*xyz), wp.quat_rpy(*rpy))


def fixed_frames() -> dict[str, tuple[str, wp.transform]]:
    """Fixed sensor frames: ``frame -> (parent link, parent_T_frame)``, resolved to a movable link."""
    root = ET.parse(URDF).getroot()
    fixed = {j.find("child").get("link"): (j.find("parent").get("link"), _origin(j)) for j in root.findall("joint") if j.get("type") == "fixed"}
    resolved = {}
    for child in fixed:
        parent, xf = fixed[child]
        while parent in fixed:
            grand, pxf = fixed[parent]
            xf = wp.transform_multiply(pxf, xf)
            parent = grand
        resolved[child] = (parent, xf)
    return resolved


def camera_calibration(name: str) -> dict:
    return json.loads((CONFIG / f"{name}_calibration.yaml").read_text())


def os1_profile() -> dict:
    return json.loads((CONFIG / "os1_rev8_profile.json").read_text())


@dataclass
class RoverHandles:
    """Indices into the finalized model."""

    body: dict[str, int] = field(default_factory=dict)
    joint_dof: dict[str, int] = field(default_factory=dict)
    """Index into ``joint_qd`` / ``Control.joint_target_qd``."""
    joint_coord: dict[str, int] = field(default_factory=dict)
    """Index into ``joint_q`` / ``Control.joint_target_q`` (offset by the floating base quaternion)."""
    joint: dict[str, int] = field(default_factory=dict)
    base: int = -1
    wheel_radius: dict[str, float] = field(default_factory=dict)
    frames: dict[str, tuple[int, wp.transform]] = field(default_factory=dict)
    body_ids: list[int] = field(default_factory=list)


def add_promise(
    builder: newton.ModelBuilder, base_xform: wp.transform, wheel_soil_friction: float, *, visuals: bool = True
) -> RoverHandles:
    """Add the rover with a floating base, drives, and wheel-soil friction."""
    # Resolve package:// URIs to this checkout so a sourced ROS install is never picked instead.
    xml = URDF.read_text().replace("package://promise_description/", f"{DESCRIPTION}/")
    if not visuals:
        # Headless training only needs inertias, joints and collision primitives.
        root = ET.fromstring(xml)
        for link in root.findall("link"):
            for visual in link.findall("visual"):
                link.remove(visual)
        xml = ET.tostring(root, encoding="unicode")
    body_start, joint_start = builder.body_count, builder.joint_count
    builder.add_urdf(
        xml,
        xform=base_xform,
        floating=True,
        enable_self_collisions=False,
        collapse_fixed_joints=True,
        joint_damping_mode="passive",
    )

    h = RoverHandles()
    for b in range(body_start, builder.body_count):
        h.body[builder.body_label[b].split("/")[-1]] = b
    h.body_ids = list(range(body_start, builder.body_count))
    h.base = h.body["base_link"]
    for j in range(joint_start, builder.joint_count):
        name = builder.joint_label[j].split("/")[-1]
        h.joint[name] = j
        h.joint_dof[name] = builder.joint_qd_start[j]
        h.joint_coord[name] = builder.joint_q_start[j]

    for frame, (parent, xf) in fixed_frames().items():
        if parent in h.body:
            h.frames[frame] = (h.body[parent], xf)

    def drive(joint: str, mode, ke: float, kd: float, effort: float):
        dof = h.joint_dof[joint]
        builder.joint_target_mode[dof] = int(mode)
        builder.joint_target_ke[dof] = ke
        builder.joint_target_kd[dof] = kd
        builder.joint_effort_limit[dof] = effort

    for wheel in WHEEL_ORDER:
        drive(f"{wheel}_wheel_joint", newton.JointTargetMode.VELOCITY, 0.0, WHEEL_KV, WHEEL_EFFORT)
    for corner in STEER_ORDER:
        drive(f"{corner}_steer_joint", newton.JointTargetMode.POSITION, SERVO_KP, SERVO_KD, SERVO_EFFORT)
    for joint in ("mast_yaw_joint", "head_pitch_joint"):
        drive(joint, newton.JointTargetMode.POSITION, SERVO_KP, SERVO_KD, SERVO_EFFORT)
    for joint in ("rocker_left_joint", "rocker_right_joint", "bogie_left_joint", "bogie_right_joint"):
        builder.joint_target_mode[h.joint_dof[joint]] = int(newton.JointTargetMode.NONE)

    # Wheel-soil friction applies to every shape that touches regolith.
    for b in h.body_ids:
        for s in builder.body_shapes[b]:
            if builder.shape_flags[s] & newton.ShapeFlags.COLLIDE_PARTICLES:
                builder.shape_material_mu[s] = wheel_soil_friction
            if builder.shape_type[s] == newton.GeoType.CYLINDER and builder.body_label[b].endswith("_wheel"):
                h.wheel_radius[builder.body_label[b].split("/")[-1]] = float(builder.shape_scale[s][0])
    return h


def initial_base_height(surface_z: float, clearance: float = 0.005) -> float:
    return surface_z + NOMINAL_BASE_HEIGHT + clearance


def yaw_of(q) -> float:
    x, y, z, w = q
    return math.atan2(2.0 * (w * z + x * y), 1.0 - 2.0 * (y * y + z * z))


def pitch_of(q) -> float:
    """Pitch about +Y [rad]; positive is nose down (ROS FLU)."""
    x, y, z, w = q
    return math.asin(max(-1.0, min(1.0, 2.0 * (w * y - z * x))))


def frame_world(body_q: np.ndarray, frame: tuple[int, wp.transform]) -> np.ndarray:
    """World pose ``[px, py, pz, qx, qy, qz, qw]`` of a fixed frame from host ``body_q``."""
    b, xf = frame
    X = wp.transform(wp.vec3(*body_q[b, :3]), wp.quat(*body_q[b, 3:]))
    W = wp.transform_multiply(X, xf)
    return np.array([*W.p, *W.q], dtype=np.float32)
