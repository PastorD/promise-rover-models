"""Static sinkage tests of the lunar regolith MPM parameters.

Each test lowers a rigid indenter onto a regolith bed. A prismatic joint
leaves it free to move only vertically. It is coupled to MPM the same way
the rover is in ``drive.py``. The equilibrium sinkage is measured relative
to the rest height of a near-weightless copy of the same indenter, which
removes the sub-voxel offset of the MPM contact surface. Results are
compared with these references:

* Plate (Apollo bootprint): a 33 x 12.5 cm sole at about 7 kPa sank 0.7 cm
  in intercrater areas (Carrier et al. 1991, Lunar Sourcebook, Table 9.8
  and Fig. 9.37). The Bekker plate relation p = (kc/b + kphi) z^n, with
  kc = 1.4 kN/m^2, kphi = 820 kN/m^3 and n = 1 (Sourcebook Table 9.14),
  predicts 0.84 cm.
* Wheel: Bekker's rigid-wheel sinkage, z = (3W / ((3-n)(kc + b kphi) sqrt(D)))^(2/(2n+1)),
  for a PROMISE wheel carrying one sixth of the rover weight. Cross-check:
  the Apollo 15 LRV averaged about 1.25 cm of sinkage at 2.3 % slip
  (Costes et al. 1972, NASA TR R-401, p. 53).

Run:   uv run validate_regolith.py                 # both tests at the drive voxel size
       uv run validate_regolith.py --calibrate     # refit the preconsolidation pressure
"""

from __future__ import annotations

import argparse
import json
import math
import warnings
from pathlib import Path

import numpy as np
import warp as wp

import newton
from newton.solvers import SolverImplicitMPM
from regolith import (
    DEFAULT_VOXEL,
    LunarRegolith,
    add_regolith_particles,
    finalize_with_regolith,
    make_coupled_solver,
    make_mpm_config,
)

BEKKER = {"kc": 1.4e3, "kphi": 820.0e3, "n": 1.0}
PROMISE_MASS = 900.55
"""Estimated rover mass [kg] (README)."""
WHEEL = {"radius": 0.2634, "width": 0.34}
PLATE = {"size": (0.33, 0.125), "pressure": 7.0e3}


def bekker_plate_sinkage(pressure: float, width: float) -> float:
    return (pressure / (BEKKER["kc"] / width + BEKKER["kphi"])) ** (1.0 / BEKKER["n"])


def bekker_wheel_sinkage(load: float, width: float, diameter: float) -> float:
    n = BEKKER["n"]
    k = BEKKER["kc"] + width * BEKKER["kphi"]
    return (3.0 * load / ((3.0 - n) * k * math.sqrt(diameter))) ** (2.0 / (2.0 * n + 1.0))


def rest_height(kind: str, load: float, soil: LunarRegolith, voxel: float, seconds: float, bed_depth: float = 0.30) -> float:
    """Equilibrium height of the indenter's lowest point above the floor [m]."""
    builder = newton.ModelBuilder(up_axis=newton.Axis.Z, gravity=(0.0, 0.0, -soil.gravity))
    SolverImplicitMPM.register_custom_attributes(builder)
    cfg = newton.ModelBuilder.ShapeConfig(density=0.0, mu=soil.wheel_soil_friction)

    if kind == "wheel":
        r, half_width = WHEEL["radius"], 0.5 * WHEEL["width"]
        bottom = r
        inertia = np.diag([0.5 * r * r] * 3)
    else:
        (px, py), hz = PLATE["size"], 0.03
        bottom = hz
        inertia = np.diag([py**2 + (2 * hz) ** 2, px**2 + (2 * hz) ** 2, px**2 + py**2]) / 12.0
    z0 = bed_depth + bottom + 0.002
    start = wp.transform(wp.vec3(0.0, 0.0, z0), wp.quat_identity())
    body = builder.add_link(xform=start, label=kind)
    if kind == "wheel":
        axis_y = wp.quat_from_axis_angle(wp.vec3(1.0, 0.0, 0.0), 0.5 * math.pi)
        builder.add_shape_cylinder(body, xform=wp.transform(wp.vec3(), axis_y), radius=r, half_height=half_width, cfg=cfg)
    else:
        builder.add_shape_box(body, hx=0.5 * px, hy=0.5 * py, hz=hz, cfg=cfg)
    joint = builder.add_joint_prismatic(parent=-1, child=body, axis=(0.0, 0.0, 1.0), parent_xform=start)
    builder.add_articulation([joint])
    mass = load / soil.gravity
    builder.body_mass[body] = mass
    builder.body_inv_mass[body] = 1.0 / mass
    builder.body_inertia[body] = wp.mat33(mass * inertia)
    builder.body_inv_inertia[body] = wp.mat33(np.linalg.inv(mass * inertia))
    builder.add_ground_plane()
    rigid_model = builder.finalize()

    half = np.array([0.8, 0.6, 0.0])
    add_regolith_particles(builder, soil, -half, half + np.array([0.0, 0.0, bed_depth]), voxel)
    model = finalize_with_regolith(builder)

    solver, mpm_state = make_coupled_solver(model, [body], make_mpm_config(voxel))
    state = model.state()
    newton.eval_fk(model, model.joint_q, model.joint_qd, state)
    soil.initialize_state(model, mpm_state)
    # Rigid contacts from the particle-free model (same shape indices); MPM handles soil contact.
    pipeline = newton.CollisionPipeline(rigid_model, soft_contact_max=0)
    contacts = pipeline.contacts()
    control = model.control()

    dt = 0.01
    steps = int(seconds / dt)
    heights = []
    for i in range(steps):
        state.clear_forces()
        pipeline.collide(state, contacts)
        solver.step(state, state, control, contacts, dt)
        if i >= steps - int(1.0 / dt):
            heights.append(float(state.body_q.numpy()[body, 2]) - bottom)
    return float(np.mean(heights))


def sinkage(kind: str, load: float, soil: LunarRegolith, voxel: float, seconds: float) -> float:
    reference = rest_height(kind, 0.02 * load, soil, voxel, seconds)
    loaded = rest_height(kind, load, soil, voxel, seconds)
    return reference - loaded


def run_tests(soil: LunarRegolith, voxel: float, seconds: float) -> dict:
    wheel_load = PROMISE_MASS * soil.gravity / 6.0
    (px, py) = PLATE["size"]
    plate_load = PLATE["pressure"] * px * py
    wheel = sinkage("wheel", wheel_load, soil, voxel, seconds)
    plate = sinkage("plate", plate_load, soil, voxel, seconds)
    return {
        "voxel_m": voxel,
        "preconsolidation_ref_Pa": soil.preconsolidation_ref,
        "wheel": {
            "load_N": round(wheel_load, 1),
            "radius_m": WHEEL["radius"],
            "width_m": WHEEL["width"],
            "mpm_sinkage_cm": round(100.0 * wheel, 2),
            "bekker_sinkage_cm": round(100.0 * bekker_wheel_sinkage(wheel_load, WHEEL["width"], 2 * WHEEL["radius"]), 2),
            "apollo15_lrv_mean_sinkage_cm": 1.25,
        },
        "plate": {
            "size_m": [px, py],
            "pressure_Pa": PLATE["pressure"],
            "mpm_sinkage_cm": round(100.0 * plate, 2),
            "bekker_sinkage_cm": round(100.0 * bekker_plate_sinkage(PLATE["pressure"], py), 2),
            "apollo_bootprint_cm": 0.7,
        },
    }


def calibrate(voxel: float, seconds: float, lo: float, hi: float, iterations: int) -> float:
    """Bisect the preconsolidation pressure so the wheel sinkage matches Bekker's prediction."""
    soil = LunarRegolith()
    load = PROMISE_MASS * soil.gravity / 6.0
    target = bekker_wheel_sinkage(load, WHEEL["width"], 2 * WHEEL["radius"])
    for _ in range(iterations):
        mid = math.sqrt(lo * hi)
        z = sinkage("wheel", load, LunarRegolith(preconsolidation_ref=mid), voxel, seconds)
        print(f"p_c_ref = {mid:8.0f} Pa -> wheel sinkage {100 * z:.2f} cm (target {100 * target:.2f} cm)", flush=True)
        lo, hi = (mid, hi) if z > target else (lo, mid)
    return math.sqrt(lo * hi)


def main():
    parser = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    parser.add_argument("--voxel", type=float, default=DEFAULT_VOXEL, help="MPM voxel size [m]; match drive.py.")
    parser.add_argument("--seconds", type=float, default=4.0, help="Settling time per drop [s].")
    parser.add_argument("--preconsolidation", type=float, default=None, help="Override p_c at 7.5 cm depth [Pa].")
    parser.add_argument("--calibrate", action="store_true", help="Fit p_c to the Bekker wheel sinkage first.")
    parser.add_argument("--output", type=Path, default=Path(__file__).parent / "output" / "regolith_validation.json")
    args = parser.parse_args()
    warnings.filterwarnings("ignore", module="resolve_robotics_uri_py")

    pc = args.preconsolidation
    if args.calibrate:
        pc = calibrate(args.voxel, args.seconds, 5.0e2, 8.0e4, 7)
        print(f"calibrated p_c_ref = {pc:.0f} Pa")
    soil = LunarRegolith() if pc is None else LunarRegolith(preconsolidation_ref=pc)
    result = run_tests(soil, args.voxel, args.seconds)
    result["regolith"] = soil.summary(0.30)
    args.output.parent.mkdir(parents=True, exist_ok=True)
    args.output.write_text(json.dumps(result, indent=2))
    print(json.dumps({k: v for k, v in result.items() if k != "regolith"}, indent=2))


if __name__ == "__main__":
    main()
