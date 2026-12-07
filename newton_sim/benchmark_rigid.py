"""Real-time factor of the PROMISE drive on rigid ground, without regolith particles.

Uses the same rover model, drives, wheel-ground friction (0.6), 10 ms frame and
MuJoCo substeps as ``drive.py``. The soil bed is removed and the wheels rest
on a rigid plane. The rover drives forward while each frame is timed for
several solver setups:

* ``gpu``:        MuJoCo Warp, one Python call per substep (as in ``drive.py``)
* ``gpu-graph``:  MuJoCo Warp with each frame captured once in a CUDA graph
* ``cpu``:        MuJoCo's C implementation (no GPU for the physics)

Run:  uv run benchmark_rigid.py              -> output/benchmark_rigid.json
"""

from __future__ import annotations

import argparse
import json
import subprocess
import sys
import tempfile
import time
import warnings
from pathlib import Path

HERE = Path(__file__).resolve().parent
MODES = ("gpu", "gpu-graph", "cpu")


def worker(mode: str, substeps: int, warmup: int, frames: int, sensors: bool) -> dict:
    import numpy as np  # noqa: PLC0415
    import warp as wp  # noqa: PLC0415

    import newton  # noqa: PLC0415
    from newton.solvers import SolverMuJoCo  # noqa: PLC0415
    from regolith import LunarRegolith  # noqa: PLC0415
    from rover import STEER_ORDER, WHEEL_ORDER, add_promise, initial_base_height, wheel_commands  # noqa: PLC0415

    warnings.filterwarnings("ignore")
    wp.config.quiet = True
    soil = LunarRegolith()

    builder = newton.ModelBuilder(up_axis=newton.Axis.Z, gravity=(0.0, 0.0, -soil.gravity))
    start = wp.transform(wp.vec3(0.0, 0.0, initial_base_height(0.0)), wp.quat_identity())
    rover = add_promise(builder, start, soil.wheel_soil_friction)
    builder.add_ground_plane(cfg=newton.ModelBuilder.ShapeConfig(mu=soil.wheel_soil_friction))
    model = builder.finalize()

    cpu = mode == "cpu"
    # The CPU backend runs MuJoCo's own collision detection; the GPU modes use Newton contacts like drive.py.
    solver = SolverMuJoCo(model, use_mujoco_cpu=cpu, use_mujoco_contacts=cpu, njmax=400, nconmax=200)
    collision = None if cpu else newton.CollisionPipeline(model)
    contacts = None if cpu else collision.contacts()
    state_0, state_1 = model.state(), model.state()
    newton.eval_fk(model, model.joint_q, model.joint_qd, state_0)
    control = model.control()

    frame_dt = 0.01
    sub_dt = frame_dt / substeps
    speeds, steers = wheel_commands(0.10, 0.0)
    qd_target = control.joint_target_qd.numpy()
    q_target = control.joint_target_q.numpy()
    for w, s in zip(WHEEL_ORDER, speeds):
        qd_target[rover.joint_dof[f"{w}_wheel_joint"]] = s
    for c, a in zip(STEER_ORDER, steers):
        q_target[rover.joint_coord[f"{c}_steer_joint"]] = a
    control.joint_target_qd.assign(qd_target)
    control.joint_target_q.assign(q_target)

    def simulate():
        nonlocal state_0, state_1
        for i in range(substeps):
            if collision is not None and i == 0:
                collision.collide(state_0, contacts)
            state_0.clear_forces()
            solver.step(state_0, state_1, control, contacts, sub_dt)
            state_0, state_1 = state_1, state_0
        if substeps % 2:
            # Keep the result in state_0's buffer so a captured graph replays from the right input.
            wp.copy(state_1.body_q, state_0.body_q)
            wp.copy(state_1.body_qd, state_0.body_qd)
            wp.copy(state_1.joint_q, state_0.joint_q)
            wp.copy(state_1.joint_qd, state_0.joint_qd)
            state_0, state_1 = state_1, state_0

    graph = None
    if mode == "gpu-graph":
        simulate()  # warm-up outside the capture
        with wp.ScopedCapture() as capture:
            simulate()
        graph = capture.graph

    def frame():
        if graph is not None:
            wp.capture_launch(graph)
        else:
            simulate()

    for _ in range(warmup):
        frame()
    wp.synchronize()
    x0 = float(state_0.body_q.numpy()[rover.base, 0])
    t0 = time.perf_counter()
    for _ in range(frames):
        frame()
    wp.synchronize()
    frame_s = (time.perf_counter() - t0) / frames
    q = state_0.body_q.numpy()
    x1 = float(q[rover.base, 0])

    # drive.py also reads the state back to the host every frame to monitor the run.
    t0 = time.perf_counter()
    for _ in range(frames):
        frame()
        state_0.body_q.numpy()
        state_0.joint_q.numpy()
    wp.synchronize()
    frame_monitor_s = (time.perf_counter() - t0) / frames

    radius = np.array([rover.wheel_radius[f"{w}_wheel"] for w in WHEEL_ORDER])
    wheel_z = q[[rover.body[f"{w}_wheel"] for w in WHEEL_ORDER], 2] - radius
    result = {
        "mode": mode,
        "substeps": substeps,
        "frame_dt_s": frame_dt,
        "frame_wall_s": frame_s,
        "real_time_factor": frame_dt / frame_s,
        "frame_wall_with_host_monitor_s": frame_monitor_s,
        "real_time_factor_with_host_monitor": frame_dt / frame_monitor_s,
        "measured_speed_m_s": (x1 - x0) / (frames * frame_dt),
        "wheel_bottom_z_m": [round(float(z), 4) for z in wheel_z],
        "bodies": model.body_count,
        "shapes": model.shape_count,
    }

    if sensors and not cpu:
        from sensors import PromiseSensors  # noqa: PLC0415

        sens = PromiseSensors(model, rover)
        sens.update(state_0)
        wp.synchronize()
        n = 10
        t0 = time.perf_counter()
        for _ in range(n):
            sens.update(state_0)
            sens.images()
            sens.lidar_ranges()
        wp.synchronize()
        render = (time.perf_counter() - t0) / n
        out = Path(tempfile.gettempdir()) / "promise_benchmark_rigid_sensors"
        t0 = time.perf_counter()
        for i in range(n):
            sens.save(out, i, 0.0)
        save = (time.perf_counter() - t0) / n
        result["sensor_update_s"] = {"render_4_cameras_and_lidar": render, "write_png_npz": save}
    return result


def main():
    parser = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    parser.add_argument("--worker", choices=MODES, help=argparse.SUPPRESS)
    parser.add_argument("--substeps", type=int, nargs="+", default=[4, 1], help="MuJoCo substeps per 10 ms frame.")
    parser.add_argument("--warmup", type=int, default=100)
    parser.add_argument("--frames", type=int, default=300)
    parser.add_argument("--sensors", action="store_true", help=argparse.SUPPRESS)
    parser.add_argument("--output", type=Path, default=HERE / "output" / "benchmark_rigid.json")
    args = parser.parse_args()

    if args.worker:
        r = worker(args.worker, args.substeps[0], args.warmup, args.frames, args.sensors)
        print("RESULT " + json.dumps(r), flush=True)
        return

    results = []
    for substeps in args.substeps:
        for mode in MODES:
            cmd = [sys.executable, __file__, "--worker", mode, "--substeps", str(substeps)]
            cmd += ["--warmup", str(args.warmup), "--frames", str(args.frames)]
            if mode == "gpu" and substeps == 4:
                cmd.append("--sensors")
            proc = subprocess.run(cmd, cwd=HERE, capture_output=True, text=True)
            line = next((ln for ln in reversed(proc.stdout.splitlines()) if ln.startswith("RESULT ")), None)
            if line is None:
                tail = " | ".join((proc.stderr or proc.stdout).strip().splitlines()[-3:])
                results.append({"mode": mode, "substeps": substeps, "error": tail})
                print(f"{mode:10s} substeps={substeps}: FAILED {tail}", flush=True)
                continue
            r = json.loads(line[len("RESULT ") :])
            results.append(r)
            print(
                f"{mode:10s} substeps={substeps}: frame={1e3 * r['frame_wall_s']:6.2f} ms  RTF={r['real_time_factor']:6.2f}  "
                f"(with host readback {r['real_time_factor_with_host_monitor']:5.2f})  speed={r['measured_speed_m_s']:.3f} m/s",
                flush=True,
            )
    args.output.parent.mkdir(parents=True, exist_ok=True)
    args.output.write_text(json.dumps(results, indent=2))
    print(f"wrote {args.output}")


if __name__ == "__main__":
    main()
