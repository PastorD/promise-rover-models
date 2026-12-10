"""Real-time factor of the PROMISE regolith drive versus regolith particle count.

Each configuration builds the same scene as ``drive.py`` in a fresh process and
drives the rover. It times each phase with device synchronization: MuJoCo
rigid substeps, implicit MPM, the rest of the coupling, collision and host
monitoring. Particle count is varied two ways:

* ``length``: a longer bed at the drive voxel size (same resolution, more soil)
* ``voxel``:  a finer voxel on the shortest bed (same soil, more resolution)
* ``iterations``: the 4 m bed with different rheology iteration caps

Run:  uv run benchmark.py                 # full sweep -> output/benchmark.json
      uv run benchmark.py --quick         # three configurations
"""

from __future__ import annotations

import argparse
import json
import logging
import subprocess
import sys
import tempfile
import time
import warnings
from pathlib import Path

HERE = Path(__file__).resolve().parent

LENGTH_SWEEP = [  # (distance m, voxel m, bed depth m, MPM iteration cap)
    (0.0, 0.04, 0.15, 60),
    (0.0, 0.04, 0.30, 60),
    (2.0, 0.04, 0.30, 60),
    (4.0, 0.04, 0.30, 60),
    (6.0, 0.04, 0.30, 60),
]
VOXEL_SWEEP = [
    (0.0, 0.06, 0.30, 60),
    (0.0, 0.05, 0.30, 60),
    (0.0, 0.035, 0.30, 60),
    (0.0, 0.03, 0.30, 60),
]
ITERATION_SWEEP = [  # the 4 m drive bed with different rheology iteration caps
    (4.0, 0.04, 0.30, 20),
    (4.0, 0.04, 0.30, 40),
    (4.0, 0.04, 0.30, 120),
]


def worker(distance: float, voxel: float, depth: float, iters: int, warmup: int, frames: int, sensors: bool) -> dict:
    import numpy as np  # noqa: PLC0415
    import warp as wp  # noqa: PLC0415

    import newton.viewer  # noqa: PLC0415
    from drive import Example  # noqa: PLC0415

    warnings.filterwarnings("ignore")
    wp.config.quiet = True
    argv = ["--distance", str(distance), "--voxel", str(voxel), "--bed-depth", str(depth)]
    argv += ["--settle", "0.3", "--ramp", "0.3", "--mpm-iterations", str(iters)]
    if not sensors:
        argv.append("--no-sensors")
    args = Example.create_parser().parse_args(argv)
    viewer = newton.viewer.ViewerNull(num_frames=1_000_000)

    t0 = time.perf_counter()
    ex = Example(viewer, args)
    wp.synchronize()
    build_s = time.perf_counter() - t0
    device = wp.get_device()

    for _ in range(warmup):
        ex.step()
    wp.synchronize()

    # 1) Uninstrumented frame time: the honest real-time factor.
    t0 = time.perf_counter()
    for _ in range(frames):
        ex.step()
    wp.synchronize()
    frame_s = (time.perf_counter() - t0) / frames

    # 2) Phase breakdown: wrap the sub-solvers and collision with synchronized timers.
    phases = {"rigid_mujoco": 0.0, "mpm": 0.0, "collision": 0.0}

    def timed(name, fn):
        def wrapper(*a, **k):
            wp.synchronize()
            t = time.perf_counter()
            out = fn(*a, **k)
            wp.synchronize()
            phases[name] += time.perf_counter() - t
            return out

        return wrapper

    rigid, mpm = ex.solver.solver("rigid"), ex.solver.solver("mpm")
    rigid.step = timed("rigid_mujoco", rigid.step)
    mpm.step = timed("mpm", mpm.step)
    ex.collision.collide = timed("collision", ex.collision.collide)
    timed_steps = 0.0
    breakdown_frames = max(10, frames // 2)
    for _ in range(breakdown_frames):
        wp.synchronize()
        t = time.perf_counter()
        ex.apply_control()
        ex.simulate()
        wp.synchronize()
        timed_steps += time.perf_counter() - t
    breakdown = {k: v / breakdown_frames for k, v in phases.items()}
    breakdown["coupling_other"] = timed_steps / breakdown_frames - sum(breakdown.values())
    t = time.perf_counter()
    for _ in range(breakdown_frames):
        ex.monitor()
    breakdown["host_monitor"] = (time.perf_counter() - t) / breakdown_frames

    # 3) Rheology iterations per MPM step (verbose logging adds syncs, so measured last).
    iterations = []

    class Grab(logging.Handler):
        def emit(self, record):
            msg = record.getMessage()
            if "terminated after" in msg:
                iterations.append(int(msg.split("terminated after ")[1].split()[0]))

    log = logging.getLogger("newton._src.solvers.implicit_mpm.solve_rheology")
    log.addHandler(Grab())
    log.setLevel(logging.INFO)
    mpm.verbose = True
    for _ in range(10):
        ex.apply_control()
        ex.simulate()
    mpm.verbose = False

    result = {
        "distance_m": distance,
        "voxel_m": voxel,
        "bed_depth_m": depth,
        "bed_m": [round(h - l, 3) for l, h in zip(ex.bed["lo"], ex.bed["hi"])],
        "particles": int(ex.model.particle_count),
        "frame_dt_s": ex.frame_dt,
        "frame_wall_s": frame_s,
        "real_time_factor": ex.frame_dt / frame_s,
        "breakdown_s": breakdown,
        "mpm_iterations": iters,
        "rheology_iterations": {
            "mean": float(np.mean(iterations)) if iterations else None,
            "max": int(max(iterations)) if iterations else None,
            "limit": args.mpm_iterations,
        },
        "build_s": build_s,
        "gpu_mem_peak_GB": wp.get_mempool_used_mem_high(device) / 1e9,
        "traveled_m": ex.log[-1]["traveled_m"] if ex.log else 0.0,
    }

    if sensors:
        out = Path(tempfile.gettempdir()) / "promise_benchmark_sensors"
        n = 5
        wp.synchronize()
        t = time.perf_counter()
        for _ in range(n):
            ex.sensors.update(ex.state)
            ex.sensors.images()
            ex.sensors.lidar_ranges()
        wp.synchronize()
        render = (time.perf_counter() - t) / n
        t = time.perf_counter()
        for i in range(n):
            ex.sensors.save(out, i, ex.sim_time)
        save = (time.perf_counter() - t) / n
        result["sensor_update_s"] = {"render_4_cameras_and_lidar": render, "write_png_npz": save}
    return result


def run_config(cfg, warmup: int, frames: int, sensors: bool) -> dict:
    distance, voxel, depth, iters = cfg
    cmd = [sys.executable, __file__, "--worker", str(distance), str(voxel), str(depth), str(iters)]
    cmd += ["--warmup", str(warmup), "--frames", str(frames)] + (["--sensors"] if sensors else [])
    proc = subprocess.run(cmd, cwd=HERE, capture_output=True, text=True)
    line = next((ln for ln in reversed(proc.stdout.splitlines()) if ln.startswith("RESULT ")), None)
    if line is None:
        tail = (proc.stderr or proc.stdout).strip().splitlines()[-3:]
        return {"distance_m": distance, "voxel_m": voxel, "bed_depth_m": depth, "mpm_iterations": iters, "error": " | ".join(tail)}
    return json.loads(line[len("RESULT ") :])


def fit(rows: list[dict]) -> dict:
    """Least-squares fit of wall time per frame: t = a + b * N."""
    import numpy as np  # noqa: PLC0415

    n = np.array([r["particles"] for r in rows], dtype=float)
    t = np.array([r["frame_wall_s"] for r in rows])
    b, a = np.polyfit(n, t, 1)
    pred = a + b * n
    r2 = 1.0 - np.sum((t - pred) ** 2) / np.sum((t - t.mean()) ** 2)
    return {"intercept_ms": 1e3 * a, "ms_per_100k_particles": 1e8 * b, "r2": float(r2)}


def main():
    parser = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    parser.add_argument("--worker", nargs=4, type=float, metavar=("DISTANCE", "VOXEL", "DEPTH", "ITERS"), help=argparse.SUPPRESS)
    parser.add_argument("--warmup", type=int, default=60, help="Frames before timing (settling, kernel loads).")
    parser.add_argument("--frames", type=int, default=60, help="Timed frames per configuration.")
    parser.add_argument("--sensors", action="store_true", help="Also time camera/lidar rendering and file output.")
    parser.add_argument("--quick", action="store_true", help="Only three configurations.")
    parser.add_argument("--output", type=Path, default=HERE / "output" / "benchmark.json")
    args = parser.parse_args()

    if args.worker:
        distance, voxel, depth, iters = args.worker
        print("RESULT " + json.dumps(worker(distance, voxel, depth, int(iters), args.warmup, args.frames, args.sensors)), flush=True)
        return

    sweeps = {"length": LENGTH_SWEEP, "voxel": VOXEL_SWEEP, "iterations": ITERATION_SWEEP}
    if args.quick:
        sweeps = {"length": [LENGTH_SWEEP[1], LENGTH_SWEEP[3]], "voxel": [VOXEL_SWEEP[0]]}
    results = {}
    for name, configs in sweeps.items():
        results[name] = []
        for cfg in configs:
            r = run_config(cfg, args.warmup, args.frames, args.sensors or (name == "length" and cfg[0] == 4.0))
            results[name].append(r)
            if "error" in r:
                print(f"[{name}] {cfg}: FAILED {r['error']}", flush=True)
                continue
            b = r["breakdown_s"]
            print(
                f"[{name}] N={r['particles']:>9,}  voxel={r['voxel_m']:.3f}  frame={1e3 * r['frame_wall_s']:6.1f} ms  "
                f"RTF={r['real_time_factor']:.4f}  rigid={1e3 * b['rigid_mujoco']:.1f}  mpm={1e3 * b['mpm']:.1f}  "
                f"other={1e3 * (b['coupling_other'] + b['collision'] + b['host_monitor']):.1f} ms  "
                f"iters={r['rheology_iterations']['mean']}  mem={r['gpu_mem_peak_GB']:.2f} GB",
                flush=True,
            )
    ok = [r for r in results["length"] if "error" not in r]
    if len(ok) >= 2:
        results["length_fit"] = fit(ok)
        print("length-sweep fit:", results["length_fit"])
    args.output.parent.mkdir(parents=True, exist_ok=True)
    args.output.write_text(json.dumps(results, indent=2))
    print(f"wrote {args.output}")


if __name__ == "__main__":
    main()
