"""How many PROMISE simulations fit on this machine at once, and what each one's real-time factor becomes.

Two ways to run simulations in parallel are measured:

* ``processes``: K independent Python processes share the GPU. Every process
  builds its scene, waits at a barrier, then steps over the same wall-clock
  window. This is the only option for regolith.
* ``worlds``: one process holds K rover worlds in one batched model
  (``ModelBuilder.replicate``). One CUDA-graph replay steps all of them, and
  one ray-trace call renders every world's sensors. Rigid ground only.

Scenes: ``rigid``; ``regolith`` (the 1.09 M-particle ``drive.py`` bed);
``regolith@VOXEL``, the same bed at another voxel size. Larger voxels give
fewer particles, which shows how GPU sharing scales when MPM dominates. The
soil is calibrated only at 4 cm, so treat smaller beds as performance proxies.

Total GPU memory comes from ``nvidia-smi``, sampled during the run. It
includes each process's CUDA context, which Warp's pool statistics omit.

Sensors use the default set (4 cameras + OS1 lidar) or ``--sensors``, rendered at
10 Hz and read back to host memory, never written to disk.

Run:  uv run benchmark_parallel.py                  -> output/benchmark_parallel.json
"""

from __future__ import annotations

import argparse
import json
import subprocess
import sys
import tempfile
import time
from pathlib import Path

HERE = Path(__file__).resolve().parent
READY_DIR = Path(tempfile.gettempdir()) / "promise_parallel_ready"


def worker(scene_name: str, set_name: str, worlds: int, duration: float, ready_dir: Path, index: int) -> dict:
    import warp as wp  # noqa: PLC0415

    wp.config.quiet = True
    from bench_scenes import SENSOR_SETS, RegolithScene, RigidScene, make_sensors, run_window  # noqa: PLC0415

    t0 = time.perf_counter()
    if scene_name.startswith("regolith"):
        voxel = float(scene_name.split("@")[1]) if "@" in scene_name else 0.04
        scene = RegolithScene(voxel=voxel)
    else:
        scene = RigidScene(worlds=worlds)
    sensors = make_sensors(scene, SENSOR_SETS[set_name])
    for _ in range(30 if scene_name.startswith("regolith") else 100):
        scene.step()
    if sensors is not None:
        sensors.update(scene.state)
    wp.synchronize()
    build_s = time.perf_counter() - t0

    # Barrier: report ready, then wait for the coordinator to publish a common start time.
    (ready_dir / f"ready_{index}").touch()
    start_file = ready_dir / "start_at"
    while not start_file.exists():
        time.sleep(0.05)
    start_at = float(start_file.read_text())
    r = run_window(scene, sensors, start_at, duration)
    r.update(scene=scene_name, sensors=set_name, worlds=worlds, build_s=build_s, particles=int(scene.model.particle_count))
    return r


class GpuMemorySampler:
    """Polls ``nvidia-smi`` for device memory in use; keeps the peak."""

    def __init__(self, period: float = 0.5):
        import threading  # noqa: PLC0415

        self.period = period
        self.peak_mib = 0
        self.total_mib = 0
        self._stop = threading.Event()
        self._thread = threading.Thread(target=self._run, daemon=True)

    def _run(self):
        while not self._stop.is_set():
            try:
                out = subprocess.run(
                    ["nvidia-smi", "--query-gpu=memory.used,memory.total", "--format=csv,noheader,nounits"],
                    capture_output=True,
                    text=True,
                    timeout=5,
                ).stdout
                used, total = (int(v) for v in out.strip().splitlines()[0].split(","))
                self.peak_mib = max(self.peak_mib, used)
                self.total_mib = total
            except (OSError, ValueError, subprocess.SubprocessError):
                pass
            self._stop.wait(self.period)

    def __enter__(self):
        self._thread.start()
        return self

    def __exit__(self, *exc):
        self._stop.set()
        self._thread.join(timeout=5)


def launch(scene: str, sensors: str, processes: int, worlds: int, duration: float, build_timeout: float) -> dict:
    """Start ``processes`` workers that all begin stepping at the same wall-clock instant."""
    ready_dir = READY_DIR
    ready_dir.mkdir(exist_ok=True)
    for f in ready_dir.glob("*"):
        f.unlink()
    start_file = ready_dir / "start_at"
    sampler = GpuMemorySampler().__enter__()
    procs = []
    for i in range(processes):
        cmd = [sys.executable, __file__, "--worker", scene, sensors, str(worlds), str(duration), str(i)]
        procs.append(subprocess.Popen(cmd, cwd=HERE, stdout=subprocess.PIPE, stderr=subprocess.PIPE, text=True))
    deadline = time.time() + build_timeout
    while len(list(ready_dir.glob("ready_*"))) < processes and time.time() < deadline:
        if any(p.poll() is not None for p in procs):
            break
        time.sleep(0.2)
    # Atomic publish so no worker reads a partially written file.
    tmp = ready_dir / "start_at.tmp"
    tmp.write_text(repr(time.time() + 1.0))
    tmp.replace(start_file)

    results, errors = [], []
    for p in procs:
        out, err = p.communicate(timeout=build_timeout + duration + 120)
        line = next((ln for ln in reversed(out.splitlines()) if ln.startswith("RESULT ")), None)
        if line is None:
            errors.append(" | ".join((err or out).strip().splitlines()[-2:]))
        else:
            results.append(json.loads(line[len("RESULT ") :]))
    sampler.__exit__()
    summary = {
        "scene": scene,
        "sensors": sensors,
        "processes": processes,
        "worlds_per_process": worlds,
        "gpu_mem_used_peak_GB": sampler.peak_mib / 1024,
        "gpu_mem_total_GB": sampler.total_mib / 1024,
    }
    if errors or len(results) < processes:
        summary["error"] = errors[0] if errors else "worker did not report"
        summary["completed"] = len(results)
        return summary
    rtf = [r["real_time_factor"] for r in results]
    summary.update(
        rovers=processes * worlds,
        rtf_per_simulation=min(rtf),
        rtf_per_simulation_mean=sum(rtf) / len(rtf),
        aggregate_sim_s_per_wall_s=sum(rtf) * worlds,
        gpu_mem_peak_GB_per_process=max(r["gpu_mem_peak_GB"] for r in results),
        speed_m_s=min(r["speed_m_s"] for r in results),
        build_s=max(r["build_s"] for r in results),
        particles_per_process=results[0].get("particles", 0),
        runs=results,
    )
    return summary


def main():
    parser = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    parser.add_argument("--worker", nargs=5, metavar=("SCENE", "SET", "WORLDS", "DURATION", "INDEX"), help=argparse.SUPPRESS)
    parser.add_argument("--sensors", default="all", help="Sensor set: none, lidar, 1cam, 2cam, 4cam, all.")
    parser.add_argument("--rigid-processes", type=int, nargs="+", default=[1, 2, 4, 8, 12])
    parser.add_argument("--rigid-worlds", type=int, nargs="+", default=[1, 2, 4, 8, 16, 32])
    parser.add_argument("--regolith-processes", type=int, nargs="*", default=[1, 2])
    parser.add_argument("--small-voxel", type=float, default=0.06, help="Voxel of the small regolith proxy bed [m].")
    parser.add_argument("--small-processes", type=int, nargs="*", default=[1, 2, 3, 4])
    parser.add_argument("--duration", type=float, default=20.0, help="Measured wall-clock window [s].")
    parser.add_argument("--output", type=Path, default=HERE / "output" / "benchmark_parallel.json")
    args = parser.parse_args()

    if args.worker:
        scene, sset, worlds, duration, index = args.worker
        r = worker(scene, sset, int(worlds), float(duration), READY_DIR, int(index))
        print("RESULT " + json.dumps(r), flush=True)
        return

    plan = [("rigid", "processes", k, 1) for k in args.rigid_processes]
    plan += [("rigid", "worlds", 1, k) for k in args.rigid_worlds]
    plan += [("regolith", "processes", k, 1) for k in args.regolith_processes]
    plan += [(f"regolith@{args.small_voxel}", "processes", k, 1) for k in args.small_processes]
    results = []
    for scene, mode, processes, worlds in plan:
        build_timeout = 300 if scene.startswith("regolith") else 180
        r = launch(scene, args.sensors, processes, worlds, args.duration, build_timeout)
        r["mode"] = mode
        results.append(r)
        if "error" in r:
            print(
                f"{scene:14s} {mode:9s} x{processes * worlds:<3d}: FAILED ({r['completed']}/{processes} ran)  "
                f"GPU used peak {r['gpu_mem_used_peak_GB']:.2f}/{r['gpu_mem_total_GB']:.2f} GB  {r['error']}",
                flush=True,
            )
            continue
        print(
            f"{scene:14s} {mode:9s} x{r['rovers']:<3d}: RTF per simulation={r['rtf_per_simulation']:7.4f}  "
            f"total={r['aggregate_sim_s_per_wall_s']:7.3f} sim-s per wall-s  "
            f"GPU used peak {r['gpu_mem_used_peak_GB']:.2f}/{r['gpu_mem_total_GB']:.2f} GB  speed={r['speed_m_s']:.3f} m/s",
            flush=True,
        )
    args.output.parent.mkdir(parents=True, exist_ok=True)
    args.output.write_text(json.dumps(results, indent=2))
    print(f"wrote {args.output}")


if __name__ == "__main__":
    main()
