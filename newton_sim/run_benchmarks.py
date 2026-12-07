"""Run the PROMISE simulation benchmark suite and write a self-contained HTML report.

Suites (run all, or pick with ``--suites``):

* ``regolith``: real-time factor versus regolith particle count (MPM + rover, no sensors)
* ``rigid``:    rigid ground, no particles: GPU, CUDA-graph and CPU MuJoCo
* ``sensors``:  real-time factor with no sensors, lidar only, 1, 2 and 4 cameras, all sensors;
                on rigid ground and on regolith, rendered at 10 Hz, not written to disk
* ``parallel``: concurrent simulations, as separate processes and as batched worlds, up to the
                GPU memory limit

Every configuration runs in its own process, so a crash or out-of-memory
error in one only marks that row as failed. The report records the machine
(CPU, GPU, GPU memory, RAM, OS, power state, software versions) and is written
incrementally, so an interrupted run still leaves a usable report.

Examples:
    uv run run_benchmarks.py                          # everything (about 1 h on a 4 GB laptop GPU)
    uv run run_benchmarks.py --quick                  # smaller sweeps (about 20 min)
    uv run run_benchmarks.py --suites rigid sensors   # only some suites
    uv run run_benchmarks.py --sysinfo-only           # just detect the hardware
"""

from __future__ import annotations

import argparse
import json
import subprocess
import sys
import time
from dataclasses import dataclass
from datetime import datetime
from pathlib import Path

HERE = Path(__file__).resolve().parent
SUITES = ("regolith", "rigid", "sensors", "parallel")


# ---------------------------------------------------------------------------------------------
# Plans: what each suite runs. Full and quick variants.
# ---------------------------------------------------------------------------------------------
@dataclass(frozen=True)
class Plan:
    regolith: tuple  # (distance m, voxel m, depth m, mpm iterations)
    rigid_substeps: tuple
    sensor_sets: tuple
    sensor_rigid_s: float
    sensor_regolith_s: float
    parallel_rigid_processes: tuple
    parallel_rigid_worlds: tuple
    parallel_rigid_worlds_nosensors: tuple
    parallel_regolith_processes: tuple
    parallel_small_processes: tuple
    parallel_duration_s: float
    regolith_frames: int


FULL = Plan(
    regolith=(
        (0.0, 0.06, 0.30, 60),
        (0.0, 0.05, 0.30, 60),
        (0.0, 0.04, 0.15, 60),
        (0.0, 0.04, 0.30, 60),
        (0.0, 0.035, 0.30, 60),
        (2.0, 0.04, 0.30, 60),
        (4.0, 0.04, 0.30, 60),
        (0.0, 0.03, 0.30, 60),
        (6.0, 0.04, 0.30, 60),
        (8.0, 0.04, 0.30, 60),
        (4.0, 0.04, 0.30, 20),
        (4.0, 0.04, 0.30, 40),
        (4.0, 0.04, 0.30, 120),
    ),
    rigid_substeps=(4, 1),
    sensor_sets=("none", "lidar", "1cam", "2cam", "4cam", "all"),
    sensor_rigid_s=20.0,
    sensor_regolith_s=2.0,
    parallel_rigid_processes=(1, 2, 4, 8, 12, 16),
    parallel_rigid_worlds=(1, 2, 4, 8, 16, 32, 64),
    parallel_rigid_worlds_nosensors=(1, 8, 32, 128, 512, 1024),
    parallel_regolith_processes=(1, 2, 3),
    parallel_small_processes=(1, 2, 3, 4, 6),
    parallel_duration_s=20.0,
    regolith_frames=60,
)
QUICK = Plan(
    regolith=((0.0, 0.06, 0.30, 60), (0.0, 0.04, 0.30, 60), (4.0, 0.04, 0.30, 60)),
    rigid_substeps=(4,),
    sensor_sets=("none", "lidar", "1cam", "2cam", "all"),
    sensor_rigid_s=10.0,
    sensor_regolith_s=1.0,
    parallel_rigid_processes=(1, 2, 4),
    parallel_rigid_worlds=(1, 8, 32),
    parallel_rigid_worlds_nosensors=(1, 32, 512),
    parallel_regolith_processes=(1, 2),
    parallel_small_processes=(),
    parallel_duration_s=10.0,
    regolith_frames=30,
)


# ---------------------------------------------------------------------------------------------
# Running child benchmarks
# ---------------------------------------------------------------------------------------------
def run_worker(script: str, args: list[str], timeout: float) -> dict:
    """Run one benchmark worker in a fresh process and parse its ``RESULT {json}`` line."""
    cmd = [sys.executable, str(HERE / script), *args]
    try:
        proc = subprocess.run(cmd, cwd=HERE, capture_output=True, text=True, timeout=timeout)
    except subprocess.TimeoutExpired:
        return {"error": f"timed out after {timeout:.0f} s"}
    line = next((ln for ln in reversed(proc.stdout.splitlines()) if ln.startswith("RESULT ")), None)
    if line is None:
        return {"error": _error_summary(proc.stderr or proc.stdout)}
    return json.loads(line[len("RESULT ") :])


def _error_summary(text: str) -> str:
    lines = [ln.strip() for ln in text.strip().splitlines() if ln.strip()]
    for ln in reversed(lines):
        low = ln.lower()
        if "out of memory" in low or "failed to allocate" in low:
            return "out of GPU memory"
    errors = [ln for ln in lines if "Error" in ln or "error" in ln]
    return (errors[-1] if errors else (lines[-1] if lines else "no output"))[:300]


class Report:
    """Accumulates results and rewrites the HTML and JSON after every configuration."""

    def __init__(self, out_dir: Path, system: dict, args):
        self.out_dir = out_dir
        self.data = {
            "started": datetime.now().isoformat(timespec="seconds"),
            "finished": None,
            "command": " ".join(sys.argv),
            "plan": "quick" if args.quick else "full",
            "system": system,
            "suites": {},
        }

    def add(self, suite: str, row: dict) -> None:
        self.data["suites"].setdefault(suite, []).append(row)
        self.write()

    def write(self, final: bool = False) -> None:
        from bench_report import render_html  # noqa: PLC0415

        if final:
            self.data["finished"] = datetime.now().isoformat(timespec="seconds")
        self.out_dir.mkdir(parents=True, exist_ok=True)
        (self.out_dir / "results.json").write_text(json.dumps(self.data, indent=2))
        (self.out_dir / "report.html").write_text(render_html(self.data))


def log(msg: str) -> None:
    print(f"[{datetime.now():%H:%M:%S}] {msg}", flush=True)


# ---------------------------------------------------------------------------------------------
# Suites
# ---------------------------------------------------------------------------------------------
def suite_regolith(report: Report, plan: Plan, gpu: bool) -> None:
    if not gpu:
        report.add("regolith", {"skipped": "needs a CUDA GPU (implicit MPM runs on the GPU only)"})
        log("regolith: skipped, no CUDA GPU")
        return
    for distance, voxel, depth, iters in plan.regolith:
        args = ["--worker", str(distance), str(voxel), str(depth), str(iters), "--warmup", "30", "--frames", str(plan.regolith_frames)]
        r = run_worker("benchmark.py", args, timeout=1800)
        if "error" in r:
            r["error"] = _error_summary(r["error"])
        r.setdefault("distance_m", distance)
        r.setdefault("voxel_m", voxel)
        r.setdefault("bed_depth_m", depth)
        r.setdefault("mpm_iterations", iters)
        report.add("regolith", r)
        if "error" in r:
            log(f"regolith voxel={voxel} distance={distance} iters={iters}: FAILED ({r['error']})")
        else:
            log(f"regolith N={r['particles']:,} voxel={voxel} iters={iters}: RTF {r['real_time_factor']:.4f}")


def suite_rigid(report: Report, plan: Plan, gpu: bool) -> None:
    modes = ("gpu", "gpu-graph", "cpu") if gpu else ("cpu",)
    for substeps in plan.rigid_substeps:
        for mode in modes:
            args = ["--worker", mode, "--substeps", str(substeps), "--warmup", "100", "--frames", "300"]
            r = run_worker("benchmark_rigid.py", args, timeout=900)
            r.setdefault("mode", mode)
            r.setdefault("substeps", substeps)
            report.add("rigid", r)
            status = r.get("error") or f"RTF {r['real_time_factor']:.2f}"
            log(f"rigid {mode} substeps={substeps}: {status}")
    if not gpu:
        report.add("rigid", {"skipped": "GPU and CUDA-graph modes need a CUDA GPU"})


def suite_sensors(report: Report, plan: Plan, gpu: bool) -> None:
    scenes = ("rigid", "regolith") if gpu else ("rigid",)
    for scene in scenes:
        for sset in plan.sensor_sets:
            args = ["--worker", scene, sset, "--rigid-seconds", str(plan.sensor_rigid_s)]
            args += ["--regolith-seconds", str(plan.sensor_regolith_s)]
            if not gpu:
                args.append("--cpu")
            r = run_worker("benchmark_sensors.py", args, timeout=1800)
            r.setdefault("scene", scene)
            r.setdefault("sensors", sset)
            report.add("sensors", r)
            status = r.get("error") or f"RTF {r['real_time_factor']:.4f}"
            log(f"sensors {scene} {sset}: {status}")
    if not gpu:
        report.add("sensors", {"skipped": "regolith sensor runs need a CUDA GPU; rigid runs used CPU MuJoCo and CPU ray tracing"})


def suite_parallel(report: Report, plan: Plan, gpu: bool) -> None:
    if not gpu:
        report.add("parallel", {"skipped": "parallel GPU sharing needs a CUDA GPU"})
        log("parallel: skipped, no CUDA GPU")
        return
    import benchmark_parallel as bp  # noqa: PLC0415

    runs = [("rigid", "processes", k, 1, "all") for k in plan.parallel_rigid_processes]
    runs += [("rigid", "worlds", 1, k, "all") for k in plan.parallel_rigid_worlds]
    runs += [("rigid", "worlds", 1, k, "none") for k in plan.parallel_rigid_worlds_nosensors]
    runs += [("regolith", "processes", k, 1, "all") for k in plan.parallel_regolith_processes]
    runs += [("regolith@0.06", "processes", k, 1, "all") for k in plan.parallel_small_processes]
    failed = set()
    for scene, mode, processes, worlds, sensors in runs:
        key = (scene, mode, sensors)
        if key in failed:
            # Larger counts than one that already ran out of memory are skipped.
            report.add("parallel", {"scene": scene, "mode": mode, "sensors": sensors, "processes": processes, "worlds_per_process": worlds, "skipped": "a smaller count already failed"})
            continue
        build_timeout = 400 if scene.startswith("regolith") else 240
        r = bp.launch(scene, sensors, processes, worlds, plan.parallel_duration_s, build_timeout)
        r["mode"] = mode
        r.pop("runs", None) if "error" in r else None
        if "error" in r:
            r["error"] = _error_summary(r["error"])
            failed.add(key)
        report.add("parallel", r)
        n = processes * worlds
        status = r.get("error") or f"RTF each {r['rtf_per_simulation']:.4f}, total {r['aggregate_sim_s_per_wall_s']:.3f}"
        log(f"parallel {scene} {mode} x{n} sensors={sensors}: {status}")


SUITE_FUNCS = {"regolith": suite_regolith, "rigid": suite_rigid, "sensors": suite_sensors, "parallel": suite_parallel}


def main():
    parser = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    parser.add_argument("--suites", nargs="+", choices=SUITES, default=list(SUITES), help="Suites to run (default: all).")
    parser.add_argument("--quick", action="store_true", help="Smaller sweeps and shorter timing windows.")
    parser.add_argument("--sysinfo-only", action="store_true", help="Detect the hardware, write the report, run nothing.")
    parser.add_argument("--allow-cpu", action="store_true", help="Run without a CUDA GPU (CPU-capable suites only).")
    parser.add_argument("--output", type=Path, default=None, help="Output folder (default output/benchmarks/<host>-<time>).")
    args = parser.parse_args()

    from sysinfo import system_info  # noqa: PLC0415

    log("detecting hardware")
    system = system_info()
    gpu = system["gpu"]["cuda_available"]
    host = system["hostname"] or "machine"
    out = args.output or HERE / "output" / "benchmarks" / f"{host}-{datetime.now():%Y%m%d-%H%M%S}"
    report = Report(out, system, args)
    cpu, mem = system["cpu"], system["memory"]
    log(f"CPU: {cpu['name']} ({cpu['physical_cores']} cores / {cpu['logical_cores']} threads), RAM {mem['total_GB']} GB")
    for d in system["gpu"]["devices"]:
        log(f"GPU: {d['name']}, {d['memory_GB']} GB, compute {d['compute_capability']}")
    if not gpu:
        log(f"GPU: none usable. {system['gpu']['problem']}")
    if system["power"]["on_battery"]:
        log("WARNING: running on battery; laptop CPU and GPU clocks are lower, so results will be slower.")
    report.write()

    if args.sysinfo_only:
        report.write(final=True)
        log(f"wrote {out / 'report.html'}")
        return
    if not gpu and not args.allow_cpu:
        log("No CUDA GPU. Fix the driver (see the report), or pass --allow-cpu to run the CPU-capable parts only.")
        report.write(final=True)
        log(f"wrote {out / 'report.html'}")
        sys.exit(2)

    plan = QUICK if args.quick else FULL
    started = time.time()
    for suite in SUITES:
        if suite in args.suites:
            log(f"=== suite {suite} ===")
            SUITE_FUNCS[suite](report, plan, gpu)
    report.write(final=True)
    log(f"done in {(time.time() - started) / 60:.1f} min; wrote {out / 'report.html'}")


if __name__ == "__main__":
    main()
