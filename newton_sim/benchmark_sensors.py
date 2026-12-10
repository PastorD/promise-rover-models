"""Real-time factor cost of each sensor, rendered at 10 Hz and read back to host memory (no disk writes).

Each (scene, sensor set) pair runs in a fresh process:

* scenes: ``regolith`` (the 1.09 M-particle ``drive.py`` bed) and ``rigid``
  (the same rover on rigid ground, CUDA-graph MuJoCo)
* sensor sets: none, OS1 lidar only, one camera, two cameras, four cameras,
  and all sensors

Run:  uv run benchmark_sensors.py            -> output/benchmark_sensors.json
"""

from __future__ import annotations

import argparse
import json
import subprocess
import sys
from pathlib import Path

HERE = Path(__file__).resolve().parent
SETS = ("none", "lidar", "1cam", "2cam", "4cam", "all")


def worker(scene_name: str, set_name: str, sim_seconds: float, cpu: bool = False) -> dict:
    import warp as wp  # noqa: PLC0415

    wp.config.quiet = True
    from bench_scenes import SENSOR_SETS, RegolithScene, RigidScene, make_sensors, time_scene  # noqa: PLC0415

    scene = RegolithScene() if scene_name == "regolith" else RigidScene(mujoco_cpu=cpu)
    sensors = make_sensors(scene, SENSOR_SETS[set_name])
    warmup = 30 if scene_name == "regolith" else 100
    r = time_scene(scene, sensors, sim_seconds, warmup)
    r.update(scene=scene_name, sensors=set_name, particles=int(scene.model.particle_count), device=str(scene.model.device))
    return r


def main():
    parser = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    parser.add_argument("--worker", nargs=2, metavar=("SCENE", "SET"), help=argparse.SUPPRESS)
    parser.add_argument("--scenes", nargs="+", default=["regolith", "rigid"], choices=["regolith", "rigid"])
    parser.add_argument("--sets", nargs="+", default=list(SETS), choices=SETS)
    parser.add_argument("--rigid-seconds", type=float, default=20.0, help="Simulated seconds per rigid run.")
    parser.add_argument("--regolith-seconds", type=float, default=2.0, help="Simulated seconds per regolith run.")
    parser.add_argument("--cpu", action="store_true", help="Rigid scene with CPU MuJoCo (for machines without CUDA).")
    parser.add_argument("--output", type=Path, default=HERE / "output" / "benchmark_sensors.json")
    args = parser.parse_args()

    if args.worker:
        scene, sset = args.worker
        seconds = args.regolith_seconds if scene == "regolith" else args.rigid_seconds
        print("RESULT " + json.dumps(worker(scene, sset, seconds, args.cpu)), flush=True)
        return

    results = []
    for scene in args.scenes:
        base = None
        for sset in args.sets:
            cmd = [sys.executable, __file__, "--worker", scene, sset]
            cmd += ["--rigid-seconds", str(args.rigid_seconds), "--regolith-seconds", str(args.regolith_seconds)]
            proc = subprocess.run(cmd, cwd=HERE, capture_output=True, text=True)
            line = next((ln for ln in reversed(proc.stdout.splitlines()) if ln.startswith("RESULT ")), None)
            if line is None:
                tail = " | ".join((proc.stderr or proc.stdout).strip().splitlines()[-3:])
                results.append({"scene": scene, "sensors": sset, "error": tail})
                print(f"{scene:8s} {sset:6s}: FAILED {tail}", flush=True)
                continue
            r = json.loads(line[len("RESULT ") :])
            results.append(r)
            per_update = 1e3 * r["sensors_s"] / r["sensor_updates"] if r["sensor_updates"] else 0.0
            base = r["real_time_factor"] if sset == "none" else base
            drop = f"  ({100 * (1 - r['real_time_factor'] / base):4.1f}% slower)" if base and sset != "none" else ""
            print(
                f"{scene:8s} {sset:6s}: RTF={r['real_time_factor']:7.4f}{drop}  "
                f"physics={r['physics_s']:6.2f}s sensors={r['sensors_s']:6.2f}s ({per_update:5.1f} ms/update)  "
                f"wall={r['wall_s']:6.1f}s for {r['sim_s']:.1f}s sim  mem={r['gpu_mem_peak_GB'] or 0:.2f} GB",
                flush=True,
            )
    args.output.parent.mkdir(parents=True, exist_ok=True)
    args.output.write_text(json.dumps(results, indent=2))
    print(f"wrote {args.output}")


if __name__ == "__main__":
    main()
