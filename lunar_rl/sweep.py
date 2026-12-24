"""Score the naive drive and a checkpoint on the same unseen lanes over a grade sweep.

    python -m lunar_rl.sweep --checkpoint lunar_rl/report/policy.pt --output sweep.json

Every cell runs in a fresh process so each scorer sees the same seed and lane layout.
"""

import argparse
import json
import subprocess
import sys
from pathlib import Path


POLICIES = {
    # All six wheels at the URDF 4 rad/s limit, no steering.
    "naive": ["--baseline", "--start-speed", "4"],
    # All six wheels at the raised limit, no steering. FAST is --naive-fast.
    "naive_fast": ["--baseline", "--max-wheel-speed", "FAST", "--start-speed", "FAST"],
    "learned": ["--evaluate", "CHECKPOINT"],
    # Learned steering with every wheel held at one speed isolates per-wheel speed control. LOCK is --lock-speed.
    "steer_only": ["--evaluate", "CHECKPOINT", "--fixed-wheels", "LOCK"],
    # Learned steering and the policy's own mean wheel speed, with no differences between wheels.
    "mean_wheels": ["--evaluate", "CHECKPOINT", "--mean-wheels"],
    # Naive full-speed drive plus a tuned PID lane keeper. PID4 and PID8 are --pid-gains files.
    "pid_4": ["--pid", "PID4"],
    "pid_8": ["--pid", "PID8"],
}


def score(extra, seed, lanes, slope, roughness, device):
    cmd = [
        sys.executable, "-m", "lunar_rl.train", *extra, "--slope", str(slope), "--roughness", str(roughness),
        "--num-envs", str(lanes), "--seed", str(seed), "--device", device,
    ]
    out = subprocess.run(cmd, check=True, capture_output=True, text=True).stdout
    return json.loads([line for line in out.splitlines() if line.startswith("{")][-1])


def main():
    parser = argparse.ArgumentParser(description=__doc__.splitlines()[0])
    parser.add_argument("--checkpoint", type=Path, required=True)
    parser.add_argument("--output", type=Path, required=True)
    parser.add_argument("--grades", type=float, nargs="+", default=[20, 24, 26, 28, 30, 32, 34])
    parser.add_argument("--roughness", type=float, nargs="+", default=[1.0, 1.5])
    parser.add_argument("--lanes", type=int, default=128)
    parser.add_argument("--seed", type=int, default=10001)
    parser.add_argument("--device", default="cuda:0")
    parser.add_argument("--policies", nargs="+", default=["naive", "learned", "steer_only"], choices=list(POLICIES))
    parser.add_argument("--naive-fast", type=float, default=8.0, help="Wheel speed for naive_fast in rad/s")
    parser.add_argument("--lock-speed", type=float, default=4.0, help="Wheel speed for steer_only in rad/s")
    parser.add_argument("--pid-gains", nargs=2, metavar=("GAINS_4", "GAINS_8"), help="Gains for pid_4 and pid_8")
    args = parser.parse_args()
    rows = []
    for roughness in args.roughness:
        for grade in args.grades:
            for name in args.policies:
                values = {"CHECKPOINT": str(args.checkpoint), "FAST": f"{args.naive_fast:g}", "LOCK": f"{args.lock_speed:g}",
                          **dict(zip(("PID4", "PID8"), args.pid_gains or ("", "")))}
                extra = [values.get(arg, arg) for arg in POLICIES[name]]
                result = score(extra, args.seed, args.lanes, grade, roughness, args.device)
                rows.append({"policy": name, "grade": grade, "roughness": roughness, **result})
                print(json.dumps(rows[-1]), flush=True)
    args.output.parent.mkdir(parents=True, exist_ok=True)
    args.output.write_text(json.dumps({"checkpoint": str(args.checkpoint), "seed": args.seed, "rows": rows}, indent=1))


if __name__ == "__main__":
    main()
