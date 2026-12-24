"""Success matrix over grade and terrain frequency for each controller, averaged over several runs.

    python -m lunar_rl.matrix --output lunar_rl/report_matrix/matrix.json

The roughness axis is the dominant bump wavelength of lunar_rl.soil.spectral_terrain at a fixed RMS bump
height, so only the frequency changes. Each run draws new random wave directions, phases, wavenumber spread
and soil stiffness for every lane, from its own seed. All cells of one run drive as one batch of parallel lanes.
"""

import argparse
import json
from pathlib import Path

import torch
from isaaclab_rl.entrypoints.backends.runner_rsl_rl import create_rsl_rl_runner, wrap_rsl_rl_env

from .env import LunarClimb, task_cfg
from .pid import LaneKeeper
from .pid import load as pid_gains
from .train import checkpoint_limit, ppo_cfg, straight_action

CAUSES = ("lane", "stall", "tilt", "clearance", "rollback", "numerical", "timeout")

# name: (kind, source, wheel limit). Sources resolve relative to the repository root.
CONTROLLERS = {
    "naive_4": ("straight", 4.0, 4.0),
    "naive_8": ("straight", 8.0, 8.0),
    "learned_4": ("checkpoint", "lunar_rl/report/policy.pt", None),
    "learned_8": ("checkpoint", "lunar_rl/report_fast_wheels/policy.pt", None),
    "pid_4": ("pid", "lunar_rl/report_pid/gains_4.json", None),
    "pid_8": ("pid", "lunar_rl/report_pid/gains_8.json", None),
}


def controller(name, env, lanes, device):
    kind, source, limit = CONTROLLERS[name]
    if kind == "straight":
        targets = straight_action(source, device, limit).expand(lanes, -1)
        return limit, (lambda obs: targets), None
    if kind == "pid":
        limit, gains = pid_gains(source)
        keeper = LaneKeeper(gains, lanes, device, limit)
        return limit, keeper, keeper.on_done
    limit = checkpoint_limit(source)
    agent = ppo_cfg(device, 0, 1)
    runner = create_rsl_rl_runner(env, agent, None, inference=True)
    runner.load(source, map_location=device)
    return limit, runner.get_inference_policy(), None


def limit_of(name):
    kind, source, limit = CONTROLLERS[name]
    if kind == "straight":
        return limit
    return pid_gains(source)[0] if kind == "pid" else checkpoint_limit(source)


@torch.inference_mode()
def run(name, grades, wavelengths, height, lanes, seed, device):
    """Success per (grade, wavelength) cell and mean progress, one deterministic episode per lane."""
    cells = [(g, w) for g in grades for w in wavelengths]
    n = len(cells) * lanes
    limit = limit_of(name)
    task = LunarClimb(task_cfg(device, n, seed, max_wheel_speed=limit))
    try:
        terrain = torch.tensor([cell for cell in cells for _ in range(lanes)], device=task.device)
        task.lane_terrain = torch.stack((terrain[:, 0], torch.zeros_like(terrain[:, 0])), -1)
        task.lane_spectrum = torch.stack((torch.full_like(terrain[:, 1], height), terrain[:, 1]), -1)
        agent = ppo_cfg(device, seed, 1)
        env = wrap_rsl_rl_env(task, agent)
        _, policy, on_done = controller(name, env, n, task.device)
        env.unwrapped.reset(seed=seed)
        obs = env.get_observations()
        active = torch.ones(n, dtype=torch.bool, device=task.device)
        success = torch.zeros(n, device=task.device)
        distance = torch.zeros(n, device=task.device)
        causes = {k: torch.zeros(n, device=task.device) for k in CAUSES}
        for _ in range(task.max_episode_length):
            obs, _, done, info = env.step(policy(obs))
            if on_done is not None:
                on_done(done)
            finished = active & done.bool()
            success = torch.where(finished, info["climb"]["success"].float(), success)
            distance = torch.where(finished, info["climb"]["distance_m"], distance)
            for k in CAUSES[:-1]:
                causes[k] = torch.where(finished, info["climb"][f"fail_{k}"].float(), causes[k])
            failed = torch.stack([info["climb"][f"fail_{k}"].bool() for k in CAUSES if k != "timeout"]).any(0)
            timed_out = ~info["climb"]["success"].bool() & ~failed
            causes["timeout"] = torch.where(finished, timed_out.float(), causes["timeout"])
            active &= ~finished
            if not active.any():
                break
        shape = (len(grades), len(wavelengths), lanes)
        cell = lambda t: t.view(shape).mean(-1).cpu().tolist()  # noqa: E731
        return cell(success), cell(distance), {k: cell(v) for k, v in causes.items()}
    finally:
        task.close()


def main():
    parser = argparse.ArgumentParser(description=__doc__.splitlines()[0])
    parser.add_argument("--controllers", nargs="+", default=list(CONTROLLERS), choices=list(CONTROLLERS))
    parser.add_argument("--grades", type=float, nargs="+", default=[20, 24, 28, 30, 32, 34, 36])
    parser.add_argument("--wavelengths", type=float, nargs="+", default=[3.0, 1.5, 1.0, 0.7, 0.5, 0.35],
                        help="Dominant bump wavelengths in metres, smooth to rough")
    parser.add_argument("--height", type=float, default=0.05, help="RMS bump height in metres, fixed")
    parser.add_argument("--lanes", type=int, default=32, help="Lanes per cell per run")
    parser.add_argument("--seeds", type=int, nargs="+", default=[10001, 20001, 30001, 40001, 50001])
    parser.add_argument("--device", default="cuda:0")
    parser.add_argument("--output", type=Path, required=True)
    args = parser.parse_args()
    previous = json.loads(args.output.read_text()) if args.output.exists() else {}
    same = previous.get("grades") == args.grades and previous.get("wavelengths") == args.wavelengths and \
        previous.get("height") == args.height and previous.get("lanes") == args.lanes and previous.get("seeds") == args.seeds
    results = previous.get("results", {}) if same else {}
    for name in args.controllers:
        runs = []
        for seed in args.seeds:
            success, distance, causes = run(name, args.grades, args.wavelengths, args.height, args.lanes, seed,
                                            args.device)
            runs.append({"seed": seed, "success": success, "distance": distance, "causes": causes})
            print(json.dumps({"controller": name, "seed": seed,
                              "mean_success": round(sum(map(sum, success)) / (len(success) * len(success[0])), 3)}),
                  flush=True)
        results[name] = {"limit": limit_of(name), "source": str(CONTROLLERS[name][1]), "runs": runs}
        args.output.parent.mkdir(parents=True, exist_ok=True)
        args.output.write_text(json.dumps({
            "grades": args.grades, "wavelengths": args.wavelengths, "height": args.height, "lanes": args.lanes,
            "seeds": args.seeds, "results": results,
        }, indent=1) + "\n")


if __name__ == "__main__":
    main()
