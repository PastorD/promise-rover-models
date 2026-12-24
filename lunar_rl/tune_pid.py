"""Tune the PID lane keeper by random search on tuning lanes, then score it like any other controller.

    python -m lunar_rl.tune_pid --max-wheel-speed 8 --output lunar_rl/report_pid/gains_8.json

Tuning uses seed 777 by default, never the 10001 scoring seed. Each candidate drives every tuning cell in
one batch of parallel lanes. The objective is the mean success fraction, with mean progress breaking ties.
"""

import argparse
import json
import random
from dataclasses import asdict, replace

import torch

from .env import LunarClimb, task_cfg
from .pid import Gains, LaneKeeper, save


@torch.inference_mode()
def score(task, gains, limit, seed):
    """Run one deterministic episode per lane and return per-lane success and progress."""
    n = task.num_envs
    keeper = LaneKeeper(gains, n, task.device, limit)
    task.reset(seed=seed)
    obs = task._get_observations()
    active = torch.ones(n, dtype=torch.bool, device=task.device)
    success = torch.zeros(n, device=task.device)
    distance = torch.zeros(n, device=task.device)
    for _ in range(task.max_episode_length):
        obs, _, terminated, truncated, extras = task.step(keeper(obs))
        done = (terminated | truncated) & active
        success = torch.where(done, extras["climb"]["success"].float(), success)
        distance = torch.where(done, extras["climb"]["distance_m"], distance)
        keeper.on_done(terminated | truncated)
        active &= ~done
        if not active.any():
            break
    return success, distance


def candidates(rng, base, count):
    yield base
    for _ in range(count - 1):
        yield replace(
            base,
            kp=rng.uniform(0.3, 4.0),
            ki=rng.choice([0.0, rng.uniform(0.0, 1.0)]),
            kd=rng.uniform(0.0, 1.5),
            ky=rng.uniform(0.1, 1.2),
            max_heading=rng.uniform(0.1, 0.6),
            differential=rng.choice([0.0, rng.uniform(0.0, 0.5)]),
        )


def main():
    parser = argparse.ArgumentParser(description=__doc__.splitlines()[0])
    parser.add_argument("--max-wheel-speed", type=float, default=4.0)
    parser.add_argument("--cells", nargs="+", default=["28:1.5", "30:1", "30:1.5", "32:1"], help="grade:roughness")
    parser.add_argument("--lanes-per-cell", type=int, default=64)
    parser.add_argument("--candidates", type=int, default=48)
    parser.add_argument("--refine", type=int, default=24, help="Local perturbations around the best candidate")
    parser.add_argument("--seed", type=int, default=777)
    parser.add_argument("--device", default="cuda:0")
    parser.add_argument("--output", required=True)
    args = parser.parse_args()
    cells = [tuple(float(v) for v in c.split(":")) for c in args.cells]
    k = args.lanes_per_cell
    grade = torch.tensor([g for g, _ in cells]).repeat_interleave(k)
    rough = torch.tensor([r for _, r in cells]).repeat_interleave(k)
    task = LunarClimb(task_cfg(args.device, len(cells) * k, args.seed, max_wheel_speed=args.max_wheel_speed))
    # Every lane keeps its own cell's terrain on every reset.
    task.lane_terrain = torch.stack((grade, rough), -1).to(task.device)
    rng = random.Random(args.seed)
    history = []

    def evaluate(gains):
        success, distance = score(task, gains, args.max_wheel_speed, args.seed)
        per_cell = success.view(len(cells), k).mean(1).tolist()
        objective = float(success.mean()) + 0.01 * float(distance.mean()) / 8.0
        history.append({"gains": asdict(gains), "objective": objective, "per_cell": per_cell})
        return objective

    try:
        best, best_score = None, -1.0
        for gains in candidates(rng, Gains(), args.candidates):
            value = evaluate(gains)
            if value > best_score:
                best, best_score = gains, value
                print(json.dumps({"stage": "search", "objective": round(value, 4), **asdict(gains)}), flush=True)
        for _ in range(args.refine):
            step = lambda v, lo, hi: min(hi, max(lo, v * rng.uniform(0.7, 1.4) + rng.uniform(-0.05, 0.05)))  # noqa: E731
            trial = replace(
                best, kp=step(best.kp, 0.05, 6.0), ki=step(best.ki, 0.0, 2.0), kd=step(best.kd, 0.0, 3.0),
                ky=step(best.ky, 0.02, 2.0), max_heading=step(best.max_heading, 0.05, 0.8),
                differential=step(best.differential, 0.0, 0.8),
            )
            value = evaluate(trial)
            if value > best_score:
                best, best_score = trial, value
                print(json.dumps({"stage": "refine", "objective": round(value, 4), **asdict(trial)}), flush=True)
    finally:
        task.close()
    save(args.output, args.max_wheel_speed, best, objective=best_score, cells=args.cells,
         lanes_per_cell=k, tuning_seed=args.seed, history=history)
    print(json.dumps({"best": asdict(best), "objective": best_score}))


if __name__ == "__main__":
    main()
