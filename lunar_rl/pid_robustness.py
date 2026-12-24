"""How sensitive is the PID lane keeper to its gains and to the heading it is given?

    python -m lunar_rl.pid_robustness --gains lunar_rl/report_pid/gains_8.json --output robustness.json

Each variant drives the same scoring lanes. Sensor variants corrupt only the inputs the controller reads.
"""

import argparse
import json
from dataclasses import asdict, replace
from pathlib import Path

import torch

from .env import STEP, LunarClimb, task_cfg
from .pid import COS_YAW, LANE, SIN_YAW, YAW_RATE, Gains, LaneKeeper, load


def set_heading(o, yaw):
    o[:, SIN_YAW], o[:, COS_YAW] = yaw.sin(), yaw.cos() - 1.0


def heading_of(o):
    return torch.atan2(o[:, SIN_YAW], o[:, COS_YAW] + 1.0)


def noise(sigma, generator):
    def corrupt(o, state):
        set_heading(o, heading_of(o) + sigma * torch.randn(o.shape[0], device=o.device, generator=generator))
        return state

    return corrupt


def bias(rad, generator):
    def corrupt(o, state):
        if state is None:  # one fixed bias per lane, half positive and half negative
            state = rad * (2 * torch.randint(0, 2, (o.shape[0],), device=o.device, generator=generator) - 1)
        set_heading(o, heading_of(o) + state)
        return state

    return corrupt


def dead_reckoning(o, state):
    """No heading or lane sensor: integrate the body yaw rate from the start of the episode."""
    state = torch.zeros(o.shape[0], device=o.device) if state is None else state
    state = state + o[:, YAW_RATE] * STEP
    set_heading(o, state)
    o[:, LANE] = 0.0
    return state


@torch.inference_mode()
def run(task, gains, limit, seed, corrupt=None):
    keeper = LaneKeeper(gains, task.num_envs, task.device, limit)
    task.reset(seed=seed)
    obs = task._get_observations()["policy"]
    active = torch.ones(task.num_envs, dtype=torch.bool, device=task.device)
    success = torch.zeros_like(active)
    state = None
    for _ in range(task.max_episode_length):
        o = obs.clone()
        if corrupt is not None:
            state = corrupt(o, state)
        obs, _, terminated, truncated, extras = task.step(keeper(o))
        obs = obs["policy"]
        done = terminated | truncated
        keeper.on_done(done)
        finished = done & active
        success = torch.where(finished, extras["climb"]["success"].bool(), success)
        active &= ~finished
        if not active.any():
            break
    return success


def main():
    parser = argparse.ArgumentParser(description=__doc__.splitlines()[0])
    parser.add_argument("--gains", type=Path, required=True)
    parser.add_argument("--cells", nargs="+", default=["30:1.5", "32:1"])
    parser.add_argument("--lanes", type=int, default=128)
    parser.add_argument("--seed", type=int, default=10001)
    parser.add_argument("--device", default="cuda:0")
    parser.add_argument("--output", type=Path, required=True)
    args = parser.parse_args()
    limit, g = load(args.gains)
    cells = [tuple(float(v) for v in c.split(":")) for c in args.cells]
    k = args.lanes
    terrain = torch.tensor([cell for cell in cells for _ in range(k)])
    task = LunarClimb(task_cfg(args.device, len(cells) * k, args.seed, max_wheel_speed=limit))
    task.lane_terrain = terrain.to(task.device)
    generator = torch.Generator(device=task.device).manual_seed(5)
    variants = [
        ("gains", "tuned", g, None),
        ("gains", "kp ×0.5", replace(g, kp=g.kp * 0.5), None),
        ("gains", "kp ×2", replace(g, kp=g.kp * 2), None),
        ("gains", "kd ×0.5", replace(g, kd=g.kd * 0.5), None),
        ("gains", "kd ×2", replace(g, kd=g.kd * 2), None),
        ("gains", "no integral (ki = 0)", replace(g, ki=0.0), None),
        ("gains", "PD on heading only (ki = 0, ky = 0)", replace(g, ki=0.0, ky=0.0), None),
        ("gains", "untuned starting gains", Gains(), None),
        ("sensors", "ideal heading and lane offset", g, None),
        ("sensors", "no lane offset (ky = 0)", replace(g, ky=0.0), None),
        ("sensors", "heading noise 0.02 rad", g, noise(0.02, generator)),
        ("sensors", "heading noise 0.05 rad", g, noise(0.05, generator)),
        ("sensors", "heading bias ±0.03 rad", g, bias(0.03, generator)),
        ("sensors", "heading bias ±0.1 rad", g, bias(0.1, generator)),
        ("sensors", "gyro dead reckoning, no heading or lane sensor", replace(g, ky=0.0, ki=0.0), dead_reckoning),
    ]
    rows = []
    try:
        for group, name, gains, corrupt in variants:
            success = run(task, gains, limit, args.seed, corrupt).float().view(len(cells), k).mean(1).tolist()
            rows.append({"group": group, "variant": name, "gains": asdict(gains),
                         **{f"{c[0]:g}:{c[1]:g}": round(v, 4) for c, v in zip(cells, success, strict=True)}})
            print(json.dumps(rows[-1]), flush=True)
    finally:
        task.close()
    args.output.parent.mkdir(parents=True, exist_ok=True)
    args.output.write_text(json.dumps({"limit": limit, "cells": args.cells, "lanes": k, "seed": args.seed,
                                       "rows": rows}, indent=1) + "\n")


if __name__ == "__main__":
    main()
