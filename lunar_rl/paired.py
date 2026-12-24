"""Paired per-lane test of the full policy against its per-wheel speed ablations or a PID lane keeper.

    python -m lunar_rl.paired --checkpoint lunar_rl/report_fast_wheels/policy.pt \
        --cells 30:1.5 32:1 --output lunar_rl/report_fast_wheels/paired.json

All three controllers drive the same lanes. McNemar's exact test counts lanes that only one of the pair climbs.
Lanes from several seeds are pooled. GPU soil forces are summed with atomics, so a rerun can flip marginal lanes.
"""

import argparse
import json
import math
from pathlib import Path

import torch
from isaaclab_rl.entrypoints.backends.runner_rsl_rl import create_rsl_rl_runner, wrap_rsl_rl_env

from .env import LunarClimb, task_cfg, wheel_action, wheel_target
from .pid import LaneKeeper
from .pid import load as pid_gains
from .train import checkpoint_limit, ppo_cfg, straight_action

ABLATIONS = ("mean_wheels", "steer_only")


@torch.inference_mode()
def outcomes(checkpoint, kind, grade, roughness, lanes, seed, device, pid=None):
    limit = checkpoint_limit(checkpoint)
    task = LunarClimb(task_cfg(device, lanes, seed, slope=grade, roughness=roughness, max_wheel_speed=limit))
    try:
        agent = ppo_cfg(device, seed, 1)
        env = wrap_rsl_rl_env(task, agent)
        runner = create_rsl_rl_runner(env, agent, None, inference=True)
        runner.load(str(checkpoint), map_location=device)
        learned = runner.get_inference_policy()
        locked = straight_action(limit, env.device, limit)[:6].expand(lanes, -1)

        keeper = LaneKeeper(pid_gains(pid)[1], lanes, env.device, limit) if kind == "pid" else None

        def policy(obs):
            if keeper is not None:
                return keeper(obs)
            actions = learned(obs).clamp(-1.0, 1.0)
            if kind == "mean_wheels":
                speed = wheel_target(actions[:, :6], limit).mean(-1, keepdim=True)
                return torch.cat((wheel_action(speed, limit).expand(-1, 6), actions[:, 6:]), dim=-1)
            if kind == "steer_only":
                return torch.cat((locked, actions[:, 6:]), dim=-1)
            return actions

        task.reset(seed=seed)
        obs = env.get_observations()
        active = torch.ones(lanes, dtype=torch.bool, device=env.device)
        success = torch.zeros_like(active)
        for _ in range(task.max_episode_length):
            obs, _, done, info = env.step(policy(obs))
            if keeper is not None:
                keeper.on_done(done)
            finished = active & done.bool()
            success = torch.where(finished, info["climb"]["success"].bool(), success)
            active &= ~finished
            if not active.any():
                break
        return success.cpu()
    finally:
        task.close()


def mcnemar(only_a, only_b):
    n, k = only_a + only_b, min(only_a, only_b)
    return min(1.0, 2 * sum(math.comb(n, i) for i in range(k + 1)) / 2**n) if n else 1.0


def main():
    parser = argparse.ArgumentParser(description=__doc__.splitlines()[0])
    parser.add_argument("--checkpoint", type=Path, required=True)
    parser.add_argument("--cells", nargs="+", default=["30:1.5", "32:1"], help="grade:roughness pairs")
    parser.add_argument("--lanes", type=int, default=128)
    parser.add_argument("--seeds", type=int, nargs="+", default=[10001, 20001, 30001])
    parser.add_argument("--device", default="cuda:0")
    parser.add_argument("--output", type=Path, required=True)
    parser.add_argument("--pid", type=Path, help="Compare the policy with this PID lane keeper instead of the ablations")
    args = parser.parse_args()
    if args.pid and pid_gains(args.pid)[0] != checkpoint_limit(args.checkpoint):
        parser.error("The PID gains and the checkpoint use different wheel limits")
    rows = []
    for cell in args.cells:
        grade, roughness = (float(v) for v in cell.split(":"))
        run = lambda kind: torch.cat([  # noqa: E731
            outcomes(args.checkpoint, kind, grade, roughness, args.lanes, seed, args.device, args.pid)
            for seed in args.seeds
        ])
        full = run("learned")
        for kind in (("pid",) if args.pid else ABLATIONS):
            other = run(kind)
            only_full, only_other = int((full & ~other).sum()), int((~full & other).sum())
            rows.append({
                "grade": grade, "rough": roughness, "vs": kind, "lanes": len(full), "seeds": args.seeds,
                "learned": float(full.float().mean()), "ablation": float(other.float().mean()),
                "learned_only": only_full, "ablation_only": only_other, "p": round(mcnemar(only_full, only_other), 4),
            })
            print(json.dumps(rows[-1]), flush=True)
    args.output.parent.mkdir(parents=True, exist_ok=True)
    args.output.write_text(json.dumps(rows, indent=1) + "\n")


if __name__ == "__main__":
    main()
