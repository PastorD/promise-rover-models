"""Record one deterministic rollout per lane for the report. Run with python -m lunar_rl.record.

Each lane is the same terrain the scorer uses for that seed and lane count. The output is an
.npz with joint coordinates, base trajectory, commands and the final soil bed of every lane.
"""

import argparse
import json
from pathlib import Path

import numpy as np
import torch
from isaaclab_rl.entrypoints.backends.runner_rsl_rl import (
    create_rsl_rl_runner,
    wrap_rsl_rl_env,
)

from .env import LunarClimb, task_cfg
from .soil import NX, NY
from .pid import LaneKeeper
from .pid import load as pid_gains
from .train import checkpoint_limit, ppo_cfg, straight_action


@torch.inference_mode()
def rollout(env, policy):
    """Step until every lane finishes its first episode and freeze each lane at that point."""
    task = env.unwrapped
    obs = env.get_observations()
    n = env.num_envs
    active = torch.ones(n, dtype=torch.bool, device=env.device)
    frames = {"q": [], "wheel_speed": [], "command": [], "action": [], "wheel_load": [], "wheel_slip": [], "reward": []}
    final = {}
    beds = torch.zeros((n, NX * NY), device=env.device)
    # Step at which each soil column first takes permanent sinkage, for animating ruts.
    first_rut = torch.full((n, NX * NY), np.iinfo(np.int32).max, dtype=torch.int32, device=env.device)
    end = torch.zeros(n, dtype=torch.long, device=env.device)
    for step in range(task.max_episode_length):
        frames["q"].append(task.q.clone())
        frames["wheel_speed"].append(task.qd[:, task.drive].clone())
        # Final soil is read before the reset that clears each finished lane.
        rut = task.soil.history[..., 0]
        bed_before = task.soil.bed - rut
        fresh = (rut > 0) & (first_rut == np.iinfo(np.int32).max) & active[:, None]
        first_rut[fresh] = step
        actions = policy(obs)
        obs, reward, done, info = env.step(actions)
        if hasattr(policy, "on_done"):
            policy.on_done(done)
        frames["command"].append(task.command.clone())
        frames["action"].append(actions.clone())
        # Per-wheel soil impulse over the step: normal load and load-weighted scrub speed.
        impulse, scrub = task.soil.loads.unbind(-1)
        frames["wheel_load"].append(impulse / task.step_dt)
        frames["wheel_slip"].append(scrub / impulse.clamp_min(1.0e-6))
        frames["reward"].append(reward.clone())
        finished = active & done.bool()
        if finished.any():
            # The step that ended the episode already reset those lanes. The previous
            # frame is the last valid pose, and its ruts are in bed_before.
            beds[finished] = bed_before[finished]
            end[finished] = step + 1
            for name, values in info["climb"].items():
                final.setdefault(name, torch.zeros_like(values))
                final[name] = torch.where(finished, values, final[name])
        active &= ~finished
        if not active.any():
            break
    if active.any():
        raise RuntimeError("Some lanes never terminated")
    stack = {k: torch.stack(v, 1).cpu().numpy() for k, v in frames.items()}
    final = {k: v.float().cpu().numpy() for k, v in final.items()}
    return stack, end.cpu().numpy(), beds.cpu().numpy(), first_rut.cpu().numpy(), final


def main():
    parser = argparse.ArgumentParser(description="Record PROMISE rollouts for the climb report")
    parser.add_argument("--device", default="cuda:0")
    parser.add_argument("--num-envs", type=int, default=16)
    parser.add_argument("--seed", type=int, default=10001)
    parser.add_argument("--slope", type=float, default=30.0)
    parser.add_argument("--roughness", type=float, default=1.0)
    parser.add_argument("--output", type=Path, required=True)
    mode = parser.add_mutually_exclusive_group(required=True)
    mode.add_argument("--checkpoint", type=Path, help="Trusted model_N.pt to replay deterministically")
    mode.add_argument("--speed", type=float, help="Straight-drive wheel speed in rad/s")
    mode.add_argument("--pid", type=Path, help="PID lane keeper gains from lunar_rl.tune_pid")
    parser.add_argument("--max-wheel-speed", type=float, help="Wheel limit for --speed. A checkpoint sets its own.")
    parser.add_argument("--wavelength", type=float, help="Use the matrix's spectral terrain with this bump wavelength [m]")
    parser.add_argument("--height", type=float, default=0.19, help="RMS bump height for --wavelength [m]")
    args = parser.parse_args()
    limit = checkpoint_limit(args.checkpoint) or (pid_gains(args.pid)[0] if args.pid else None) or args.max_wheel_speed or 4.0
    if args.checkpoint and args.max_wheel_speed not in (None, limit):
        parser.error(f"The checkpoint was trained with --max-wheel-speed {limit:g}")
    if args.speed is not None and not 0 <= args.speed <= limit:
        parser.error(f"--speed must be between 0 and {limit:g} rad/s")
    cfg = task_cfg(args.device, args.num_envs, args.seed, slope=args.slope, roughness=args.roughness,
                   max_wheel_speed=limit)
    agent = ppo_cfg(args.device, args.seed, 1)
    task = LunarClimb(cfg)
    if args.wavelength:
        n = args.num_envs
        task.lane_terrain = torch.tensor([[args.slope, 0.0]] * n, device=task.device)
        task.lane_spectrum = torch.tensor([[args.height, args.wavelength]] * n, device=task.device)
    try:
        env = wrap_rsl_rl_env(task, agent)
        if args.checkpoint:
            runner = create_rsl_rl_runner(env, agent, None, inference=True)
            runner.load(str(args.checkpoint), map_location=args.device)
            policy = runner.get_inference_policy()
        elif args.pid:
            policy = LaneKeeper(pid_gains(args.pid)[1], env.num_envs, env.device, limit)
        else:
            targets = straight_action(args.speed, env.device, limit).expand(env.num_envs, -1)
            policy = lambda obs: targets  # noqa: E731
        frames, end, beds, first_rut, final = rollout(env, policy)
        # The scorer and the recorder must agree: both reset with the same seed.
        task.reset(seed=args.seed)
        initial = task.soil.bed.cpu().numpy()
        spectrum = task.spectrum_waves.cpu().numpy() if args.wavelength else None
        # Replay the first reset's draw so the renderer can extend each lane past the soil patch.
        generator = torch.Generator(device=task.device).manual_seed(args.seed)
        phases = 2 * np.pi * torch.rand((args.num_envs, 7), device=task.device, generator=generator)[:, 2:6]
        handles = task.handles
        args.output.parent.mkdir(parents=True, exist_ok=True)
        np.savez_compressed(
            args.output,
            q=frames["q"].astype(np.float32),
            command=frames["command"].astype(np.float32),
            action=frames["action"].astype(np.float32),
            wheel_speed=frames["wheel_speed"].astype(np.float32),
            wheel_load=frames["wheel_load"].astype(np.float32),
            wheel_slip=frames["wheel_slip"].astype(np.float32),
            reward=frames["reward"].astype(np.float32),
            end=end,
            bed=initial.reshape(-1, NX, NY).astype(np.float32),
            rutted=beds.reshape(-1, NX, NY).astype(np.float32),
            first_rut=first_rut.reshape(-1, NX, NY),
            phases=phases.cpu().numpy(),
            **({"spectrum": spectrum} if spectrum is not None else {}),
            joint_coord=json.dumps(handles.joint_coord),
            meta=json.dumps(
                {
                    "slope": args.slope,
                    "roughness": args.roughness,
                    "seed": args.seed,
                    "lanes": args.num_envs,
                    "step_dt": task.step_dt,
                    "max_wheel_speed": limit,
                    "wavelength": args.wavelength,
                    "height": args.height if args.wavelength else None,
                    "policy": str(args.checkpoint or args.pid or f"straight {args.speed} rad/s"),
                }
            ),
            **{f"final_{k}": v for k, v in final.items()},
        )
        print(json.dumps({"output": str(args.output), **{k: float(v.mean()) for k, v in final.items()}}))
    finally:
        task.close()


if __name__ == "__main__":
    main()
