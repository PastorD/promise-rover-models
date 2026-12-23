"""Run with python -m lunar_rl.train from the repository root."""

import argparse
import json
import math
from datetime import datetime
from pathlib import Path

import torch
from isaaclab_rl.entrypoints.backends.runner_rsl_rl import (
    create_rsl_rl_runner,
    wrap_rsl_rl_env,
)
from isaaclab_rl.rsl_rl import (
    RslRlMLPModelCfg,
    RslRlOnPolicyRunnerCfg,
    RslRlPpoAlgorithmCfg,
)

from .env import LunarClimb, task_cfg

RUNS = Path(__file__).parent / "runs"


def ppo_cfg(device, seed, iterations):
    net = {"hidden_dims": [128, 128, 64], "activation": "elu", "obs_normalization": False}
    return RslRlOnPolicyRunnerCfg(
        device=device,
        seed=seed,
        num_steps_per_env=64,
        max_iterations=iterations,
        save_interval=50,
        experiment_name="promise_lunar_climb",
        init_at_random_ep_len=False,
        obs_groups={"actor": ["policy"], "critic": ["policy"]},
        clip_actions=1.0,
        actor=RslRlMLPModelCfg(
            **net, distribution_cfg=RslRlMLPModelCfg.GaussianDistributionCfg(init_std=0.45, std_type="log")
        ),
        critic=RslRlMLPModelCfg(**net),
        algorithm=RslRlPpoAlgorithmCfg(
            num_learning_epochs=5,
            num_mini_batches=4,
            learning_rate=3.0e-4,
            schedule="adaptive",
            gamma=0.995,
            lam=0.95,
            entropy_coef=0.003,
            desired_kl=0.01,
            max_grad_norm=1.0,
            value_loss_coef=1.0,
            use_clipped_value_loss=True,
            clip_param=0.2,
        ),
    )


def straight_action(speed, device):
    """Invert the task's wheel target curve, including its quadratic braking term."""
    correction = speed - 3.0 if speed >= 3.0 else (1.0 - math.sqrt(25.0 - 8.0 * speed)) / 4.0
    return torch.tensor([correction] * 6 + [0.0], device=device)


@torch.no_grad()
def initialize_drive(actor, speed):
    """Start exploration around the same command used by the straight-line benchmark."""
    output = actor.mlp[-1]
    output.weight.zero_()
    output.bias.copy_(straight_action(speed, output.bias.device))


@torch.inference_mode()
def evaluate(env, policy):
    """Score each initial lane exactly once, regardless of the order in which rovers finish."""
    obs = env.get_observations()
    active = torch.ones(env.num_envs, device=env.device, dtype=torch.bool)
    results = {}
    for _ in range(env.max_episode_length):
        obs, _, done, info = env.step(policy(obs))
        finished = active & done.bool()
        for name, values in info["climb"].items():
            if name not in results:
                results[name] = torch.zeros_like(values)
            results[name] = torch.where(finished, values, results[name])
        active &= ~finished
        if not active.any():
            break
    if active.any():
        raise RuntimeError("Some lanes never terminated")
    return {"lanes": env.num_envs, **{key: t.float().mean().item() for key, t in results.items()}}


def main():
    parser = argparse.ArgumentParser(description="Train or score PROMISE on rough lunar slopes with PPO")
    parser.add_argument("--device", default="cuda:0", help="cuda:0 or cpu. Both run MuJoCo Warp.")
    parser.add_argument("--num-envs", type=int, help="Parallel lanes, default 256 CUDA or 4 CPU")
    parser.add_argument("--iterations", type=int, default=1000, help="Additional PPO updates, 64 steps each")
    parser.add_argument("--seed", type=int, help="Default 42 training, 10001 evaluation")
    parser.add_argument(
        "--slope", type=float, help="Fix grade in degrees, default curriculum or 25 for evaluation"
    )
    parser.add_argument("--roughness", type=float, help="Fix bump amplitude multiplier from 0 to 1")
    parser.add_argument(
        "--curriculum-steps", type=int, default=25600, help="Steps per world to reach 22–30 degrees"
    )
    parser.add_argument("--run-dir", type=Path, help="New training directory for logs and checkpoints")
    parser.add_argument(
        "--start-speed",
        type=float,
        help="Straight wheel speed in rad/s for the baseline or initial policy mean",
    )
    mode = parser.add_mutually_exclusive_group()
    mode.add_argument("--resume", type=Path, help="Continue training from a trusted model_N.pt")
    mode.add_argument("--evaluate", type=Path, help="Score a trusted checkpoint on fresh lanes")
    mode.add_argument("--baseline", action="store_true", help="Score a straight controller, default 3 rad/s")
    args = parser.parse_args()
    scoring = args.evaluate is not None or args.baseline
    if args.num_envs is None:
        args.num_envs = 4 if args.device == "cpu" else 256
    if args.seed is None:
        args.seed = 10001 if scoring else 42
    if args.start_speed is not None:
        if not 0.0 <= args.start_speed <= 4.0:
            parser.error("--start-speed must be between 0 and 4 rad/s")
        if args.resume or args.evaluate:
            parser.error("--start-speed applies only to a new policy or --baseline")
    if args.slope is not None and not 0 <= args.slope <= 35:
        parser.error("--slope must be between 0 and 35 degrees")
    if args.roughness is not None and not 0 <= args.roughness <= 1:
        parser.error("--roughness must be between 0 and 1")
    if min(args.num_envs, args.iterations, args.curriculum_steps) < 1:
        parser.error("Environment, iteration and curriculum step counts must be positive")
    if scoring:
        if args.slope is None:
            args.slope = 25.0
        if args.roughness is None:
            args.roughness = 1.0
    if args.device == "cpu":
        torch.set_num_threads(1)
    cfg = task_cfg(
        args.device,
        args.num_envs,
        args.seed,
        slope=args.slope,
        roughness=args.roughness,
        curriculum_steps=args.curriculum_steps,
    )
    agent = ppo_cfg(args.device, args.seed, args.iterations)
    run = None
    if not scoring:
        run = args.run_dir or RUNS / datetime.now().strftime("%Y%m%d-%H%M%S")
        run.mkdir(parents=True, exist_ok=False)
        (run / "arguments.json").write_text(json.dumps(vars(args), default=str, indent=2) + "\n")
    task = LunarClimb(cfg)
    try:
        env = wrap_rsl_rl_env(task, agent)
        if args.baseline:
            speed = args.start_speed if args.start_speed is not None else 3.0
            targets = straight_action(speed, env.device).expand(env.num_envs, -1)
            print(json.dumps({"baseline_rad_s": speed, **evaluate(env, lambda obs: targets)}))
            return
        runner = create_rsl_rl_runner(env, agent, str(run) if run else None, inference=scoring)
        if args.evaluate:
            runner.load(str(args.evaluate), map_location=args.device)
            print(json.dumps(evaluate(env, runner.get_inference_policy())))
            return
        if args.resume:
            runner.load(str(args.resume), map_location=args.device)
            runner.current_learning_iteration += 1  # saved index is the last completed update
            env.reset()
        elif args.start_speed is not None:
            initialize_drive(runner.alg.get_policy(), args.start_speed)
        runner.learn(num_learning_iterations=args.iterations, init_at_random_ep_len=False)
        print(f"Checkpoint saved to {run / f'model_{runner.current_learning_iteration}.pt'}")
    finally:
        task.close()


if __name__ == "__main__":
    main()
