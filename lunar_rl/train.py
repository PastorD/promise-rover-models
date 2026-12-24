"""Run with python -m lunar_rl.train from the repository root."""

import argparse
import json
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

from .env import LunarClimb, task_cfg, wheel_action, wheel_target
from .pid import LaneKeeper
from .pid import load as pid_gains

RUNS = Path(__file__).parent / "runs"


def ppo_cfg(device, seed, iterations, clip=True):
    net = {"hidden_dims": [128, 128, 64], "activation": "elu", "obs_normalization": False}
    return RslRlOnPolicyRunnerCfg(
        device=device,
        seed=seed,
        num_steps_per_env=64,
        max_iterations=iterations,
        save_interval=50,
        experiment_name="promise_lunar_climb",
        init_at_random_ep_len=False,
        obs_groups={"actor": ["policy"], "critic": ["critic"]},
        # Without clipping the task clamps actions itself and can see how far they overshoot.
        clip_actions=1.0 if clip else None,
        # With the mean at the 4 rad/s limit, clipped samples cost nothing, so any entropy
        # bonus inflates the noise until steering jitter drives rovers out of the lane.
        # The upper bound is only a guard. A clamped log-std receives no gradient.
        actor=RslRlMLPModelCfg(
            **net,
            distribution_cfg=RslRlMLPModelCfg.GaussianDistributionCfg(
                init_std=0.45, std_type="log", std_range=(0.05, 0.6)
            ),
        ),
        critic=RslRlMLPModelCfg(**net),
        algorithm=RslRlPpoAlgorithmCfg(
            num_learning_epochs=5,
            num_mini_batches=4,
            # The adaptive schedule raised the rate past 7e-3 once the KL became small,
            # and one such update locked in a steering bias that left every lane.
            learning_rate=3.0e-4,
            schedule="fixed",
            gamma=0.995,
            lam=0.95,
            entropy_coef=0.0,
            desired_kl=0.01,
            max_grad_norm=1.0,
            value_loss_coef=1.0,
            use_clipped_value_loss=True,
            clip_param=0.2,
        ),
    )


def straight_action(speed, device, limit=4.0):
    """Invert the task's wheel target curve, including its quadratic braking term."""
    correction = float(wheel_action(float(speed), limit))
    return torch.tensor([correction] * 6 + [0.0], device=device)


def checkpoint_limit(path):
    """Wheel speed limit a checkpoint was trained with, from its arguments.json or the 4 rad/s default."""
    if path is None:
        return None
    saved = Path(path).parent / "arguments.json"
    if saved.exists():
        return float(json.loads(saved.read_text()).get("max_wheel_speed") or 4.0)
    return 4.0


@torch.no_grad()
def initialize_drive(actor, speed, limit=4.0):
    """Start exploration around the same command used by the straight-line benchmark."""
    output = actor.mlp[-1]
    output.weight.zero_()
    output.bias.copy_(straight_action(speed, output.bias.device, limit))


@torch.inference_mode()
def evaluate(env, policy, on_done=None):
    """Score each initial lane exactly once, regardless of the order in which rovers finish."""
    obs = env.get_observations()
    active = torch.ones(env.num_envs, device=env.device, dtype=torch.bool)
    results = {}
    for _ in range(env.max_episode_length):
        obs, _, done, info = env.step(policy(obs))
        if on_done is not None:
            on_done(done)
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
    parser.add_argument("--roughness", type=float, help="Fix bump amplitude multiplier from 0 to 2")
    parser.add_argument(
        "--curriculum-steps", type=int, default=25600, help="Steps per world to reach the final terrain"
    )
    parser.add_argument(
        "--max-slope", type=float, default=30.0, help="Steepest curriculum grade in degrees, 14 to 40"
    )
    parser.add_argument(
        "--max-roughness", type=float, default=1.0, help="Largest curriculum bump multiplier, 0.3 to 2"
    )
    parser.add_argument(
        "--max-wheel-speed",
        type=float,
        help="Wheel speed limit in rad/s, default 4 (URDF). A checkpoint restores its own limit.",
    )
    parser.add_argument(
        "--saturation-cost",
        type=float,
        default=0.0,
        help="Reward cost on the squared excess of raw actions beyond ±1, default 0",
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
    mode.add_argument("--pid", type=Path, help="Score the PID lane keeper with gains from lunar_rl.tune_pid")
    parser.add_argument(
        "--fixed-wheels",
        type=float,
        help="With --evaluate, keep the learned steering but hold all six wheels at this speed in rad/s",
    )
    parser.add_argument(
        "--mean-wheels",
        action="store_true",
        help="With --evaluate, give all six wheels the mean of the policy's six wheel speeds at each step",
    )
    args = parser.parse_args()
    scoring = args.evaluate is not None or args.baseline or args.pid is not None
    if args.num_envs is None:
        args.num_envs = 4 if args.device == "cpu" else 256
    if args.seed is None:
        args.seed = 10001 if scoring else 42
    trained_limit = checkpoint_limit(args.resume or args.evaluate) if not args.pid else pid_gains(args.pid)[0]
    if trained_limit is not None:
        if args.max_wheel_speed not in (None, trained_limit):
            parser.error(f"The checkpoint was trained with --max-wheel-speed {trained_limit:g}")
        args.max_wheel_speed = trained_limit
    if args.max_wheel_speed is None:
        args.max_wheel_speed = 4.0
    if not 1.0 <= args.max_wheel_speed <= 12.0:
        parser.error("--max-wheel-speed must be between 1 and 12 rad/s")
    limit = args.max_wheel_speed
    if args.pid and (args.start_speed is not None or args.fixed_wheels is not None or args.mean_wheels):
        parser.error("--pid takes its wheel speed from the gains file")
    if args.start_speed is not None:
        if not 0.0 <= args.start_speed <= limit:
            parser.error(f"--start-speed must be between 0 and {limit:g} rad/s")
        if args.resume or args.evaluate:
            parser.error("--start-speed applies only to a new policy or --baseline")
    if args.fixed_wheels is not None and (args.evaluate is None or not 0.0 <= args.fixed_wheels <= limit):
        parser.error(f"--fixed-wheels needs --evaluate and a speed between 0 and {limit:g} rad/s")
    if args.mean_wheels and (args.evaluate is None or args.fixed_wheels is not None):
        parser.error("--mean-wheels needs --evaluate and cannot be combined with --fixed-wheels")
    if args.slope is not None and not 0 <= args.slope <= 40:
        parser.error("--slope must be between 0 and 40 degrees")
    if args.roughness is not None and not 0 <= args.roughness <= 2:
        parser.error("--roughness must be between 0 and 2")
    if not 14 <= args.max_slope <= 40:
        parser.error("--max-slope must be between 14 and 40 degrees")
    if not 0.3 <= args.max_roughness <= 2:
        parser.error("--max-roughness must be between 0.3 and 2")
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
        max_slope=args.max_slope,
        max_roughness=args.max_roughness,
        max_wheel_speed=limit,
        saturation_cost=args.saturation_cost,
    )
    agent = ppo_cfg(args.device, args.seed, args.iterations, clip=args.saturation_cost == 0)
    run = None
    if not scoring:
        run = args.run_dir or RUNS / datetime.now().strftime("%Y%m%d-%H%M%S")
        run.mkdir(parents=True, exist_ok=False)
        (run / "arguments.json").write_text(json.dumps(vars(args), default=str, indent=2) + "\n")
    task = LunarClimb(cfg)
    try:
        env = wrap_rsl_rl_env(task, agent)
        if args.pid:
            _, gains = pid_gains(args.pid)
            keeper = LaneKeeper(gains, env.num_envs, env.device, limit)
            print(json.dumps({"pid": str(args.pid), **evaluate(env, keeper, on_done=keeper.on_done)}))
            return
        if args.baseline:
            speed = args.start_speed if args.start_speed is not None else 3.0
            targets = straight_action(speed, env.device, limit).expand(env.num_envs, -1)
            print(json.dumps({"baseline_rad_s": speed, **evaluate(env, lambda obs: targets)}))
            return
        runner = create_rsl_rl_runner(env, agent, str(run) if run else None, inference=scoring)
        if args.evaluate:
            runner.load(str(args.evaluate), map_location=args.device)
            policy = runner.get_inference_policy()
            if args.fixed_wheels is not None:
                # Ablation: does the policy gain anything from its per-wheel speeds?
                drive = straight_action(args.fixed_wheels, env.device, limit)[:6]
                learned = policy

                def policy(obs):
                    return torch.cat((drive.expand(env.num_envs, -1), learned(obs)[:, 6:]), dim=-1)

            elif args.mean_wheels:
                # Ablation: same overall wheel speed as the policy, no differences between wheels.
                learned = policy

                def policy(obs):
                    actions = learned(obs).clamp(-1.0, 1.0)
                    speed = wheel_target(actions[:, :6], limit).mean(-1, keepdim=True)
                    return torch.cat((wheel_action(speed, limit).expand(-1, 6), actions[:, 6:]), dim=-1)

            print(json.dumps(evaluate(env, policy)))
            return
        if args.resume:
            runner.load(str(args.resume), map_location=args.device)
            runner.current_learning_iteration += 1  # saved index is the last completed update
            env.reset()
        elif args.start_speed is not None:
            initialize_drive(runner.alg.get_policy(), args.start_speed, limit)
        runner.learn(num_learning_iterations=args.iterations, init_at_random_ep_len=False)
        print(f"Checkpoint saved to {run / f'model_{runner.current_learning_iteration}.pt'}")
    finally:
        task.close()


if __name__ == "__main__":
    main()
