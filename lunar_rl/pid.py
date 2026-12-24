"""Hand-tuned lane keeper: the naive full-speed drive plus a PID steering loop.

It reads the same signals as the learned actor: heading (sin, cos - 1), lane offset and the body yaw rate.
An outer loop turns the lane offset into a heading reference back toward the centreline. An inner PID
turns the heading error into a steering command. The wheels hold one speed, by default the limit. With
`differential` above zero, the wheels on the inside of the turn also slow down to help it.
"""

import json
from dataclasses import asdict, dataclass
from pathlib import Path

import torch

from .env import STEER_RANGE, STEP, wheel_action

# Observation layout, see LunarClimb._get_observations.
YAW_RATE, SIN_YAW, COS_YAW, LANE = 5, 35, 36, 37
LANE_SCALE = 1.2


@dataclass
class Gains:
    kp: float = 2.0  # steering rad per rad of heading error
    ki: float = 0.0  # steering rad per rad·s of integrated heading error
    kd: float = 0.3  # steering rad per rad/s of yaw rate
    ky: float = 0.4  # heading reference rad per m of lane offset
    max_heading: float = 0.35  # largest heading reference, rad
    differential: float = 0.0  # inside wheels lose this fraction of their speed at full steering
    speed: float | None = None  # wheel speed in rad/s, default the limit


def load(path):
    """Gains file written by lunar_rl.tune_pid: {"limit": rad/s, "gains": {...}}."""
    saved = json.loads(Path(path).read_text())
    return float(saved["limit"]), Gains(**saved["gains"])


def save(path, limit, gains, **extra):
    Path(path).parent.mkdir(parents=True, exist_ok=True)
    Path(path).write_text(json.dumps({"limit": limit, "gains": asdict(gains), **extra}, indent=1) + "\n")


class LaneKeeper:
    """Vectorized over lanes. Call it with observations, and with on_done after each step."""

    def __init__(self, gains, num_envs, device, limit):
        self.g, self.limit = gains, limit
        self.speed = limit if gains.speed is None else gains.speed
        self.integral = torch.zeros(num_envs, device=device)

    def on_done(self, done):
        self.integral[done.bool()] = 0.0

    def __call__(self, obs):
        o = obs["policy"] if not torch.is_tensor(obs) else obs
        g = self.g
        yaw = torch.atan2(o[:, SIN_YAW], o[:, COS_YAW] + 1.0)
        offset = o[:, LANE] * LANE_SCALE
        reference = -(g.ky * offset).clamp(-g.max_heading, g.max_heading)
        error = torch.atan2(torch.sin(yaw - reference), torch.cos(yaw - reference))
        steer = -(g.kp * error + g.ki * self.integral + g.kd * o[:, YAW_RATE])
        steer_action = (steer / STEER_RANGE).clamp(-1.0, 1.0)
        # Integrate only while the steering is not saturated, so the integrator cannot wind up.
        self.integral += torch.where(steer.abs() < STEER_RANGE, error * STEP, torch.zeros_like(error))
        self.integral.clamp_(-1.0, 1.0)
        # Positive steering turns left, so the left wheels are on the inside.
        left = self.speed * (1.0 - g.differential * steer_action.clamp_min(0.0))
        right = self.speed * (1.0 - g.differential * (-steer_action).clamp_min(0.0))
        drive = wheel_action(torch.stack((left, left, left, right, right, right), -1), self.limit)
        return torch.cat((drive, steer_action[:, None]), dim=-1)
