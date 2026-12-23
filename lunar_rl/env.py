"""Headless Isaac Lab task with six independent drives and coordinated steering."""

import math

import newton
import torch
import warp as wp
from isaaclab.envs import DirectRLEnv, DirectRLEnvCfg
from isaaclab.scene import InteractiveSceneCfg
from isaaclab.sim import SimulationCfg
from isaaclab.utils import configclass
from isaaclab.utils.math import quat_apply_inverse
from isaaclab_newton.physics import (
    MJWarpSolverCfg,
    NewtonBuilderCfg,
    NewtonCfg,
    create_builder,
)

from newton_sim import rover

from .soil import LunarSoil

STEP = 0.05
SUBSTEPS = 10
GOAL = 8.0
STEER_RANGE = 0.12
SUSPENSION = ("rocker_left_joint", "rocker_right_joint", "bogie_left_joint", "bogie_right_joint")


@configclass
class ClimbCfg(DirectRLEnvCfg):
    action_space = 7
    observation_space = 35
    decimation = 1
    episode_length_s = 30.0
    slope: float | None = None
    roughness: float | None = None
    curriculum_steps: int = 25600


def task_cfg(device="cuda:0", num_envs=256, seed=42, **kwargs):
    cpu = device == "cpu"
    if not cpu and not torch.cuda.is_available():
        raise RuntimeError("CUDA is unavailable. For the CPU smoke test pass --device cpu.")
    physics = NewtonCfg(
        solver_cfg=MJWarpSolverCfg(
            use_mujoco_cpu=False,
            integrator="implicitfast",
            disable_contacts=True,
            iterations=20,
            ls_iterations=10,
        ),
        num_substeps=SUBSTEPS,
        use_cuda_graph=not cpu,
    )
    return ClimbCfg(
        seed=seed,
        scene=InteractiveSceneCfg(num_envs=num_envs, env_spacing=0.0),
        sim=SimulationCfg(dt=STEP, device=device, gravity=(0.0, 0.0, -1.62), physics=physics),
        **kwargs,
    )


class LunarClimb(DirectRLEnv):
    cfg: ClimbCfg

    def _setup_scene(self):
        # Independent Newton worlds share the same local coordinates. No rigid ground,
        # particle solver, USD conversion, rendering or perception pipeline is needed.
        builder = self.sim.get_or_create_backend(NewtonBuilderCfg(physics_cfg=self.cfg.sim.physics))
        proto = create_builder(self.cfg.sim.physics)
        start = wp.transform(wp.vec3(0.0, 0.0, rover.initial_base_height(0.0)), wp.quat_identity())
        self.handles = rover.add_promise(proto, start, wheel_soil_friction=0.7, visuals=False)
        self.wheel_ids = [self.handles.body[f"{name}_wheel"] for name in rover.WHEEL_ORDER]
        self.dimensions = []
        for body in self.wheel_ids:
            (shape,) = [s for s in proto.body_shapes[body] if proto.shape_type[s] == newton.GeoType.CYLINDER]
            radius, half_width = proto.shape_scale[shape][:2]
            self.dimensions.append((float(radius), 2 * float(half_width)))
        builder.replicate(proto, self.num_envs)

    def __init__(self, cfg, **kwargs):
        super().__init__(cfg, **kwargs)
        n = self.num_envs
        backend = self.sim.backend_manager.backend
        model, state = backend.model, backend.state_0
        if model.world_count != n or model.articulation_count != n:
            raise RuntimeError("Expected one PROMISE articulation per Newton world")
        self.articulations = wp.array([[i] for i in range(n)], dtype=wp.int32, device=self.device)
        stride = model.body_count // n
        wheels = [[i * stride + b for b in self.wheel_ids] for i in range(n)]
        self.soil = LunarSoil(model, wheels, self.dimensions, backend.solver_dt)
        self.sim.backend_manager.register_state_force_callback(self.soil.apply)

        # MJWarp steps in place. Keep zero-copy torch views for the whole rollout.
        self.q = wp.to_torch(state.joint_q).view(n, -1)
        self.qd = wp.to_torch(state.joint_qd).view(n, -1)
        self.home = self.q[0].clone()
        self.body = wp.to_torch(state.body_q).view(n, stride, 7)
        self.twist = wp.to_torch(state.body_qd).view(n, stride, 6)
        self.base = self.body[:, self.handles.base]
        self.ctrl_v = wp.to_torch(backend.control.joint_target_qd).view(n, -1)
        self.ctrl_p = wp.to_torch(backend.control.joint_target_q).view(n, -1)
        steer = tuple(f"{s}_steer_joint" for s in rover.STEER_ORDER)
        self.drive = [self.handles.joint_dof[f"{w}_wheel_joint"] for w in rover.WHEEL_ORDER]
        self.joint_pos = [self.handles.joint_coord[j] for j in (*steer, *SUSPENSION)]
        self.joint_vel = [self.handles.joint_dof[j] for j in (*steer, *SUSPENSION)]
        self.countersteer = torch.tensor([1.0, -1.0, 1.0, -1.0], device=self.device)
        self.gravity = torch.tensor([0.0, 0.0, -1.0], device=self.device).expand(n, 3)
        self.command = torch.zeros(n, 7, device=self.device)
        self.slope = torch.zeros(n, device=self.device)
        self.total_slip = torch.zeros_like(self.slope)
        self.high_water = torch.zeros_like(self.slope)
        self.idle = torch.zeros_like(self.episode_length_buf)
        self.random = torch.Generator(device=self.device).manual_seed(cfg.seed)

    def checkpoint(self):
        return {"steps": torch.tensor(self.common_step_counter), "generator": self.random.get_state()}

    def restore(self, saved):
        self.common_step_counter = int(saved["steps"])
        # CPU and CUDA generators use different state formats. When moving
        # between devices, keep the seed selected for the new run.
        if saved["generator"].numel() == self.random.get_state().numel():
            self.random.set_state(saved["generator"].cpu())

    def reset(self, seed=None, options=None):
        if seed is not None:
            self.random.manual_seed(seed)
        return super().reset(seed=seed, options=options)

    def _reset_idx(self, env_ids):
        if "climb" in self.extras:
            self.extras["log"] = {
                f"Climb/{name}": values[env_ids].float().mean()
                for name, values in self.extras["climb"].items()
            }
        super()._reset_idx(env_ids)
        self.q[env_ids] = self.home
        self.qd[env_ids] = 0
        self.ctrl_v[env_ids] = 0
        self.ctrl_p[env_ids] = 0
        self.command[env_ids] = 0
        self.high_water[env_ids] = 0
        self.total_slip[env_ids] = 0
        self.idle[env_ids] = 0
        mask = torch.zeros_like(self.reset_buf)
        mask[env_ids] = True
        self.sim.backend_manager.invalidate_fk(wp.from_torch(mask), self.articulations)
        # Phases and stiffness vary independently for every new lane. Curriculum
        # changes apply only on reset, never underneath a moving rover.
        u = torch.rand((len(env_ids), 7), device=self.device, generator=self.random)
        level = min(1.0, self.common_step_counter / self.cfg.curriculum_steps)
        grade = 6 + 16 * level + (6 + 2 * level) * u[:, 0]
        rough = (0.3 + 0.7 * level) * (0.65 + 0.35 * u[:, 1])
        if self.cfg.slope is not None:
            grade.fill_(self.cfg.slope)
        if self.cfg.roughness is not None:
            rough.fill_(self.cfg.roughness)
        self.slope[env_ids] = grade
        self.soil.reset(env_ids, grade, rough, 2 * math.pi * u[:, 2:6], 0.85 + 0.3 * u[:, 6])

    def _pre_physics_step(self, actions):
        self.extras.pop("log", None)
        self.soil.loads.zero_()
        self.prev_x = self.base[:, 0].clone()
        actions = actions.clamp(-1.0, 1.0)
        # Zero residual is the straight 3 rad/s controller. The extra quadratic
        # term on braking reaches a full stop at -1 while +1 reaches 4 rad/s.
        delta = actions[:, :6]
        drive = 3.0 + delta - 2.0 * delta.clamp_max(0).square()
        target = torch.cat((drive, STEER_RANGE * actions[:, 6:]), dim=-1)
        self.change = target - self.command
        self.change[:, :6].clamp_(-0.20, 0.20)
        self.change[:, 6].clamp_(-0.03, 0.03)
        self.command += self.change

    def _apply_action(self):
        self.ctrl_v[:, self.drive] = self.command[:, :6]
        self.ctrl_p[:, self.joint_pos[:4]] = self.command[:, 6:] * self.countersteer

    def _get_observations(self):
        rot = self.base[:, 3:]
        # Neither actor nor critic sees pose, world velocity, grade, contacts or soil.
        return {
            "policy": torch.cat(
                (
                    quat_apply_inverse(rot, self.gravity),
                    quat_apply_inverse(rot, self.twist[:, self.handles.base, 3:]),
                    self.qd[:, self.drive] / 4.0,
                    self.q[:, self.joint_pos],
                    self.qd[:, self.joint_vel],
                    self.command[:, :6] / 4.0,
                    self.command[:, 6:] / STEER_RANGE,
                ),
                dim=-1,
            )
        }

    def _get_dones(self):
        x, y, z = self.base[:, :3].unbind(-1)
        improved = x > self.high_water + 0.05
        self.idle.copy_(torch.where(improved, 0, self.idle + 1))
        self.high_water.copy_(torch.where(improved, x, self.high_water))
        up = 1.0 - 2.0 * self.base[:, 3:5].square().sum(-1)
        ramp = (x - 2.0).clamp_min(0) * torch.tan(torch.deg2rad(self.slope))
        bad = (~torch.isfinite(self.q).all(-1)) | (~torch.isfinite(self.qd).all(-1))
        self.failed = (
            bad | (up < 0.57) | (z < ramp + 0.42) | (y.abs() > 1.2) | (x < -1.0) | (self.idle >= 100)
        )
        self.success = (x >= GOAL) & ~self.failed
        return self.failed | self.success, self.episode_length_buf >= self.max_episode_length

    def _get_rewards(self):
        x, y = self.base[:, 0], self.base[:, 1]
        # Reward actual uphill progress. Wheel spin alone cannot earn progress.
        speed = (x - self.prev_x) / self.step_dt
        load, scrub = self.soil.loads.sum(1).unbind(-1)
        slip = scrub / load.clamp_min(1.0e-6)
        self.total_slip += slip
        rough_control = self.change[:, :6].square().mean(-1) + 40 * self.change[:, 6].square()
        reward = speed - 0.25 * slip - 0.12 * y.square() - 0.2 * rough_control - 0.02
        self.extras["climb"] = {
            "success": self.success,
            "distance_m": x.clone(),
            "grade_deg": self.slope.clone(),
            "elapsed_s": self.episode_length_buf * self.step_dt,
            "slip_mps": self.total_slip / self.episode_length_buf,
        }
        return torch.where(self.failed, -10.0, reward + 15.0 * self.success)
