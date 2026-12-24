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

from .soil import SPECTRAL_SPREAD, SPECTRAL_WAVES, LunarSoil

STEP = 0.05
SUBSTEPS = 10
GOAL = 8.0
WHEEL_SLEW = 4.0  # rad/s²
STEER_RANGE = 0.35  # rad. Joints allow 1.4. Below 0.3 the rover cannot hold a 30 deg lane.
SUSPENSION = ("rocker_left_joint", "rocker_right_joint", "bogie_left_joint", "bogie_right_joint")


@configclass
class ClimbCfg(DirectRLEnvCfg):
    action_space = 7
    observation_space = 38
    state_space = 51
    decimation = 1
    episode_length_s = 30.0
    slope: float | None = None
    roughness: float | None = None
    curriculum_steps: int = 25600
    max_slope: float = 30.0
    max_roughness: float = 1.0
    # Wheel speed at action +1 [rad/s]. The URDF drive limit is 4. The 4 rad/s² slew limit is fixed.
    max_wheel_speed: float = 4.0
    # Cost on raw actions beyond ±1. Clipped actions otherwise let the mean drift past the
    # limit, where a wheel can no longer be trimmed by a small change in output.
    saturation_cost: float = 0.0


def wheel_target(delta, limit=4.0):
    """Wheel speed for drive actions in [-1, 1]: 0 is 3/4 of the limit, +1 the limit, -1 a full stop.

    With the 4 rad/s limit this is the original 3 + a - 2 min(a, 0)^2 rad/s.
    """
    return limit / 4.0 * (3.0 + delta - 2.0 * delta.clamp_max(0).square())


def wheel_action(speed, limit=4.0):
    """Inverse of wheel_target for speeds in [0, limit]."""
    u = 4.0 * torch.as_tensor(speed) / limit
    return torch.where(u >= 3.0, u - 3.0, (1.0 - torch.sqrt((25.0 - 8.0 * u).clamp_min(0))) / 4.0)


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
        self.roughness = torch.zeros_like(self.slope)
        self.strength = torch.ones_like(self.slope)
        self.total_slip = torch.zeros_like(self.slope)
        self.high_water = torch.zeros_like(self.slope)
        self.idle = torch.zeros_like(self.episode_length_buf)
        self.random = torch.Generator(device=self.device).manual_seed(cfg.seed)
        self.lane_terrain = None  # optional (num_envs, 2) tensor of fixed grade and roughness
        # Optional (num_envs, 2) tensor of RMS bump height [m] and dominant wavelength [m]. When set, lanes use
        # spectral_terrain with fresh random wave directions and phases on every reset. Grade comes from
        # lane_terrain[:, 0] or the configured slope.
        self.lane_spectrum = None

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
        # Grades rise from 6-12 deg to the 8 deg band below max_slope. Bump amplitudes
        # rise from 20-30% to 65-100% of max_roughness.
        grade = 6 + (self.cfg.max_slope - 14) * level + (6 + 2 * level) * u[:, 0]
        rough = (0.3 + (self.cfg.max_roughness - 0.3) * level) * (0.65 + 0.35 * u[:, 1])
        if self.cfg.slope is not None:
            grade.fill_(self.cfg.slope)
        if self.cfg.roughness is not None:
            rough.fill_(self.cfg.roughness)
        if self.lane_terrain is not None:
            # Per-lane fixed grade and roughness, for tuning a controller on several terrains at once.
            ids = torch.as_tensor(env_ids, device=self.device).long()
            grade = self.lane_terrain[ids, 0].clone()
            rough = self.lane_terrain[ids, 1].clone()
        self.slope[env_ids] = grade
        self.roughness[env_ids] = rough
        self.strength[env_ids] = 0.85 + 0.3 * u[:, 6]
        if self.lane_spectrum is not None:
            ids = torch.as_tensor(env_ids, device=self.device).long()
            height, wavelength = self.lane_spectrum[ids].unbind(-1)
            m = SPECTRAL_WAVES
            spread = torch.randn((len(ids), m), device=self.device, generator=self.random)
            angles = torch.rand((len(ids), 2, m), device=self.device, generator=self.random)
            wavenumber = 2 * math.pi / wavelength[:, None] * torch.exp(SPECTRAL_SPREAD * spread)
            self.roughness[env_ids] = height
            direction, phase = 2 * math.pi * angles[:, 0], 2 * math.pi * angles[:, 1]
            # Kept so a recorder can rebuild the surface beyond the soil patch for rendering.
            if not hasattr(self, "spectrum_waves") or self.spectrum_waves.shape[1] != m:
                self.spectrum_waves = torch.zeros((self.num_envs, m, 3), device=self.device)
            self.spectrum_waves[ids] = torch.stack((wavenumber, direction, phase), -1)
            self.soil.reset_spectral(env_ids, grade, height, wavenumber, direction, phase, self.strength[env_ids])
            return
        self.soil.reset(env_ids, grade, rough, 2 * math.pi * u[:, 2:6], self.strength[env_ids])

    def _pre_physics_step(self, actions):
        self.extras.pop("log", None)
        self.soil.loads.zero_()
        self.prev_x = self.base[:, 0].clone()
        self.excess = (actions.abs() - 1.0).clamp_min(0).square().sum(-1)
        actions = actions.clamp(-1.0, 1.0)
        drive = wheel_target(actions[:, :6], self.cfg.max_wheel_speed)
        target = torch.cat((drive, STEER_RANGE * actions[:, 6:]), dim=-1)
        self.change = target - self.command
        self.change[:, :6].clamp_(-WHEEL_SLEW * STEP, WHEEL_SLEW * STEP)
        self.change[:, 6].clamp_(-0.03, 0.03)
        self.command += self.change

    def _apply_action(self):
        self.ctrl_v[:, self.drive] = self.command[:, :6]
        self.ctrl_p[:, self.joint_pos[:4]] = self.command[:, 6:] * self.countersteer

    def _get_observations(self):
        rot = self.base[:, 3:]
        # The actor adds a heading and lane offset, as from a star tracker or visual
        # odometry. It never sees world velocity, grade, contacts or soil.
        x, y, z, w = rot.unbind(-1)
        yaw = torch.atan2(2 * (w * z + x * y), 1 - 2 * (y * y + z * z))
        policy = torch.cat(
            (
                quat_apply_inverse(rot, self.gravity),
                quat_apply_inverse(rot, self.twist[:, self.handles.base, 3:]),
                self.qd[:, self.drive] / self.cfg.max_wheel_speed,
                self.q[:, self.joint_pos],
                self.qd[:, self.joint_vel],
                self.command[:, :6] / self.cfg.max_wheel_speed,
                self.command[:, 6:] / STEER_RANGE,
                torch.stack((yaw.sin(), yaw.cos() - 1, self.base[:, 1] / 1.2), -1),
            ),
            dim=-1,
        )
        # The critic is used only in training. It also sees the terrain and wheel loads
        # so it can tell a hard lane from a bad action.
        load = self.soil.loads[..., 0] / (self.step_dt * 300.0)
        critic = torch.cat(
            (
                policy,
                quat_apply_inverse(rot, self.twist[:, self.handles.base, :3]),
                (self.base[:, :1] - GOAL / 2) / GOAL,
                torch.stack((self.slope / 30.0, self.roughness, self.strength - 1), -1),
                load,
            ),
            dim=-1,
        )
        return {"policy": policy, "critic": critic}

    def _get_dones(self):
        x, y, z = self.base[:, :3].unbind(-1)
        improved = x > self.high_water + 0.05
        self.idle.copy_(torch.where(improved, 0, self.idle + 1))
        self.high_water.copy_(torch.where(improved, x, self.high_water))
        up = 1.0 - 2.0 * self.base[:, 3:5].square().sum(-1)
        ramp = (x - 2.0).clamp_min(0) * torch.tan(torch.deg2rad(self.slope))
        bad = (~torch.isfinite(self.q).all(-1)) | (~torch.isfinite(self.qd).all(-1))
        # Causes can overlap. Each is logged as a fraction of finished episodes.
        self.causes = {
            "fail_numerical": bad,
            "fail_tilt": up < 0.57,
            "fail_clearance": z < ramp + 0.42,
            "fail_lane": y.abs() > 1.2,
            "fail_rollback": x < -1.0,
            "fail_stall": self.idle >= 100,
        }
        self.failed = torch.stack(list(self.causes.values())).any(0)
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
        q = self.base[:, 3:]
        yaw = torch.atan2(2 * (q[:, 3] * q[:, 2] + q[:, 0] * q[:, 1]), 1 - 2 * q[:, 1:3].square().sum(-1))
        # SCM shear saturates with slip, so a slower wheel loses thrust without gaining
        # traction. Keep the slip cost small enough not to trade climbing for it.
        reward = speed - 0.05 * slip - 0.12 * y.square() - 0.1 * yaw.square() - 0.2 * rough_control - 0.02
        reward = reward - self.cfg.saturation_cost * self.excess
        self.extras["climb"] = {
            "success": self.success,
            "distance_m": x.clone(),
            "grade_deg": self.slope.clone(),
            "elapsed_s": self.episode_length_buf * self.step_dt,
            "slip_mps": self.total_slip / self.episode_length_buf,
            **self.causes,
        }
        # Every failure costs the same, so stalling is never a safer choice than a lane exit.
        return torch.where(self.failed, -20.0, reward + 15.0 * self.success)
