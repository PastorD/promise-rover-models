"""CPU integration checks. Run python -m unittest lunar_rl.test_climb from the repo root."""

import tempfile
import unittest
from pathlib import Path
from types import SimpleNamespace

import torch
import warp as wp
from isaaclab_rl.entrypoints.backends.runner_rsl_rl import (
    create_rsl_rl_runner,
    wrap_rsl_rl_env,
)

from .env import GOAL, LunarClimb, task_cfg, wheel_action, wheel_target
from .pid import Gains, LaneKeeper
from .soil import CELL, ELASTIC, NY, X0, Y0, LunarSoil
from .train import initialize_drive, ppo_cfg, straight_action


class ContactTest(unittest.TestCase):
    def test_loading_slip_and_unload(self):
        model = SimpleNamespace(
            device=wp.get_device("cpu"), body_com=wp.zeros(6, dtype=wp.vec3, device="cpu")
        )
        soil = LunarSoil(model, [list(range(6))], [(0.26, 0.34)] * 6, 0.005)
        poses = torch.zeros(6, 7)
        poses[:, 6] = 1
        poses[:, 0] = torch.arange(6)
        poses[:, 2] = 1
        twists = torch.zeros(6, 6)
        forces = torch.zeros(6, 6)
        state = SimpleNamespace(
            body_q=wp.from_torch(poses, dtype=wp.transform),
            body_qd=wp.from_torch(twists, dtype=wp.spatial_vector),
            body_f=wp.from_torch(forces, dtype=wp.spatial_vector),
        )

        def contact(height, omega):
            forces.zero_()
            poses[0, 2] = height
            twists[0, 4] = omega
            soil.apply(state)
            return forces[0].clone()

        # One wheel penetrates 10 mm on level soil. Check the central column analytically.
        static = contact(0.25, 0)
        center = round(-X0 / CELL) * NY + round(-Y0 / CELL)
        depth = soil.history[0, center, 0].item()
        self.assertAlmostEqual(depth, 0.01 * (1 - (1400 / 0.34 + 820000) / ELASTIC), places=6)
        self.assertGreater(static[2], 0)
        self.assertLess(abs(static[0]), 1.0e-3)
        drive = contact(0.25, 2)
        self.assertGreater(drive[0], 0)
        self.assertLess(drive[4], 0)
        self.assertGreater(contact(0.25, 2)[0], drive[0])
        self.assertTrue((contact(0.5, 0) == 0).all())
        # Lifting the wheel clears shear memory but retains the rut.
        self.assertLess(abs(contact(0.25, 0)[0]), 1.0e-3)
        self.assertEqual(soil.history[0, center, 0].item(), depth)


class ClimbTest(unittest.TestCase):
    @classmethod
    def setUpClass(cls):
        torch.set_num_threads(1)
        cls.task = LunarClimb(task_cfg("cpu", 2, slope=25.0, roughness=1.0))
        cls.addClassCleanup(cls.task.close)

    def setUp(self):
        self.task.reset(seed=10001)

    def test_actor_inputs_and_seed(self):
        env = self.task
        initial = env._get_observations()
        self.assertEqual(set(initial), {"policy", "critic"})
        self.assertEqual(initial["policy"].shape, (2, 38))
        self.assertEqual(initial["critic"].shape, (2, 51))
        torch.testing.assert_close(initial["critic"][:, :38], initial["policy"])
        bed = env.soil.bed.clone()
        self.assertFalse(torch.equal(bed[0], bed[1]))
        # The actor ignores progress, height, world velocity, grade and soil.
        env.slope += 5.0
        env.base[:, [0, 2]] += 1.0
        env.twist[:, :, :3] += 1.0
        env.soil.bed.zero_()
        env.soil.history.fill_(0.01)
        moved = env._get_observations()
        torch.testing.assert_close(initial["policy"], moved["policy"])
        self.assertFalse(torch.equal(initial["critic"], moved["critic"]))
        # Lane offset is the only position the actor sees.
        env.base[:, 1] += 0.6
        torch.testing.assert_close(env._get_observations()["policy"][:, 37] - initial["policy"][:, 37],
                                   torch.full((2,), 0.5))
        env.reset(seed=10001)
        torch.testing.assert_close(bed, env.soil.bed)

    def test_rough_climb_and_independent_resets(self):
        env = self.task
        backend = env.sim.backend_manager.backend
        self.assertFalse(backend.solver.use_mujoco_cpu)
        self.assertGreater(backend.solver.mj_model.neq, 0)  # rocker coupling
        self.assertAlmostEqual(backend.model.gravity.numpy()[0, 2], -1.62, places=5)
        actions = torch.zeros(2, 7)
        actions[0, :6] = -1  # stopped, the second rover drives straight
        for step in range(1, env.max_episode_length + 1):
            obs, reward, ended, timeout, extras = env.step(actions)
            self.assertTrue(torch.isfinite(obs["policy"]).all() and torch.isfinite(reward).all())
            if step == 60:
                ruts = env.soil.history[:, :, 0].clone()
                self.assertTrue((ruts.amax(1) > 0.001).all())
            if step == 100:
                self.assertEqual(ended.tolist(), [True, False])
                self.assertTrue((env.soil.history[0] == 0).all())
                self.assertTrue((env.soil.history[1, :, 0] >= ruts[1]).all())
                self.assertGreater(env.base[1, 0], 2.0)
                self.assertGreater(env.base[1, 2], 1.1)
            if ended[1] or timeout[1]:
                self.assertTrue(extras["climb"]["success"][1])
                self.assertGreaterEqual(extras["climb"]["distance_m"][1], GOAL)
                self.assertEqual(env.episode_length_buf[1], 0)
                self.assertTrue((env.soil.history[1] == 0).all())
                break
        else:
            self.fail("No terminal transition")

    def test_timeout_and_steering(self):
        env = self.task
        env.episode_length_buf[0] = env.max_episode_length - 1
        _, _, ended, timeout, _ = env.step(torch.ones(2, 7))
        self.assertFalse(ended.any())
        self.assertEqual(timeout.tolist(), [True, False])
        torch.testing.assert_close(env.ctrl_v[1, env.drive], torch.full((6,), 0.2))
        torch.testing.assert_close(env.ctrl_p[1, env.joint_pos[:4]], torch.tensor([0.03, -0.03, 0.03, -0.03]))

    def test_baseline_speed(self):
        for speed in (0.0, 1.5, 3.0, 4.0):
            command = straight_action(speed, "cpu").expand(2, -1)
            for _ in range(21):
                self.task._pre_physics_step(command)
            torch.testing.assert_close(self.task.command[:, :6], torch.full((2, 6), speed))
            self.assertTrue((self.task.command[:, 6] == 0).all())

    def test_raised_wheel_limit(self):
        env = self.task
        original = env.cfg.max_wheel_speed
        self.addCleanup(setattr, env.cfg, "max_wheel_speed", original)
        env.cfg.max_wheel_speed = 8.0
        for speed in (0.0, 3.0, 6.0, 8.0):
            torch.testing.assert_close(wheel_target(wheel_action(speed, 8.0), 8.0), torch.tensor(speed))
            env.command.zero_()
            command = straight_action(speed, "cpu", 8.0).expand(2, -1)
            # The 4 rad/s² slew limit is unchanged, so 8 rad/s takes 40 steps from rest.
            for _ in range(41):
                env._pre_physics_step(command)
            torch.testing.assert_close(env.command[:, :6], torch.full((2, 6), speed))
        # At the 4 rad/s limit the curve is the original 3 + a - 2 min(a, 0)^2.
        a = torch.linspace(-1, 1, 9)
        torch.testing.assert_close(wheel_target(a), 3 + a - 2 * a.clamp_max(0).square())

    def test_pid_lane_keeper(self):
        env = self.task
        keeper = LaneKeeper(Gains(kp=2.0, kd=0.0, ky=0.0), 2, "cpu", 4.0)
        obs = env._get_observations()["policy"].clone()
        obs[:, 35] = torch.tensor([0.1, -0.1]).sin()  # heading left, then right
        obs[:, 36] = torch.tensor([0.1, -0.1]).cos() - 1
        obs[:, 5] = 0.0
        action = keeper(obs)
        # Steer back toward uphill, with every wheel at the limit.
        self.assertLess(action[0, 6], 0)
        self.assertGreater(action[1, 6], 0)
        torch.testing.assert_close(wheel_target(action[:, :6]), torch.full((2, 6), 4.0))
        # The integrator resets with each episode.
        keeper.integral.fill_(0.5)
        keeper.on_done(torch.tensor([True, False]))
        torch.testing.assert_close(keeper.integral, torch.tensor([0.0, 0.5]))

    def test_spectral_terrain(self):
        env = self.task
        self.addCleanup(setattr, env, "lane_spectrum", None)
        self.addCleanup(setattr, env, "lane_terrain", None)
        env.lane_terrain = torch.tensor([[0.0, 0.0], [0.0, 0.0]])
        env.lane_spectrum = torch.tensor([[0.05, 3.0], [0.05, 0.5]])
        env.reset(seed=3)
        x = env.soil.x[0, :, 0]
        bed = env.soil.bed.view(2, len(x), -1)[:, x > 2.6]
        # Same RMS height at both wavelengths, so only the frequency differs.
        torch.testing.assert_close(bed.std((1, 2)), torch.full((2,), 0.05), atol=0.012, rtol=0)
        slope = (bed[:, 1:] - bed[:, :-1]).abs().mean((1, 2))
        self.assertGreater(slope[1], 4 * slope[0])
        first = env.soil.bed.clone()
        env.reset(seed=4)
        self.assertFalse(torch.equal(first, env.soil.bed))  # new random waves on every reset seed

    def test_ppo_update_and_resume(self):
        cfg = ppo_cfg("cpu", 42, 1)
        cfg.num_steps_per_env = 16
        env = wrap_rsl_rl_env(self.task, cfg)
        with tempfile.TemporaryDirectory() as run:
            runner = create_rsl_rl_runner(env, cfg, run)
            initialize_drive(runner.alg.get_policy(), 4.0)
            torch.testing.assert_close(
                runner.get_inference_policy()(env.get_observations()),
                straight_action(4.0, "cpu").expand(2, -1),
            )
            before = [p.clone() for p in runner.alg.get_policy().parameters()]
            runner.learn(1)
            after = runner.get_inference_policy()
            self.assertTrue(
                any(not torch.equal(a, b) for a, b in zip(before, after.parameters(), strict=True))
            )
            steps = self.task.common_step_counter
            self.task.common_step_counter = 0
            resumed = create_rsl_rl_runner(env, cfg)
            resumed.load(str(Path(run) / "model_0.pt"), map_location="cpu")
            self.assertEqual(self.task.common_step_counter, steps)
            obs = env.get_observations()
            torch.testing.assert_close(resumed.get_inference_policy()(obs), after(obs))


if __name__ == "__main__":
    unittest.main()
