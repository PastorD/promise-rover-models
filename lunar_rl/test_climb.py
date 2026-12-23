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

from .env import GOAL, LunarClimb, task_cfg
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

    def test_proprioception_only_and_seed(self):
        env = self.task
        initial = env._get_observations()
        self.assertEqual(set(initial), {"policy"})
        self.assertEqual(initial["policy"].shape, (2, 35))
        bed = env.soil.bed.clone()
        self.assertFalse(torch.equal(bed[0], bed[1]))
        env.slope += 5.0
        env.base[:, :3] += 1.0
        env.twist[:, :, :3] += 1.0
        env.soil.bed.zero_()
        env.soil.history.fill_(0.01)
        torch.testing.assert_close(initial["policy"], env._get_observations()["policy"])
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
