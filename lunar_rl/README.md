# PROMISE lunar climb

Train a straight uphill traverse from a standing start. Each rover must reach **8 m of horizontal progress within 30 s**. Compare the learned controller with straight drives at 3 and 4 rad/s on the same unseen lanes. The task runs headlessly and uses only proprioception.

## Run on CUDA

Run these commands from the repository root on Linux x86-64 with [uv](https://docs.astral.sh/uv/) and an NVIDIA driver compatible with CUDA 13.0. Keep this environment separate from the particle example in `newton_sim/`. The [pinned packages](requirements.txt) include Isaac Lab 3.1.0, Newton 1.9.0, MuJoCo Warp 4.1.0 and RSL-RL. Isaac Sim, ROS, USD conversion, a display and the donor meshes are unnecessary.

```bash
uv venv .build-rl --python 3.12
uv pip install --python .build-rl/bin/python --torch-backend cu130 -r lunar_rl/requirements.txt
source .build-rl/bin/activate
python -m lunar_rl.train --device cuda:0 --num-envs 256 --iterations 1000 --run-dir lunar_rl/runs/first
```

The first run compiles Warp kernels. Reduce `--num-envs` if memory is tight. A run directory must be new. Omit `--run-dir` to use a timestamp under `lunar_rl/runs/`. The runner saves arguments, TensorBoard events, checkpoints every 50 updates starting at index 0 and the last checkpoint. A default run collects 16,384,000 transitions. This is a training budget, with success measured separately.

```bash
tensorboard --logdir lunar_rl/runs
```

Watch `Climb/success`, `Climb/grade_deg`, `Climb/distance_m`, `Climb/elapsed_s` and `Climb/slip_mps`. These appear when episodes finish. To continue for another 200 PPO updates, load a trusted checkpoint into a new run.

```bash
python -m lunar_rl.train --resume lunar_rl/runs/first/model_999.pt --iterations 200
```

Resuming restores policy, critic, optimizer and curriculum step. It starts fresh episodes and restores the lane generator when the device type matches. Use the original terrain and curriculum options again if you changed them.

For a focused experiment on the steepest curriculum grade, initialize the actor's mean action at the 4 rad/s wheel limit. The rover still starts at rest and accelerates under the same slew limits. PPO can change all seven outputs from the first update.

```bash
python -m lunar_rl.train --slope 30 --roughness 1 --start-speed 4 --run-dir lunar_rl/runs/steep
```

By default RSL-RL initializes the network. With `--start-speed` (0–4 rad/s), the last layer starts with zero weights and biases set for straight driving at that speed. This option applies to new training runs and baselines. A loaded checkpoint supplies its own actions.

## Score on unseen terrain

```bash
for grade in 20 25 30; do
    python -m lunar_rl.train --baseline --slope "$grade" --num-envs 64 --seed 10001
    python -m lunar_rl.train --baseline --start-speed 4 --slope "$grade" --num-envs 64 --seed 10001
    python -m lunar_rl.train --evaluate lunar_rl/runs/first/model_999.pt --slope "$grade" --num-envs 64 --seed 10001
done
```

Use the same device, seed, lane count, slope and roughness for paired comparisons. Evaluation uses deterministic actions and scores the **first episode per lane** once. Its final JSON line reports the success fraction and means across all lanes, including failures. Compare success first, then time and load-weighted slip. Training defaults to seed 42. Scoring defaults to seed 10001, 25° and full roughness. Set `--slope` (0–35°) or `--roughness` (0–1) to fix either variable in training or evaluation. Use additional seeds for independent trials.

## Check on CPU

A CPU run uses the same MuJoCo Warp solver with CUDA graph capture disabled. In a fresh checkout or separate virtual environment, run

```bash
uv venv .build-rl-cpu --python 3.12
uv pip install --python .build-rl-cpu/bin/python --torch-backend cpu -r lunar_rl/requirements.txt
source .build-rl-cpu/bin/activate
python -m unittest -v lunar_rl.test_climb
python -m lunar_rl.train --device cpu --num-envs 4 --iterations 2 --run-dir lunar_rl/runs/smoke
python -m lunar_rl.train --device cpu --num-envs 4 --evaluate lunar_rl/runs/smoke/model_1.pt
```

Two updates check the training pipeline. They do not establish climbing performance. The tests also check contact forces, retained ruts, shear release, observation isolation, a rough 25° climb, per-world reset, timeouts, a real PPO update and checkpoint reload.

## What the policy controls

[The task](env.py) is an Isaac Lab `DirectRLEnv`. It replicates the existing [Newton rover loader](../newton_sim/rover.py) in independent worlds, retaining the URDF inertias, passive rocker-bogie, differential coupling and actuator limits. Gravity is 1.62 m/s². The policy runs at 20 Hz, with ten 5 ms physics substeps per decision.

| Signals | Meaning |
|---|---|
| 35 inputs to both networks | Body-frame unit gravity and angular velocity (6), wheel speeds (6), steering and suspension angles and rates (16), previous applied speed and steering targets (7). IMU and encoders are idealized. |
| 7 actions | Six drive corrections in front, middle, rear order on the left, then the right. One steering correction turns both front wheels together and countersteers the rear wheels. |
| Zero action | Drive straight at 3 rad/s. For drive correction `a` in [−1, 1], the target is `3 + a − 2 min(a, 0)²` rad/s. Commands range from stopped to 4 rad/s, with a 4 rad/s² slew limit. Steering range is ±0.12 rad with a 0.6 rad/s slew limit. |
| Reward | Forward progress per second less load-weighted wheel slip, cross-track error, command changes and a time cost. Reaching the goal earns 15 extra. Failure gives −10. |
| Termination | Success, excessive tilt, loss of clearance, leaving the ±1.2 m lane, rolling back past −1 m, numerical failure, or 5 s without 5 cm of new progress. At 30 s the episode times out. |

Position, absolute heading, linear velocity, soil data and terrain parameters are unavailable to both networks. There are no camera, lidar, terrain scans or lighting passes. The rover starts facing uphill. This task trains traction and stability on a known heading, with no route selection.

## Terrain and contact

The first 1.5 m are flat. A one-metre transition leads to the grade with oblique ripples and staggered bumps at roughly 0.55, 1.37 and 3 m longitudinal wavelengths. Each reset randomizes phases and soil stiffness (±15%). Over the first 25,600 policy steps per lane (400 PPO updates), the grade range rises from 6–12° to 22–30° and bump amplitudes rise from about 20–30% to 65–100%. Change the duration with `--curriculum-steps`. The surface changes only on reset.

[The Warp soil kernel](soil.py) runs before every Newton solver substep. Each wheel's tilted URDF cylinder samples vertical soil columns. Bekker–Wong pressure, elastic unloading and Janosi–Hanamoto shear use the [web lunar SCM parameters and references](../web/README.md#deformable-wheel-tracks). Forces and moments act on the wheel about its centre of mass. Permanent depressions survive following wheels. Shear history expires when contact breaks. Each reset clears only the affected worlds, including solver history.

For throughput, each world stores a 4 cm grid on a 14 × 6.8 m patch and samples just the wheel neighborhoods. The model smooths over individual grousers. SCM supplies all wheel support and traction. Rigid ground, rock collisions, chassis contact, berms and granular transport are omitted. This is an engineering approximation for controller development. A successful simulated ascent does not validate the soil model or predict flight performance.

[Isaac Lab Newton backend](https://isaac-sim.github.io/IsaacLab/v3.1.0/source/concepts/physics-backends/newton.html) · [Newton solver callbacks](https://isaac-sim.github.io/IsaacLab/v3.1.0/source/developer-tools/extending_newton_solvers.html)
