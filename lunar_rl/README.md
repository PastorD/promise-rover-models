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

## Steeper, rougher terrain and the report

The [report](report/index.html) uses the shipped checkpoint [`report/policy.pt`](report/policy.pt) (update 1,999, [arguments](report/arguments.json)). It compares the learned policy with the naive drive (all six wheels at 4 rad/s, no steering) on the same unseen lanes. It includes videos, top-view paths, a grade sweep, failure causes and training logs. On 128 fresh lanes per cell, the learned policy reaches 8 m on every lane at 28° and roughness ×1.5, against 70% for the naive drive. At 30° and roughness ×1 the figures are 87% against 63%. Neither controller climbs 32°.

The policy can set each wheel's speed, but it barely uses that. Five wheels stay at the 4 rad/s limit almost all the time. The rear-left wheel slows in 17% of steps, nearly always during right turns, and that partly cancels the turn. With the learned steering kept and all six wheels held at 4 rad/s (`--evaluate … --fixed-wheels 4`, the `steer_only` rows in `sweep.json`), success matches the full policy within sampling noise. The gain over the naive drive comes from steering. The report shows each wheel's command and measured speed, and the videos carry a live per-wheel gauge.

To rebuild the report, train on the harder curriculum, score, record and render:

```bash
python -m lunar_rl.train --num-envs 1024 --iterations 2000 --start-speed 4 \
    --max-slope 32 --max-roughness 1.5 --curriculum-steps 64000 --run-dir lunar_rl/runs/steep_rough
cp lunar_rl/runs/steep_rough/model_1999.pt lunar_rl/report/policy.pt
python -m lunar_rl.sweep --checkpoint lunar_rl/report/policy.pt --lanes 128 --output lunar_rl/report/sweep.json
python -m lunar_rl.record --speed 4 --slope 28 --roughness 1.5 --num-envs 16 --output lunar_rl/report/naive.npz
python -m lunar_rl.record --checkpoint lunar_rl/report/policy.pt --slope 28 --roughness 1.5 \
    --num-envs 16 --output lunar_rl/report/learned.npz
for p in naive learned; do
    MUJOCO_GL=egl python -m lunar_rl.render lunar_rl/report/$p.npz --lanes 0 1 11 13 \
        --output lunar_rl/report/$p.mp4 --poster lunar_rl/report/$p.png
done
python -m lunar_rl.report --run lunar_rl/runs/steep_rough --checkpoint lunar_rl/report/policy.pt \
    --sweep lunar_rl/report/sweep.json --naive-video lunar_rl/report/naive.mp4 --learned-video lunar_rl/report/learned.mp4 \
    --naive-recording lunar_rl/report/naive.npz --learned-recording lunar_rl/report/learned.npz \
    --video-lanes 0 1 11 13 --trace-lane 1 --output lunar_rl/report/index.html
```

On an RTX 3080 Ti, training takes about 20 minutes at roughly 110,000 steps per second. `record` replays one deterministic episode per lane on the scorer's terrain. `render` draws those Newton states with the MuJoCo meshes on the SCM heightfield and needs EGL and ffmpeg. Lanes 0, 1, 11 and 13 were picked to show the naive failures. The path plots in the report include all 16 recorded lanes.

### Raised wheel speed limit

A second report, [report_fast_wheels](report_fast_wheels/index.html), retrains with `--max-wheel-speed 8`, twice the URDF drive limit. The 4 rad/s² acceleration limit and 80 N·m torque limit are unchanged. On 128 unseen lanes at 30° and roughness ×1.5, the new policy reaches 8 m on 89% of lanes. The 4 rad/s policy reaches none, and straight drives reach 36% at 8 rad/s and 1% at 4 rad/s. At 32° and roughness ×1 it reaches 73%, against 61% for the 8 rad/s straight drive and 0% for the 4 rad/s policy. Neither policy climbs 34°, or 32° at ×1.5.

This policy does vary individual wheel speeds. It keeps a wheel below 7 rad/s in about half of all steps. The effect on climbing is small, which a paired test on 384 lanes shows. Making all six wheels equal at the policy's own mean speed costs 6.5 points of success at 32° ×1 and nothing at 30° ×1.5. Locking all wheels at 8 rad/s costs 6.5 points at 30° ×1.5 and nothing at 32° ×1. Steering and the higher wheel speed account for most of the gain.

```bash
python -m lunar_rl.train --num-envs 1024 --iterations 2000 --max-wheel-speed 8 --start-speed 6 --saturation-cost 0.1 \
    --max-slope 34 --max-roughness 1.5 --curriculum-steps 64000 --run-dir lunar_rl/runs/fast_wheels
```

The rest of the pipeline appears in the report's Reproduce section. It adds the `naive_fast` and `mean_wheels` policies to `sweep.py` and a paired test in `lunar_rl.paired`. `--saturation-cost` stops clipping actions before PPO and instead penalizes raw outputs beyond ±1. A checkpoint's wheel limit is read from the `arguments.json` next to it, so `--evaluate` and `record` use the right limit automatically.

### PID lane keeper baseline

The [PID report](report_pid/index.html) asks whether the naive drive matches the learned policies once it gets a steering loop. The loop reads the same heading, lane offset and yaw rate as the learned actor and keeps every wheel at the limit. `lunar_rl.tune_pid` tunes seven gains by random search, on lanes from seed 777 rather than the scoring seed. That takes about 10 minutes per wheel limit. Paired results, from 384 lanes over 3 seeds:

| Limit, terrain | PID | Learned |
|---|---|---|
| 8 rad/s, 30° ×1.5 | 98% | 88% |
| 8 rad/s, 32° ×1 | 98% | 77% |
| 4 rad/s, 30° ×1 | 99% | 90% |
| 4 rad/s, 28° ×1.5 | 99% | 99% |

The PID matches or beats the learned policy everywhere, with p < 0.001 where they differ. A plain PD heading hold does almost as well, and halving or doubling any gain keeps success at 95% or more. A heading bias of 0.1 rad, however, drives the rover out of nearly every lane. On this task, the learned policies' gain over the naive drive was lane keeping, and a classical loop does that better.

```bash
for L in 4 8; do python -m lunar_rl.tune_pid --max-wheel-speed $L --output lunar_rl/report_pid/gains_$L.json; done
python -m lunar_rl.train --pid lunar_rl/report_pid/gains_8.json --slope 30 --roughness 1.5 --num-envs 128
```

The report's Reproduce section lists the sweep, paired test, robustness study, recordings and renders. `--pid` also works with `lunar_rl.record`, `lunar_rl.sweep` (`pid_4`, `pid_8`) and `lunar_rl.paired`.

### Grade and terrain frequency matrix

The [matrix report](report_matrix/index.html) scores all six controllers on an 8 × 6 grid. Grade runs from 0° to 34°. The roughness axis is the bump wavelength, from 4 m to 1 m at a fixed 19 cm RMS height, so rougher means more frequent bumps, not taller ones. Each cell averages 5 runs with independent random terrain, 160 lanes in total. The axes end where no controller climbs more than half the lanes: 1% at 34° and 29% at 1 m on flat ground.

Mean success over all 48 cells:

| Controller | Success |
|---|---|
| PID, 4 rad/s | 43% |
| PID, 8 rad/s | 41% |
| Learned, 8 rad/s | 37% |
| Learned, 4 rad/s | 32% |
| Naive, 4 rad/s | 28% |
| Naive, 8 rad/s | 28% |

The wheel limit trades off between the axes. The 4 rad/s PID is best on rough, gentle terrain, where faster wheels knock the rover out of the lane more often. The 8 rad/s controllers are best on steep, smooth terrain.

```bash
python -m lunar_rl.matrix --grades 0 6 12 18 22 26 30 34 --wavelengths 4 3 2 1.5 1.25 1 --height 0.19 \
    --lanes 32 --seeds 10001 20001 30001 40001 50001 --output lunar_rl/report_matrix/matrix.json
python -m lunar_rl.report_matrix --matrix lunar_rl/report_matrix/matrix.json
```

The frequency-controlled surface is `soil.spectral_terrain`, with 12 random sinusoids of equal amplitude. Setting `LunarClimb.lane_spectrum` enables it per lane. The full matrix takes about 35 minutes on an RTX 3080 Ti.

With uv 0.9, also pass `"hydra-core>=1.4.0rc3" "omegaconf>=2.4.1rc1"` to `uv pip install`. Isaac Lab 3.1.0 depends on these prereleases, and this uv version will not select a prerelease it pulls in only as a dependency.

## Score on unseen terrain

```bash
for grade in 20 25 30; do
    python -m lunar_rl.train --baseline --slope "$grade" --num-envs 64 --seed 10001
    python -m lunar_rl.train --baseline --start-speed 4 --slope "$grade" --num-envs 64 --seed 10001
    python -m lunar_rl.train --evaluate lunar_rl/runs/first/model_999.pt --slope "$grade" --num-envs 64 --seed 10001
done
```

Use the same device, seed, lane count, slope and roughness for paired comparisons. Evaluation uses deterministic actions and scores the **first episode per lane** once. Its final JSON line reports the success fraction and means across all lanes, including failures. Compare success first, then time and load-weighted slip. Training defaults to seed 42. Scoring defaults to seed 10001, 25° and full roughness. Set `--slope` (0–40°) or `--roughness` (0–2) to fix either variable in training or evaluation. Use additional seeds for independent trials.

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
| 38 actor inputs | Body-frame unit gravity and angular velocity (6), wheel speeds (6), steering and suspension angles and rates (16), previous applied speed and steering targets (7), heading as sin and cos − 1 (2) and lane offset (1). IMU, encoders, heading and offset are idealized. Heading and offset stand in for a star tracker or visual odometry. |
| 51 critic inputs | The actor inputs plus body linear velocity (3), progress (1), grade, roughness and soil stiffness (3) and the six wheel normal loads (6). The critic is used only in training. |
| 7 actions | Six drive corrections in front, middle, rear order on the left, then the right. One steering correction turns both front wheels together and countersteers the rear wheels. |
| Zero action | Drive straight at 3 rad/s. For drive correction `a` in [−1, 1], the target is `3 + a − 2 min(a, 0)²` rad/s. Commands range from stopped to 4 rad/s, with a 4 rad/s² slew limit. Steering range is ±0.35 rad with a 0.6 rad/s slew limit. |
| Reward | Forward progress per second less load-weighted wheel slip (0.05), squared cross-track error (0.12), squared heading (0.1), command changes and a time cost. Reaching the goal earns 15 extra. Any failure gives −20. |
| Termination | Success, excessive tilt, loss of clearance, leaving the ±1.2 m lane, rolling back past −1 m, numerical failure, or 5 s without 5 cm of new progress. At 30 s the episode times out. |

The actor never sees progress along the slope, height, linear velocity, soil data or terrain parameters. There are no camera, lidar, terrain scans or lighting passes. The rover starts facing uphill. This task trains traction, stability and lane keeping on a known heading, with no route selection.

PPO uses a fixed learning rate of 3e-4 with no entropy bonus, and the action log-std is clamped to [0.05, 0.6]. With the mean at the 4 rad/s limit, clipped samples cost nothing. An entropy bonus therefore inflated the noise until steering jitter drove every rover out of its lane. The adaptive-KL schedule raised the rate to 7e-3 and locked in a steering bias. The full history is in the [report](report/index.html).

## Terrain and contact

The first 1.5 m are flat. A one-metre transition leads to the grade with oblique ripples and staggered bumps at roughly 0.55, 1.37 and 3 m longitudinal wavelengths. Each reset randomizes phases and soil stiffness (±15%). Over the first 25,600 policy steps per lane (400 PPO updates), the grade range rises from 6–12° to an 8° band ending at `--max-slope` (default 30°), and bump amplitudes rise from about 20–30% to 65–100% of `--max-roughness` (default 1). Change the duration with `--curriculum-steps`. The surface changes only on reset.

[The Warp soil kernel](soil.py) runs before every Newton solver substep. Each wheel's tilted URDF cylinder samples vertical soil columns. Bekker–Wong pressure, elastic unloading and Janosi–Hanamoto shear use the [web lunar SCM parameters and references](../web/README.md#deformable-wheel-tracks). Forces and moments act on the wheel about its centre of mass. Permanent depressions survive following wheels. Shear history expires when contact breaks. Each reset clears only the affected worlds, including solver history.

For throughput, each world stores a 4 cm grid on a 14 × 6.8 m patch and samples just the wheel neighborhoods. The model smooths over individual grousers. SCM supplies all wheel support and traction. Rigid ground, rock collisions, chassis contact, berms and granular transport are omitted. This is an engineering approximation for controller development. A successful simulated ascent does not validate the soil model or predict flight performance.

[Isaac Lab Newton backend](https://isaac-sim.github.io/IsaacLab/v3.1.0/source/concepts/physics-backends/newton.html) · [Newton solver callbacks](https://isaac-sim.github.io/IsaacLab/v3.1.0/source/developer-tools/extending_newton_solvers.html)
