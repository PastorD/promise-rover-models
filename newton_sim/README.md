# PROMISE rover on lunar regolith — Newton simulation

The PROMISE rover drives 4 m forward over a bed of granular lunar regolith in
[NVIDIA Newton](https://github.com/newton-physics/newton) **1.8.0**, the latest
release on PyPI. It carries the same four turret cameras and Ouster OS1 lidar
as the Gazebo model in `../ros2/promise_description`.

- **Rover**: loaded directly from `ros2/promise_description/urdf/promise.urdf`
  with all of NASA's visual meshes, the URDF collision shapes and inertias,
  and the rocker-differential mimic joint. MuJoCo Warp simulates it with a
  floating base under lunar gravity. Drive commands come from the ROS
  package's `kinematics.py`.
- **Regolith**: about 1.1 million implicit-MPM particles in a bed
  7.8 × 3.7 × 0.30 m. The material parameters come from the Lunar
  Sourcebook and Apollo data (see below).
- **Coupling**: two-way. `SolverCoupledProxy` passes lagged impulses between
  the MuJoCo rigid solver and `SolverImplicitMPM`. The wheels sink, compact
  and shear the soil, and the soil carries the rover.
- **Sensors**: `newton.sensors.SensorCamera` ray-traces the rover meshes and
  every regolith particle. It renders four 1280 × 720 cameras with the
  package calibrations and a 128 × 1024 OS1 scan with the head-aperture
  mask, both at 10 Hz.

## Run

[uv](https://docs.astral.sh/uv/) manages all dependencies. Run from this folder.
An NVIDIA GPU with at least 4 GB of memory is required.

```bash
uv sync                                         # once: creates .venv with Newton 1.8.0
uv run drive.py                                 # interactive OpenGL viewer
uv run drive.py --viewer null --output output/drive_4m   # headless: sensor frames + summary
uv run validate_regolith.py                     # sinkage checks of the regolith model
```

Useful options of `drive.py`:

| Option | Default | Meaning |
|---|---|---|
| `--distance` | 4.0 | Forward distance [m]; the bed is sized to it |
| `--flat-ground` | off | No regolith: drive on a rigid plane, MuJoCo only, CUDA-graph stepped. Adds a 0.12 m ramp (2.2–6.2 m ahead) and a block beside the path, and drives 9 m to cross the ramp: about 1.5 min with all sensors (see below) |
| `--no-obstacles` | off | With `--flat-ground`: no ramp or block, default distance 4 m |
| `--speed` | 0.20 | Commanded speed [m/s]. The Gazebo/MuJoCo demos, the benchmarks and the reference run below use 0.10 |
| `--bed-depth` | 0.30 | Regolith depth [m] |
| `--voxel` | 0.04 | MPM voxel size [m]; 8 particles per voxel |
| `--no-sensors` | off | Skip cameras/lidar (dynamics only) |
| `--camera-scale` | 1.0 | Scale the 1280 × 720 images |
| `--sensor-rate` | 10 | Camera/lidar rate [Hz] |
| `--cameras`, `--no-lidar` | all, off | Choose which cameras to render (comma-separated names, or `''` for none) and drop the OS1 |
| `--mast-yaw`, `--head-pitch` | 0, 0 | Turret pose [rad], as in Gazebo. `--head-pitch 0.45` aims the cameras at the ground 2–5 m ahead |
| `--test` | off | Fail unless the rover reaches the target without touching the floor |

The run settles for 2 s, ramps up to speed over 2 s, drives until the base
has moved 4 m, then coasts for 1 s. On an RTX A2000 Laptop GPU (4 GB) it
takes about 33 s of wall time per simulated second (real-time factor 0.030).
At the default 0.20 m/s that is about 25 s of simulated time, so roughly
14 minutes in total (estimated); at 0.10 m/s, 27 minutes (measured). The GPU memory peak is
about 2.5 GB. See [Performance](#performance-benchmarkpy) for how this
scales with particle count.

### Outputs (`--output DIR`)

| Path | Content |
|---|---|
| `summary.json` | Distance traveled, time, heading and drift, wheel sinkage, minimum wheel-to-floor gap, floor contacts, regolith parameters |
| `trajectory.json` | Every 0.1 s: base pose, wheel angles and rates, sinkage, slip, rocker angles |
| `sensors/{stereo_left,stereo_right,dashcam_left,dashcam_right}/NNNNN.png` | Camera images, 10 Hz |
| `sensors/os1/NNNNN.npz` | OS1 scans in the same NPZ layout as the MuJoCo/Blender tools: `ranges_m[128,1024]`, `points_sensor_m`, `valid`, `origin_world_m`, `rotation_world_from_sensor`, `time_s` |
| `sensors/camera_info.json` | The camera calibrations used |

### Flat ground with a ramp

`uv run drive.py --flat-ground` drives the rover 9 m at 0.20 m/s over a 0.12 m
ramp, past a block. It takes about 100 s of wall time with all sensors, against
about 27 min for the regolith drive. In the headless run with `--test`, it
reached 9.03 m in 46 s after the settle phase. It climbed 9 cm, pitched at
most 3.7° on the slopes, slipped at most 7 %, and drifted 7 mm sideways.

![Rover climbing the ramp on flat ground, with the block ahead](docs/flat_ground_ramp.png)

## Result of the reference run

`uv run drive.py --viewer null --test --speed 0.10 --output output/drive_4m` produced these results (RTX A2000 Laptop, 27 min wall time). This run predates the 0.20 m/s default:

| Metric | Value |
|---|---|
| Distance traveled | 4.007 m in 46.3 s after the settle phase (0.088 m/s at steady state, 2–5 % slip) |
| Heading change / lateral drift | −0.07° / −3.7 mm |
| Mean wheel sinkage (FL, ML, RL, FR, MR, RR) | 1.41, 1.95, 1.59, 1.42, 2.12, 1.52 cm; maximum 3.12 cm |
| Minimum wheel rim height above the rigid floor | 0.269 m |
| Rover–floor contacts | 0 |
| Sensor frames | 494 per sensor (4 cameras + OS1) at 10 Hz |

## The rover never touches the ground below

The regolith rests on a rigid floor at z = 0, and its surface is at
z = 0.30 m. The wheels sink about 1.5–3 cm, so roughly 27 cm of soil stays
under every wheel. `drive.py` checks this every step and reports it in
`summary.json`:

- `min_wheel_floor_gap_m` is the lowest wheel-rim height above the floor.
- `rover_floor_contacts_max` counts rigid contacts between any rover shape
  and the floor. It must be 0.

The bed extends at least 0.5 m beyond every wheel along the whole path.
Around it, static regolith-colored terrain extends 150 m, flush with the
surface. That terrain gives the cameras and the 170 m lidar an unbroken
horizon, and it walls in the bed like a soil bin.

## Performance (`benchmark.py`)

To run all benchmarks on another computer and get an HTML report, see
[BENCHMARKS.md](BENCHMARKS.md): `uv run run_benchmarks.py`.

Measured on an RTX A2000 Laptop GPU (4 GB) with an i9-11950H. Each configuration
runs in a fresh process: 60 warm-up frames, then 60 timed frames of 10 ms
simulated time each, synchronized on the GPU. "RTF" is the real-time factor,
simulated time divided by wall time.

| Particles | Bed (L × W × D, m) | Voxel | Frame (ms) | RTF | MPM | MuJoCo | Other | GPU peak |
|---:|---|---:|---:|---:|---:|---:|---:|---:|
| 158,750 | 3.8 × 3.7 × 0.30 | 6 cm | 64 | **0.156** | 48 | 14.2 | 2.1 | 0.53 GB |
| 273,600 | 3.8 × 3.7 × 0.30 | 5 cm | 92 | 0.108 | 77 | 14.3 | 2.2 | 0.76 GB |
| 284,240 | 3.8 × 3.7 × 0.15 | 4 cm | 100 | 0.100 | 84 | 13.8 | 2.2 | 0.81 GB |
| 532,950 | 3.8 × 3.7 × 0.30 | 4 cm | 167 | 0.060 | 160 | 14.3 | 2.4 | 1.26 GB |
| 793,084 | 3.8 × 3.7 × 0.30 | 3.5 cm | 223 | 0.045 | 214 | 14.9 | 2.6 | 1.76 GB |
| 813,450 | 5.8 × 3.7 × 0.30 | 4 cm | 263 | 0.038 | 249 | 14.8 | 2.8 | 1.82 GB |
| **1,093,950** | **7.8 × 3.7 × 0.30 (4 m drive)** | **4 cm** | **330** | **0.030** | 314 | 15.8 | 3.2 | 2.46 GB |
| 1,264,920 | 3.8 × 3.7 × 0.30 | 3 cm | 363 | 0.028 | 333 | 16.9 | 3.4 | 2.72 GB |
| ~1,370,000 | 9.8 × 3.7 × 0.30 | 4 cm | — | out of memory | | | | > 4 GB |

"Other" is the collision pipeline (0.5 ms), proxy coupling (1.4–2.6 ms) and host
monitoring (0.2 ms). The default drive configuration, 1.09 M particles, runs at
RTF 0.030: about 33 s of wall time per simulated second. The full run, with
sensor output, took 1612 s for about 49 s of simulated time, which gives
RTF 0.030 as well.

**Cost model.** A least-squares fit over all eight configurations gives

    frame time ≈ 20 ms + 27.7 ms per 100,000 particles      (R² = 0.992)
    RTF        ≈ 10 ms / frame time

- **MPM is about 95 % of the cost and scales linearly with particle count**,
  at 263–306 ns per particle per frame. Voxel size matters only through the
  particle count it produces. At equal counts, a finer voxel on a smaller bed
  is about 10 % cheaper than a coarser voxel on a larger bed, because it has
  fewer grid cells.
- **MuJoCo costs a constant 14–17 ms per frame**: 4 substeps of the
  29-body articulated rover. This caps the RTF at about 0.5, even with no
  soil.
- **The rheology solver always uses its full iteration budget.** It hits the
  cap (`--mpm-iterations`, default 60) on every step rather than converging
  to the 1e-5 tolerance. At 1.09 M particles MPM costs ≈ 191 ms + 1.7 ms per
  iteration:

  | Iteration cap | 20 | 40 | **60** | 120 |
  |---|---:|---:|---:|---:|
  | Frame (ms) | 238 | 274 | **330** | 410 |
  | RTF | 0.042 | 0.037 | **0.030** | 0.024 |

  Lowering the cap is the cheapest speed-up, but it leaves the soil less
  converged. The wheel-sinkage calibration was done at 60.

**Projections from the fit** (4 cm voxel, 60 iterations):

| Particles | RTF | Wall time per simulated second | 4 m drive (≈ 49 s simulated) |
|---:|---:|---:|---:|
| 100 k | 0.21 | 4.8 s | 4 min |
| 290 k | 0.10 | 10 s | 8 min |
| 500 k | 0.063 | 16 s | 13 min |
| 1.09 M | 0.030 | 33 s | 27 min |

Sensors are not part of the frame time. Rendering all four 1280 × 720
cameras and the 131 k-ray OS1 lidar takes 36 ms per update. Writing the
four PNGs and the NPZ takes another 108 ms, which is CPU-bound. At 10 Hz this
adds about 1.4 s of wall time per simulated second, 4 % of the run.

**Rigid ground, no particles (`benchmark_rigid.py`).** This is the same rover, drives,
friction and 10 ms frame on a rigid plane. The rover drives at the commanded
0.100 m/s in every case.

| MuJoCo setup | Substeps / frame | Frame (ms) | RTF |
|---|---:|---:|---:|
| MuJoCo Warp (GPU), Python loop: the drive.py setup | 4 | 12.5–15.3 | **0.65–0.80** |
| MuJoCo Warp, frame captured in a CUDA graph | 4 | 1.42 | 7.1 |
| MuJoCo C (CPU) | 4 | 2.30 | 4.4 |
| MuJoCo Warp, Python loop | 1 | 3.6 | 2.8 |
| MuJoCo Warp, CUDA graph | 1 | 0.48 | 20.8 |
| MuJoCo C (CPU) | 1 | 0.57 | 17.7 |

With a single 29-body rover, the default GPU loop is limited by kernel-launch
overhead, not by computation. A CUDA graph removes that overhead, a 9×
speed-up. The CPU solver also beats the uncaptured GPU loop. One substep
means a 10 ms MuJoCo step; the MJCF model uses 2 ms. That is fine for this
straight 0.1 m/s drive but has not been validated for rough terrain.
On regolith these options barely help, because MuJoCo is only about 5 % of
the frame.

On rigid ground the sensors dominate. Each 10 Hz update renders in 21 ms
and writes files in 101 ms. With the CUDA-graph solver, one simulated
second costs 0.14 s of physics, 0.21 s of rendering and 1.0 s of PNG/NPZ
writing: RTF ≈ 2.8 without file output, or ≈ 0.74 with it.

**Memory.** GPU memory peaks at about 0.23 GB plus 2.0 GB per million
particles. The 9.8 m bed, about 1.37 M particles at a 4 cm voxel, did not fit
in 4 GB. With this GPU, about 1.25 M particles is the practical maximum.

### Sensor cost (`benchmark_sensors.py`)

Sensors render at 10 Hz and are copied to host memory but never written to disk.
Each configuration runs in a fresh process. The rigid-ground runs use the
CUDA-graph MuJoCo setup.

| Sensors | Rigid ground RTF | Change | Render time per update | Regolith (1.09 M particles) RTF | Render time per update |
|---|---:|---:|---:|---:|---:|
| a) none | **7.08** | — | — | **0.032** | — |
| b) OS1 lidar only | **6.04** | −15 % | 2.4 ms | 0.032 | 6.6 ms |
| c) one camera | **5.85** | −17 % | 3.0 ms | 0.032 | 7.3 ms |
| d) two cameras | **4.92** | −31 % | 6.2 ms | 0.032 | 11.5 ms |
| four cameras | 3.59 | −49 % | 13.7 ms | 0.032 | 20.3 ms |
| four cameras + lidar | 3.33 | −53 % | 15.9 ms | 0.032 | 23.0 ms |

- **Regolith:** rendering is less than 1 % of the frame. The physics takes
  300 ms per frame, and a sensor update every 10 frames adds 7–23 ms. The
  measured RTF ranged from 0.029 to 0.033 between runs. That spread comes
  from GPU clock and thermal variation, not from the sensors. Two repeat
  no-sensor runs on a warm GPU gave 0.0321 and 0.0325.
- **Rigid ground:** each 1280 × 720 camera costs about 3 ms per update and
  the lidar 2.4 ms. The physics takes only 1.4 ms per frame, so at 10 Hz the
  sensors make up about half of the wall time.
- Regolith render times are 2–3 times higher because rays also hit about
  1.1 M particles. Writing PNG/NPZ files to disk, which this benchmark
  leaves out, costs about 100 ms per update.

### Running simulations in parallel (`benchmark_parallel.py`)

All simulations run concurrently on the one GPU and are measured over the
same 20 s wall-clock window, with all sensors at 10 Hz. "Total" is the
combined simulated seconds per wall second. GPU memory is the device total
from `nvidia-smi`, including CUDA contexts.

**Separate processes**, the only option for regolith:

| Scene | Simulations | RTF each | Total | GPU memory |
|---|---:|---:|---:|---:|
| Rigid ground | 1 | 3.33 | 3.33 | 0.46 GB |
| Rigid ground | 2 | 1.59 | 3.17 | 0.91 GB |
| Rigid ground | 4 | 0.83 | 3.34 | 1.81 GB |
| Rigid ground | **8 (maximum)** | 0.42 | 3.40 | 3.60 GB |
| Rigid ground | 12 | out of memory | | > 4 GB |
| Regolith, 1.09 M particles (4 cm) | **1 (maximum)** | 0.032 | 0.032 | 3.18 GB |
| Regolith, 1.09 M particles | 2 | out of memory | | > 4 GB |
| Regolith, 325 k particles (6 cm) | 1 | 0.090 | 0.090 | 1.28 GB |
| Regolith, 325 k particles | **2 (maximum)** | 0.043 | 0.086 | 2.51 GB |
| Regolith, 325 k particles | 3 | out of memory | | > 4 GB |

Parallel processes time-share the GPU. **Each simulation's RTF falls as
1/N and the total stays flat** for rigid ground and regolith alike. A
single simulation already keeps the GPU busy, so running several in
parallel adds no throughput. It only lets several independent experiments
progress side by side. Each process costs about 0.45 GB for its CUDA
context and rover meshes, plus about 2.2 GB per million particles. The 4 GB
of GPU memory is what limits the count.

**Batched worlds in one process**, rigid ground only. `ModelBuilder.replicate`
creates N independent rovers in one model. One CUDA-graph replay steps all
of them, and one ray-trace call renders every world's sensors.

| Rovers | RTF each, all sensors | Total | GPU memory | RTF each, no sensors | Total | GPU memory |
|---:|---:|---:|---:|---:|---:|---:|
| 1 | 3.31 | 3.3 | 0.46 GB | 7.10 | 7.1 | 0.37 GB |
| 2 | 2.14 | 4.3 | 0.46 GB | | | |
| 4 | 1.24 | 5.0 | 0.53 GB | | | |
| 8 | 0.58 | 4.7 | 0.65 GB | 6.65 | 53 | 0.37 GB |
| 16 | 0.28 | 4.5 | 0.87 GB | | | |
| 32 | 0.14 | 4.4 | 1.34 GB | 6.07 | 194 | 0.40 GB |
| 128 | | | | 5.05 | 647 | 0.40 GB |
| 512 | | | | 2.57 | 1314 | 0.48 GB |

- **To watch it:** `uv run view_worlds.py` opens the OpenGL viewer with 512
  rovers on a grid. Use `--worlds N` and `--spacing M` to change the layout.
  Drawing every frame takes about 18 ms at 512 rovers, which limits the
  run to RTF ≈ 0.56 while the window is open.
- **Without sensors**, batching scales almost perfectly: 512 rovers each
  still run at 2.6× real time, 185 times the throughput of one rover, in
  under 0.5 GB. All 512 drove the same 0.285 m in 3 s with no cross-talk
  between worlds.
- **With sensors**, total throughput levels off at about 4.4–5 simulated
  seconds per wall second from 4 rovers onward. Rendering grows linearly
  with the number of rovers, about 22 ms per rover per 10 Hz update, and
  makes up 98 % of the wall time at 32 rovers. Memory grows by about
  0.03 GB per rover, so roughly 100 fully equipped rovers would fit in 4 GB.
- Batching is not available for regolith here. GPU memory scales with
  particle count either way, so batching would not fit more regolith runs
  on this GPU.

## Regolith model

`regolith.py` documents the sources and the derivations. Depth `z` is
measured below the undisturbed surface.

| Quantity | Value | Source |
|---|---|---|
| Bulk density | ρ = 1.92 (z+12.2)/(z+18) g/cm³, z in cm. 1.30 at the surface, 1.58 at 15 cm, 1.69 at 30 cm | Carrier et al. 1991, *Lunar Sourcebook* ch. 9, p. 493 |
| Grain specific gravity | 3.1 | Sourcebook Table 9.3 |
| Friction angle φ, cohesion c | 42°, 0.52 kPa (0–15 cm); 46°, 0.90 kPa (0–30 cm); 54°, 3.0 kPa (30–60 cm). Interpolated with depth | Sourcebook Table 9.12 |
| MPM friction coefficient | μ = sin φ (Mohr–Coulomb, plane strain, no plastic volume change) | Drucker & Prager 1952; Dunatunga & Kamrin 2015 |
| Tensile cutoff | c · cot φ (apex of the Mohr–Coulomb cone) | — |
| Compression index | Cc = 0.30 (loose soil) | Sourcebook Table 9.9 |
| Cap hardening | ξ = ln 10 · (1 + e₀)/Cc, with e₀ = Gs/ρ − 1 | Derived; Newton's `sinh` hardening law |
| Preconsolidation | p_c(7.5 cm) = 5.7 kPa, following the same compression line with depth | **Calibrated**: Bekker wheel sinkage, below |
| Young's modulus | 7.7 MPa, from the P-wave modulus ρVp² with Vp = 105 m/s | Watkins & Kovach 1973, in Sourcebook pp. 516–517 |
| Poisson ratio | 0.40 | JSC-1A tests, Hasan 2009 / Alshibli & Hasan 2009 |
| Wheel–soil friction | 0.6 | Costes et al. 1972, NASA TR R-401, p. 15 |
| Gravity | 1.62 m/s² | — |

Newton's `SolverImplicitMPM` uses the Daviet & Bertails-Descoubes (2016)
implicit Drucker–Prager rheology. It is in the same family as the
Dunatunga–Kamrin model that Agarwal et al. (2019, *J. Terramechanics* 85)
validated against rigid-wheel sinkage experiments in dry granular media.

### Validation (`validate_regolith.py`, 4 cm voxels)

The tests lower an indenter on a vertical prismatic joint, coupled exactly
as the rover is. Its settled sinkage is measured relative to a
near-weightless copy of the same indenter.

| Test | Newton MPM | Reference |
|---|---|---|
| PROMISE wheel (r = 0.263 m, b = 0.34 m) carrying 1/6 of 900.55 kg × 1.62 m/s² = 243 N | 1.49 cm | 1.48 cm, Bekker rigid wheel with Sourcebook Table 9.14 parameters (calibration target); 1.25 cm, Apollo 15 LRV average (Costes et al. 1972, p. 53) |
| Boot-sized plate, 33 × 12.5 cm at 7 kPa | 3.8 cm | 0.7 cm, Apollo bootprints (Sourcebook Table 9.8); 0.84 cm, Bekker plate |

The wheel, which is what matters for this drive, matches the Bekker
prediction. That is expected, since it is the calibration target. It is
also within 0.25 cm of the Apollo LRV field average, which is an
independent check. The narrow plate sinks too far. The model's
near-surface shear strength is too low for small, flat footings, and
sweeping Cc (0.05–0.30) did not reconcile the two tests. Treat footprint-
scale results as qualitative.

## Sensors

| Sensor | Implementation |
|---|---|
| `stereo_left/right`, `dashcam_left/right` | 1280 × 720, intrinsics from `config/*_calibration.yaml` (fx = fy = 914.0 px, 70° HFOV), poses from the URDF camera frames on `head_pitch_link`, 10 Hz |
| `os1_rev8` | 128 channels × 1024 columns, −22° to +22° elevation, 0.5–170 m, from `config/os1_rev8_profile.json`. The pose is `os1_lidar_frame`, which includes the 22.5° downward mount. The head-aperture visibility mask is applied as in `lidar_filter.py`. 10 Hz |

Each scan is an instantaneous geometric ray cast with a single return, as
in the other formats in this repository. There is no noise, motion
distortion or reflectivity model. Newton's ray tracer shades particles with
a fixed white albedo, so the images show relative brightness under a
single directional sun at about 50° elevation, not calibrated lunar
radiometry.

## Files

| File | Purpose |
|---|---|
| `drive.py` | The 4 m drive: scene, coupled solvers, drive commands, monitoring, sensor capture |
| `regolith.py` | Regolith material model, particle bed generation, MPM settings, rigid–MPM coupling |
| `rover.py` | URDF import from the ROS package, drives, sensor-frame lookup |
| `sensors.py` | Cameras and OS1 lidar using `newton.sensors.SensorCamera` |
| `validate_regolith.py` | Wheel and plate sinkage tests; `--calibrate` refits p_c |
| `benchmark.py` | Real-time factor and per-phase cost versus particle count |
| `benchmark_rigid.py` | Real-time factor on rigid ground (no particles) for GPU, CUDA-graph and CPU MuJoCo |
| `benchmark_sensors.py` | Real-time factor with no sensors, lidar only, 1/2/4 cameras, all sensors |
| `benchmark_parallel.py` | Concurrent simulations: separate processes vs. batched worlds, memory limits |
| `bench_scenes.py` | Shared benchmark scenes (regolith, rigid with N worlds) and sensor timing |
| `view_worlds.py` | Visualize N batched rovers on rigid ground (default 512), no sensors or regolith |
| `run_benchmarks.py` | Runs all benchmark suites and writes an HTML report; see [BENCHMARKS.md](BENCHMARKS.md) |
| `bench_report.py` | Renders the HTML report from the suite results |
| `sysinfo.py` | Detects CPU, GPU, GPU memory, RAM, OS and power state for the report |

## Limitations

- Wheels use the URDF's smooth collision cylinders. The NASA wheel grousers
  are visual only.
- The wheel velocity gain is raised from 30 (MJCF) to 400 N·m·s/rad, within
  the URDF's 80 N·m effort limit. With the MJCF gain the drives produce at
  most about 11 N·m, which cannot overcome the regolith's rolling
  resistance.
- Each MPM voxel is 4 cm (2 × 2 × 2 particles), set by the 4 GB GPU. Sinkage
  is resolved to about a voxel; wheel ruts and bulldozing are coarse.
- The regolith model is a continuum Drucker–Prager material with a
  compaction cap. It does not model grain-scale effects, electrostatic
  cohesion or particle-size distribution.
