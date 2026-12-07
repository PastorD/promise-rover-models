# Running the benchmarks on another computer

`run_benchmarks.py` runs every PROMISE performance benchmark and writes one
self-contained HTML report:

| Suite | What it measures |
|---|---|
| `regolith` | Real-time factor vs. regolith particle count (159 k – 1.65 M particles), plus the MPM iteration cap |
| `rigid` | Rigid ground, no particles: GPU, CUDA-graph and CPU MuJoCo |
| `sensors` | No sensors, lidar only, 1 camera, 2 cameras, 4 cameras, all, on rigid ground and on regolith; not written to disk |
| `parallel` | How many simulations run at once (separate processes, and batched worlds) and how their real-time factor changes |

It also records the machine: CPU, GPU, GPU memory, RAM, OS, power state and
software versions.

## Requirements

| | Minimum | Notes |
|---|---|---|
| GPU | NVIDIA Turing (RTX 20 series, T4) or newer, 4 GB | Compute capability 7.5+. Regolith, sensors-on-regolith and parallel suites need it. More memory lets more configurations run |
| NVIDIA driver | R580 series or newer | Required by Warp 1.20 (CUDA 13.4). `nvidia-smi` must work. Warp brings its own CUDA runtime, so no CUDA toolkit install is needed |
| RAM | 8 GB | The largest bed uses about 2 GB of host memory |
| Disk | 2 GB | About 1 GB for the Python environment, 250 MB for the rover meshes, plus the kernel cache |
| OS | Linux x86-64 (tested: Ubuntu 24.04) | Windows 10/11 x86-64 should work: every package has Windows wheels, but it is untested. macOS has no CUDA, so only `--allow-cpu` suites run |
| Software | git, [uv](https://docs.astral.sh/uv/) | uv installs Python 3.13 and every package itself |

Without a usable NVIDIA GPU the script stops and explains why. With
`--allow-cpu` it runs the CPU-capable parts instead: rigid ground with CPU
MuJoCo, and sensors on rigid ground with CPU ray tracing.

## Setup

1. **Install uv** if it isn't installed:

   ```bash
   curl -LsSf https://astral.sh/uv/install.sh | sh          # Linux / macOS
   # Windows (PowerShell):  irm https://astral.sh/uv/install.ps1 | iex
   ```

2. **Get the repository.** The benchmarks read the rover model from
   `ros2/promise_description`, so copy or clone the whole repository, not
   only `newton_sim/`:

   ```bash
   git clone git@github.com:PastorD/promise-rover-models.git
   cd promise-rover-models/newton_sim
   ```

   If `newton_sim/` is not in the clone yet, copy that folder from this
   machine into the clone. Leave out `.venv/` and `output/`.

3. **Check the GPU driver:**

   ```bash
   nvidia-smi
   ```

   It must list your GPU. If it prints "couldn't communicate with the NVIDIA
   driver", fix that first (see [Troubleshooting](#troubleshooting)).

4. **Install the environment and check detection.** This takes a few
   minutes the first time:

   ```bash
   uv sync
   uv run run_benchmarks.py --sysinfo-only
   ```

   This writes a report that only contains the machine section. Check that
   the GPU, its memory, the CPU and the RAM are right.

## Run

```bash
uv run run_benchmarks.py                 # all suites
uv run run_benchmarks.py --quick         # smaller sweeps, shorter timing windows
uv run run_benchmarks.py --suites regolith rigid    # only some suites
uv run run_benchmarks.py --allow-cpu     # no CUDA GPU: CPU-capable parts only
uv run run_benchmarks.py --output DIR    # choose the output folder
```

Estimated duration on an RTX A2000 Laptop GPU (4 GB), worked out from the
times each benchmark took when run on its own. A faster GPU finishes sooner;
the full suite has not yet been timed end to end.

| Suite | Full | `--quick` |
|---|---:|---:|
| `regolith` | 15 min | 4 min |
| `rigid` | 3 min | 1 min |
| `sensors` | 13 min | 8 min |
| `parallel` | 25 min | 8 min |
| **All** | **about 1 h** | **about 20 min** |

The first run also compiles GPU kernels, which adds a few minutes. Later runs
reuse the kernel cache.

For comparable numbers:

- **Laptops: plug in AC power.** On battery the CPU and GPU clocks drop. The
  report warns when it detects battery power.
- **Close other GPU programs:** browsers with hardware acceleration, games,
  other simulations. They take GPU memory and time.
- Don't use the machine heavily during the run.

## Output

Everything goes to `output/benchmarks/<hostname>-<date>-<time>/`:

| File | Content |
|---|---|
| `report.html` | The report: machine description, charts and tables. One file, works offline, open in any browser |
| `results.json` | All raw numbers and the machine description, for comparing machines |

The report is rewritten after every configuration, so an interrupted run
still leaves a usable partial report. To share results, send `report.html`
(and `results.json` if you want to compare numbers).

### How to read it

- **Real-time factor (RTF)** = simulated time ÷ wall time. 1.0 is real time.
  0.03 means 33 s of computing per simulated second.
- **Regolith:** RTF vs. particle count on log–log axes, with a fitted cost model:
  frame time ≈ fixed part + cost per 100,000 particles.
- **Sensors:** RTF for each sensor set. A smaller drop means cheaper sensors.
- **Parallel:** total simulated seconds per wall second, summed over all
  simulations running at once. A flat line means extra simulations only share
  the GPU. A rising line means batching adds throughput. The "most that ran at
  once" table gives the memory limit for each setup.
- Failed rows say why, usually "out of GPU memory". For the parallel suite,
  once a count runs out of memory, larger counts of that setup are skipped.

## Troubleshooting

**`nvidia-smi` fails, or the report says "NVIDIA GPU is on the PCI bus but
CUDA is unavailable".** The NVIDIA kernel module isn't loaded. On Ubuntu this
usually follows a kernel update without the matching driver package. Check:

```bash
uname -r                                   # running kernel, e.g. 7.0.0-44-generic
dpkg -l | grep linux-modules-nvidia        # which kernels have NVIDIA modules
```

If your running kernel has no module, install the one that matches it, then
reboot:

```bash
sudo apt install linux-modules-nvidia-595-open-$(uname -r)    # use your driver series
sudo reboot
```

Or boot the previous kernel from the GRUB menu (Advanced options).

**A configuration fails with "out of GPU memory".** That is a result, not a
bug: the configuration doesn't fit on this GPU. The report shows where the
limit is.

**`uv sync` fails to download.** It needs internet access to PyPI. Behind a
proxy, set `HTTPS_PROXY` before running it.

**Multiple GPUs.** The benchmarks use the first GPU. To pick another, run with
`CUDA_VISIBLE_DEVICES=1 uv run run_benchmarks.py`.

**A run seems stuck.** The first configuration of each suite compiles GPU
kernels, which can take several minutes without output. Each configuration
has a time limit, so a truly hung run fails that row and moves on.

## Running a single benchmark

The suite calls these scripts, which you can also run on their own:

```bash
uv run benchmark.py            # regolith particle-count sweep  -> output/benchmark.json
uv run benchmark_rigid.py      # rigid ground                   -> output/benchmark_rigid.json
uv run benchmark_sensors.py    # sensor cost                    -> output/benchmark_sensors.json
uv run benchmark_parallel.py   # parallel simulations           -> output/benchmark_parallel.json
uv run python sysinfo.py       # machine description as JSON
```
