# MuJoCo web simulation performance

## Reproduce the comparison

Use the [web build instructions](README.md) to build the revision you want to compare against. Save that build, then build the proposed revision with the same dependencies. The scripts use Node 24, the pinned MuJoCo WebAssembly package and the generated Pages assets. Run from the repository root.

```bash
# After building the reference revision
mv .build-pages .build-baseline

# On the revision under test
uv run --python 3.12 --with-requirements web/requirements.txt web/build.py
node web/test_drive.mjs
node web/benchmark.mjs --baseline .build-baseline --runs 3 --seconds 4
uv run --python 3.12 --with playwright==1.62.0 web/benchmark_site.py --baseline .build-baseline --renderer canvas --frames 6
uv run --python 3.12 --with playwright==1.62.0 web/benchmark_site.py --baseline .build-baseline --renderer webgl --frames 6
```

Omit `--baseline` for one build. Set `CHROME` to a Chrome executable if necessary. Use `--renderer swiftshader` for the software WebGL path used by CI. Add `--no-lidar` to the browser command to check the default Moon and playground configuration. Both scripts accept course names after the options. For example, `node web/benchmark.mjs --seconds 12 moon pile` measures a longer drive into rough terrain.

## Physics and sensing

The table shows median **wall milliseconds per simulated second** for a straight 0.8 m/s command, including initial settling and acceleration. Lower is better. The reference is [181ec50](https://github.com/PastorD/promise-rover-models/commit/181ec50ed5e2011c8b79cd304f948502c4434f7c). The test ran under Linux on an AMD EPYC 9V74 with Node 24.24.0 and MuJoCo 4.0.0. Each build had one warm-up and three four-second trials in alternating order.

| Course | Reference | Optimized | Time saved | Lidar before → after | SCM before → after |
| --- | ---: | ---: | ---: | ---: | ---: |
| Ramp | 184.6 | 108.2 | 41% | 148.4 → 74.0 | — |
| Bridge | 257.9 | 233.8 | 9% | 219.1 → 194.8 | — |
| Moon | 919.4 | 367.2 | 60% | 647.9 → 165.9 | 228.4 → 166.7 |
| Beach sand | 1,354.8 | 438.8 | 68% | 971.2 → 135.8 | 247.8 → 182.7 |
| Very loose sand | 1,683.7 | 677.0 | 60% | 968.1 → 149.1 | 511.0 → 371.7 |
| Rock pile | 1,597.1 | 732.1 | 54% | 1,241.3 → 448.4 | 220.4 → 161.1 |

[The numerical replay](benchmark.mjs) steps the built drive at 2 ms, samples forces and flushes track heights at 50 Hz, and runs all 38,171 aperture-visible OS1 beams at 10 Hz. The total includes the solver, contact callback, track heights and scans. Each column has its own median. The measurement excludes loading, DOM updates, mesh creation, drawing and output hashing.

The script requires matching hashes of joint and free-body positions and velocities, wheel forces, all scan coordinates and hit classes, and the final terrain patches. It checks the scan count and forward motion separately. All six comparisons matched. Compare on the same machine and runtime because floating-point results can vary across engines.

## Drawing and interaction

[The browser replay](benchmark_site.py) loads the actual simulation at 1024 × 720, keeps the left camera enabled, advances one second to put the wheels in contact and measures fixed 100 ms intervals. It reports the median of the per-run medians. **Step** includes the live UI, terrain mesh updates and sensors. **Draw** includes the external view, stereo feed and a one-pixel readback to wait for completion. The script compares the final telemetry and hashes of both images for each replay. A different renderer can produce different pixels, so compare builds with the same backend.

The controlled clock removes display scheduling from the measurement. Readback serializes work that a GPU could normally overlap. Use these numbers to compare changes on a given device. They do not predict interactive FPS on another device.

Chrome Headless Shell 151.0.7922.34 on the same host gave the following **Canvas fallback** timings with lidar and stereo enabled, in milliseconds per 100 ms of motion. Three runs of six frames produced matching telemetry and final image hashes for each pair.

| Course | Step before → after | Draw before → after | Total before → after |
| --- | ---: | ---: | ---: |
| Moon | 92.0 → 40.8 | 724.7 → 204.4 | 818.5 → 244.8 |
| Very loose sand | 159.3 → 81.0 | 228.1 → 171.4 | 394.2 → 250.2 |

These are software measurements. A physical GPU was unavailable for a hardware WebGL timing comparison.

## Where the savings come from

- **Lidar** projects obstacle bounds into the sensor aperture each scan. MuJoCo tests candidate beams against the actual meshes. The height-field traversal skips clear 8 × 8 blocks while allowing for displaced soil. The floor shortcut respects the finite MJCF plane. The bridge occupies much of the field of view, so fewer beams can skip mesh tests.
- **Soil** uses the reachable wheel chord to limit contact work. It caches the original 24 × 24 column heights in double precision only on touched tiles, costing 4.5 KiB per allocated tile. A shared padded depth grid supplies the slopes at track boundaries.
- **Rendering** culls playground blocks independently, uploads changed index ranges and reuses the Sun shadow map during paused camera motion when geometry and lighting are unchanged. Canvas reuses a fixed vertex layout and bounds the scanlines of long, thin triangles.
- **Startup** overlaps the selected course and WebAssembly initialization with loading the rover. The simulation timestep, sensor cadence, model resolution and terrain sample grids are unchanged.
