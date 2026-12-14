# Building the rover explorer

Use Ubuntu with Git LFS, Node 24, npm, uv and Chrome. From the repository root run

```bash
git lfs pull --include="glb/promise.glb"
npm ci --prefix web --ignore-scripts
uv run --python 3.12 --with-requirements web/requirements.txt web/build.py
node web/test_drive.mjs
uv run --python 3.12 --with playwright==1.62.0 web/test_site.py
python3 -m http.server --bind 127.0.0.1 --directory .build-pages 8000
```

Open [localhost:8000](http://localhost:8000/). Set `CHROME` to a Chromium executable for the browser test if Chrome is not on PATH. Serve the output over HTTP because the viewer loads modules, WebAssembly and assets on demand. To use a downloaded Actions preview, unpack it and serve the directory containing `index.html` the same way. No ROS installation or CDN is required at runtime.

Rebuild after editing the xacro, an included URDF, geometry, MJCF, OS1 profile, drive adapter or README. The URDF link tree drives the explorer. The WebAssembly simulator still takes its dynamics from the MJCF, so keep the joint names and axes in sync. Joint presets use the steering centers in `scripts/kinematics.py`. The displayed geometry uses Z-up metre-scale Collada triangles with normals and diffuse colors. The web copy uses meshopt compression with 16-bit positions. It does not change any source assets.

The browser course uses one ramp profile for the MJCF collision mesh and the rendered geometry. The toe is positioned relative to the front-left tire. The build also generates `os1.bin` from the 128 × 1024 OS1 grid and the head aperture mask in `data/os1_rev8_profile.json`. The simulation rotates the visible rays with the current lidar site and calls `mj_multiRay` at up to 10 Hz of simulated time. The ground and ramp are visible to the sensor. Group 3 rover collision shapes are excluded. The site displays one in four valid returns and counts the full scan. Disabling the cloud stops ray casting.

`node web/test_drive.mjs` runs the WebAssembly solver through a full-speed crossing, checks which wheels contact the ramp, verifies the scan against both surfaces and exercises manual steering and spin direction. The Chrome test also checks the keyboard, on-screen controls, focus loss, lidar toggle and reset.

If WebGL 2 is unavailable, the explorer, simulator and wheel clip use Canvas 2D to draw a lower-detail 3D model. The page loads only one mesh set. The camera, link tree, animation tracks and WebAssembly solver stay the same. Chrome tests cover both renderers, including a run with WebGL disabled.

Set **Settings → Pages → Source** to **GitHub Actions**. The deploy job targets the protected `github-pages` environment on `main` and `feature/rover-explorer-ci`. To publish before merging, add the exact branch `feature/rover-explorer-ci` under **Settings → Environments → github-pages → Deployment branches and tags**. Keep the existing rules. Both branches publish to the same URL, so the most recent successful deployment is live. The explorer branch and pull requests also produce a `PROMISE-explorer` preview archive in Actions. Pull requests never deploy. Only the deploy job needs Pages and identity-token write access. All browser assets are served under the project path. GitHub Pages publishes one site per repository. If a separate publishing workflow is added later, combine its output into a subdirectory of this build before deploying.

## Attribution

See [NOTICE.md](../NOTICE.md) for NASA/JPL-Caltech and Ouster terms and [LICENSE](../LICENSE) for project code. The build bundles Three.js and meshoptimizer under MIT, the MuJoCo JavaScript and WebAssembly bindings under Apache 2.0, and Space Grotesk and IBM Plex Mono under the SIL Open Font License. Copies of these licenses ship under `vendor/` on the site.
