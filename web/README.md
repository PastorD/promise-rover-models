# Building the PROMISE website

Use Ubuntu with Git LFS, Node 24, npm, uv and Chrome. From the repository root run

```bash
git lfs pull --include="glb/promise.glb"
npm ci --prefix web --ignore-scripts
uv run --python 3.12 --with-requirements web/requirements.txt web/build.py
node web/test_drive.mjs
uv run --python 3.12 --with playwright==1.62.0 web/test_site.py
python3 -m http.server --bind 127.0.0.1 --directory .build-pages 8000
```

Open [localhost:8000](http://localhost:8000/) and choose **3D printing** for the [print guide](http://localhost:8000/printing/). Set `CHROME` to a Chromium executable for the browser test if Chrome is not on PATH. Serve the output over HTTP because the viewer loads modules, WebAssembly and assets on demand. To use a downloaded Actions preview, unpack it and serve the directory containing `index.html` the same way. No ROS installation or CDN is required at runtime.

Rebuild after editing the xacro, an included URDF, geometry, MJCF, OS1 profile, drive adapter or README. The URDF link tree drives the explorer. The WebAssembly simulator still takes its dynamics from the MJCF, so keep the joint names and axes in sync. Joint presets use the steering centers in `scripts/kinematics.py`. The displayed geometry uses Z-up metre-scale Collada triangles with normals and diffuse colors. The web copy uses meshopt compression with 16-bit positions. It does not change any source assets.

The browser course uses one ramp profile for the MJCF collision mesh and the rendered geometry. The toe is positioned relative to the front-left tire. The build also generates `os1.bin` from the 128 × 1024 OS1 grid and the head aperture mask in `data/os1_rev8_profile.json`. The simulation rotates the visible rays with the current lidar site and calls `mj_multiRay` at up to 10 Hz of simulated time. The ground and ramp are visible to the sensor. Group 3 rover collision shapes are excluded. The site displays one in four valid returns and counts the full scan. Disabling the cloud stops ray casting.

`node web/test_drive.mjs` runs the WebAssembly solver through a full-speed crossing, checks which wheels contact the ramp, verifies the scan against both surfaces and exercises manual steering and spin direction. The Chrome test also checks the keyboard, on-screen controls, focus loss, lidar toggle and reset.

If WebGL 2 is unavailable, the explorer, simulator and wheel clip use Canvas 2D to draw a lower-detail 3D model. The page loads only one mesh set. The camera, link tree, animation tracks and WebAssembly solver stay the same. Chrome tests cover both renderers, including a run with WebGL disabled.

## 3D printing

`web/build.py` runs the [print guide builder](../printing/README.md) in `.build-pages/printing/`. It verifies the plate contents, exports four resin STLs and builds the offline FDM kit. The print guide uses the shared navigation and loads its own viewer only when opened. The HTML guide inside the kit works without a server.

`web/test_site.py` serves the build under the repository path. It tests the shared tabs, the print selector, the 3D view and fallback, and the downloadable files. Run `python3 printing/build.py` for the independent print guide and downloads in `.build-printing/`.

## GitHub Pages

Set **Settings → Pages → Source** to **GitHub Actions**. The [Pages workflow](../.github/workflows/pages.yml) publishes one site for all five tabs. The protected `github-pages` environment handles deployments from `main` and `feature/rover-explorer-ci`. Both target the same URL. Only the deploy job needs Pages and identity-token write access.

Pushes to `feature/3d-printing` and pull requests build and test the site without deploying. Download **PROMISE-explorer** from the workflow run for the complete preview, including the `printing/` folder. Extract it and serve the folder containing the top-level `index.html` over HTTP.

## Attribution

See [NOTICE.md](../NOTICE.md) for NASA/JPL-Caltech and Ouster terms and [LICENSE](../LICENSE) for project code. The build bundles Three.js and meshoptimizer under MIT, the MuJoCo JavaScript and WebAssembly bindings under Apache 2.0, and Space Grotesk and IBM Plex Mono under the SIL Open Font License. Copies of these licenses ship under `vendor/` on the site.
