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

## Courses and sensors

The builder creates independent MJCF worlds for the ramp, bridge and Moon. It uses the same convex cross sections and lateral extents for contact and rendering. The edge paint is cosmetic. The bridge is two separate planks suspended between two ramps. Each course has a shareable URL and loads its own world. Desktop models remain unchanged.

The live inset takes its pose from MuJoCo’s `stereo_left` camera, its vertical field of view from `cam_fovy` and its aspect ratio from `cam_resolution`. The browser renders the Three.js scene at up to 640 × 360 (384 × 216 in CPU view), with a target cadence of 10 Hz in simulation time. The optical view excludes the point cloud and rover geometry. The pitch control sets the MJCF head servo while driving and positions the joint immediately while paused. It affects both sensors.

`os1.bin` comes from the 128 × 1024 OS1 grid and aperture mask in `data/os1_rev8_profile.json`. The browser rotates all visible beams with the lidar site. MuJoCo casts rays against the obstacles, including rocks, and against the flat floor in the test courses. Group 3 rover proxies are excluded. On the Moon, grid traversal intersects the same SW–NE height-field triangles as MuJoCo and takes the nearest hit across terrain and rocks. The viewer draws one in four returns and counts the full scan. Scanning starts off on the Moon to make the shadows easier to see.

## Lunar terrain and illumination

The regional reference point and photometric analogue follow [Lunar Terrain for Blender](https://github.com/PastorD/lunar-terrain-blender/blob/main/POLAR_SITES.md). Local X is east, Y north and Z up. The checked-in [Site20 crop](data/mons-mouton.json) stores relative centimetres on nested east/north grids derived from [NASA GSFC adjusted LOLA](https://pgda.gsfc.nasa.gov/products/78). The source grid is spaced at 5 m and includes interpolated elevations. Recreate the crop from the repository root with the following optional commands. The normal build works offline with the existing crop.

```bash
mkdir -p .build-dem
curl -fL https://pgda.gsfc.nasa.gov/data/LOLA_5mpp/Site20/Site20_final_adj_5mpp_surf.tif -o .build-dem/Site20.tif
uv run --with numpy --with pillow web/terrain.py .build-dem/Site20.tif
```

The extractor verifies the SHA-256, projects offsets onto a 1,737.4 km lunar sphere and samples the south polar stereographic raster at pixel centers. Samples include the curvature correction. The 25 cm contact grid is a **simulation resolution**. Seeded bowls, raised rims with varying degradation, correlated roughness and convex blocks create local hazards. A short level start patch blends into the grade. The fine optical texture and distant landscape out to 4.75 km along the axes are visual only. The outer mesh uses 240 logarithmically spaced rings with 64 samples per side. Heavily eroded craters and roughness fade in beyond the driving patch. The browser loads `moon.bin` directly into the compiled model’s `hfield_data` in south-to-north order, so `moon.xml` alone has no relief. This is rigid terrain with no sinkage model.

The Sun follows local hour angle at fixed −1.5° declination. Noon points north at about 6.08° elevation. The hour represents one twenty-fourth of a [lunar solar cycle](https://science.nasa.gov/resource/shadows-near-the-moons-south-pole/). The dial ignores date-specific libration, seasons and distant terrain occultation. An approximate solar disc, local terrain shadows and a dim display floor help interpret lighting. WebGL casts detailed rover and rock shadows. CPU view approximates them with simpler shapes.

The lighting pass interpolates the 257 × 257 heights onto a 1025 × 1025 grid with a 6.25 cm spacing. It sweeps parallel rays along the solar direction and filters ground coverage across adjacent rays. Each ray also records the height at which sunlight clears the terrain and the width of the penumbra. Both cameras compare the world height of each visible rock or rover surface against this field. A rock can have a sunlit top and a shaded base. A moving wheel can drop into shadow while the mast remains lit. Only direct sunlight is blocked. The field updates when the solar hour changes. WebGL also samples the terrain slopes per pixel.

The reduced Hapke radiance factor uses a two-lobed Henyey–Greenstein phase function, shadow-hiding opposition and approximate multiple scattering. It uses rounded [LROC WAC 566 nm](https://data.lroc.im-ldi.com/lroc/view_rdr/WAC_HAPKEPARAMMAP) Apollo 17 values from the [Blender project’s provenance](https://github.com/PastorD/lunar-terrain-blender/blob/main/lunar_terrain/data/hapke_provenance.json). The map stops short of the poles. The browser omits the full roughness correction and uses display exposure. Camera brightness is qualitative.

### Night driving

**Fill light** controls a faint ambient contribution on the soil, rocks and rover. **Front lights** switches the two lower front arrays together. Both controls start on. At midnight with both off, the scene is dark. The lidar overlay is independent of lighting.

The build extracts the two nine-window arrays from the base link glass before mesh compression. Each beam starts at the centre of its array and follows the centre window normal, about 14° down. Steering, suspension motion and chassis attitude move the visible parts and their shadows. Tilting the mast changes the stereo view while the lamps remain fixed to the chassis.

The chassis lamps use the [VIPER Visible Imaging System HazLight specifications, Beyer et al., 2022, p. 2](https://www.hou.usra.edu/meetings/lpsc2022/pdf/2466.pdf#page=2). Each blue 457 nm source is modelled at the published maximum of 32 W optical with a 100° full field. For continuous viewing the simulator omits the flight duty cycle. The reflector pattern is approximate. The simulation normalizes a circular cone with a smooth falloff from 35° to 50° off axis to 32 W. Surface irradiance includes incidence angle and inverse-square attenuation. A rendering cutoff fades the contribution from 18 to 22 m. The blue RGB colour, night exposure and material responses are illustrative.

WebGL uses a 512 × 512 depth map for each beam. Both views share those maps until the chassis or front wheels move. Terrain, rocks and front wheels can block either lamp independently of sunlight. CPU view interpolates lamp brightness across triangles and omits lamp shadows. Lighting does not change physics or OS1 returns.

### Rock surfaces and performance

The low-Sun views in [MARE](https://raulcastar.me/mare/) and the pits and chipped rims of [NASA's Apollo 15 sample 15556](https://ares.jsc.nasa.gov/Astromaterials3D/sample-catalog.htm?origin=A15) informed the artwork. The build generates all rock surfaces procedurally. It requires no scan downloads. A single 512 KiB file, `basalt.bin`, stores the grayscale albedo, two tangent-space normal components and displacement for every rock. Projection onto a sphere and latitude-dependent pit widths limit stretching. Eight shapes use the same material with different orientations.

WebGL selects meshes by apparent size. A nearby rock with radius at least 36 cm has 4,992 triangles. Distant rocks have 288. Canvas uses smaller meshes, applies the displacement at load time and samples the normal map while drawing. The original convex rock shapes remain in MuJoCo for contact and OS1 ray casting. Rendered edges and small cavities can differ from these simpler shapes.

`node web/test_drive.mjs` checks suspension travel and contact pairs, drives across the bridge and lunar relief, compares accelerated lunar scans to MuJoCo, checks the left camera transform and verifies solar geometry, shadow sampling, beam power, lamp alignment, map contents and rock triangle budgets. Chrome tests exercise all three environments, tilt, camera enlargement, night and noon, all four lighting combinations, controls, focus loss, lidar and reset.

## Rendering and deployment

If WebGL 2 is unavailable, the explorer, simulator and wheel clip use Canvas 2D to draw a lower-detail 3D model. The page loads only one mesh set. The camera, link tree, animation tracks and WebAssembly solver stay the same. Chrome tests cover both renderers, including a run with WebGL disabled.

## 3D printing

`web/build.py` runs the [print guide builder](../printing/README.md) in `.build-pages/printing/`. It verifies the plate contents, exports four resin STLs and builds the offline FDM kit. The print guide uses the shared navigation and loads its own viewer only when opened. The HTML guide inside the kit works without a server.

`web/test_site.py` serves the build under the repository path. It tests the shared tabs, the print selector, the 3D view and fallback, and the downloadable files. Run `python3 printing/build.py` for the independent print guide and downloads in `.build-printing/`.

## GitHub Pages

Set **Settings → Pages → Source** to **GitHub Actions**. The [Pages workflow](../.github/workflows/pages.yml) publishes one site for all five tabs. The protected `github-pages` environment handles deployments from `main` and `feature/rover-explorer-ci`. Both target the same URL. Only the deploy job needs Pages and identity-token write access.

Pushes to `feature/3d-printing` and pull requests build and test the site without deploying. Download **PROMISE-explorer** from the workflow run for the complete preview, including the `printing/` folder. Extract it and serve the folder containing the top-level `index.html` over HTTP.

## Attribution

See [NOTICE.md](../NOTICE.md) for NASA/JPL-Caltech and Ouster terms and [LICENSE](../LICENSE) for project code. The build bundles Three.js and meshoptimizer under MIT, the MuJoCo JavaScript and WebAssembly bindings under Apache 2.0, and Space Grotesk and IBM Plex Mono under the SIL Open Font License. Copies of these licenses ship under `vendor/` on the site.
