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

## Measuring the web simulation

After building the site, run these from the repository root. The [timing notes](PERFORMANCE.md) include a comparison with the original build and instructions for checking a change against a saved baseline.

```bash
node web/benchmark.mjs
uv run --python 3.12 --with playwright==1.62.0 web/benchmark_site.py --renderer canvas
uv run --python 3.12 --with playwright==1.62.0 web/benchmark_site.py --renderer webgl
```

## Courses and sensors

The builder creates independent MJCF worlds for the ramp, bridge, Moon and soil playground. Rigid obstacles use the same convex cross sections and lateral extents for contact and rendering. The edge paint is cosmetic. The bridge is two separate planks suspended between two ramps. Each course has a shareable URL and loads its own world. Desktop models remain unchanged.

The live inset takes its pose from MuJoCo’s `stereo_left` camera, its vertical field of view from `cam_fovy` and its aspect ratio from `cam_resolution`. The browser renders the Three.js scene at up to 640 × 360 (384 × 216 in CPU view), with a target cadence of 10 Hz in simulation time. The optical view excludes the point cloud and rover geometry. The pitch control sets the MJCF head servo while driving and positions the joint immediately while paused. It affects both sensors.

`os1.bin` comes from the 128 × 1024 OS1 grid and aperture mask in `data/os1_rev8_profile.json`. The browser rotates all visible beams with the lidar site. MuJoCo tests rays that can reach obstacles, including moving rocks. Rays that miss all obstacle bounds on the ramp and bridge use the same horizontal floor dimensions as the MJCF. Group 3 rover proxies are excluded. On the Moon and soil playground, grid traversal intersects the SW–NE height-field triangles and any refined wheel tracks and takes the nearest hit across terrain and rocks. The viewer draws one in four returns and counts the full scan. Scanning starts off on both deformable surfaces so that the tracks are easy to see.

### Stereo frustums

The optional [frustum overlay](site/frustums.js) reads each mast camera's optical frame, horizontal field of view and image size from the expanded xacro in Explorer. MuJoCo supplies both live camera poses, vertical fields of view and resolutions in the simulator. The depth slider moves a plane perpendicular to each optical axis. It changes only the drawing, leaving the stereo image, lidar and dynamics alone.

Thin lines mark the viewing volume and dashed lines mark the optical axes. Bold contours sample the image borders and the cut through the far plane. Explorer uses the flat ground at z = 0. MuJoCo uses rigid world geometry and the same terrain and wheel tracks as the lidar. These contours approximate the boundary and can miss small obstacles between samples or inside the image. **Fit view** positions the external camera to include the rover and both frustums.

### Wheel forces

**Wheel forces** starts off on every course. The [drive](site/drive.js) samples the last solved step of each displayed frame before any sensor refresh. It transforms the normal and both friction components from each MuJoCo contact frame into world coordinates, reverses the sign for the first geometry and sums all contacts per wheel. On deformable surfaces it adds the wheel's SCM reaction. A tire can rest partly on sand and partly on a rock. The reading excludes motor torque, gravity and suspension loads.

The [overlay](site/forces.js) draws each resultant from its wheel hub in the external view only. The nominal arrow length is 0.9 m at one sixth of the rover's weight, scaled with the selected gravity. Arrows saturate at 1.7 m for impacts. The six magnitudes in newtons remain unclipped, including in the narrow phone layout. A dot with 0 N indicates an unloaded wheel. Pause retains the last measurement and reset clears it.

## Soil playground

Open [Soil playground](https://pastord.github.io/promise-rover-models/?view=mujoco&course=playground). The five lanes share a 32 × 32 m level field. You can drive between them or use **Start lane**. The **Course map** button toggles an overhead view. The camera menu also includes **Wheel tracks**. Selecting a new start or soil clears the tracks. Gravity stays at the selected value and defaults to 1.62 m/s² for direct comparisons with the Moon.

Each ramp climbs over a horizontal run of 5 m to a 4 m deck, then descends at the same angle. The 5°, 15° and 25° grades rise 0.44, 1.34 and 2.33 m, respectively. The steepest ramp tests traction and the rover can stall, especially with Earth gravity. Compare the measured horizontal speed and body pitch in the viewport with the commanded speed. Positive pitch indicates nose up.

**Smooth bands** load the wheels on both sides together. **Staggered moguls** offset neighboring rows by half a cycle to articulate the suspension. Both lanes have a level base with flat approaches between sections. **Starting wavelength** lets you skip to any section. Drive straight to cover the remaining sections in sequence.

| Start | Wavelength | Nominal crest height | Cycles |
|---|---:|---:|---:|
| Wheel diameter | 0.53 m | 4.7 cm | 8 |
| Front to middle axle | 1.19 m | 10.7 cm | 4 |
| Rover length over the wheels | 2.79 m | 25.1 cm | 2 |

The [generator](playground.py) reads wheel radius and steering centers at build time. It writes the terrain to `playground.bin` for the `playground.xml` height field. The base mesh samples every 6.25 cm. Each 25 cm soil tile spans 4 × 4 base cells and uses the same 24 × 24 [SCM grid](#deformable-wheel-tracks) as the Moon. Terrain profiles, tire loading, tread marks, cameras and OS1 ranges share the same surface. Lane markings are visual guides.

**Lunar regolith** uses the Moon preset below. **Beach sand** represents dry sand using [NASA/TM-20250006958, table 1](https://ntrs.nasa.gov/api/citations/20250006958/downloads/TM-20250006958.pdf#page=12). Its Bekker parameters are `n = 1.1`, `k_c = 990 N/m^(n+1)` and `k_φ = 1,528,430 N/m^(n+2)`. Cohesion is 1,040 Pa and the friction angle is 28°. We use a shear displacement length of 0.025 m, the upper end of the [dry sand range in appendix B](https://pure.tue.nl/ws/files/390691237/1755455-ModellingVehicleDynamicsAndTerrainInteractionOfTrackedVehiclesToAnalyzeEnergyConsumption.pdf#page=102). Both presets retain compaction without moving soil between columns.

**Very loose sand** is an illustrative SCM preset for studying bulldozing on the [transverse bands](https://www.youtube.com/watch?v=2RiH4ZInTZM). Its values are modeling assumptions. In SI units, `n = 1.1`, `k_c = 400`, `k_φ = 78,000`, cohesion is 90 Pa, friction angle is 31°, shear length is 21 mm and normal damping is 5.5 kPa·s/m. The loose layer is 35 mm thick on level ground and grows by up to 35 mm with feature height. Beyond that layer, the loading limit increases by 1.95 MPa per metre of additional penetration.

Every 20 ms, the model redistributes up to 75% of the newly displaced volume. Up to 40% of that share builds a wedge in the direction of travel. The balance goes to the shoulders. The remainder of the indentation represents compaction. Banks are capped at 12 cm above the original surface and steep rut walls settle inward after the wheel passes. **Sand moved** counts cumulative redeposition in litres, including sand handled repeatedly. The wheel solver, both cameras and lidar use the changed surface. This approximation does not simulate individual grains.

**Rock pile** starts 3 m before the center of the mound beyond the 5° ramp. The core consists of 72 embedded cobbles. Eight smaller stones have free joints and can roll or slide. Both sets have MuJoCo collision hulls and return lidar hits. Loose stones use the rigid base height field for support. Only the wheels use SCM. Try lunar gravity for the crossing. Under Earth gravity the rover can stall against the pile. Reset restores every stone.

## Lunar terrain and illumination

The regional reference point and photometric analogue follow [Lunar Terrain for Blender](https://github.com/PastorD/lunar-terrain-blender/blob/main/POLAR_SITES.md). Local X is east, Y north and Z up. The checked-in [Site20 crop](data/mons-mouton.json) stores relative centimetres on nested east/north grids derived from [NASA GSFC adjusted LOLA](https://pgda.gsfc.nasa.gov/products/78). The source grid is spaced at 5 m and includes interpolated elevations. Recreate the crop from the repository root with the following optional commands. The normal build works offline with the existing crop.

```bash
mkdir -p .build-dem
curl -fL https://pgda.gsfc.nasa.gov/data/LOLA_5mpp/Site20/Site20_final_adj_5mpp_surf.tif -o .build-dem/Site20.tif
uv run --with numpy --with pillow web/terrain.py .build-dem/Site20.tif
```

The extractor verifies the SHA-256, projects offsets onto a 1,737.4 km lunar sphere and samples the south polar stereographic raster at pixel centers. Samples include the curvature correction. The 25 cm base grid is a **simulation resolution**. Seeded bowls, raised rims with varying degradation, correlated roughness and convex blocks create local hazards. A short level start patch blends into the grade. The fine optical texture and distant landscape out to 4.75 km along the axes are visual only. The outer mesh uses 240 logarithmically spaced rings with 64 samples per side. Heavily eroded craters and roughness fade in beyond the driving patch. The browser loads `moon.bin` directly into the compiled model’s `hfield_data` in south-to-north order, so `moon.xml` alone has no relief. The browser adds the optional wheel–soil interaction described below.

The Sun follows local hour angle at fixed −1.5° declination. Noon points north at about 6.08° elevation. The hour represents one twenty-fourth of a [lunar solar cycle](https://science.nasa.gov/resource/shadows-near-the-moons-south-pole/). The dial ignores date-specific libration, seasons and distant terrain occultation. An approximate solar disc, local terrain shadows and a dim display floor help interpret lighting. WebGL casts detailed rover and rock shadows. CPU view approximates them with simpler shapes.

The lighting pass interpolates the 257 × 257 heights onto a 1025 × 1025 grid with a 6.25 cm spacing. It sweeps parallel rays along the solar direction and filters ground coverage across adjacent rays. Each ray also records the height at which sunlight clears the terrain and the width of the penumbra. Both cameras compare the world height of each visible rock or rover surface against this field. A rock can have a sunlit top and a shaded base. A moving wheel can drop into shadow while the mast remains lit. Only direct sunlight is blocked. The field updates when the solar hour changes. WebGL also samples the terrain slopes per pixel.

The reduced Hapke radiance factor uses a two-lobed Henyey–Greenstein phase function, shadow-hiding opposition and approximate multiple scattering. It uses rounded [LROC WAC 566 nm](https://data.lroc.im-ldi.com/lroc/view_rdr/WAC_HAPKEPARAMMAP) Apollo 17 values from the [Blender project’s provenance](https://github.com/PastorD/lunar-terrain-blender/blob/main/lunar_terrain/data/hapke_provenance.json). The map stops short of the poles. The browser omits the full roughness correction and uses display exposure. Camera brightness is qualitative.

### Deformable wheel tracks

Choose **Lunar SCM** on the Moon course and drive forward. Select **Wheel tracks** in the camera menu to follow the track bed through turns. **Sinkage** shows the largest current penetration under a loaded wheel relative to the original surface. **Deepest rut** shows the largest permanent depression anywhere since reset. The latter can include the initial landing as the suspension settles. Both readings are in millimetres.

The [soil contact model](site/soil.js) runs at the 2 ms MuJoCo step, independent of rendering. It reads each wheel cylinder's radius and width from the MJCF and samples its lower envelope against vertical soil columns about 10.4 mm apart. Wheel spin and the orientation of the axle determine the phase of 48 approximate curved grousers. This retains tread detail in a turn or a skid. Grouser relief (4 mm) and shoulder rounding (6 mm) are modelling choices.

Each column stores permanent sinkage and, while loaded, tangential displacement. The loading model uses the Bekker–Wong pressure law with the following SI parameters from the [Lunar Sourcebook, table 9.14](https://www.lpi.usra.edu/publications/books/lunar_sourcebook/pdf/Chapter09.pdf#page=55) and [NASA's terramechanics white paper, table 1](https://ntrs.nasa.gov/api/citations/20220010732/downloads/Terramechanics_white_paper.pdf#page=7). The shear parameters are consistent with the [DARTS Lunar_soft reference](https://gitlab.com/darts_lab/modules/terramechanics/-/blob/b053d60add38e061424c901756bb239602b95f23/darts/terramechanics/assemblies/soil_mechanics.py#L136). [DARTS wheel contact](https://gitlab.com/darts_lab/modules/terramechanics/-/blob/b053d60add38e061424c901756bb239602b95f23/darts/terramechanics/models/bekker_terra_mechanics.cc) and the [Chrono SCM overview](https://sbel.wisc.edu/wp-content/uploads/sites/569/2018/05/TR-2017-01.pdf) informed this independent browser implementation.

| Quantity | Value |
|---|---|
| Sinkage exponent n | 1 |
| Cohesive modulus k_c | 1,400 N/m² |
| Frictional modulus k_φ | 820,000 N/m³ |
| Wheel–soil cohesion c | 170 Pa |
| Friction angle φ | 35° |
| Shear displacement length K | 0.018 m |

For wheel width `b` and penetration `z` below undisturbed ground, the loading limit is `p = (k_c/b + k_φ) z^n`, with `n = 1` on the Moon. Unloading and reloading follow a stiffer elastic line from the retained depth. When the loading limit is reached, the stored depth increases to `z − p/k_e`. Repeating the same penetration leaves the same rut. The elastic stiffness `k_e = 3.2 MPa/m` and normal damping `10 kPa·s/m` are numerical assumptions. Damping acts on the instantaneous force and cannot permanently deepen a rut on its own.

Janosi–Hanamoto shear opposes accumulated contact slip `j` with magnitude `(c + p tan φ) (1 − exp(−|j|/K))`. Shear memory is limited to four K and resets on loss of contact. The simulator sums forces and moments about each wheel centre and supplies them between MuJoCo's `mj_step1` and `mj_step2`. Collision masks exclude duplicate wheel–ground forces. Rocks and non-wheel rover parts keep rigid contacts. **Rigid** restores the original height-field contacts for comparison.

Only disturbed 25 cm cells need refined surface meshes. Both cameras, headlight shadows and the browser OS1 terrain raycaster share the retained depths. The Sun uses local rut slopes and the original large-scale horizon. The small-scale darkening of compacted soil is illustrative. Pausing, orbiting, changing lighting and revisiting a track preserve the soil. Reset, changing the soil model or reloading the course clears it.

These are Apollo-era engineering estimates. Soil properties at Mons Mouton are uncertain. The lunar preset omits particle transport, berms, excavation and density variations. The native MuJoCo files and the separate Newton particle simulation are unchanged.

### Night driving

**Fill light** controls a faint ambient contribution on the soil, rocks and rover. **Front lights** switches the two lower front arrays together. Both controls start on. At midnight with both off, the scene is dark. The lidar overlay is independent of lighting.

The build extracts the two nine-window arrays from the base link glass before mesh compression. Each beam starts at the centre of its array and follows the centre window normal, about 14° down. Steering, suspension motion and chassis attitude move the visible parts and their shadows. Tilting the mast changes the stereo view while the lamps remain fixed to the chassis.

The chassis lamps use the [VIPER Visible Imaging System HazLight specifications, Beyer et al., 2022, p. 2](https://www.hou.usra.edu/meetings/lpsc2022/pdf/2466.pdf#page=2). Each blue 457 nm source is modelled at the published maximum of 32 W optical with a 100° full field. For continuous viewing the simulator omits the flight duty cycle. The reflector pattern is approximate. The simulation normalizes a circular cone with a smooth falloff from 35° to 50° off axis to 32 W. Surface irradiance includes incidence angle and inverse-square attenuation. A rendering cutoff fades the contribution from 18 to 22 m. The blue RGB colour, night exposure and material responses are illustrative.

WebGL uses a 512 × 512 depth map for each beam. Both views share those maps until the chassis, front wheels or tracked surface change. Terrain, rocks and front wheels can block either lamp independently of sunlight. CPU view interpolates lamp brightness across triangles and omits lamp shadows. Lighting does not change physics or OS1 returns.

### Rock surfaces and performance

The low-Sun views in [MARE](https://raulcastar.me/mare/) and the pits and chipped rims of [NASA's Apollo 15 sample 15556](https://ares.jsc.nasa.gov/Astromaterials3D/sample-catalog.htm?origin=A15) informed the artwork. The build generates all rock surfaces procedurally. It requires no scan downloads. A single 512 KiB file, `basalt.bin`, stores the grayscale albedo, two tangent-space normal components and displacement for every rock. Projection onto a sphere and latitude-dependent pit widths limit stretching. Eight shapes use the same material with different orientations.

WebGL selects meshes by apparent size. A nearby rock with radius at least 36 cm has 4,992 triangles. Distant rocks have 288. Canvas uses smaller meshes, applies the displacement at load time and samples the normal map while drawing. The original convex rock shapes remain in MuJoCo for contact and OS1 ray casting. Rendered edges and small cavities can differ from these simpler shapes.

`node web/test_drive.mjs` checks suspension travel and contact pairs, drives across the bridge and lunar relief, compares accelerated lunar scans to MuJoCo, checks the left camera transform and verifies solar geometry, shadow sampling, beam power, lamp alignment, soil loading and unloading, retained tracks, range changes, rigid mode, map contents and rock triangle budgets. Playground checks cover ramp grades, wavelength, stagger, soil response and lidar returns. Chrome tests exercise all four environments, tilt, camera enlargement, night and noon, all four lighting combinations, the wheel tracks camera, soil switching, controls, focus loss, lidar and reset.

## Rendering and deployment

If WebGL 2 is unavailable, the explorer, simulator and wheel clip use Canvas 2D to draw a lower-detail 3D model. The page loads only one mesh set. The camera, link tree, animation tracks and WebAssembly solver stay the same. Chrome tests cover both renderers, including a run with WebGL disabled.

## 3D printing

`web/build.py` runs the [print guide builder](../printing/README.md) in `.build-pages/printing/`. It verifies the 37 FDM plates and five assembly inventories, exports four resin STLs and packages the manuals, selector and viewer for offline use. The print guide uses the shared navigation and loads its own viewer only when opened. The HTML guide inside the kit works without a server.

`web/test_site.py` serves the build under the repository path. It tests the shared tabs, the print selector, the 3D view and fallback, and the downloadable files. Run `python3 printing/build.py` for the independent print guide and downloads in `.build-printing/`.

## GitHub Pages

Set **Settings → Pages → Source** to **GitHub Actions**. The [Pages workflow](../.github/workflows/pages.yml) publishes one site for all five tabs. The protected `github-pages` environment handles deployments from `main` and `feature/rover-explorer-ci`. Both target the same URL. Only the deploy job needs Pages and identity-token write access.

Pushes to `feature/3d-printing`, `feature/print-levels` and pull requests build and test the site without deploying. Download **PROMISE-explorer** from the workflow run for the complete preview, including the `printing/` folder. Extract it and serve the folder containing the top-level `index.html` over HTTP.

## Attribution

See [NOTICE.md](../NOTICE.md) for NASA/JPL-Caltech and Ouster terms and [LICENSE](../LICENSE) for project code. The build bundles Three.js and meshoptimizer under MIT, the MuJoCo JavaScript and WebAssembly bindings under Apache 2.0, and Space Grotesk and IBM Plex Mono under the SIL Open Font License. Copies of these licenses ship under `vendor/` on the site.
