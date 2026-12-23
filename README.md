# PROMISE rover — NASA-derived simulation model

Built against NASA's **November 7, 2026 PROMISE announcement** and the public PROMISE visualization available on November 8, 2026. This is an articulated reconstruction for simulation and visualization, **not NASA flight CAD or a validated dynamics model**.

The main simulation geometry comes from NASA's public PROMISE model (`promise-rover-draco-x2.glb` from the [interactive viewer](https://www.nasa.gov/moonbase/promise-model/)), at full resolution with NASA's materials and shading normals. It was split into rigid parts and given joints: NASA models each side's rocker-bogie as one mesh, so it is divided into rocker and bogie, and the mast into yaw and pitch parts. Joint axes are fitted to the bearing rings in NASA's geometry. The only additions are the recessed Ouster OS1 lidar, its open-front head enclosure and internal cradle.

![PROMISE reconstruction](previews/promise_rover.png)

Four turret cameras and a CAD-derived Ouster OS1 Rev 8 lidar are included in every simulation format. The OS1 is recessed inside the white mast enclosure, tilted down 22.5°, with a 150 × 92 mm front opening and an internal cradle. See [SENSORS.md](SENSORS.md) for the VisionSIM workflow, lidar activation, calibration assumptions and validation.

## 3D printing

**[Open the 3D printing guide](https://pastord.github.io/promise-rover-models/printing/)** · [Print the fit plate](printing/FDM/00-Fit-tests.3mf) · [Color and assembly guide](printing/FDM/README.md) · [3D viewer and offline downloads](printing/README.md)

Choose a **1:12 FDM** build. Follow its illustrated manual for a plate list, placement arrows and checks at each step. Open the **3D printing** tab to try the mechanisms.

| Build | Pieces | Joints | Colors | What moves | Illustrated manual |
| --- | ---: | ---: | ---: | --- | --- |
| **One piece** | 1 | 0 | 1 | Fixed body, wheels, mast and drill | [3 steps · PDF](printing/FDM/Manuals/PROMISE-One-piece.pdf) |
| **Rolling** | 9 | 6 | 3 | Six wheels roll. Everything else is fixed. | [6 steps · PDF](printing/FDM/Manuals/PROMISE-Rolling.pdf) |
| **Straight** | 19 | 9 | 4 | Six wheels roll, mast turns, drill folds and auger spins | [14 steps · PDF](printing/FDM/Manuals/PROMISE-Straight.pdf) |
| **Steering** | 27 | 13 | 4 | Straight motions plus four steering pivots | [20 steps · PDF](printing/FDM/Manuals/PROMISE-Steering.pdf) |
| **Rocker-bogie** | 34 | 19 | 4 | Steering motions plus linked rockers, two bogies, a balance beam and a sliding drill | [30 steps · PDF](printing/FDM/Manuals/PROMISE-Rocker-bogie.pdf) |

Count one piece per printed unit, including a captive wheel with its hub. Count each rotating pivot or slide as one joint. Colors are suggested filament colors. The test plate, temporary gauge and supports are excluded.

The [one-piece model](printing/FDM/Common/Display.3mf) scales uniformly and needs supports from the bed. Keep the four moving builds at 100%. Try 0.30 mm per side first, then use the [test plate](printing/FDM/00-Fit-tests.3mf) to pick a running fit. All four use the same six matte black wheels.

The [1:30 resin model](printing/Resin/) prints in one piece on a Phrozen Sonic Mini 8K. A [flat tree ornament](printing/Ornament/) is also available.

## Browser and CI

[Explore the xacro](https://pastord.github.io/promise-rover-models/) · [Drive in MuJoCo](https://pastord.github.io/promise-rover-models/?view=mujoco) · [Play the GLB](https://pastord.github.io/promise-rover-models/?view=clip) · [3D printing](https://pastord.github.io/promise-rover-models/printing/) · [Rendered README](https://pastord.github.io/promise-rover-models/readme.html)

When WebGL 2 is unavailable, the viewer switches automatically to **CPU view**. It shows simpler meshes with the same joint controls, frames and MuJoCo physics.

Drag to orbit, scroll or pinch to zoom, and right-drag or use two fingers to pan. Choose **Joints** to drag a slider or enter an angle in degrees. The rockers follow the URDF mimic constraint. **Frames** shows all axes or any subset, including the optical and lidar frames. X is red, Y green, Z blue.

**Default** restores the zero pose. Left and right 30° and 45° specify the inside front wheel. The other wheels follow the same turn center using [the drive adapter](scripts/kinematics.py). **In place** points the corners tangent to a turn about the base origin.

### Drive the web rover

Pick a course in [MuJoCo](https://pastord.github.io/promise-rover-models/?view=mujoco) and hold **W** or **↑**. Switching courses starts a new run.

| Course | What to try |
|---|---|
| [Ramp](https://pastord.github.io/promise-rover-models/?view=mujoco) | After 2 m, the left wheels climb a 46 cm ramp while the right wheels stay on flat ground. Watch body roll and the left rocker and bogie angles in **Live telemetry**. |
| [Bridge](https://pastord.github.io/promise-rover-models/?view=mujoco&course=bridge) | Climb 56 cm, cross two parallel 4 m planks, descend and negotiate two staggered slopes. There is an open gap between the planks. |
| [Moon](https://pastord.github.io/promise-rover-models/?view=mujoco&course=moon) | Drive among craters and rocks near Mons Mouton. Change **Local solar hour** to compare low-angle light and shadow. Reset at the edge of the 64 m square driving area. |
| [Soil playground](https://pastord.github.io/promise-rover-models/?view=mujoco&course=playground) | Compare beach sand, very loose sand and lunar regolith on 5°, 15° and 25° ramps, smooth bands, staggered moguls and a rock pile. |

In **Soil playground**, start with **Beach sand** and select **Smooth bands**. Hold **W** to progress from short ripples to rover-length waves. For a direct comparison, select **Staggered moguls** at the same wavelength, then try **Lunar regolith** without changing gravity. **Course map** shows all five lanes. Use **Wheel tracks** to inspect the ruts. Changing the soil or starting point resets the run. [See dimensions and soil parameters](web/README.md#soil-playground).

For bulldozing, choose **Very loose sand** with **Smooth bands** and **Wheel · 0.53 m**. Watch the wheels flatten the crests and push sand forward and out to the sides. Reverse over the same tracks to see the wheels interact with the displaced sand. Select **Rock pile** under **Start lane** to drive straight into loose stones in front of a fixed mound.

In any MuJoCo course, turn on **Wheel forces** below **Run simulation**. Each arrow shows the net contact force on a wheel. Pause and orbit to inspect the directions and magnitudes in newtons. The first letter identifies the front, middle or rear axle and the second identifies the left or right side.

Tap **Stereo L** to enlarge the left mast camera. **Head tilt** aims the camera and lidar together. The head starts 12° down on the ramp, bridge and playground and level on the Moon. Orbit and zoom operate the external camera independently.

In **Explorer** or any **MuJoCo** course, enable **Stereo frustums** to see the left mast camera in cyan and the right in orange. The overlay starts off. **Frustum depth** sets the distance along each optical axis from 0.25 to 20 m. Start at 0.75 m to inspect the lenses, or choose 7 m and tap **Fit view** to see where the lower edges meet the ground. Bold lines trace the surface. Try changing the head tilt to bring the footprint closer to the rover.

On the Moon, **Lunar SCM** lets all six wheels compress the soil. Select **Wheel tracks** in the camera menu and drive or pivot to see the tread marks. The wheels respond to the ruts on later passes, and the lidar measures them. **Sinkage** shows current wheel penetration and **Deepest rut** shows the largest permanent depression, both in millimetres. **Reset** clears the tracks. Choosing **Rigid** restarts the course with its original surface. See the [soil model and Apollo reference parameters](web/README.md#deformable-wheel-tracks).

On the Moon, **Fill light** and **Front lights** start on and work independently. Set **Local solar hour** to 00:00, turn off **Fill light** and tilt the head 15° down to see the two steady blue beams in **Stereo L**. The lamps follow the chassis and use [VIPER HazLight specifications](https://www.hou.usra.edu/meetings/lpsc2022/pdf/2466.pdf#page=2) of 457 nm, up to 32 W of optical power each and a 100° field.

The Moon course uses the [Mons Mouton regional preset](https://github.com/PastorD/lunar-terrain-blender/blob/main/POLAR_SITES.md) at 85.42088° S, 31.62180° E. [NASA’s adjusted LOLA Site20 data](https://pgda.gsfc.nasa.gov/products/78) supplies the larger landforms. Smaller craters, rocks and surface roughness are synthetic. Rocks use shared color, normal and displacement maps, with more triangles for large nearby rocks. Contacts and lidar use the original convex rock shapes. A simplified Hapke model uses Apollo 17 parameters as an analogue. The 24-hour dial spans one lunar solar day, about 29.5 Earth days. It assumes southern summer with a fixed subsolar latitude of −1.5°. This is an illustrative lighting study. See [terrain and camera notes](web/README.md) for assumptions and sources.

| Hold these keys or the on-screen buttons | Command |
|---|---|
| W / ↑ or S / ↓ | Drive forward or reverse |
| A / ← or D / → | Steer left or right with a 30° inside front angle. Combine with forward or reverse to drive a curve. |
| Q or E | Spin left or right in place |

Manual input starts the simulation. Release all controls to brake and recenter the wheels. For continuous driving, select a preset and press **Run simulation**. The default speed is 0.8 m/s and the straight-line maximum is 1.0 m/s. A negative speed reverses a cruise preset. Manual commands use the magnitude. In-place turns use rad/s. Turns automatically respect the model’s wheel speed limits.

**OS1 point cloud** toggles live scans from the mast. Teal dots mark ground and yellow dots mark obstacles. The cloud is initially off on the Moon. The counter includes all valid hits. The renderer draws every fourth hit for speed. Turn the cloud off to skip scanning on slower devices.

### Browser support

| Workflow | What runs in a static browser |
|---|---|
| Xacro / URDF | CI expands the Gazebo wrapper with its included URDF. The browser reads the resulting joint tree, limits, origins, axes, mimic rules and mesh references. Each build repacks the referenced Collada meshes. |
| [MuJoCo WebAssembly](https://github.com/google-deepmind/mujoco/tree/main/wasm) | Live 4.0.0 physics from the repository MJCF, including contact, free base, actuator limits and rocker equality. Three.js draws the URDF visuals, so the web MJCF omits non-contact render meshes and the Python-filled lidar buffer. The browser adds four courses and calculates lidar returns in WebAssembly and JavaScript. The Python demos below run locally. |
| [GLB](https://threejs.org/docs/pages/GLTFLoader.html) | Play, pause and scrub the exported Blender clip. This is animation playback. |
| [3D printing](https://pastord.github.io/promise-rover-models/printing/) | Choose FDM clearances and colors, inspect the assembly, and download the FDM kit, resin STLs or ornament. |
| [Gazebo](https://gazebosim.org/docs/latest/web_visualization/) | The web client needs a running simulator and WebSocket server. Use the Docker check below or the ROS launch instructions. |
| [Newton](https://newton-physics.github.io/newton/latest/guide/installation.html) | The regolith run uses native Warp and CUDA. The rigid-ground fallback runs locally on CPU using MuJoCo C. |
| [Isaac Sim](https://docs.isaacsim.omniverse.nvidia.com/6.0.1/installation/install_container.html) | Streaming needs a running Isaac Sim instance. Use the USD instructions below. |
| [Blender / VisionSIM](https://visionsim.readthedocs.io/en/stable/installation.html) | The capture workflow uses local Blender and Python packages. See [SENSORS.md](SENSORS.md). |

[Model checks](.github/workflows/models.yml) validate the URDF, xacro and mesh references, run the documented headless MuJoCo drive and ramp render, test camera and lidar output, check the GLB and USD exports, reopen the Blender scene and drive Newton on CPU. The Gazebo job builds the ROS package, checks both URDFs and the world, launches Harmonic, and checks controllers, wheel rotation, mast motion, the rocker constraint, all four image and calibration topics, and filtered lidar. CI does not run GPU regolith, Isaac Sim, VisionSIM captures or the full donor-asset rebuild.

To repeat the Gazebo check from the repository root with Docker installed, run

```bash
mkdir -p .build-gazebo
docker run --rm --shm-size=1g -v "$PWD:/repo:ro" -v "$PWD/.build-gazebo:/results" \
  ros:jazzy-ros-base bash /repo/ci/gazebo.sh
```

[The Pages workflow](.github/workflows/pages.yml) builds from the checked-out commit and tests the presets, steering, ramp contacts and lidar in WebAssembly and exercises the site in headless Chrome. The same build verifies the print files and places the guide under `printing/`. Configured feature branches and pull requests get a downloadable **PROMISE-explorer** preview. Pushes to `feature/3d-printing` and `feature/print-levels` only build and test the preview. Pushes to `main` and `feature/rover-explorer-ci` request publication through the protected `github-pages` environment. After deployment, open explorer tabs check for updates once a minute. See [web/README.md](web/README.md) for local builds, publishing and third-party licenses.

## Files

Use Git LFS for the GLB, Blender and USD binaries (`git lfs install` and `git lfs pull` after cloning). Keep the folder structure intact: URDF, MJCF and USD use the accompanying mesh files.

| Requested format | Entry point | What is included |
|---|---|---|
| ROS 2 / Gazebo URDF | `ros2/promise_description/urdf/promise.urdf` | 29 links including sensor frames; 16 movable joints; inertials and simplified collisions; Collada meshes |
| Gazebo configuration | `ros2/promise_description/urdf/promise.gazebo.urdf.xacro` | ROS 2 control, four cameras, OS1 GPU lidar, camera calibration, controller launch and a lunar-gravity world |
| MuJoCo 4.0 MJCF | `mujoco/promise.xml` | Native MJCF, floating base, 12 actuators, passive suspension, rocker differential, four cameras, IMU, OS1 user sensor/runner and ground |
| General GLB | `glb/promise.glb` | glTF 2.0, NASA PBR materials, named link hierarchy and one six-wheel animation |
| Animated Blender | `blender/promise_wheel_animation.blend` | Editable meshes, named link pivots, studio lights and an eight-second wheel loop |
| Isaac Sim USD | `usd/promise.usdc` | Rigid bodies, articulation, joints, collision shapes, drives, camera prims, an RTX lidar profile and PhysX rocker mimic metadata |
| Isaac Sim scene | `usd/promise_scene.usda` | References the rover; adds a ground plane, lighting and lunar gravity |

`data/robot_spec.json` records link frames, masses, inertias, materials, collisions, camera estimates and source provenance. `validation.json` records the checks actually run.

## Geometry and assumptions

| Item | Implementation |
|---|---|
| Coordinates | Meters, radians, ROS FLU: +X forward, +Y left, +Z up |
| Base | `base_link` at nominal body height 0.90 m; `base_footprint` is a fixed frame 0.90 m below it |
| Wheels | NASA's six PROMISE wheels, 0.527 m grouser-tip diameter, 0.34 m wide; independent +Y spin axes. NASA's axles lean 0.5–0.7°; each wheel is turned that much so it spins true on its joint |
| Steering | Front and rear wheels steer; middle wheels stay aligned with their bogie |
| Suspension | One rocker and one bogie on each side, split from NASA's one-piece rocker-bogie meshes. Pivots at x 0.214 m / z 0.894 m (rocker) and x −0.540 m / z 0.664 m (bogie), fitted to NASA's hub rings |
| Rocker differential | `q_left + q_right = 0`; implemented as URDF mimic, MJCF equality, and USD PhysX mimic |
| Head | Compact NASA PROMISE head; manually assigned yaw and pitch joints |
| Stereo interpretation | Two forward stereo pairs: `stereo_left/right` and `dashcam_left/right`; four virtual cameras |
| Camera estimates | 1280 × 720, 10 Hz, 70° horizontal FOV; estimated baselines 0.40 m and 0.31 m |
| Arm | None; NASA's PROMISE model has no robotic arm |
| Drill | TRIDENT is fixed in the stowed driving pose; deployment and drilling are not simulated |
| Estimated mass | 900.55 kg total; editable, not an asserted PROMISE flight mass |
| Dynamics | Estimated inertias, limits, damping, gains and friction; smooth-cylinder wheel contact |
| Terrain | The base model uses rigid ground. The browser Moon and Soil playground courses add deformable soil and the separate Newton example uses particles. |

The published picture in the supplied Google link shows the drill deployed. The delivered driving configuration follows the stowed drill in NASA's interactive model. NASA's model is a visualization: its geometry is used as published, and no unprovided engineering dimensions are represented as measured flight values.

The visual meshes total about 950,000 triangles. Simulators use simple collision shapes; the visual meshes are never contact hulls.

## Run in MuJoCo 4.0

From this folder, with `uv` installed:

```bash
uv run --python 3.12 --with mujoco==4.0.0 scripts/mujoco_demo.py
```

Headless forward drive or a turning drive:

```bash
uv run --python 3.12 --with mujoco==4.0.0 scripts/mujoco_demo.py --headless --seconds 12
uv run --python 3.12 --with mujoco==4.0.0 scripts/mujoco_demo.py --speed 0.10 --yaw-rate 0.03
```

The demo settles for two seconds and ramps the commanded speed over two more seconds. `--gravity 9.81` selects Earth gravity. The validated default is lunar gravity, 1.62 m/s². The runner activates the 10 Hz Python lidar scanner by default; `--no-lidar` disables it for dynamics-only runs. The interactive example uses MuJoCo's Python viewer; the native XML can also be opened by compatible MuJoCo 4.0 tools.

The six wheel actuators are torque-limited velocity servos. Four steering and two mast actuators are position servos. Actuator names are exposed in the XML. The two rockers and two bogies are passive. The rocker equality has finite solver compliance.

### Ramp, block, lidar and camera

`scripts/mujoco_obstacles.py` puts the rover in a world with obstacles. It is the same layout as the Newton flat-ground run: a 0.12 m ramp across the path at x = 2.2–6.2 m and a 0.6 m block beside it. They are added at load time, so `mujoco/promise.xml` is unchanged. The rover drives 9 m at 0.20 m/s. The 10 Hz OS1 scan is drawn as red points in the 3D view, and one turret camera is shown in the corner (`--camera`, default `stereo_left`). The head is pitched 0.35 rad down (`--head-pitch`) so the camera sees the ground ahead.

```bash
uv run --python 3.12 --with mujoco==4.0.0 scripts/mujoco_obstacles.py
MUJOCO_GL=egl uv run --python 3.12 --with mujoco==4.0.0 --with pillow \
  scripts/mujoco_obstacles.py --headless --screenshot previews/mujoco_obstacles.png
```

![MuJoCo: rover climbing the ramp, OS1 scan in red, stereo_left camera inset](previews/mujoco_obstacles.png)

The screenshot is taken at base x = 3.0 m, on the incline, pitched 3° nose up. The full 9 m run crosses the ramp without help. It rises 9 cm, pitches between −3.7° and +3.7°, drifts 9 mm sideways, and has no MuJoCo warnings. The rocker-differential residual stays under 0.0002 rad. The scan runs `mj_multiRay` on 8 threads, about 0.1 s per 131,072-ray scan instead of 0.55 s on one thread, with identical results.

## Train a lunar climbing policy

[Train and evaluate PPO in Isaac Lab](lunar_rl/README.md) with the PROMISE URDF, Newton and MuJoCo Warp. Six wheel drives and four steering joints take the rover up an 8 m course. Each parallel world has its own deformable SCM soil and wheel tracks. The curriculum progresses from 6–12° to 22–30° slopes. The policy uses IMU and joint measurements and previous commands. Training is headless, with a CPU check and a CUDA training recipe.

## Run in Newton on lunar regolith

[`newton_sim/`](newton_sim/) drives the rover 4 m over about 1.1 million particles of granular lunar regolith in NVIDIA Newton 1.8.0. The soil and the rover are coupled both ways, and the same cameras and OS1 lidar as in Gazebo are rendered. The regolith run needs an NVIDIA GPU with at least 4 GB of memory.

```bash
cd newton_sim
uv sync
uv run drive.py                 # regolith, interactive viewer
uv run drive.py --flat-ground   # rigid ground with the ramp and block
# CI smoke test without CUDA, from the same directory
uv run --locked drive.py --flat-ground --no-sensors --viewer null --device cpu --distance 0.20 --test
```

![Newton: the rover after 1.6 m on the regolith bed, with wheel tracks behind it](newton_sim/docs/regolith_drive.png)

The screenshot is taken after 1.6 m at 0.20 m/s. The wheels sink 1–3 cm and leave tracks in the bed. On an RTX A2000 Laptop GPU the regolith runs at a real-time factor of 0.03, so the 4 m drive takes about 14 minutes. See [newton_sim/README.md](newton_sim/README.md) for the regolith parameters, derived from the Lunar Sourcebook and Apollo data, and for the sensor outputs and benchmarks.

## Run with ROS 2 Jazzy / Gazebo Harmonic

The ROS package targets your Ubuntu 24.04 / Jazzy setup. Gazebo Harmonic is the intended Gazebo version. Install the dependencies in a ROS-enabled terminal:

```bash
sudo apt install ros-jazzy-ros-gz ros-jazzy-gz-ros2-control \
  ros-jazzy-ros2-controllers ros-jazzy-xacro ros-jazzy-robot-state-publisher \
  ros-jazzy-rviz2 ros-jazzy-ros2controlcli python3-colcon-common-extensions python3-numpy
```

Copy `ros2/promise_description` into a colcon workspace's `src` directory, then:

```bash
source /opt/ros/jazzy/setup.bash
colcon build --packages-select promise_description --symlink-install
source install/setup.bash
ros2 launch promise_description gazebo.launch.py
```

`scripts/gazebo_runtime_test.sh <workspace> <out_dir>` runs the same launch headless, drives the rover, and checks the controllers, lidar cloud and cameras.

The world uses Gazebo's Bullet Featherstone physics engine: the default DART engine ignores URDF mimic joints, which leaves the rocker differential unconstrained. The launch file adds the package's install folder to `GZ_SIM_RESOURCE_PATH` so Gazebo can find the meshes.

The launch also opens RViz with `config/promise.rviz`. It shows the robot model, the filtered OS1 cloud (`/promise/os1/points`) and the `stereo_left` image, with `base_link` as the fixed frame, because no odometry is published. Use `rviz:=false` to skip it. The Gazebo window uses `config/gazebo_gui.config`, which opens on a view of the rover and the scene. The world `worlds/moon.sdf` adds five static shapes for the sensors to see: a box, cylinder, sphere and pillar 6–11 m ahead, and a wall at 15 m. All of them stay outside |y| = 1.8 m, so the rover can drive straight ahead for 14 m.

![Gazebo: the rover and the test shapes](previews/gazebo_scene.png)

![RViz: robot model, filtered OS1 cloud and the stereo_left image](previews/rviz_sensors.png)

Both screenshots were taken after driving 1.5 m forward at 0.10 m/s.

In another sourced terminal:

```bash
ros2 topic pub -r 10 /cmd_vel geometry_msgs/msg/Twist \
  '{linear: {x: 0.10}, angular: {z: 0.0}}'
```

The adapter computes six wheel speeds and four corner steering angles. It stops wheel commands after 0.5 seconds without a new message. Commands beyond the modeled steering or speed limits stop the rover and log a warning. Lateral `linear.y` commands are not supported. No odometry estimator, navigation stack, or `odom -> base_link` publisher is supplied.

Direct controller topics:

| Topic | Message / order |
|---|---|
| `/wheel_controller/commands` | `std_msgs/msg/Float64MultiArray`; front-left, middle-left, rear-left, front-right, middle-right, rear-right; rad/s |
| `/steering_controller/commands` | Same message; front-left, rear-left, front-right, rear-right; radians |
| `/mast_controller/commands` | Same message; mast yaw, head pitch; radians |
| `/joint_states` | `sensor_msgs/msg/JointState` |
| `/promise/{camera}/image` | Image for each of the four camera names in the table above |
| `/promise/{camera}/camera_info` | Estimated rectified calibration, synchronized to each image's header |

`stereo_info.py` supplies the nonzero right-camera projection term `P[3] = -fx × baseline`. Independent Gazebo cameras otherwise provide monocular projection matrices. The calibration is synthetic, not flight calibration. `imu_link` is a frame in the ROS model; an IMU sensor is implemented in MJCF only. The requested OS1 Rev 8 replaces the visual-only turret lidar approximation. The Gazebo bridge publishes `/promise/os1/points_raw`; the launched `lidar_filter.py` applies the physical enclosure mask and publishes `/promise/os1/points` as PointCloud2. Science-instrument data models are not implemented.

The bare `promise.urdf` is useful for RViz, URDF importers or other simulators. The xacro wrapper adds Gazebo-specific control and sensors. Gazebo's ros2_control velocity/position command interfaces do not reproduce the same actuator servo dynamics as MJCF.

## Blender and GLB

Open `blender/promise_wheel_animation.blend` in **Blender 4.5 or newer** and press Space. Frames 1–240 are an eight-second loop at 30 fps. Each wheel turns about its own axle; the rover stays in place for this animation demonstration. The key at frame 241 closes one full revolution. The wheel animation is not a simulated vehicle trajectory.

The GLB contains the same wheel animation as a single clip. Its glTF coordinates follow the +Y-up convention. The exporter converts the common Z-up model. Blender, ROS, MJCF and USD remain Z-up.

## Isaac Sim

Open `usd/promise_scene.usda` in Isaac Sim. Keep `promise.usdc` and `os1_rev8_lidar.usda` beside it. Press Play to settle the floating rover under lunar gravity. The articulation root API is on `/World/PROMISE/base_link`.

Joint prims are under `/World/PROMISE/Joints`. Six wheel angular drives are velocity drives; corner steering and mast drives are position drives. **USD drive angles and target velocities use degrees and degrees/second**, unlike ROS and MJCF. The helper converts them:

```bash
# Run from the Isaac Sim installation, using its Python environment:
./python.sh /absolute/path/promise_rover/scripts/isaac_demo.py
```

The helper targets the `isaacsim` / `isaacsim.core.api` API family. Its raw RTX output needs the supplied head-aperture mask after decoding; see SENSORS.md. The included launcher creates four RTX camera sensors and the OS1 RTX lidar using the Isaac Sim 6.x experimental RTX API. Use `--capture PATH` for snapshots; see SENSORS.md. A ROS bridge / OmniGraph pipeline is not embedded.

PhysX's documented mimic equation is `q_target + gearing*q_reference + offset = 0`, so the rocker mimic uses gearing **+1**. The URDF multiplier is **-1** for the equivalent relation. The PhysX schema is intentionally authored in USD even though standalone OpenUSD cannot evaluate it.

## What was verified

The generated files were verified with Blender 4.5.3, MuJoCo **4.0.0**, yourdfpy, xacro, OpenUSD 26.11 and Gazebo Harmonic 8.15 with ROS 2 Jazzy. See `validation.json`, `references/sensor_validation.json` and `references/blender_validation.json` for the recorded results.

| Check | Result |
|---|---|
| URDF and all referenced Collada meshes | Parsed successfully; 29 links, 16 movable joints; nominal transforms match the common specification |
| Gazebo xacro | Expanded; four camera sensors, one GPU lidar and 16 ros2_control joint declarations |
| Gazebo / ROS 2 runtime | Headless launch: all 176 visual meshes load; four controllers active; 0.10 m/s `cmd_vel` for 15 s drives 1.50 m straight with all wheels turning; rocker differential held at 0.0 rad; mast reaches commanded yaw/pitch; filtered OS1 cloud and camera images published; no errors in the launch log |
| MuJoCo stationary / forward / turning tests | Passed, finite state, zero numerical warnings, all six wheels touching ground at each test end |
| MuJoCo forward run | 12 s simulated; approximately 0.862 m traveled after settling / acceleration |
| Rocker differential | Maximum residual 0.00059 rad in these flat-ground tests |
| MuJoCo rendering | Model rendered successfully with EGL |
| GLB | Valid binary container, one animation driving all six wheels |
| Blender | Reopened; six wheel actions checked at half cycle |
| USD | Composed successfully, 18 rigid bodies, 16 revolute joints, one fixed joint, no unresolved references |
| NASA model match | Every point of NASA's model surface is within 5 mm of this model's surface except the 0.6% of the mast head cut away for the lidar opening; see `references/nasa_comparison.png` |
| Isaac Sim runtime | **Not run**: Isaac Sim was unavailable in the build environment |

These checks establish file integrity and basic flat-ground behavior, not mission performance, terrain fidelity or flight qualification.

## Rebuild or modify

Use `scripts/build_geometry.py` for mesh selection, geometry changes, link anchors, mass and camera estimates. `scripts/export_simulators.py` exports the common specification to simulator formats. Changing only `data/robot_spec.json` updates simulator exports but does not change the existing Blender/GLB meshes; rebuild geometry when changing visual placement.

```bash
uv venv .build-bpy --python 3.11
uv pip install --python .build-bpy/bin/python bpy==4.5.3 pillow numpy==1.26.4
uv venv .build-sim --python 3.12
uv pip install --python .build-sim/bin/python mujoco==4.0.0 usd-core==26.11 cadquery-ocp==8.0.1.1.0 \
  numpy scipy trimesh yourdfpy xacro pillow

.build-sim/bin/python scripts/fetch_sources.py
.build-bpy/bin/python scripts/inspect_sources.py
.build-sim/bin/python scripts/prepare_os1_cad.py
.build-bpy/bin/python scripts/build_geometry.py
.build-sim/bin/python scripts/export_simulators.py
.build-sim/bin/python scripts/validate.py
```

The source archives are included in the complete package. `fetch_sources.py` verifies their pinned hashes and extracts them; it downloads missing files from NASA and Ouster. It stops if a publisher has replaced an asset with different bytes, so a changed source must be reviewed deliberately.

Source geometry is transformed, segmented and assigned joint pivots explicitly; this is not a renamed static rover mesh. NASA's meshes are used at full resolution; only the OS1 CAD is reduced for simulation. Simulation contacts use independent simple shapes. `build_geometry.py` reads only the PROMISE GLB and the Ouster CAD. `fetch_sources.py` also downloads the Curiosity and Perseverance assets for checksum verification.

## NASA references and provenance

The dates below are the download/listing dates shown by NASA, not proof that every mesh was redesigned on that date. These were the newest relevant downloadable NASA listings found during this research.

1. [NASA announcement, November 7, 2026](https://www.nasa.gov/news-release/nasa-awards-moon-base-transportation-technology-science-projects/) — mission update, nuclear power and science payloads.
2. [NASA PROMISE mission](https://www.nasa.gov/mission/promise/) — Curiosity testbed body/mobility heritage, instrument descriptions and Lunar Dashcam.
3. [NASA PROMISE interactive model](https://www.nasa.gov/moonbase/promise-model/) — **the source of all rover geometry for the simulation.** The downloaded GLB is `source_assets/promise_nasa.glb`; it was unchanged when re-downloaded on November 16, 2026.
4. [NASA Curiosity Rover (MSL)](https://science.nasa.gov/3d-resources/curiosity-rover-msl/) — Clean Blender ZIP, listing dated July 7, 2026.
5. [NASA Mars 2020 Perseverance Rover](https://science.nasa.gov/3d-resources/mars-2020-perseverance-rover/) — Blender ZIP listed October 16, 2026; GLB listed April 10, 2025.
6. [NASA Perseverance wheel description](https://www.nasa.gov/solar-system/nasas-perseverance-mars-rover-gets-its-wheels-and-air-brakes/) — approximately 52.5/52.6 cm diameter, 48 curved grousers.
7. [Supplied image, resolved to NASA's PROMISE rendering](https://www.nasa.gov/wp-content/uploads/2026/11/promise-7.jpg) — visual comparison, deployed drill pose.
8. [Existing Space ROS Curiosity URDF/xacro](https://github.com/space-ros/simulation/tree/main/models/curiosity_path/urdf) — inspected as a kinematic reference, including `curiosity_mars_rover_properties.xacro` and `left_wheel_group.xacro`. Its old ROS transmission/plugin configuration was not copied into this package.
9. [Another existing Curiosity ROS model](https://github.com/OMRIFIJI/curiosity-mars-rover) — identified during the requested existing-URDF search.
10. [MuJoCo 4.0 changelog](https://mujoco.readthedocs.io/en/4.0.0/changelog.html), [Jazzy gz_ros2_control](https://control.ros.org/jazzy/doc/gz_ros2_control/doc/index.html), and [PhysX mimic joint schema](https://docs.omniverse.nvidia.com/kit/docs/omni_usd_schema_physics/latest/physxschema/class_physx_schema_physx_mimic_joint_a_p_i.html) — simulator implementation references.

NASA/JPL-Caltech supplied the source visualization assets. The derived model and generated code are independent modifications, with no NASA endorsement. Source hashes are in `references/source_checksums.json`; object-level edits are recorded in `data/robot_spec.json`. See `NOTICE.md` for asset attribution and `LICENSE` for newly written code.
