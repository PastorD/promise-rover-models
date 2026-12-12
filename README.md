# PROMISE rover — NASA-derived simulation model

Built against NASA's **November 7, 2026 PROMISE announcement** and the public PROMISE visualization available on November 8, 2026. This is an articulated reconstruction for simulation and visualization, **not NASA flight CAD or a validated dynamics model**.

All visible rover geometry is NASA's public PROMISE model (`promise-rover-draco-x2.glb` from the [interactive viewer](https://www.nasa.gov/moonbase/promise-model/)), at full resolution with NASA's materials and shading normals. It was split into rigid parts and given joints: NASA models each side's rocker-bogie as one mesh, so it is divided into rocker and bogie, and the mast into yaw and pitch parts. Joint axes are fitted to the bearing rings in NASA's geometry. The only additions are the recessed Ouster OS1 lidar, its open-front head enclosure and internal cradle.

![PROMISE reconstruction](previews/promise_rover.png)

**Revision 0.4:** rebuilt from NASA's public PROMISE model; previous revisions used Curiosity's body and suspension with Perseverance wheels. Four turret cameras and a CAD-derived Ouster OS1 Rev 8 lidar are included in every format. The OS1 is recessed inside the white mast enclosure, tilted down 22.5°, with a 150 × 92 mm front opening and an internal cradle. See [SENSORS.md](SENSORS.md) for the VisionSIM workflow, lidar activation, calibration assumptions and validation.

## Files

Keep the folder structure intact: URDF, MJCF and USD use the accompanying mesh files.

| Requested format | Entry point | What is included |
|---|---|---|
| ROS 2 / Gazebo URDF | `ros2/promise_description/urdf/promise.urdf` | 29 links including sensor frames; 16 movable joints; inertials and simplified collisions; Collada meshes |
| Gazebo configuration | `ros2/promise_description/urdf/promise.gazebo.urdf.xacro` | ROS 2 control, four cameras, OS1 GPU lidar, camera calibration, controller launch and a lunar-gravity world |
| Gazebo Classic 11 configuration | `ros2/promise_description/urdf/promise.gazebo_classic.urdf.xacro` | gazebo_ros2_control, the same cameras, OS1 and topics, a rocker-differential linkage and a lunar-gravity world; see [Gazebo Classic 11](#gazebo-classic-11) |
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
| Terrain | Rigid flat ground; no granular regolith, sinkage, soil shear or tread-resolved contact |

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

## Run in Newton on lunar regolith

[`newton_sim/`](newton_sim/) drives the rover 4 m over about 1.1 million particles of granular lunar regolith in NVIDIA Newton 1.8.0. The soil and the rover are coupled both ways, and the same cameras and OS1 lidar as in Gazebo are rendered. It needs an NVIDIA GPU with at least 4 GB of memory.

```bash
cd newton_sim
uv sync
uv run drive.py                 # regolith, interactive viewer
uv run drive.py --flat-ground   # rigid ground with the ramp and block
```

![Newton: the rover after 1.6 m on the regolith bed, with wheel tracks behind it](newton_sim/docs/regolith_drive.png)

The screenshot is taken after 1.6 m at 0.20 m/s. The wheels sink 1–3 cm and leave tracks in the bed. On an RTX A2000 Laptop GPU the regolith runs at a real-time factor of 0.03, so the 4 m drive takes about 14 minutes. See [newton_sim/README.md](newton_sim/README.md) for the regolith parameters, derived from the Lunar Sourcebook and Apollo data, and for the sensor outputs and benchmarks.

## Run with ROS 2 Jazzy / Gazebo Harmonic

The ROS package targets your Ubuntu 24.04 / Jazzy setup. Gazebo Harmonic is the intended Gazebo version. Install the dependencies in a ROS-enabled terminal:

```bash
sudo apt install ros-jazzy-ros-gz ros-jazzy-gz-ros2-control \
  ros-jazzy-ros2-controllers ros-jazzy-xacro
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

### Gazebo Classic 11

`urdf/promise.gazebo_classic.urdf.xacro` runs the same rover in Gazebo Classic 11 (tested with 11.15.1), with the same controllers, topics, RViz view and test shapes as the Harmonic launch:

```bash
ros2 launch promise_description gazebo_classic.launch.py            # gui:=false and rviz:=false are available
```

Gazebo Classic is not packaged for Ubuntu 24.04, so with Jazzy it must be built from source. `ros2/gazebo_classic/Dockerfile` builds Gazebo 11.15.1, `gazebo_ros_pkgs` (`ros2` branch) and `gazebo_ros2_control` (`master`, the Jazzy branch) on `osrf/ros:jazzy-desktop-full`. The build took 22 minutes here. The cameras and `gpu_ray` lidar need OpenGL, so the container needs the NVIDIA Container Toolkit for `--gpus all`:

```bash
docker build -t promise-gzclassic:jazzy ros2/gazebo_classic
xhost +local:   # let the container open windows on this display
docker run -it --rm --gpus all -e NVIDIA_DRIVER_CAPABILITIES=all -e __GLX_VENDOR_LIBRARY_NAME=nvidia \
  -e DISPLAY -v /tmp/.X11-unix:/tmp/.X11-unix -v "$PWD/ros2/promise_description:/ws/src/promise_description" \
  promise-gzclassic:jazzy bash -c 'source /opt/setup_gazebo_classic.bash && cd /ws && colcon build --symlink-install && \
  source install/setup.bash && ros2 launch promise_description gazebo_classic.launch.py'
```

In an existing Gazebo Classic workspace, add this package and build it as usual. The launch sets `GAZEBO_MODEL_PATH` so Gazebo finds the meshes. `scripts/gazebo_classic_runtime_test.sh <workspace> <out_dir>` runs it headless and checks the controllers, the drive, the rocker differential, the mast, the lidar cloud and the cameras.

![Gazebo Classic 11: the rover and the test shapes](previews/gazebo_classic_scene.png)

![RViz with Gazebo Classic: robot model, filtered OS1 cloud and the stereo_left image](previews/rviz_classic_sensors.png)

The Classic wrapper keeps `promise.urdf` unchanged. It differs from the Harmonic wrapper in these ways:

| Item | Harmonic (`promise.gazebo.urdf.xacro`) | Classic (`promise.gazebo_classic.urdf.xacro`) |
|---|---|---|
| ros2_control | `gz_ros2_control/GazeboSimSystem` | `gazebo_ros2_control/GazeboSystem`. Wheels use `velocity_pid` (kp 200) and steering and mast use `position_pid` (kp 350, kd 45), so the joints are torque-driven within the URDF effort limits. Plain `velocity`/`position` would set the joint state directly |
| Rocker differential | URDF `<mimic>` on Bullet Featherstone | Gazebo Classic ignores `<mimic>`. A closed linkage of SDF links and joints couples the rockers, as on a real rocker-bogie: a bar pivoting on the body 0.6 m above the rocker pivots, with a rod down to each rocker. It adds 1.5 kg and has no visuals or collisions. The coupling is exact to first order: the residual is 1.4e-4 rad at 0.2 rad of rocker travel |
| Cameras | `camera` sensors bridged by `ros_gz_bridge`; `stereo_info.py` publishes `camera_info` | `camera` sensors with `libgazebo_ros_camera.so`, which publishes the same image and `camera_info` topics, with the calibration's principal point and the right-camera `-fx × baseline` |
| OS1 | `gpu_lidar` | `gpu_ray` with `libgazebo_ros_ray_sensor.so`, publishing `/promise/os1/points_raw` for `lidar_filter.py` |
| Physics | Bullet Featherstone, 1 ms | ODE quickstep, 200 iterations, 1 ms (`worlds/moon_classic.world`). ODE's direct solver logged thousands of LCP errors |
| Wheel contact | kp 1e6, kd 100 | kp 1e6, kd 30000. With kd 100 the parked rover creeps forward about 2 mm/s in ODE |

Headless results on an RTX A2000 Laptop GPU, in the Docker image above:

- The four controllers activate.
- 0.10 m/s for 15 s drives 1.44–1.47 m straight: 0.5 mm drift, all six wheels turning.
- A 350 N lift on the front-left wheel swings the rockers about 0.15 rad in opposite directions, with at most 0.0009 rad of differential error. The rover settles back level afterwards.
- The mast reaches its commanded yaw and pitch.
- All four cameras publish 1280 × 720 images at 10 Hz, with the calibrated `camera_info`.
- The filtered OS1 cloud shows the test shapes.
- The real-time factor is 0.98–1.0, and the log has no errors.

Known differences from Harmonic:

- The filtered OS1 cloud averages about 7 Hz instead of 10 Hz. The plugin publishes the raw cloud reliably at 10 Hz, but some clouds are dropped before the filter. The Classic launch sets `lidar_filter.py`'s `reliable` parameter so it subscribes reliably, which raised the rate from about 5 Hz.
- The raw cloud is unorganized: one row of finite points, instead of 128 × 1024 with NaNs.
- `gzserver` 11.15.1 built on Ubuntu 24.04 aborts with "double free or corruption" when it exits. This happens with an empty world too, and does not affect the run.

### In the Apollo 16 lunar worlds

`launch/apollo16.launch.py` puts PROMISE in the Apollo 16 terrains from the `apollo16_worlds` package. It loads the world with its sun and Earth ephemeris, frame provider and lunar lighting. It spawns `promise.gazebo_classic.urdf.xacro` with this package's controllers, `cmd_vel` adapter, lidar filter and RViz view.

Run it in Docker. You need a colcon workspace whose `src` holds `apollo16_worlds` (with its Git LFS terrain pulled) and the packages its own launch files use. The host needs an NVIDIA GPU, the NVIDIA Container Toolkit and an X display. The commands below assume that workspace is at `~/lunar_ws`.

1. Build the image once, from this repository's root (about 20 minutes):

   ```bash
   docker build -t promise-gzclassic:jazzy ros2/gazebo_classic
   ```

2. Start a container that keeps the build between sessions. It mounts the workspace's `src`, with this package added as `src/promise_description`:

   ```bash
   xhost +local:docker
   docker run -d --name promise_apollo16 --gpus all -e NVIDIA_DRIVER_CAPABILITIES=all -e __GLX_VENDOR_LIBRARY_NAME=nvidia \
     -e DISPLAY -v /tmp/.X11-unix:/tmp/.X11-unix \
     -v ~/lunar_ws/src:/root/lunar_ws/src \
     -v "$PWD/ros2/promise_description:/root/lunar_ws/src/promise_description" \
     promise-gzclassic:jazzy sleep infinity
   ```

3. Build the workspace once (about 3 minutes). `gazebo_ros_pkgs` is already in the image, so any copy in the workspace is skipped:

   ```bash
   docker exec -it promise_apollo16 bash
   source /opt/setup_gazebo_classic.bash
   cd /root/lunar_ws
   colcon build --symlink-install --packages-skip gazebo_dev gazebo_msgs gazebo_ros gazebo_plugins gazebo_ros_pkgs \
     --cmake-args -DCMAKE_BUILD_TYPE=Release -DRMAGINE_DEPENDENCY_MODE=Local -DOGRE_PLUGIN_DIR=/usr/lib/x86_64-linux-gnu/OGRE-1.9.0
   ```

4. Launch, in the same shell. Gazebo and RViz open on the host display:

   ```bash
   source install/setup.bash
   ros2 launch promise_description apollo16.launch.py               # Apollo16-Origin, 2048 DEM
   ```

5. Drive, from a second host terminal:

   ```bash
   docker exec -it promise_apollo16 bash -c 'source /opt/setup_gazebo_classic.bash && source /root/lunar_ws/install/setup.bash && \
     ros2 topic pub -r 10 /cmd_vel geometry_msgs/msg/Twist "{linear: {x: 0.10}}"'
   ```

Later sessions only need `xhost +local:docker`, `docker start promise_apollo16`, and steps 4–5. Rerun step 3 after adding or changing C++ packages; launch, URDF and config edits take effect without rebuilding. Remove the container, and its build, with `docker rm -f promise_apollo16`.

Notes on the build:

- `build/`, `install/` and `log/` stay inside the container, under `/root/lunar_ws`. On the host, the container (running as root) creates two things in the workspace's `src`: an empty `promise_description` folder for the mount point, and the downloaded kernels below.
- On its first build, `irg_frame_provider` downloads SPICE kernels from NAIF into its source folder (`irg_frame_provider/kernels`, which is in its `.gitignore`).
- `--symlink-install` keeps `apollo16_worlds`' 6 GB of terrain from being copied into `install/`.
- In an environment that already has Gazebo Classic 11 for Jazzy, build the same workspace with the same `colcon` command and launch it the same way. It also needs `gazebo_ros2_control` (`master` branch) in the workspace, and `gdal-bin` for the Apollo 16 frame provider.

Launch arguments:

| Argument | Default | Meaning |
|---|---|---|
| `site` | `Origin` | `Origin` or `SiteAA` |
| `resolution` | `2048` | DEM resolution: `2048`, `4096` or `8192` |
| `x`, `y`, `z`, `Y` | 0, 0, 1.5, 0 | Spawn pose [m, rad]. The rover drops onto the terrain |
| `gui`, `rviz` | `true` | Start gzclient and RViz |
| `follow` | `true` | Start the gzclient camera on the sunlit side of the rover and follow it |
| `spawn_delay` | 5 | Seconds before spawning, so the terrain tiles finish loading |

![PROMISE in the Apollo16-Origin world, 2048 DEM](previews/apollo16_gazebo.png)

![RViz: robot model, filtered OS1 cloud of the Apollo 16 terrain and the stereo_left image](previews/apollo16_rviz.png)

The Apollo 16 worlds light the scene with real solar irradiance (about 1361 W/m²), and their shaders and cameras use a matching exposure. Plain Collada materials would render saturated white, so the launch converts the rover to SDF. Every visual gets the worlds' physically lit rover shader material with its NASA colour, read from `config/visual_colours.json`. Each turret camera gets `libIRGCameraSimSensorPlugin.so` with the same exposure as the worlds' GUI camera. The scene is set on 1972-04-22 with a low morning sun in the east, so the follow camera looks at the lit side of the rover.

`scripts/apollo16_drive_test.sh <workspace> <out_dir> [gui]` settles the rover, drives 0.10 m/s for 30 s, and records the distance, attitude, rocker differential and sensor rates. With `gui` it also saves screenshots of gzclient and RViz, like the two above. Results in Apollo16-Origin-2048, in the Docker image above on an RTX A2000 Laptop GPU:

- The four controllers activate. The rover settles on the slope at 1.1° roll and 3.6° pitch (nose up).
- Driving forward (+x, uphill) for 30 s covers 2.6–2.8 m over two runs. It climbs 0.18–0.19 m, pitches up to 5.6–5.9°, and drifts 5–6 cm sideways. All six wheels turn.
- The rockers follow the terrain at ±0.02 rad, with no measurable differential error.
- Headless, the real-time factor is 0.99, and the cameras and raw OS1 cloud run at 7–7.5 Hz of sim time. With gzclient and RViz open on the same GPU, they drop to about 2.5 Hz, and the real-time factor is 0.96.
- The world references a `libWorldBoundsMonitorPlugin.so` that its workspace doesn't provide, so it fails to load. The world's wheel-track plugin is configured for another rover's wheel links and logs errors, and PROMISE leaves no tracks. Neither affects the drive.
- The world uses ODE's direct (`world`) solver at 2 ms, which logs 50–120 "LCP internal error" messages per run.

## Blender and GLB

Open `blender/promise_wheel_animation.blend` in **Blender 4.5 or newer** and press Space. Frames 1–240 are an eight-second loop at 30 fps. Each wheel turns about its own axle; the rover stays in place for this animation demonstration. The key at frame 241 closes one full revolution. The wheel animation is not a simulated vehicle trajectory.

The GLB contains the same wheel animation as a single clip. Its glTF coordinates follow the standard +Y-up convention; the exporter converts the common Z-up model. Blender, ROS, MJCF and USD remain Z-up.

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

The generated files were verified with Blender 4.5.3, MuJoCo **4.0.0**, yourdfpy, xacro, OpenUSD 26.11, Gazebo Harmonic 8.15 and Gazebo Classic 11.15.1 with ROS 2 Jazzy. See `validation.json`, `references/sensor_validation.json` and `references/blender_validation.json` for the recorded results.

| Check | Result |
|---|---|
| URDF and all referenced Collada meshes | Parsed successfully; 29 links, 16 movable joints; nominal transforms match the common specification |
| Gazebo xacro | Expanded; four camera sensors, one GPU lidar and 16 ros2_control joint declarations |
| Gazebo / ROS 2 runtime | Headless launch: all 176 visual meshes load; four controllers active; 0.10 m/s `cmd_vel` for 15 s drives 1.50 m straight with all wheels turning; rocker differential held at 0.0 rad; mast reaches commanded yaw/pitch; filtered OS1 cloud and camera images published; no errors in the launch log |
| Apollo16-Origin-2048 runtime | Gazebo Classic 11.15.1 with `apollo16_worlds`: four controllers active; 0.10 m/s `cmd_vel` for 30 s drives 2.6–2.8 m uphill; rocker differential error below 1e-5 rad; cameras and OS1 at about 7 Hz of sim time headless; real-time factor 0.99 |
| Gazebo Classic 11 / ROS 2 runtime | Headless gzserver 11.15.1: four controllers active; 0.10 m/s `cmd_vel` for 15 s drives 1.44–1.47 m straight; a 350 N front-left wheel lift swings the rockers ±0.15 rad with at most 0.0009 rad differential error; mast reaches commanded yaw/pitch; four 1280 × 720 camera streams with calibrated `camera_info`; filtered OS1 cloud published; real-time factor 0.98–1.0; no errors in the launch log |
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

Source geometry is transformed, segmented and assigned joint pivots explicitly; this is not a renamed static rover mesh. NASA's meshes are used at full resolution; only the OS1 CAD is reduced for simulation. Simulation contacts use independent simple shapes. `build_geometry.py` reads only the PROMISE GLB and the Ouster CAD; `fetch_sources.py` still downloads the Curiosity and Perseverance files that earlier revisions used, so their pinned hashes stay checkable.

## NASA references and provenance

The dates below are the download/listing dates shown by NASA, not proof that every mesh was redesigned on that date. These were the newest relevant downloadable NASA listings found during this research.

1. [NASA announcement, November 7, 2026](https://www.nasa.gov/news-release/nasa-awards-moon-base-transportation-technology-science-projects/) — mission update, nuclear power and science payloads.
2. [NASA PROMISE mission](https://www.nasa.gov/mission/promise/) — Curiosity testbed body/mobility heritage, instrument descriptions and Lunar Dashcam.
3. [NASA PROMISE interactive model](https://www.nasa.gov/moonbase/promise-model/) — **the source of all rover geometry since revision 0.4.** The downloaded GLB is `source_assets/promise_nasa.glb`; it was unchanged when re-downloaded on November 16, 2026.
4. [NASA Curiosity Rover (MSL)](https://science.nasa.gov/3d-resources/curiosity-rover-msl/) — Clean Blender ZIP, listing dated July 7, 2026; body, MMRTG/radiators and suspension source for revisions up to 0.3.
5. [NASA Mars 2020 Perseverance Rover](https://science.nasa.gov/3d-resources/mars-2020-perseverance-rover/) — Blender ZIP listed October 16, 2026; GLB listed April 10, 2025. Wheel source for revisions up to 0.3.
6. [NASA Perseverance wheel description](https://www.nasa.gov/solar-system/nasas-perseverance-mars-rover-gets-its-wheels-and-air-brakes/) — approximately 52.5/52.6 cm diameter, 48 curved grousers.
7. [Supplied image, resolved to NASA's PROMISE rendering](https://www.nasa.gov/wp-content/uploads/2026/11/promise-7.jpg) — visual comparison, deployed drill pose.
8. [Existing Space ROS Curiosity URDF/xacro](https://github.com/space-ros/simulation/tree/main/models/curiosity_path/urdf) — inspected as a kinematic reference, including `curiosity_mars_rover_properties.xacro` and `left_wheel_group.xacro`. Its old ROS transmission/plugin configuration was not copied into this package.
9. [Another existing Curiosity ROS model](https://github.com/OMRIFIJI/curiosity-mars-rover) — identified during the requested existing-URDF search.
10. [MuJoCo 4.0 changelog](https://mujoco.readthedocs.io/en/4.0.0/changelog.html), [Jazzy gz_ros2_control](https://control.ros.org/jazzy/doc/gz_ros2_control/doc/index.html), and [PhysX mimic joint schema](https://docs.omniverse.nvidia.com/kit/docs/omni_usd_schema_physics/latest/physxschema/class_physx_schema_physx_mimic_joint_a_p_i.html) — simulator implementation references.

NASA/JPL-Caltech supplied the source visualization assets. The derived model and generated code are independent modifications, with no NASA endorsement. Source hashes are in `references/source_checksums.json`; object-level edits are recorded in `data/robot_spec.json`. See `NOTICE.md` for asset attribution and `LICENSE` for newly written code.
