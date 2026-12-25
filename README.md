# FSDS + ROS 2 Humble

The simulator runs on Windows. ROS 2 Humble runs in Docker and connects to
FSDS on port `41451`. The [one-command launcher](#one-command-slam-and-foxglove-session)
starts the live SLAM stack and serves it to Foxglove at `ws://127.0.0.1:8765`.
The container desktop for RViz and rqt is at `http://localhost:6080` with password `vscode`.

## PC requirements

Both pieces run at the same time: the FSDS Windows app (Unreal Engine 4.27) and a Docker Desktop Linux container (ROS 2, the bridge compile, and the noVNC desktop). Docker needs WSL2, so virtualization has to be enabled.

| | Minimum | Comfortable |
| --- | --- | --- |
| OS | Windows 10/11 64-bit | Windows 11 64-bit |
| CPU | 4 cores | 8 cores |
| RAM | 16 GB | 32 GB |
| GPU | DirectX 11, 2 GB VRAM | Discrete GPU, 4 GB VRAM |
| Disk free | 30 GB | 50 GB |

16 GB is enough to compile the bridge and drive the car. The first `docker compose build` and AirLib compile use several cores for a long time. 32 GB leaves room for the sim, the container, and the editor together. The sim uses the Windows GPU. `rviz2` inside the container is software OpenGL, so it does not need a GPU passed into Docker.

The one-time compile is stored on Docker volumes. Restarting the container does not repeat it.

| Volume | What it keeps |
| --- | --- |
| `fsds_ros2_fsds_src` | FSDS v2.2.0 checkout, AirLib, and the built ROS 2 bridge |
| `fsds_ros2_ws_build` | `ws/build` |
| `fsds_ros2_ws_install` | `ws/install` |
| `fsds_ros2_ws_log` | `ws/log` |

`docker compose stop` and `docker compose down` keep these volumes. `docker compose down -v` deletes them, and the initial setup has to be run again.

Git Bash hides folders that start with a dot. From the repo root, `cd .devcontainer` still works. `ls -a` shows the folder.

---

## Initial setup

Do this once.

### 1. Start Docker Desktop

Open Docker Desktop and wait until the engine is running. If it is not running, `docker compose` fails with `dockerDesktopLinuxEngine: The system cannot find the file specified.`

### 2. Build the image and start the container

```bash
cd .devcontainer
docker compose up -d --build
docker compose exec dev bash
```

The first build downloads ROS 2 and the desktop. Open http://localhost:6080, click **Connect**, and enter `vscode`. That page is the container desktop.

### 3. Compile the bridge onto the volumes

In the container:

```bash
bash /workspaces/fsds_ros2/.devcontainer/scripts/bootstrap.sh
```

Wait until it prints `Ready.` This clones FSDS v2.2.0 and compiles AirLib. It takes a long time and prints many Eigen warnings. Those warnings are normal. If it stops partway, run the same command again. Finished steps are skipped.

When it finishes, the bridge binary is on `fsds_ros2_fsds_src` and the workspace install is on `fsds_ros2_ws_install`. Running bootstrap again prints `Nothing to build.`

### 4. Download the simulator

Download [fsds-v2.2.0-windows.zip](https://github.com/FS-Driverless/Formula-Student-Driverless-Simulator/releases/download/v2.2.0/fsds-v2.2.0-windows.zip) and unzip it. Allow inbound TCP **41451** in Windows Firewall for `FSDS.exe`.

---

## Workflow after setup

### One-command SLAM and Foxglove session

With Docker Desktop running, open Windows PowerShell at the repository root:

```powershell
powershell.exe -NoProfile -ExecutionPolicy Bypass -File .\run-fsds.ps1
```

The launcher opens FSDS with the repo's sensor settings and starts SLAM and
Foxglove. Click **Run simulation** in FSDS. The launcher waits for the simulator
RPC port before starting the ROS bridge. All the launch logs appear in the same
terminal. If FSDS is installed elsewhere, add `-SimulatorPath` with the full
path to its `FSDS.exe`.

In Foxglove, connect to `ws://127.0.0.1:8765` and import the
[TREV Cone SLAM layout](ws/src/fsds_slam/config/TREV%20Cone%20SLAM.json) once.
Press **Ctrl+C** in the launcher terminal to stop its ROS processes. Close FSDS
when you're done. Docker stays available for the next run.

The steps below are useful when running the components separately.

### 1. Start the container

Docker Desktop must be running. From `.devcontainer`:

```bash
docker compose up -d
docker compose exec dev bash
```

Do not pass `--build` unless the image itself changed. Open http://localhost:6080, click **Connect**, password `vscode`.

### 2. Start the simulator

In PowerShell, point `FSDS.exe` at this repo's sensor file:

```powershell
& "C:\path\to\FSDS.exe" -settings "C:\path\to\fsds_ros2\sim\settings.json"
```

The window opens on a menu. Click **Run simulation**. The on-screen log should say it loaded `sim\settings.json`. A line about reflection captures needing a rebuild is normal. Arrow keys drive the car until the bridge connects.

Port 41451 opens only after **Run simulation**.

### 3. Start the bridge

For [live cone SLAM](#live-cone-slam) or [simulated detections alone](#simulated-cone-detections),
start the chosen launch file in a separate terminal **before** the bridge.
FSDS sends its track once at startup.

In the container:

```bash
bash /workspaces/fsds_ros2/.devcontainer/scripts/launch-fsds-bridge.sh
```

Wait for `Connected to the simulator!`. Leave this terminal running. After it connects, the sim takes control through ROS and the arrow keys stop working. To keep keyboard driving while you watch sensors, press Ctrl+C and run:

```bash
ros2 launch fsds_ros2_bridge fsds_ros2_bridge.launch.py host:=host.docker.internal manual_mode:=true
```

### 4. Start the perception graph

This does not replace the simulator or the bridge. Leave the bridge terminal running. The bringup launch is a second process: it starts the perception graph and the planning node. Perception subscribes to `/lidar/Lidar1`, `/lidar/Lidar2`, and the camera topics the bridge is already publishing. Planning publishes `/control_command` and does not drive the car until it sends a command.

Open a second container shell from `.devcontainer`:

```bash
docker compose exec dev bash
```

```bash
cd /workspaces/fsds_ros2/ws
colcon build --symlink-install --packages-select fsds_perception_msgs fsds_perception fsds_planning
source install/setup.bash
ros2 launch fsds_planning bringup.launch.py
```

Leave this terminal running too. The three perception nodes and `/planning` stay up until you press Ctrl+C here. The bridge shell is still the one connected to the simulator.

### 5. Check data and the GUI

Open another container shell from `.devcontainer`. The bridge shell and the perception shell stay running.

```bash
docker compose exec dev bash
```

```bash
ros2 node list
ros2 topic hz /imu
```

`ros2 node list` should include `/ros_bridge`, `/planning`, and the perception nodes `/lidar_pipeline`, `/mono_pipeline`, and `/stereo_pipeline`. `ros2 topic hz /imu` should print a steady rate. A rate around 170 Hz is a healthy link. After both lidars have published, `ros2 topic hz /perception/lidar/cones` should also print a rate.

On the desktop (http://localhost:6080), from that same container shell:

```bash
rqt_graph
rviz2
ros2 run rqt_image_view rqt_image_view /fsds/cam1/image_color
```

A host terminal does not have `rqt_graph`.

**FSDS** topics come from the bridge. **Ours** are the perception graph.

| Source | Topic | Message | Output |
| --- | --- | --- | --- |
| **FSDS** | `/imu` | `sensor_msgs/msg/Imu` | Linear acceleration and angular velocity of the car. |
| **FSDS** | `/gps` | `sensor_msgs/msg/NavSatFix` | Latitude, longitude, and altitude. |
| **FSDS** | `/gss` | `geometry_msgs/msg/TwistWithCovarianceStamped` | Exact simulated ground velocity. The velocity estimator adds sensor noise in FSDS mode. |
| **Ours** | `/state_estimation/velocity` | `geometry_msgs/msg/TwistWithCovarianceStamped` | EKF forward and left velocity in m/s and yaw rate in rad/s. Included in the SLAM launch. |
| **Ours** | `/slam/pose` | `geometry_msgs/msg/PoseWithCovarianceStamped` | Local vehicle pose and planar covariance in `slam_map`. Ends at loop closure. |
| **Ours** | `/slam/path` | `nav_msgs/msg/Path` | Up to 1,200 optimized poses in `slam_map`. |
| **Ours** | `/slam/markers` | `visualization_msgs/msg/MarkerArray` | Track-colored cone boxes and green vehicle box for Foxglove. |
| **Ours** | `/slam/cone_map` | `fsds_perception_msgs/msg/ConeDetections` | Optimized cone locations in `slam_map`, with first-observed colors. |
| **Ours** | `/slam/map_frozen` | `std_msgs/msg/Bool` | True after the first verified loop closure. |
| **FSDS** | `/wheel_states` | `fs_msgs/msg/WheelStates` | Per-wheel rpm, rotation angle, and steering angle. |
| **FSDS** | `/lidar/Lidar1`, `/lidar/Lidar2` | `sensor_msgs/msg/PointCloud2` | Raw lidar points. `/lidar_pipeline` reads both topics. |
| **FSDS** | `/fsds/cam1/image_color` | `sensor_msgs/msg/Image` | Left camera image. Mono uses this, and stereo uses it as the left image. |
| **FSDS** | `/fsds/cam2/image_color` | `sensor_msgs/msg/Image` | Right camera image for the stereo pipeline. |
| **FSDS** | `/fsds/cam1/camera_info`, `/fsds/cam2/camera_info` | `sensor_msgs/msg/CameraInfo` | Camera intrinsics for the matching image. |
| **FSDS** | `/signal/go` | `fs_msgs/msg/GoSignal` | Mission name and track name when the run starts. |
| **FSDS** | `/testing_only/odom` | `nav_msgs/msg/Odometry` | Ground-truth pose of the car. Testing only. |
| **FSDS** | `/testing_only/track` | `fs_msgs/msg/Track` | Ground-truth cone positions and colors. Testing only. |
| **Ours** | `/perception/sim/cones` | `fsds_perception_msgs/msg/ConeDetections` | Simulated noisy detections in the vehicle frame. Testing only. |
| **FSDS** | `/control_command` | `fs_msgs/msg/ControlCommand` | Throttle, steering, and brake. The bridge applies this to the car. `planning.py` publishes it. |
| **FSDS** | `/reset` | `fs_msgs/srv/Reset` | Service that resets the car. |
| **Ours** | `/perception/lidar/cones` | `fsds_perception_msgs/msg/LidarCones` | Cones from `/lidar_pipeline` after both lidar clouds arrive. No fields yet. |
| **Ours** | `/perception/mono/cones` | `fsds_perception_msgs/msg/MonoCones` | Cones from YOLO, RektNet, and PnP. No fields yet. |
| **Ours** | `/perception/stereo/cones` | `fsds_perception_msgs/msg/StereoCones` | Cones from SIFT and the ZED SDK. No fields yet. |

One throttle command:

```bash
ros2 topic pub --once /control_command fs_msgs/msg/ControlCommand \
  "{header: {frame_id: ''}, throttle: 0.2, steering: 0.0, brake: 0.0}"
```

Your own nodes go in `ws/src` and subscribe to these topics directly. `fs_msgs` is already in the workspace.

```bash
cd /workspaces/fsds_ros2/ws
colcon build --symlink-install --packages-skip fsds_ros2_bridge
source install/setup.bash
```

The running bridge is the one stored on `fsds_ros2_fsds_src`, under `/root/Formula-Student-Driverless-Simulator/ros2`. The `fsds_ros2_bridge` folder in `ws/src` is skipped because it expects AirSim at a different path.

### 6. Stop

Ctrl+C the perception launch, then Ctrl+C the bridge. Close `FSDS.exe`. From `.devcontainer`:

```bash
docker compose stop
```

Next session starts at [Workflow after setup](#workflow-after-setup).

### If something stays quiet

- The bridge log still says `Waiting for connection`: click **Run simulation**. The menu does not open port 41451.
- http://localhost:6080 does not load: from `.devcontainer`, `docker compose ps` should show `0.0.0.0:6080->6080/tcp`.
- A GUI command runs and no window appears: `echo $DISPLAY` must print `:1`. Open the shell with `docker compose exec dev bash`.
- Bootstrap did not print `Ready.` or `Nothing to build.`: run it again. AirLib trouble clears by deleting `/root/Formula-Student-Driverless-Simulator/AirSim/build_debug` on the `fsds_ros2_fsds_src` volume and rerunning bootstrap.
- `/perception/lidar/cones` stays quiet: `/lidar_pipeline` waits until both `/lidar/Lidar1` and `/lidar/Lidar2` have published. Check `ros2 topic hz /lidar/Lidar1` and `ros2 topic hz /lidar/Lidar2`.

## Cone SLAM

The SLAM node integrates the velocity estimator's body twist and corrects the
pose with vehicle-relative cone detections. The graph associates observations
using Mahalanobis distance, checks loop closures against the cone layout and
freezes the map and trajectory on the first verified closure. This ends both
mapping and localization. Only the simulated cone publisher subscribes to the
testing topics.

### Build and test

Run these in the development container. New image builds install GTSAM 4.3
in an isolated Python 3.14 environment. The ROS nodes keep Humble's Python 3.10.
The ROS node keeps one local GTSAM process running and exchanges graph updates
over a private socket. The setup script also works in existing containers.

```bash
cd /workspaces/fsds_ros2/ws
test -x /opt/cone-slam/bin/python || bash ../.devcontainer/scripts/install-slam.sh
colcon build --symlink-install --packages-up-to fsds_slam
source install/setup.bash
colcon test --packages-select fsds_state_estimation fsds_slam
colcon test-result --test-result-base build/fsds_state_estimation --verbose
colcon test-result --test-result-base build/fsds_slam --verbose
```

The graph comes from `Terps-Racing-EV/cone-slam-sim` at `5e34850`. The tests use
synthetic cones and odometry and run without FSDS. To run the graph tests
directly from `ws`, use the isolated interpreter with the source package on its path.

```bash
PYTHONPATH=src/fsds_slam /opt/cone-slam/bin/python -P src/fsds_slam/test/check_graph_slam.py -v
```

### Live cone SLAM

Start this launch file in the container before the bridge. It starts the velocity
estimator, simulated cone publisher and SLAM node together. Stop any earlier
instances first to avoid duplicate publishers.

```bash
source /workspaces/fsds_ros2/ws/install/setup.bash
ros2 launch fsds_slam slam.launch.py foxglove:=true
```

In another container shell, start the bridge with testing topics enabled.
For keyboard driving use the following command.

```bash
ros2 launch fsds_ros2_bridge fsds_ros2_bridge.launch.py host:=host.docker.internal manual_mode:=true competition_mode:=false
```

Wait for `Received track` in the launch terminal. If the track was missed,
restart the bridge while the publisher is listening. Connect Foxglove to
`ws://127.0.0.1:8765` and import the [TREV Cone SLAM layout](ws/src/fsds_slam/config/TREV%20Cone%20SLAM.json).

1. Drive in FSDS. While the indicator reads **Mapping**, the green box follows the
   estimated vehicle pose over the ground grid. The box and chase camera
   interpolate between estimates at up to 60 Hz, about one SLAM update behind.
2. When SLAM verifies a previously seen cone layout, it applies the loop
   correction and shows **Map frozen**. Crossing the start line alone does
   not trigger closure.
3. The vehicle box and cones stay fixed even if you keep driving or lose
   sensor data. SLAM stops publishing live poses and repeats the final scene
   once per second with its original timestamps so Foxglove can reconnect.
   Press **Backspace** in FSDS to return to the start. When simulator odometry
   shows the reset jump, SLAM starts a fresh run and Foxglove clears the old
   markers. A reset at almost the same pose may not produce a detectable jump.

Check these outputs in a third container shell while mapping.

```bash
ros2 topic echo /slam/pose --once
ros2 topic echo /slam/cone_map --once
ros2 topic hz /slam/pose
```

When the updated velocity node and cone publisher are already running, start
only the graph with `ros2 run fsds_slam slam`. Both inputs must use the same
vehicle frame (`body_frame:=fsds/FSCar` by default) and acquisition clock.
The EKF includes IMU-derived yaw rate in `twist.twist.angular.z` at the same
stamp as linear velocity. SLAM uses the largest reported diagonal variances
over each interval, with the noise floors from `slam.yaml`.

- The first valid velocity sets the origin and heading of `slam_map`. This
  local frame has no alignment to the FSDS world. Pose and cone map messages
  retain their estimation timestamps. The `slam_vehicle` display transform
  uses interpolated timestamps while the car is moving.
- SLAM interpolates twists at scan times, integrates turns and lateral motion,
  and skips duplicate or already processed timestamps. With no scans it
  advances by velocity alone at 10 Hz after allowing 50 ms for late scans.
  A pose by itself does not confirm that the track was received.
- Before closure, output stops when velocity stops. If the next velocity stamp jumps ahead by
  more than `velocity_timeout_s` (0.2 s by default), SLAM discards the old
  map and starts over. Check pose age before use. Restart the stack after
  changing tracks or moving the sensor clock backward.

### Simulated cone detections

To run the simulated publisher on its own, start
`ros2 launch fsds_slam simulated_cones.launch.py` before the bridge and inspect
`ros2 topic echo /perception/sim/cones --once`.

The node reads `/testing_only/track` and `/testing_only/odom`. Each scan carries
the odometry stamp and vehicle child frame, with x forward and y left in metres.
It preserves cone colors and publishes empty scans when no cones are visible.
The default rate is 10 Hz in simulator time, limited by available odometry.
The visibility limits are under 15 m range and at most 1 m behind the car.
Independent Gaussian noise defaults to 0.05 m in range and 0.007 rad in bearing.
The `cone_observation` keys in [slam.yaml](ws/src/fsds_slam/config/slam.yaml)
are startup parameters. For a repeatable noise sequence, run
`ros2 run fsds_slam simulated_cones --ros-args -p noise_seed:=42` in place of the launch command.

## Velocity estimator

Run one estimator alongside the bridge. In the container, stop any previous
estimator before launching the updated version.

```bash
cd /workspaces/fsds_ros2/ws
colcon build --symlink-install --packages-select fsds_state_estimation
source install/setup.bash
ros2 run fsds_state_estimation velocity_estimator
```

The EKF uses three inputs. It never reads testing topics, wheel states, steering
angles, drivetrain commands or the IMU quaternion. A single motor does not
establish which wheel speeds are measured or how slip affects them.

| Input | What to supply on the car | Default FSDS treatment |
| --- | --- | --- |
| `/imu` | Body x/y acceleration in m/s² and z yaw rate in rad/s | FSDS already simulates noise and bias on these channels. Its exact orientation is ignored. |
| `/gss` | Signed forward and left velocities in m/s at the vehicle reference point | Adds independent Gaussian noise with 0.32 m/s standard deviation per axis. |
| `/gps` | Valid latitude and longitude fixes | Adds independent Gaussian noise with 1 m standard deviation per horizontal axis, including the first fix. |

The default `sensor_mode:=fsds` applies noise inside the node. Raw bridge topics
are unchanged. Use `--ros-args -p noise_seed:=42` for repeatable noise with
the same input sequence. The default seed of -1 varies between runs.

For recorded or live hardware data, use the following command after adapting
the topics and frames. Hardware mode disables all added noise.

```bash
ros2 run fsds_state_estimation velocity_estimator --ros-args -p sensor_mode:=hardware
```

- Use synchronized acquisition timestamps. Transform the IMU and GSS to the
  same named vehicle frame (x forward, y left, positive yaw left). Account for
  mounting offsets in the drivers. A speed-only GSS cannot supply lateral
  velocity. Do not fill a missing axis with zero.
- The model assumes a locally level track. For slopes or appreciable pitch and
  roll, provide gravity-compensated planar acceleration from real sensor fusion.
  GPS corrections begin once accumulated motion and GPS displacement agree
  over a sufficient distance (about 8.5 m at the default uncertainty).
- The node buffers samples for `reorder_seconds` (0.04 s). It requires IMU
  and GSS to start. After gaps exceeding `imu_timeout_s` (0.2 s) or
  `gss_timeout_s` (0.5 s), it waits for fresh inputs and reinitializes.
  Consumers must check output age. Restart the node if replay time jumps backward.
- Treat `gss_sigma_m_s`, `gps_min_position_sigma_m` and `gyro_sigma_rad_s`
  (0.035 rad/s) as provisional standard deviation floors. The first two also
  set the simulated noise. Larger reported diagonal variances take precedence
  in the EKF. `velocity_noise_density` defaults to 0.3 m/s per √s.
  Calibrate against stationary and driving logs before using these settings
  on the vehicle. Check timing, turns, braking, sensor bias and dropouts.

Run `colcon test --packages-select fsds_state_estimation` followed by
`colcon test-result --verbose` from the workspace to check the estimator.

## Perception graph

These are the nodes started in [step 4](#4-start-the-perception-graph). The executables are in `ws/src/fsds_perception/fsds_perception/`. Lidar, mono, and stereo each have one pipeline node. Each pipeline publishes a cone message in `ws/src/fsds_perception_msgs/msg/` with no fields yet. `planning.py` subscribes to those three `/perception` topics and publishes `/control_command`.

`lidar_pipeline.py` keeps the latest cloud from `/lidar/Lidar1` and `/lidar/Lidar2`. It publishes `/perception/lidar/cones` after both topics have arrived. Ground filtering, cone clustering, and cone reconstruction run inside that one node.

| File | Subscribes | Publishes | Algorithm |
| --- | --- | --- | --- |
| `lidar_pipeline.py` | `/lidar/Lidar1`, `/lidar/Lidar2` (`sensor_msgs/msg/PointCloud2`) | `/perception/lidar/cones` (`LidarCones`) | Ground filtering, RANSAC, DBSCAN, geometric filtering, then cone reconstruction |
| `mono_pipeline.py` | `/fsds/cam1/image_color` (`sensor_msgs/msg/Image`) | `/perception/mono/cones` (`MonoCones`) | YOLO, RektNet, PnP |
| `stereo_pipeline.py` | `/fsds/cam1/image_color`, `/fsds/cam2/image_color` (`sensor_msgs/msg/Image`) | `/perception/stereo/cones` (`StereoCones`) | SIFT, ZED SDK |
| `planning.py` | `/perception/lidar/cones`, `/perception/mono/cones`, `/perception/stereo/cones` | `/control_command` (`fs_msgs/msg/ControlCommand`) | Planning. Lives in `fsds_planning`. |
