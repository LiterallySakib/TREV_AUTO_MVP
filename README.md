# FSDS + ROS 2 Humble

The simulator runs on Windows. ROS 2 Humble runs in Docker and talks to it on port 41451. Graphs and camera views open in a browser desktop at http://localhost:6080 (password `vscode`).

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

In the container:

```bash
bash /workspaces/fsds_ros2/.devcontainer/scripts/launch-fsds-bridge.sh
```

Wait for `Connected to the simulator!`. Leave this terminal running. After it connects, the sim takes control through ROS and the arrow keys stop working. To keep keyboard driving while you watch sensors, press Ctrl+C and run:

```bash
ros2 launch fsds_ros2_bridge fsds_ros2_bridge.launch.py host:=host.docker.internal manual_mode:=true
```

### 4. Start the perception graph

This does not replace the simulator or the bridge. Leave the bridge terminal running. The perception launch is a second process: it subscribes to the lidar and camera topics the bridge is already publishing, and it does not drive the car. `cone_output` advertises `/control_command` and publishes nothing on it.

Open a second container shell from `.devcontainer`:

```bash
docker compose exec dev bash
```

```bash
cd /workspaces/fsds_ros2/ws
colcon build --symlink-install --packages-select fsds_perception_msgs fsds_perception
source install/setup.bash
ros2 launch fsds_perception perception.launch.py
```

Leave this terminal running too. The seven nodes stay up until you press Ctrl+C here. The bridge shell is still the one connected to the simulator.

### 5. Check data and the GUI

Open another container shell from `.devcontainer`. The bridge shell and the perception shell stay running.

```bash
docker compose exec dev bash
```

```bash
ros2 node list
ros2 topic hz /imu
```

`ros2 node list` should include `/ros_bridge` and the perception nodes `/ground_filtering`, `/cone_filtering`, `/cone_reconstruction`, `/mono_pipeline`, `/stereo_pipeline`, `/ekf_slam`, and `/cone_output`. `ros2 topic hz /imu` should print a steady rate. A rate around 170 Hz is a healthy link.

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
| **FSDS** | `/gss` | `geometry_msgs/msg/TwistWithCovarianceStamped` | Ground speed of the car. |
| **FSDS** | `/wheel_states` | `fs_msgs/msg/WheelStates` | Per-wheel rpm, rotation angle, and steering angle. |
| **FSDS** | `/lidar/Lidar1`, `/lidar/Lidar2` | `sensor_msgs/msg/PointCloud2` | Raw lidar points. The perception graph reads `/lidar/Lidar1`. |
| **FSDS** | `/fsds/cam1/image_color` | `sensor_msgs/msg/Image` | Left camera image. Mono uses this, and stereo uses it as the left image. |
| **FSDS** | `/fsds/cam2/image_color` | `sensor_msgs/msg/Image` | Right camera image for the stereo pipeline. |
| **FSDS** | `/fsds/cam1/camera_info`, `/fsds/cam2/camera_info` | `sensor_msgs/msg/CameraInfo` | Camera intrinsics for the matching image. |
| **FSDS** | `/signal/go` | `fs_msgs/msg/GoSignal` | Mission name and track name when the run starts. |
| **FSDS** | `/testing_only/odom` | `nav_msgs/msg/Odometry` | Ground-truth pose of the car. Testing only. |
| **FSDS** | `/testing_only/track` | `fs_msgs/msg/Track` | Ground-truth cone positions and colors. Testing only. |
| **FSDS** | `/control_command` | `fs_msgs/msg/ControlCommand` | Throttle, steering, and brake. The bridge applies this to the car. `cone_output` advertises the topic for planning to publish later. |
| **FSDS** | `/reset` | `fs_msgs/srv/Reset` | Service that resets the car. |
| **Ours** | `/perception/lidar/ground_filtered` | `fsds_perception_msgs/msg/GroundFiltered` | Lidar cloud after RANSAC ground removal. No fields yet. |
| **Ours** | `/perception/lidar/cone_filtered` | `fsds_perception_msgs/msg/ConeFiltered` | Cone clusters after DBSCAN. No fields yet. |
| **Ours** | `/perception/lidar/cones` | `fsds_perception_msgs/msg/LidarCones` | Cones reconstructed from the lidar clusters. No fields yet. |
| **Ours** | `/perception/mono/cones` | `fsds_perception_msgs/msg/MonoCones` | Cones from YOLO, RektNet, and PnP. No fields yet. |
| **Ours** | `/perception/stereo/cones` | `fsds_perception_msgs/msg/StereoCones` | Cones from SIFT and the ZED SDK. No fields yet. |
| **Ours** | `/perception/ekf/cones` | `fsds_perception_msgs/msg/EkfCones` | Fused cones: 3D coordinates relative to the car, plus color. No fields yet. |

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

## Perception graph

These are the nodes started in [step 4](#4-start-the-perception-graph). The executables are in `ws/src/fsds_perception/fsds_perception/`. The LiDAR, Point Grey, and stereo camera boxes are the bridge topics in the table above. Each later arrow has a message in `ws/src/fsds_perception_msgs/msg/` with no fields yet. `cone_output.py` advertises `/control_command` for planning to publish later.

| File | Subscribes | Publishes | Algorithm |
| --- | --- | --- | --- |
| `ground_filtering.py` | `/lidar/Lidar1` (`sensor_msgs/msg/PointCloud2`) | `/perception/lidar/ground_filtered` (`fsds_perception_msgs/msg/GroundFiltered`) | Ground filtering, RANSAC |
| `cone_filtering.py` | `/perception/lidar/ground_filtered` (`GroundFiltered`) | `/perception/lidar/cone_filtered` (`ConeFiltered`) | Cone filtering, DBSCAN |
| `cone_reconstruction.py` | `/perception/lidar/cone_filtered` (`ConeFiltered`) | `/perception/lidar/cones` (`LidarCones`) | Geometric filtering, then cone reconstruction |
| `mono_pipeline.py` | `/fsds/cam1/image_color` (`sensor_msgs/msg/Image`) | `/perception/mono/cones` (`MonoCones`) | YOLO, RektNet, PnP |
| `stereo_pipeline.py` | `/fsds/cam1/image_color`, `/fsds/cam2/image_color` (`sensor_msgs/msg/Image`) | `/perception/stereo/cones` (`StereoCones`) | SIFT, ZED SDK |
| `ekf_slam.py` | `/perception/lidar/cones` (`LidarCones`), `/perception/mono/cones` (`MonoCones`), `/perception/stereo/cones` (`StereoCones`) | `/perception/ekf/cones` (`EkfCones`) | EKF SLAM, late sensor fusion |
| `cone_output.py` | `/perception/ekf/cones` (`EkfCones`) | `/control_command` (`fs_msgs/msg/ControlCommand`) | 3D cone coordinates relative to the car, plus color |
