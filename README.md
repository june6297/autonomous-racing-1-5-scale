# 1:5 Scale Autonomous Racing Vehicle

This ROS 2 stack runs a 1:5 scale competition vehicle on NVIDIA Jetson. It provides three standalone controllers for camera-based lane following, LiDAR obstacle avoidance, and GPS waypoint tracking. Each controller has its own entry point and publishes steering and speed commands through the same vehicle interface.

## System architecture

```mermaid
flowchart LR
    ZED["ZED 2 camera"] -->|RGB image| Vision
    Lidar["RPLIDAR S2"] -->|Laser scan| FGM
    Segmenter["Local lane segmentation module"] -->|Lane mask| Vision
    Lidar -->|Emergency stop input| Vision
    GNSS["u-blox ZED-F9P"] -->|Position and heading of motion| GPS
    Route["Selected waypoint CSV"] --> GPS

    subgraph Controllers["Independent ROS 2 controllers"]
        Vision["Vision lane following"]
        FGM["Follow-the-Gap"]
        GPS["GPS waypoint tracking"]
    end

    Vision --> Command["/ackermann_cmd"]
    FGM --> Command
    GPS --> Command
    Command --> Bridge["ROS 2 vehicle interface"]
    Bridge -->|Serial| Vehicle["Steering and drive"]
```

| Controller | Inputs | Source |
| --- | --- | --- |
| Vision | Rectified camera images, LiDAR obstacle check | [`choi/vision.py`](choi/vision.py) |
| Follow-the-Gap (FGM) | LiDAR scans on `/scan` | [`choi/fgm.py`](choi/fgm.py) |
| GPS | u-blox `fix` and `navpvt`, [synthetic example waypoints](waypoints/example.csv) | [`choi/gps.py`](choi/gps.py) |

## Repository layout

| Directory | Role |
| --- | --- |
| [choi](choi/) | Vision, LiDAR and GPS controllers and their shared vehicle interface. |
| [ros2_ws/src](ros2_ws/src/) | Serial vehicle bridge, Slamtec RPLIDAR driver and ZED ROS 2 wrapper. |
| [choi_ws/src](choi_ws/src/) | u-blox GNSS driver, ROS messages, NMEA converter and NTRIP client. |
| [udev](udev/) | USB device rules for the vehicle bridge and LiDAR. |

## Build

The board configuration used Ubuntu 22.04, ROS 2 Humble, Python 3.10, and Jetson Linux 36.4.3. Vision used ZED SDK 5.0.1, CUDA 12.6, TensorRT 10.3.0, Ultralytics 8.4.21, and the Jetson build of PyTorch 2.5. The Python environment also included OpenCV 4.11, NumPy 1.24.4, pandas 1.3.5, pyproj 3.7.1, and pyserial 3.5. Use the same Python environment for the ROS bindings and controller dependencies.

Install the board runtime, CUDA and ZED SDK. The ZED wrapper also requires the external ROS package zed_msgs. Resolve the ROS dependencies, then build from the repository root. The combined build puts the drivers and u-blox message definitions in one ROS workspace.

```bash
source /opt/ros/humble/setup.bash
sudo apt install ros-humble-cv-bridge ros-humble-topic-tools
rosdep install --from-paths ros2_ws/src choi_ws/src --ignore-src -r -y
colcon build --base-paths ros2_ws/src choi_ws/src --merge-install \
  --allow-overriding ublox ublox_gps ublox_msgs ublox_serialization
```

On a new board, install the udev rules and reconnect the devices. The rules create `/dev/car` and `/dev/lidar`. The default GPS device is `/dev/ttyACM0`.

```bash
sudo install -m 644 udev/99-sensors.rules udev/99-lidar.rules /etc/udev/rules.d/
sudo udevadm control --reload-rules
```

For camera lane following, provide a local `choi/lane_segmentation.py` with a `segment_lanes(image)` function. It receives an OpenCV BGR image and returns a two-dimensional NumPy `uint8` mask of the same height and width, with lane pixels set to 255 and the background set to 0. The public [Vision controller](choi/vision.py) uses this mask for tracking and steering. The original trained weights and TensorRT engine are private.

## Run a controller

Start each process in its own terminal at the repository root. Source the ROS underlay and workspace in every terminal. Use the same ROS domain across processes. The original board used `7`.

```bash
source /opt/ros/humble/setup.bash
source install/local_setup.bash
export ROS_DOMAIN_ID=7
```

Start the vehicle interface and the sensor drivers for the controller you want to run.

| Process | Command |
| --- | --- |
| Vehicle interface | `ros2 launch scale_vehicle_control bringup.launch.py` |
| LiDAR with RViz | `ros2 launch rplidar_ros view_rplidar_s2_launch.py` |
| ZED 2 camera | `ros2 launch zed_wrapper zed_camera.launch.py camera_model:=zed2 ros_params_override_path:="$PWD/choi/zed_params.yaml"` |
| u-blox GPS | `ros2 launch ublox_gps ublox_gps_node-launch.py` |

Run one controller at a time when connected to the vehicle. All three publish to `/ackermann_cmd`. To switch controllers, stop the running process with `Ctrl+C` before starting the next one.

For GPS, set `ROUTE_CSV` to the absolute path of the surveyed CSV for your vehicle. For a simulation, use `export ROUTE_CSV="$PWD/waypoints/example.csv"` to load the synthetic ellipse. The GPS node requires an explicit route on startup.

| Task | Command |
| --- | --- |
| Follow camera lanes | `python3 -m choi.vision` |
| Avoid obstacles with LiDAR | `python3 -m choi.fgm` |
| Follow the GPS route in waypoint order | `python3 -m choi.gps --ros-args -p waypoint_file:="$ROUTE_CSV"` |
| Follow the GPS route in reverse waypoint order | `python3 -m choi.gps --ros-args -p waypoint_file:="$ROUTE_CSV" -p direction:=reverse` |

GPS control waits until the receiver establishes a heading of motion after approximately 0.2 m of initial movement. Vision and GPS logs are written to `choi/logs/`.

### Optional RTK corrections

Start the NMEA converter and RTCM relay in separate ROS terminals.

```bash
ros2 run fix2nmea fix2nmea
```

```bash
ros2 run topic_tools relay /rtcm /ntrip_client/rtcm
```

In the NTRIP terminal, export the four variables below with values from your correction service. They can also be loaded from a local `.ntrip.env` file, which Git ignores.

```bash
export NTRIP_HOST='caster.example.org'
export NTRIP_MOUNTPOINT='<mountpoint>'
export NTRIP_USERNAME='<username>'
export NTRIP_PASSWORD='<password>'
ros2 launch ntrip_client ntrip_client_launch.py
```

## Driver baselines

The source trees include board-specific driver changes and launch settings. The GPS configuration uses a 10 Hz measurement rate.

| Driver source | Upstream commit |
| --- | --- |
| [Vehicle control](https://github.com/Gukdoli/1-5-scale_vehicle_control) | `3927e0d1157949c762d67632cb7096f13ea5b760` |
| [RPLIDAR ROS](https://github.com/Slamtec/rplidar_ros) | `d71b45d770e0424f5f81cdd5be032fcbbcc6b35a` |
| [ZED ROS 2 wrapper](https://github.com/stereolabs/zed-ros2-wrapper) | `b07d7e5fe44f2590507e2559d8dd8e5b35080d75` |
| [RTK GPS NTRIP](https://github.com/olvdhrm/RTK_GPS_NTRIP) | `38f8f0c1e39a0f5a91d5ef00170dda0c0cbb1333` |
