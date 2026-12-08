# 1:5 Scale Autonomous Racing Vehicle

ROS 2 controller source for a 1:5 scale competition vehicle on NVIDIA Jetson. The three controllers publish steering and speed commands on `/ackermann_cmd`. Run one controller at a time.

| Controller | Inputs | Source |
| --- | --- | --- |
| Follow-the-Gap obstacle avoidance | RPLIDAR laser scans | [FGM controller](choi/fgm.py) |
| GPS waypoint tracking | u-blox position and heading, selected waypoint CSV | [GPS controller](choi/gps.py) |
| Camera lane following | Rectified camera images, a local lane segmenter and LiDAR obstacle checks | [Vision controller](choi/vision.py) |

## Environment

The original board ran Ubuntu 22.04, ROS 2 Humble and Python 3.10. Source the ROS environment and the workspace containing the vehicle interface and sensor drivers before running a controller. The controllers use NumPy, pandas, pyproj, OpenCV and the ROS message packages imported by each node. [Shared vehicle interface code](choi/drive_common.py)

## GPS and LiDAR

For a GPS simulation, the included [synthetic ellipse](waypoints/example.csv) provides WGS84 latitude and longitude in the zone used by the controller (UTM 52N). Select your own surveyed CSV before connecting the controller to a vehicle.

```bash
python3 -m choi.gps --ros-args -p waypoint_file:="$PWD/waypoints/example.csv"
```

To follow the selected route in reverse, add `-p direction:=reverse`. Run the LiDAR controller with `python3 -m choi.fgm`.

## Camera lane following

The camera controller includes lane tracking, steering, LiDAR obstacle checks and visualization. Supply a local `choi/lane_segmentation.py` defining `segment_lanes(image)` before running `python3 -m choi.vision`. The function receives an OpenCV BGR image and must return a two-dimensional NumPy `uint8` mask of the same height and width (lane pixels 255, background 0). Use a segmenter and weights you have permission to run. The [camera settings](choi/zed_params.yaml) describe the original ZED configuration.

## Sensor and vehicle drivers

These upstream revisions were the starting points for the board-specific ROS workspace. Install and configure the drivers separately for your hardware.

| Driver | Source revision |
| --- | --- |
| Vehicle control | [Gukdoli vehicle interface](https://github.com/Gukdoli/1-5-scale_vehicle_control/tree/3927e0d1157949c762d67632cb7096f13ea5b760) |
| RPLIDAR | [Slamtec ROS driver](https://github.com/Slamtec/rplidar_ros/tree/d71b45d770e0424f5f81cdd5be032fcbbcc6b35a) |
| ZED | [Stereolabs ROS 2 wrapper](https://github.com/stereolabs/zed-ros2-wrapper/tree/b07d7e5fe44f2590507e2559d8dd8e5b35080d75) |
| u-blox and NTRIP | [RTK GPS workspace](https://github.com/olvdhrm/RTK_GPS_NTRIP/tree/38f8f0c1e39a0f5a91d5ef00170dda0c0cbb1333) |
