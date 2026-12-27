# grasp_point_cv

Grasp candidates from a RealSense RGB-D camera without neural networks.
The node finds round objects with `cv::HoughCircles`, takes the median depth around each centre and returns 3D points through a ROS 2 service.

## Interface

- Service `/grasp_point_cv/get_grasp_candidates` (`grasp_point_cv_interfaces/srv/GetGraspCandidates`).
- Subscribes to:
  - `/camera/camera/color/image_raw` (`sensor_msgs/Image`)
  - `/camera/camera/aligned_depth_to_color/image_raw` (`sensor_msgs/Image`, 16UC1 in mm, or 32FC1 in m from a simulator)
  - `/camera/camera/color/camera_info` (`sensor_msgs/CameraInfo`)
- Publishes `/grasp_point_cv/debug_image` (`sensor_msgs/Image`, circles drawn, on each call).

The response holds the candidates best first, with a score per candidate.
Positions are in metres in `camera_color_optical_frame`, stamped with the capture time of the colour image.
The orientation is identity, because a circle has no rotation.

## Build

```bash
source /opt/ros/jazzy/setup.bash
colcon build --packages-up-to grasp_point_cv
source install/setup.bash
```

## Run with the camera

Needs a RealSense D435 on a USB 3 port (on USB 2 the camera drops out).
One command starts the camera driver with aligned depth and the node:

```bash
ros2 launch grasp_point_cv grasp_point_cv.launch.py
```

## Run with a rosbag

Record one with the camera running (the command above), moving the objects in front of it:

```bash
ros2 bag record /camera/camera/color/image_raw /camera/camera/aligned_depth_to_color/image_raw \
  /camera/camera/color/camera_info /tf_static -o <bag_name>
```

Play it back and start only the node:

```bash
ros2 launch grasp_point_cv grasp_point_cv.launch.py camera:=false
ros2 bag play <bag_name> --loop
```

## Run in Isaac Sim

With the simulation running ([manipulation_isaac_sim](../manipulation_isaac_sim/README.md)), its wrist camera publishes the same topics as the real one.
Start only the node, with the thresholds for the rendered images:

```bash
ros2 launch grasp_point_cv grasp_point_cv.launch.py camera:=false \
  params_file:=$(ros2 pkg prefix grasp_point_cv)/share/grasp_point_cv/config/grasp_point_cv_sim.yaml
```

`config/grasp_point_cv_sim.yaml` lowers the Hough thresholds, because the rendered caps have softer edges than on the real camera; the other parameters keep their defaults.
Point the camera at the objects first: in the `home` pose it looks up, past everything.

## Ask for candidates

```bash
ros2 service call /grasp_point_cv/get_grasp_candidates grasp_point_cv_interfaces/srv/GetGraspCandidates
```

The debug image is in `rqt_image_view` on `/grasp_point_cv/debug_image`.

## Parameters

All parameters are in [config/grasp_point_cv.yaml](config/grasp_point_cv.yaml): topics, Hough settings, depth window, colour/depth sync tolerance.
The launch file reads the installed copy, so after editing run `colcon build` (it only copies the file, nothing is compiled) and restart.
To try other values without touching the package, pass your own file:
`ros2 launch grasp_point_cv grasp_point_cv.launch.py params_file:=/path/to/params.yaml`.
For a bag without depth, set `fixed_z` to the distance in metres.

The node checks the parameters at start and refuses to start with invalid ones, logging the reason.
`hough.blur_kernel` and `depth_window` must be odd and positive, `hough.min_radius` must not exceed `hough.max_radius`, and `hough.dp`, the thresholds and `max_sync_dt` must be positive.

## Tests

The unit tests check the logic on synthetic images, without a camera:

```bash
colcon test --packages-select grasp_point_cv --event-handlers console_direct+
colcon test-result --verbose
```

`colcon test` also runs the ament linters (cpplint, uncrustify, flake8 and others).

## Code layout

- `include/grasp_point_cv/grasp_point_cv.hpp`, `src/grasp_point_cv.cpp`: the math (Hough, median depth, pinhole), OpenCV only, no ROS.
- `include/grasp_point_cv/grasp_point_cv_ros.hpp`, `src/grasp_point_cv_ros.cpp`: the node class (subscriptions, service, parameters).
- `src/grasp_point_cv_node.cpp`: `main`.
- `test/test_grasp_point_cv.cpp`: gtest unit tests of the logic.
