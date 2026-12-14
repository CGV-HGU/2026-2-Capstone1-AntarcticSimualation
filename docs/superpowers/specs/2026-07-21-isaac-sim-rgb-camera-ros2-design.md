# Isaac Sim RGB Camera to ROS 2 Design

## Goal

Provide a minimal, script-controlled Isaac Sim 5.1 scene that publishes an
independent RGB camera to ROS 2 Jazzy so it can be viewed in RViz2. The user
must not need to create or edit an Action Graph in the Isaac Sim GUI.

## Supported environment

- Isaac Sim 5.1
- ROS 2 Jazzy
- Linux
- Fast DDS with `ROS_DOMAIN_ID=0` by default
- Isaac Sim GUI mode by default

The scripts will use Isaac Sim's bundled Python launcher. The Isaac Sim root
will be supplied by an environment variable or a launcher argument rather
than being hard-coded.

## Architecture

`rgb_camera_ros2.py` will start `SimulationApp`, create a small scene, and add
an independent camera. It will then create the required OmniGraph nodes using
Python. Isaac Sim's ROS 2 camera helper will publish rendered frames rather
than converting render products into ROS messages with a custom `rclpy`
publisher.

The runtime data flow is:

1. Isaac Sim renders the independent camera at 640 by 480 pixels.
2. The ROS 2 camera helper publishes the render product.
3. RViz2 subscribes to the image topic.
4. The camera-info helper output supplies the camera calibration metadata.
5. Isaac Sim publishes `/clock` for simulation-time consumers.

## Scene

The script will create:

- a ground plane;
- a lit, colored cube that makes image output visually obvious;
- a perspective camera aimed at the cube;
- a distant or dome light sufficient for RGB rendering.

The camera is independent of any robot articulation or USD asset. Its frame
identifier is `camera_rgb`.

## ROS 2 interface

The default topics are:

- `/camera/color/image_raw` (`sensor_msgs/msg/Image`)
- `/camera/color/camera_info` (`sensor_msgs/msg/CameraInfo`)
- `/clock` (`rosgraph_msgs/msg/Clock`)

The default image size is 640 by 480 and the target update rate is 30 Hz. The
topic namespace, frame identifier, resolution, and domain ID will be exposed
as configuration values rather than repeated throughout the implementation.

## Files

- `scripts/rgb_camera_ros2.py`: Isaac Sim scene, camera, render product,
  programmatic OmniGraph construction, and simulation loop.
- `scripts/config.py`: dependency-free defaults and validation that ordinary
  Python tests can import without an Isaac Sim installation.
- `scripts/run_rgb_camera.sh`: checks the Isaac Sim location, sources ROS 2
  Jazzy when available, and invokes Isaac Sim's `python.sh`.
- `rviz/rgb_camera.rviz`: RViz2 profile containing an Image display for the
  default image topic.
- `tests/test_config.py`: tests configuration defaults and invalid values.
- `README.md`: exact launch, topic inspection, and RViz instructions.

## Runtime behavior and errors

The application will fail early with a useful message if the ROS 2 bridge,
camera prim, render product, or graph cannot be initialized. Shutdown will
stop the timeline and close `SimulationApp`, including when the user
interrupts the process.

The shell launcher will reject a missing or invalid Isaac Sim root instead of
falling back to a system Python interpreter.

## Verification

Automated tests will verify dependency-free configuration behavior. Syntax
checks will cover the launcher and Python files. Full integration requires an
Isaac Sim 5.1 runtime with rendering and will be verified with:

```bash
ros2 topic list
ros2 topic hz /camera/color/image_raw
ros2 topic echo /camera/color/camera_info --once
rviz2 -d rviz/rgb_camera.rviz
```

Success means the image topic has a sustained publication rate, camera info
is available, and RViz displays the lit cube from the independent camera.

## Out of scope

Depth images, point clouds, robot-mounted cameras, odometry, joint states,
navigation, and command subscribers are deliberately excluded from this
first connection test.
