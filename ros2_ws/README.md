# ROS 2 workspace for DDSM400 / tablet

Source imported from `ros2_ws.tar.gz`. Generated `build/`, `install/`,
`log/`, Python caches, and the nested upstream `.git` directory are excluded.
The original TurtleBot3 license is retained in `src/turtlebot3/LICENSE`.

## Included packages

- `turtlebot3_bringup`: DDSM400 ESP32 console driver, Serial or TCP transport,
  BNO085 yaw publication on `/imu/yaw`, and a command timeout watchdog.
- `turtlebot3_teleop`: keyboard control publishing `/cmd_vel`.

The driver and teleop select `TwistStamped` on Jazzy and `Twist` on Humble.
Serial transport requires `pyserial`; ROS dependencies include `rclpy`,
`geometry_msgs`, `std_msgs`, `launch`, `launch_ros`, and the package build tools.

## Build and run on a configured ROS 2 Jazzy Linux environment

```bash
source /opt/ros/jazzy/setup.bash
cd ros2_ws
colcon build --symlink-install --packages-select turtlebot3_bringup turtlebot3_teleop
source install/setup.bash
ros2 launch turtlebot3_bringup ddsm400.launch.py port:=/dev/ttyACM0
```

For an existing TCP-to-USB bridge, replace the last command with:

```bash
ros2 launch turtlebot3_bringup ddsm400.launch.py port:=tcp://127.0.0.1:9001
```

The TCP-to-USB bridge itself is not included in this archive.
In a second terminal with ROS and the workspace sourced:

```bash
ros2 run turtlebot3_teleop teleop_keyboard
```

Use W/S for linear velocity, A/D for angular velocity, Space or K to command
zero velocity, and Ctrl+C to exit.

## Import validation

All 32 imported source files match the archive. The 10 Python files pass syntax
parsing and both package XML files parse successfully. ROS 2 builds and hardware
operation have not been verified on this Windows machine.
