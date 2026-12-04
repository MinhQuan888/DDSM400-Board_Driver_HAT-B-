#!/usr/bin/env python3
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node


def generate_launch_description():
    return LaunchDescription([
        DeclareLaunchArgument('port', default_value='/dev/ttyACM0'),
        DeclareLaunchArgument('baudrate', default_value='115200'),
        DeclareLaunchArgument('wheel_diameter', default_value='0.0745'),
        DeclareLaunchArgument('wheel_base', default_value='0.20'),
        DeclareLaunchArgument('left_id', default_value='2'),
        DeclareLaunchArgument('right_id', default_value='1'),
        DeclareLaunchArgument('left_dir', default_value='1.0'),
        DeclareLaunchArgument('right_dir', default_value='-1.0'),
        DeclareLaunchArgument('accel', default_value='10'),
        DeclareLaunchArgument('max_rpm', default_value='200.0'),
        DeclareLaunchArgument('cmd_timeout', default_value='1.0'),
        DeclareLaunchArgument('dry_run', default_value='false'),
        Node(
            package='turtlebot3_bringup',
            executable='ddsm400_driver.py',
            name='ddsm400_driver',
            output='screen',
            parameters=[{
                'port': LaunchConfiguration('port'),
                'baudrate': LaunchConfiguration('baudrate'),
                'wheel_diameter': LaunchConfiguration('wheel_diameter'),
                'wheel_base': LaunchConfiguration('wheel_base'),
                'left_id': LaunchConfiguration('left_id'),
                'right_id': LaunchConfiguration('right_id'),
                'left_dir': LaunchConfiguration('left_dir'),
                'right_dir': LaunchConfiguration('right_dir'),
                'accel': LaunchConfiguration('accel'),
                'max_rpm': LaunchConfiguration('max_rpm'),
                'cmd_timeout': LaunchConfiguration('cmd_timeout'),
                'dry_run': LaunchConfiguration('dry_run'),
            }],
        ),
    ])
