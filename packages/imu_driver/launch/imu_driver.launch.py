#!/usr/bin/env python3

from launch import LaunchDescription
from launch_ros.actions import Node
from launch.actions import DeclareLaunchArgument
from launch.substitutions import LaunchConfiguration


def generate_launch_description():
    """Generate launch description for the IMU driver node."""

    # Declare launch arguments
    robot_name_arg = DeclareLaunchArgument(
        'robot_name',
        default_value='',
        description='Name of the robot (leave empty for auto-detection)'
    )

    imu_name_arg = DeclareLaunchArgument(
        'imu_name',
        default_value='base',
        description='Name of the IMU (the hardware driver exposes sensor/imu/<imu_name>)'
    )

    log_level_arg = DeclareLaunchArgument(
        'log_level',
        default_value='info',
        description='Logging level (debug, info, warn, error, fatal)'
    )

    node = Node(
        package='imu_driver',
        executable='imu_driver_node',
        name='imu_node',
        namespace=LaunchConfiguration('robot_name'),
        parameters=[{
            'imu_name': LaunchConfiguration('imu_name'),
        }],
        arguments=['--ros-args', '--log-level', LaunchConfiguration('log_level')],
        output='screen',
        emulate_tty=True,
        respawn=True,
        respawn_delay=2.0,
    )

    return LaunchDescription([
        robot_name_arg,
        imu_name_arg,
        log_level_arg,
        node,
    ])


if __name__ == '__main__':
    generate_launch_description()
