#!/usr/bin/env python3

from launch import LaunchDescription
from launch_ros.actions import Node
from launch.actions import DeclareLaunchArgument
from launch.substitutions import LaunchConfiguration


def generate_launch_description():
    """Generate launch description for the display driver node."""

    # Declare launch arguments
    robot_name_arg = DeclareLaunchArgument(
        'robot_name',
        default_value='',
        description='Name of the robot (leave empty for auto-detection)'
    )

    display_name_arg = DeclareLaunchArgument(
        'display_name',
        default_value='interaction_plate',
        description='Name of the display (the hardware driver exposes actuator/display/<display_name>)'
    )

    log_level_arg = DeclareLaunchArgument(
        'log_level',
        default_value='info',
        description='Logging level (debug, info, warn, error, fatal)'
    )

    node = Node(
        package='display_driver',
        executable='display_driver_node',
        name='display_driver_node',
        namespace=LaunchConfiguration('robot_name'),
        parameters=[{
            'display_name': LaunchConfiguration('display_name'),
        }],
        arguments=['--ros-args', '--log-level', LaunchConfiguration('log_level')],
        output='screen',
        emulate_tty=True,
        respawn=True,
        respawn_delay=2.0,
    )

    return LaunchDescription([
        robot_name_arg,
        display_name_arg,
        log_level_arg,
        node,
    ])


if __name__ == '__main__':
    generate_launch_description()
