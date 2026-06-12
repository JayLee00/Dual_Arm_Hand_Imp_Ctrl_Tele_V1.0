"""SHM Arm_q_pos / Arm_q_tar monitor for R and L Franka arms."""

from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node


def generate_launch_description():
    rate_hz = LaunchConfiguration('rate_hz')
    return LaunchDescription([
        DeclareLaunchArgument(
            'rate_hz', default_value='10',
            description='Refresh rate [Hz]'),
        Node(
            package='vive_teleop',
            executable='arm_state_monitor',
            name='arm_state_monitor',
            output='screen',
            emulate_tty=True,
            arguments=[rate_hz],
        ),
    ])
