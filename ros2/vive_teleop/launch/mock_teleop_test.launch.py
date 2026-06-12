"""Launch mock Vive publishers + teleop nodes for software-in-the-loop testing."""

from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node


def generate_launch_description():
    control_hz_arg = DeclareLaunchArgument('control_hz', default_value='200.0')

    teleop_r = Node(
        package='vive_teleop',
        executable='vive_teleop_node',
        name='vive_teleop_node_r',
        output='screen',
        parameters=[{
            'arm_index': 0,
            'delta_topic': '/vive/tracker/right/delta',
            'control_hz': LaunchConfiguration('control_hz'),
            'teleop_scale': 0.01,
        }],
    )

    teleop_l = Node(
        package='vive_teleop',
        executable='vive_teleop_node',
        name='vive_teleop_node_l',
        output='screen',
        parameters=[{
            'arm_index': 1,
            'delta_topic': '/vive/tracker/left/delta',
            'control_hz': LaunchConfiguration('control_hz'),
            'teleop_scale': 0.01,
        }],
    )

    mock_r = Node(
        package='vive_teleop',
        executable='mock_vive_delta_pub.py',
        name='mock_vive_right',
        output='screen',
        parameters=[{
            'tracker_side': 'right',
            'delta_topic': '/vive/tracker/right/delta',
            'engage': True,
            'amplitude_m': 0.001,
            'amplitude_rad': 0.005,
        }],
    )

    mock_l = Node(
        package='vive_teleop',
        executable='mock_vive_delta_pub.py',
        name='mock_vive_left',
        output='screen',
        parameters=[{
            'tracker_side': 'left',
            'delta_topic': '/vive/tracker/left/delta',
            'engage': True,
            'amplitude_m': 0.001,
            'amplitude_rad': 0.005,
        }],
    )

    return LaunchDescription([
        control_hz_arg,
        teleop_r,
        teleop_l,
        mock_r,
        mock_l,
    ])
