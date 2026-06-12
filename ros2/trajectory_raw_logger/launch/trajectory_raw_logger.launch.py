"""
trajectory_raw_logger.launch.py
────────────────────────────────────────────────────────────────────────────────
R arm + L arm 두 action 채널의 raw goal 을 동시에 파일로 기록합니다.

기본 로그 경로:
  R arm → /tmp/trajectory_raw_r.log
  L arm → /tmp/trajectory_raw_l.log
"""

from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node


def generate_launch_description():
    # ── R arm 파라미터 ────────────────────────────────────────────────────
    r_action_arg = DeclareLaunchArgument(
        "r_action_name",
        default_value="/fr3_r_arm_controller/follow_joint_trajectory",
        description="R arm FollowJointTrajectory action name to monitor",
    )
    r_log_path_arg = DeclareLaunchArgument(
        "r_log_path",
        default_value="/tmp/trajectory_raw_r.log",
        description="R arm raw goal log file path",
    )

    # ── L arm 파라미터 ────────────────────────────────────────────────────
    l_action_arg = DeclareLaunchArgument(
        "l_action_name",
        default_value="/fr3_l_arm_controller/follow_joint_trajectory",
        description="L arm FollowJointTrajectory action name to monitor",
    )
    l_log_path_arg = DeclareLaunchArgument(
        "l_log_path",
        default_value="/tmp/trajectory_raw_l.log",
        description="L arm raw goal log file path",
    )

    # ── 공통 파라미터 ─────────────────────────────────────────────────────
    append_arg = DeclareLaunchArgument(
        "append",
        default_value="true",
        description="Append to log file (true) or overwrite each session (false)",
    )

    # ── R arm 로거 노드 ───────────────────────────────────────────────────
    node_r = Node(
        package="trajectory_raw_logger",
        executable="trajectory_raw_logger_node",
        name="trajectory_raw_logger_node_r",
        output="screen",
        parameters=[{
            "action_name": LaunchConfiguration("r_action_name"),
            "log_path":    LaunchConfiguration("r_log_path"),
            "append":      LaunchConfiguration("append"),
        }],
    )

    # ── L arm 로거 노드 ───────────────────────────────────────────────────
    node_l = Node(
        package="trajectory_raw_logger",
        executable="trajectory_raw_logger_node",
        name="trajectory_raw_logger_node_l",
        output="screen",
        parameters=[{
            "action_name": LaunchConfiguration("l_action_name"),
            "log_path":    LaunchConfiguration("l_log_path"),
            "append":      LaunchConfiguration("append"),
        }],
    )

    return LaunchDescription([
        r_action_arg,
        r_log_path_arg,
        l_action_arg,
        l_log_path_arg,
        append_arg,
        node_r,
        node_l,
    ])
