"""
dual_arm.launch.py
──────────────────────────────────────────────────────────────────────────────
R arm (arm_index=0) + L arm (arm_index=1) 동시 실행 launch 파일.

각 노드는 독립적인 ROS 2 action server / JointState publisher 를 갖습니다:
  trajectory_receiver_node_r  ← /fr3_r_arm_controller/follow_joint_trajectory
  trajectory_receiver_node_l  ← /fr3_l_arm_controller/follow_joint_trajectory

JointState publish:
  /joint_states_r  (R arm 7DoF + R hand 16DoF)
  /joint_states_l  (L arm 7DoF + L hand 16DoF)

SHM (key=0x7951, shm.h):
  Arm_q_tar[0], Arm_dq_tar[0]  ← R arm
  Arm_q_tar[1], Arm_dq_tar[1]  ← L arm
"""

from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node


def generate_launch_description():
    # ── 공통 파라미터 ──────────────────────────────────────────────────────
    write_shm_arg = DeclareLaunchArgument(
        "write_shm", default_value="true",
        description="Write interpolated q/dq into SHM")
    loop_hz_arg = DeclareLaunchArgument(
        "loop_hz", default_value="1000.0",
        description="SHM update rate [Hz]")
    publish_joint_state_arg = DeclareLaunchArgument(
        "publish_joint_state", default_value="true",
        description="Publish JointState from SHM")
    joint_state_hz_arg = DeclareLaunchArgument(
        "joint_state_hz", default_value="1000.0",
        description="JointState publish rate [Hz]")
    status_log_hz_arg = DeclareLaunchArgument(
        "status_log_hz", default_value="0.0",
        description="Terminal status log rate (0=disable, both arms would collide on stdout)")

    # ── R arm 전용 파라미터 ───────────────────────────────────────────────
    r_action_arg = DeclareLaunchArgument(
        "r_action_name",
        default_value="/fr3_r_arm_controller/follow_joint_trajectory",
        description="R arm FollowJointTrajectory action name")
    r_js_topic_arg = DeclareLaunchArgument(
        "r_joint_state_topic", default_value="/joint_states_r",
        description="R arm JointState topic")

    # ── L arm 전용 파라미터 ───────────────────────────────────────────────
    l_action_arg = DeclareLaunchArgument(
        "l_action_name",
        default_value="/fr3_l_arm_controller/follow_joint_trajectory",
        description="L arm FollowJointTrajectory action name")
    l_js_topic_arg = DeclareLaunchArgument(
        "l_joint_state_topic", default_value="/joint_states_l",
        description="L arm JointState topic")

    # ── R arm 노드 ────────────────────────────────────────────────────────
    node_r = Node(
        package="trajectory_receiver",
        executable="trajectory_receiver_node",
        name="trajectory_receiver_node_r",
        output="screen",
        emulate_tty=True,
        parameters=[{
            "arm_index":            0,
            "action_name":          LaunchConfiguration("r_action_name"),
            "expected_joint_count": 7,
            "write_shm":            LaunchConfiguration("write_shm"),
            "loop_hz":              LaunchConfiguration("loop_hz"),
            "publish_joint_state":  LaunchConfiguration("publish_joint_state"),
            "joint_state_topic":    LaunchConfiguration("r_joint_state_topic"),
            "joint_state_hz":       LaunchConfiguration("joint_state_hz"),
            "status_log_hz":        LaunchConfiguration("status_log_hz"),
            "joint_state_names": [
                "fr3_r_joint1", "fr3_r_joint2", "fr3_r_joint3", "fr3_r_joint4",
                "fr3_r_joint5", "fr3_r_joint6", "fr3_r_joint7"],
            "expected_joint_names": [
                "fr3_r_joint1", "fr3_r_joint2", "fr3_r_joint3", "fr3_r_joint4",
                "fr3_r_joint5", "fr3_r_joint6", "fr3_r_joint7"],
        }],
    )

    # ── L arm 노드 ────────────────────────────────────────────────────────
    node_l = Node(
        package="trajectory_receiver",
        executable="trajectory_receiver_node",
        name="trajectory_receiver_node_l",
        output="screen",
        emulate_tty=True,
        parameters=[{
            "arm_index":            1,
            "action_name":          LaunchConfiguration("l_action_name"),
            "expected_joint_count": 7,
            "write_shm":            LaunchConfiguration("write_shm"),
            "loop_hz":              LaunchConfiguration("loop_hz"),
            "publish_joint_state":  LaunchConfiguration("publish_joint_state"),
            "joint_state_topic":    LaunchConfiguration("l_joint_state_topic"),
            "joint_state_hz":       LaunchConfiguration("joint_state_hz"),
            "status_log_hz":        LaunchConfiguration("status_log_hz"),
            "joint_state_names": [
                "fr3_l_joint1", "fr3_l_joint2", "fr3_l_joint3", "fr3_l_joint4",
                "fr3_l_joint5", "fr3_l_joint6", "fr3_l_joint7"],
            "expected_joint_names": [
                "fr3_l_joint1", "fr3_l_joint2", "fr3_l_joint3", "fr3_l_joint4",
                "fr3_l_joint5", "fr3_l_joint6", "fr3_l_joint7"],
        }],
    )

    return LaunchDescription([
        write_shm_arg,
        loop_hz_arg,
        publish_joint_state_arg,
        joint_state_hz_arg,
        status_log_hz_arg,
        r_action_arg,
        r_js_topic_arg,
        l_action_arg,
        l_js_topic_arg,
        node_r,
        node_l,
    ])
