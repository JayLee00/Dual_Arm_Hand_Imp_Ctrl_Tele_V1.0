"""
trajectory_receiver.launch.py
──────────────────────────────
R arm (arm_index=0) 단독 실행용 launch 파일.
양팔 동시 실행은 dual_arm.launch.py 를 사용하세요.
"""

from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node


def generate_launch_description():
    arm_index_arg = DeclareLaunchArgument(
        "arm_index",
        default_value="0",
        description="0=R arm, 1=L arm",
    )
    action_name_arg = DeclareLaunchArgument(
        "action_name",
        default_value="/fr3_r_arm_controller/follow_joint_trajectory",
        description="FollowJointTrajectory action name (arm-specific)",
    )
    expected_joint_count_arg = DeclareLaunchArgument(
        "expected_joint_count",
        default_value="7",
        description="Set 0 to disable joint count check",
    )
    write_shm_arg = DeclareLaunchArgument(
        "write_shm",
        default_value="true",
        description="Write interpolated q/dq targets into shared memory",
    )
    loop_hz_arg = DeclareLaunchArgument(
        "loop_hz",
        default_value="1000.0",
        description="Shared memory update rate in Hz",
    )
    publish_joint_state_arg = DeclareLaunchArgument(
        "publish_joint_state",
        default_value="true",
        description="Publish JointState from shared memory",
    )
    joint_state_topic_arg = DeclareLaunchArgument(
        "joint_state_topic",
        default_value="/joint_states_r",
        description="JointState topic name",
    )
    joint_state_hz_arg = DeclareLaunchArgument(
        "joint_state_hz",
        default_value="1000.0",
        description="JointState publish rate in Hz",
    )
    status_log_hz_arg = DeclareLaunchArgument(
        "status_log_hz",
        default_value="10.0",
        description="Terminal status log rate (0 to disable)",
    )

    node = Node(
        package="trajectory_receiver",
        executable="trajectory_receiver_node",
        name="trajectory_receiver_node",
        output="screen",
        emulate_tty=True,
        parameters=[
            {
                "arm_index":            LaunchConfiguration("arm_index"),
                "action_name":          LaunchConfiguration("action_name"),
                "expected_joint_count": LaunchConfiguration("expected_joint_count"),
                "write_shm":            LaunchConfiguration("write_shm"),
                "loop_hz":              LaunchConfiguration("loop_hz"),
                "publish_joint_state":  LaunchConfiguration("publish_joint_state"),
                "joint_state_topic":    LaunchConfiguration("joint_state_topic"),
                "joint_state_hz":       LaunchConfiguration("joint_state_hz"),
                "status_log_hz":        LaunchConfiguration("status_log_hz"),
            }
        ],
    )

    return LaunchDescription([
        arm_index_arg,
        action_name_arg,
        expected_joint_count_arg,
        write_shm_arg,
        loop_hz_arg,
        publish_joint_state_arg,
        joint_state_topic_arg,
        joint_state_hz_arg,
        status_log_hz_arg,
        node,
    ])
