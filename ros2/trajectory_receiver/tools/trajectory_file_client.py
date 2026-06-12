#!/usr/bin/env python3

import argparse
import pathlib
import sys

import rclpy
from rclpy.action import ActionClient
from rclpy.node import Node
from control_msgs.action import FollowJointTrajectory
from trajectory_msgs.msg import JointTrajectoryPoint
import yaml


class TrajectoryFileClient(Node):
    def __init__(self, action_name: str):
        super().__init__("trajectory_file_client")
        self._client = ActionClient(self, FollowJointTrajectory, action_name)
        self._done = False
        self._ok = False

    @property
    def done(self):
        return self._done

    @property
    def ok(self):
        return self._ok

    def send(self, goal_msg: FollowJointTrajectory.Goal):
        if not self._client.wait_for_server(timeout_sec=5.0):
            self.get_logger().error("Action server not available.")
            self._done = True
            return

        send_future = self._client.send_goal_async(goal_msg)
        send_future.add_done_callback(self._on_goal_response)

    def _on_goal_response(self, future):
        goal_handle = future.result()
        if not goal_handle.accepted:
            self.get_logger().error("Goal rejected.")
            self._done = True
            return
        self.get_logger().info("Goal accepted.")
        result_future = goal_handle.get_result_async()
        result_future.add_done_callback(self._on_result)

    def _on_result(self, future):
        wrapped = future.result()
        self.get_logger().info(
            f"Result: code={wrapped.status}, error_code={wrapped.result.error_code}, "
            f"error_string='{wrapped.result.error_string}'"
        )
        self._ok = wrapped.result.error_code == FollowJointTrajectory.Result.SUCCESSFUL
        self._done = True


def _as_sec(n) -> float:
    if isinstance(n, dict):
        sec = float(n.get("sec", 0.0))
        nanosec = float(n.get("nanosec", 0.0))
        return sec + nanosec * 1e-9
    return float(n)


def load_goal_from_yaml(path: pathlib.Path, default_action_name: str):
    data = yaml.safe_load(path.read_text())
    if not isinstance(data, dict):
        raise ValueError("YAML root must be a mapping.")

    action_name = str(data.get("action_name", default_action_name))
    joint_names = data.get("joint_names", [])
    points = data.get("points", [])
    if not joint_names or not points:
        raise ValueError("joint_names and points are required.")

    goal = FollowJointTrajectory.Goal()
    goal.trajectory.joint_names = [str(j) for j in joint_names]

    dof = len(goal.trajectory.joint_names)
    for i, p in enumerate(points):
        pt = JointTrajectoryPoint()
        pt.positions = [float(x) for x in p.get("positions", [])]
        if len(pt.positions) != dof:
            raise ValueError(f"points[{i}].positions size must be {dof}")

        vel = p.get("velocities", [])
        if vel:
            pt.velocities = [float(x) for x in vel]
            if len(pt.velocities) != dof:
                raise ValueError(f"points[{i}].velocities size must be {dof}")

        acc = p.get("accelerations", [])
        if acc:
            pt.accelerations = [float(x) for x in acc]
            if len(pt.accelerations) != dof:
                raise ValueError(f"points[{i}].accelerations size must be {dof}")

        t = _as_sec(p.get("time_from_start", 0.0))
        sec = int(t)
        nanosec = int((t - sec) * 1e9)
        pt.time_from_start.sec = sec
        pt.time_from_start.nanosec = nanosec

        goal.trajectory.points.append(pt)

    return action_name, goal


def main():
    parser = argparse.ArgumentParser(description="Send FollowJointTrajectory goal from YAML file.")
    parser.add_argument("--file", required=True, help="YAML file path")
    parser.add_argument(
        "--action-name",
        default="/fr3_arm_controller/follow_joint_trajectory",
        help="Fallback action name if YAML has no action_name",
    )
    args = parser.parse_args()

    yaml_path = pathlib.Path(args.file).resolve()
    if not yaml_path.exists():
        print(f"File not found: {yaml_path}", file=sys.stderr)
        return 1

    action_name, goal = load_goal_from_yaml(yaml_path, args.action_name)
    rclpy.init()
    node = TrajectoryFileClient(action_name)
    node.get_logger().info(f"Sending goal from {yaml_path}")
    node.send(goal)

    while rclpy.ok() and not node.done:
        rclpy.spin_once(node, timeout_sec=0.1)

    ok = node.ok
    node.destroy_node()
    rclpy.shutdown()
    return 0 if ok else 2


if __name__ == "__main__":
    raise SystemExit(main())
