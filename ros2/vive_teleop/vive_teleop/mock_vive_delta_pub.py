#!/usr/bin/env python3
"""Mock Vive tracker delta publisher for bench testing without hardware."""

import math

import rclpy
from rclpy.node import Node

from vive_teleop.msg import ViveTrackerDelta


class MockViveDeltaPublisher(Node):
    def __init__(self) -> None:
        super().__init__('mock_vive_delta_pub')
        self.declare_parameter('tracker_side', 'right')
        self.declare_parameter('publish_hz', 90.0)
        self.declare_parameter('engage', True)
        self.declare_parameter('amplitude_m', 0.002)
        self.declare_parameter('amplitude_rad', 0.01)

        side = self.get_parameter('tracker_side').get_parameter_value().string_value
        default_topic = (
            '/vive/tracker/right/delta' if side == 'right' else '/vive/tracker/left/delta'
        )
        self.declare_parameter('delta_topic', default_topic)

        topic = self.get_parameter('delta_topic').get_parameter_value().string_value
        hz = self.get_parameter('publish_hz').get_parameter_value().double_value
        self._engage = self.get_parameter('engage').get_parameter_value().bool_value
        self._amp_m = self.get_parameter('amplitude_m').get_parameter_value().double_value
        self._amp_rad = self.get_parameter('amplitude_rad').get_parameter_value().double_value

        self._pub = self.create_publisher(ViveTrackerDelta, topic, 10)
        self._t0 = self.get_clock().now()
        self._timer = self.create_timer(1.0 / max(hz, 1.0), self._on_timer)
        self.get_logger().info(f'Publishing mock Vive delta on {topic} at {hz:.1f} Hz')

    def _on_timer(self) -> None:
        elapsed = (self.get_clock().now() - self._t0).nanoseconds * 1e-9
        msg = ViveTrackerDelta()
        msg.header.stamp = self.get_clock().now().to_msg()
        msg.header.frame_id = 'vive_tracker'
        msg.dx = self._amp_m * math.sin(elapsed)
        msg.dy = 0.0
        msg.dz = self._amp_m * math.cos(elapsed)
        msg.drx = 0.0
        msg.dry = self._amp_rad * math.sin(elapsed * 0.5)
        msg.drz = 0.0
        msg.engage = self._engage
        self._pub.publish(msg)


def main() -> None:
    rclpy.init()
    node = MockViveDeltaPublisher()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        rclpy.shutdown()


if __name__ == '__main__':
    main()
