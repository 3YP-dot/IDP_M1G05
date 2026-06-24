#!/usr/bin/env python3

import math
import rclpy
from rclpy.node import Node
from rclpy.action import ActionClient

from action_msgs.msg import GoalStatus
from geometry_msgs.msg import PoseStamped
from nav2_msgs.action import NavigateToPose
from visualization_msgs.msg import Marker


def yaw_to_quaternion(yaw):
    qz = math.sin(yaw / 2.0)
    qw = math.cos(yaw / 2.0)
    return qz, qw


class NavSequence(Node):
    def __init__(self):
        super().__init__("nav_sequence")

        self.client = ActionClient(
            self,
            NavigateToPose,
            "navigate_to_pose",
        )

        self.marker_pub = self.create_publisher(
            Marker,
            "/target_marker",
            10,
        )

    def publish_marker(self, x, y):
        marker = Marker()
        marker.header.frame_id = "map"
        marker.header.stamp = self.get_clock().now().to_msg()

        marker.ns = "target_marker"
        marker.id = 1
        marker.type = Marker.SPHERE
        marker.action = Marker.ADD

        marker.pose.position.x = x
        marker.pose.position.y = y
        marker.pose.position.z = 0.15
        marker.pose.orientation.w = 1.0

        marker.scale.x = 0.25
        marker.scale.y = 0.25
        marker.scale.z = 0.25

        marker.color.r = 1.0
        marker.color.g = 0.0
        marker.color.b = 0.0
        marker.color.a = 1.0

        self.marker_pub.publish(marker)

    def send_goal(self, x, y, yaw):
        goal_msg = NavigateToPose.Goal()

        goal_msg.pose = PoseStamped()
        goal_msg.pose.header.frame_id = "map"
        goal_msg.pose.header.stamp = self.get_clock().now().to_msg()

        goal_msg.pose.pose.position.x = x
        goal_msg.pose.pose.position.y = y
        goal_msg.pose.pose.position.z = 0.0

        qz, qw = yaw_to_quaternion(yaw)
        goal_msg.pose.pose.orientation.z = qz
        goal_msg.pose.pose.orientation.w = qw

        self.get_logger().info(f"Waiting for Nav2 action server...")
        self.client.wait_for_server()

        self.get_logger().info(f"Sending goal: x={x:.2f}, y={y:.2f}, yaw={yaw:.2f}")

        send_future = self.client.send_goal_async(goal_msg)
        rclpy.spin_until_future_complete(self, send_future)

        goal_handle = send_future.result()

        if not goal_handle.accepted:
            self.get_logger().error("Goal rejected")
            return False

        self.get_logger().info("Goal accepted")

        result_future = goal_handle.get_result_async()
        rclpy.spin_until_future_complete(self, result_future)

        result = result_future.result()

        if result.status == GoalStatus.STATUS_SUCCEEDED:
            self.get_logger().info("Goal succeeded")
            return True

        self.get_logger().error(f"Goal failed with status: {result.status}")
        return False

    def run_sequence(self):
        # 1. Go only to point A
        goal_x = 0.5
        goal_y = 0.0
        goal_yaw = 0.0

        ok = self.send_goal(goal_x, goal_y, goal_yaw)

        if not ok:
            self.get_logger().error("Failed to reach (0.5, 0.0). Marker will not be published.")
            return

        # 2. After reaching (0.5, 0.0), plot marker at (1.0, 0.0)
        marker_x = 1.0
        marker_y = 0.0

        self.get_logger().info("Reached (0.5, 0.0). Publishing marker at (1.0, 0.0).")

        # Publish several times so RViz can receive it
        for _ in range(20):
            self.publish_marker(marker_x, marker_y)
            rclpy.spin_once(self, timeout_sec=0.1)

        self.get_logger().info("Sequence complete. Robot stopped at (0.5, 0.0).")

def main():
    rclpy.init()

    node = NavSequence()
    node.run_sequence()

    node.destroy_node()
    rclpy.shutdown()


if __name__ == "__main__":
    main()