# #!/usr/bin/env python3

# import math
# import socket
# from typing import Optional, Tuple

# import rclpy
# from geometry_msgs.msg import TransformStamped
# from nav_msgs.msg import Odometry
# from rclpy.node import Node
# from tf2_ros import TransformBroadcaster


# def normalize_angle(angle: float) -> float:
#     return (angle + math.pi) % (2.0 * math.pi) - math.pi


# def int32_delta(current: int, previous: int) -> int:
#     return ((current - previous + (1 << 31)) % (1 << 32)) - (1 << 31)


# class UdpOdometryNode(Node):
#     def __init__(self) -> None:
#         super().__init__("udp_odometry_node")

#         self.declare_parameter("udp_bind_address", "0.0.0.0")
#         self.declare_parameter("udp_port", 5005)
#         self.declare_parameter("counts_per_revolution", 1056.0)
#         self.declare_parameter("wheel_diameter_m", 0.060)
#         self.declare_parameter("distance_calibration", 0.8701)
#         self.declare_parameter("motor_a_forward_sign", -1.0)
#         self.declare_parameter("motor_b_forward_sign", 1.0)
#         self.declare_parameter("motor_a_is_right_wheel", True)
#         self.declare_parameter("heading_sign", -1.0)
#         self.declare_parameter("odom_frame", "odom")
#         self.declare_parameter("base_frame", "base_link")
#         self.declare_parameter("publish_tf", True)
#         self.declare_parameter("require_imu_ready", True)

#         self.bind_address = str(self.get_parameter("udp_bind_address").value)
#         self.udp_port = int(self.get_parameter("udp_port").value)
#         self.counts_per_revolution = float(self.get_parameter("counts_per_revolution").value)
#         self.wheel_diameter_m = float(self.get_parameter("wheel_diameter_m").value)
#         self.distance_calibration = float(self.get_parameter("distance_calibration").value)
#         self.motor_a_forward_sign = float(self.get_parameter("motor_a_forward_sign").value)
#         self.motor_b_forward_sign = float(self.get_parameter("motor_b_forward_sign").value)
#         self.motor_a_is_right_wheel = bool(self.get_parameter("motor_a_is_right_wheel").value)
#         self.heading_sign = float(self.get_parameter("heading_sign").value)
#         self.odom_frame = str(self.get_parameter("odom_frame").value)
#         self.base_frame = str(self.get_parameter("base_frame").value)
#         self.publish_tf = bool(self.get_parameter("publish_tf").value)
#         self.require_imu_ready = bool(self.get_parameter("require_imu_ready").value)

#         if self.counts_per_revolution <= 0.0:
#             raise ValueError("counts_per_revolution must be positive")
#         if self.wheel_diameter_m <= 0.0:
#             raise ValueError("wheel_diameter_m must be positive")

#         self.metres_per_count = (
#             math.pi
#             * self.wheel_diameter_m
#             * self.distance_calibration
#             / self.counts_per_revolution
#         )

#         self.odom_publisher = self.create_publisher(Odometry, "/odom", 20)
#         self.tf_broadcaster = TransformBroadcaster(self) if self.publish_tf else None

#         self.sock = socket.socket(socket.AF_INET, socket.SOCK_DGRAM)
#         self.sock.setsockopt(socket.SOL_SOCKET, socket.SO_REUSEADDR, 1)
#         self.sock.bind((self.bind_address, self.udp_port))
#         self.sock.setblocking(False)

#         self.last_sequence: Optional[int] = None
#         self.last_esp_ms: Optional[int] = None
#         self.last_count_a: Optional[int] = None
#         self.last_count_b: Optional[int] = None
#         self.last_raw_yaw: Optional[float] = None

#         self.x = 0.0
#         self.y = 0.0
#         self.yaw = 0.0

#         self.packet_count = 0
#         self.bad_packet_count = 0
#         self.last_sender: Optional[Tuple[str, int]] = None

#         self.create_timer(0.002, self.poll_udp)
#         self.create_timer(5.0, self.print_status)

#         self.get_logger().info(
#             f"Listening for ESP32 odometry on {self.bind_address}:{self.udp_port}"
#         )
#         self.get_logger().info(
#             f"Distance per encoder count: {self.metres_per_count:.9f} m"
#         )

#     def reset_packet_baseline(
#         self,
#         sequence: int,
#         esp_ms: int,
#         count_a: int,
#         count_b: int,
#         raw_yaw: float,
#     ) -> None:
#         self.last_sequence = sequence
#         self.last_esp_ms = esp_ms
#         self.last_count_a = count_a
#         self.last_count_b = count_b
#         self.last_raw_yaw = raw_yaw

#     def poll_udp(self) -> None:
#         for _ in range(64):
#             try:
#                 data, sender = self.sock.recvfrom(512)
#             except BlockingIOError:
#                 return
#             except OSError as exc:
#                 self.get_logger().error(f"UDP receive error: {exc}")
#                 return

#             try:
#                 text = data.decode("ascii").strip()
#                 fields = text.split(",")

#                 if len(fields) != 7 or fields[0] != "ODOM":
#                     raise ValueError("unexpected packet format")

#                 sequence = int(fields[1])
#                 esp_ms = int(fields[2])
#                 count_a = int(fields[3])
#                 count_b = int(fields[4])
#                 heading_deg = float(fields[5])
#                 imu_ready = int(fields[6])

#                 self.process_packet(
#                     sequence,
#                     esp_ms,
#                     count_a,
#                     count_b,
#                     heading_deg,
#                     imu_ready,
#                 )

#                 self.packet_count += 1

#                 if self.last_sender != sender:
#                     self.last_sender = sender
#                     self.get_logger().info(
#                         f"Receiving ESP32 odometry from {sender[0]}:{sender[1]}"
#                     )

#             except (UnicodeDecodeError, ValueError) as exc:
#                 self.bad_packet_count += 1
#                 if self.bad_packet_count <= 5:
#                     self.get_logger().warning(f"Ignored invalid UDP packet: {exc}")

#     def process_packet(
#         self,
#         sequence: int,
#         esp_ms: int,
#         count_a: int,
#         count_b: int,
#         heading_deg: float,
#         imu_ready: int,
#     ) -> None:
#         raw_yaw = math.radians(self.heading_sign * heading_deg)

#         if self.require_imu_ready and imu_ready == 0:
#             self.reset_packet_baseline(sequence, esp_ms, count_a, count_b, raw_yaw)
#             return

#         if self.last_sequence is None:
#             self.reset_packet_baseline(sequence, esp_ms, count_a, count_b, raw_yaw)
#             self.yaw = 0.0
#             return

#         if sequence < self.last_sequence or esp_ms < self.last_esp_ms:
#             self.get_logger().warning(
#                 "ESP32 odometry stream restarted; resetting packet baseline."
#             )
#             self.reset_packet_baseline(sequence, esp_ms, count_a, count_b, raw_yaw)
#             return

#         delta_ms = (esp_ms - self.last_esp_ms) & 0xFFFFFFFF
#         if delta_ms == 0 or delta_ms > 2000:
#             self.reset_packet_baseline(sequence, esp_ms, count_a, count_b, raw_yaw)
#             return

#         delta_a_counts = int32_delta(count_a, self.last_count_a)
#         delta_b_counts = int32_delta(count_b, self.last_count_b)

#         distance_a = delta_a_counts * self.motor_a_forward_sign * self.metres_per_count
#         distance_b = delta_b_counts * self.motor_b_forward_sign * self.metres_per_count

#         if self.motor_a_is_right_wheel:
#             distance_right = distance_a
#             distance_left = distance_b
#         else:
#             distance_left = distance_a
#             distance_right = distance_b

#         delta_distance = -0.5 * (distance_left + distance_right)
#         delta_yaw = normalize_angle(raw_yaw - self.last_raw_yaw)

#         midpoint_yaw = self.yaw + 0.5 * delta_yaw
#         self.x += delta_distance * math.cos(midpoint_yaw)
#         self.y += delta_distance * math.sin(midpoint_yaw)
#         self.yaw = normalize_angle(self.yaw + delta_yaw)

#         dt = delta_ms / 1000.0
#         linear_velocity = delta_distance / dt
#         angular_velocity = delta_yaw / dt

#         self.publish_odometry(linear_velocity, angular_velocity)
#         self.reset_packet_baseline(sequence, esp_ms, count_a, count_b, raw_yaw)

#     def publish_odometry(self, linear_velocity: float, angular_velocity: float) -> None:
#         stamp = self.get_clock().now().to_msg()

#         half_yaw = 0.5 * self.yaw
#         qz = math.sin(half_yaw)
#         qw = math.cos(half_yaw)

#         odom = Odometry()
#         odom.header.stamp = stamp
#         odom.header.frame_id = self.odom_frame
#         odom.child_frame_id = self.base_frame

#         odom.pose.pose.position.x = self.x
#         odom.pose.pose.position.y = self.y
#         odom.pose.pose.orientation.z = qz
#         odom.pose.pose.orientation.w = qw

#         odom.twist.twist.linear.x = linear_velocity
#         odom.twist.twist.angular.z = angular_velocity

#         odom.pose.covariance[0] = 0.02
#         odom.pose.covariance[7] = 0.02
#         odom.pose.covariance[35] = 0.03
#         odom.twist.covariance[0] = 0.05
#         odom.twist.covariance[35] = 0.08

#         self.odom_publisher.publish(odom)

#         if self.tf_broadcaster is not None:
#             transform = TransformStamped()
#             transform.header.stamp = stamp
#             transform.header.frame_id = self.odom_frame
#             transform.child_frame_id = self.base_frame
#             transform.transform.translation.x = self.x
#             transform.transform.translation.y = self.y
#             transform.transform.rotation.z = qz
#             transform.transform.rotation.w = qw
#             self.tf_broadcaster.sendTransform(transform)

#     def print_status(self) -> None:
#         sender = (
#             f"{self.last_sender[0]}:{self.last_sender[1]}"
#             if self.last_sender is not None
#             else "none"
#         )
#         self.get_logger().info(
#             f"UDP packets={self.packet_count}, bad={self.bad_packet_count}, "
#             f"sender={sender}, pose=({self.x:.3f}, {self.y:.3f}, "
#             f"{math.degrees(self.yaw):.1f} deg)"
#         )

#     def destroy_node(self) -> bool:
#         try:
#             self.sock.close()
#         finally:
#             return super().destroy_node()


# def main(args=None) -> None:
#     rclpy.init(args=args)
#     node = UdpOdometryNode()
#     try:
#         rclpy.spin(node)
#     except KeyboardInterrupt:
#         pass
#     finally:
#         node.destroy_node()
#         rclpy.shutdown()


# if __name__ == "__main__":
#     main()
