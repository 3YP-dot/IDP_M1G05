# #!/usr/bin/env python3

# import socket
# import time

# import rclpy
# from rclpy.node import Node
# from geometry_msgs.msg import Twist


# def clamp(value, low, high):
#     return max(low, min(high, value))


# class CmdVelUdpBridge(Node):
#     def __init__(self):
#         super().__init__("cmd_vel_udp_bridge")

#         self.declare_parameter("esp32_ip", "10.221.48.100")
#         self.declare_parameter("esp32_port", 5007)
#         self.declare_parameter("cmd_vel_topic", "/cmd_vel")
#         self.declare_parameter("send_rate_hz", 20.0)
#         self.declare_parameter("stale_timeout_s", 0.35)
#         self.declare_parameter("max_linear_mps", 0.20)
#         self.declare_parameter("max_angular_rps", 1.00)

#         self.esp32_ip = (
#             self.get_parameter("esp32_ip")
#             .get_parameter_value()
#             .string_value
#         )

#         self.esp32_port = (
#             self.get_parameter("esp32_port")
#             .get_parameter_value()
#             .integer_value
#         )

#         self.cmd_vel_topic = (
#             self.get_parameter("cmd_vel_topic")
#             .get_parameter_value()
#             .string_value
#         )

#         self.send_rate_hz = (
#             self.get_parameter("send_rate_hz")
#             .get_parameter_value()
#             .double_value
#         )

#         self.stale_timeout_s = (
#             self.get_parameter("stale_timeout_s")
#             .get_parameter_value()
#             .double_value
#         )

#         self.max_linear_mps = (
#             self.get_parameter("max_linear_mps")
#             .get_parameter_value()
#             .double_value
#         )

#         self.max_angular_rps = (
#             self.get_parameter("max_angular_rps")
#             .get_parameter_value()
#             .double_value
#         )

#         self.sock = socket.socket(
#             socket.AF_INET,
#             socket.SOCK_DGRAM
#         )

#         self.sequence = 0
#         self.last_cmd_time = 0.0
#         self.last_linear = 0.0
#         self.last_angular = 0.0

#         self.sub = self.create_subscription(
#             Twist,
#             self.cmd_vel_topic,
#             self.cmd_callback,
#             10
#         )

#         timer_period = 1.0 / self.send_rate_hz

#         self.timer = self.create_timer(
#             timer_period,
#             self.timer_callback
#         )

#         self.get_logger().info(
#             f"Sending {self.cmd_vel_topic} to "
#             f"{self.esp32_ip}:{self.esp32_port}"
#         )

#     def cmd_callback(self, msg):
#         self.last_linear = clamp(
#             float(msg.linear.x),
#             -self.max_linear_mps,
#             self.max_linear_mps
#         )

#         self.last_angular = clamp(
#             float(msg.angular.z),
#             -self.max_angular_rps,
#             self.max_angular_rps
#         )

#         self.last_cmd_time = time.monotonic()

#     def send_packet(self, text):
#         self.sock.sendto(
#             text.encode("utf-8"),
#             (self.esp32_ip, self.esp32_port)
#         )

#     def timer_callback(self):
#         now = time.monotonic()

#         if now - self.last_cmd_time > self.stale_timeout_s:
#             packet = (
#                 f"STOP,{self.sequence},{int(time.time() * 1000)}\n"
#             )
#         else:
#             packet = (
#                 f"CMD_VEL,{self.sequence},"
#                 f"{int(time.time() * 1000)},"
#                 f"{self.last_linear:.4f},"
#                 f"{self.last_angular:.4f}\n"
#             )

#         self.send_packet(packet)

#         self.sequence += 1

#     def destroy_node(self):
#         try:
#             for _ in range(5):
#                 self.send_packet(
#                     f"STOP,{self.sequence},{int(time.time() * 1000)}\n"
#                 )
#                 self.sequence += 1
#                 time.sleep(0.05)
#         except Exception:
#             pass

#         self.sock.close()

#         super().destroy_node()


# def main(args=None):
#     rclpy.init(args=args)

#     node = CmdVelUdpBridge()

#     try:
#         rclpy.spin(node)
#     except KeyboardInterrupt:
#         pass

#     node.destroy_node()
#     rclpy.shutdown()


# if __name__ == "__main__":
#     main()



#!/usr/bin/env python3

import argparse
import math
import time

import rclpy
from rclpy.node import Node
from geometry_msgs.msg import Twist, TransformStamped
from nav_msgs.msg import Odometry
from tf2_ros import TransformBroadcaster

try:
    import serial
    from serial.serialutil import SerialException
except ImportError:
    serial = None
    SerialException = Exception


def normalize_angle(angle: float) -> float:
    return (angle + math.pi) % (2.0 * math.pi) - math.pi


def int32_delta(current: int, previous: int) -> int:
    return ((current - previous + (1 << 31)) % (1 << 32)) - (1 << 31)


def format_cmd_vel(seq: int, time_ms: int, linear_x: float, angular_z: float) -> str:
    return f"CMD_VEL,{seq},{time_ms},{linear_x:.4f},{angular_z:.4f}\n"


class SerialRobotBridge(Node):
    def __init__(self, port: str, baud: int, cmd_topic: str, timeout: float) -> None:
        super().__init__("serial_robot_bridge")

        self.port = port
        self.baud = baud
        self.cmd_topic = cmd_topic
        self.timeout = timeout

        self.serial = None

        self.declare_parameter("port", port)
        self.declare_parameter("baud", baud)
        self.declare_parameter("cmd_topic", cmd_topic)
        self.declare_parameter("timeout", timeout)

        # Same parameters as your old UDP odometry node.
        self.declare_parameter("counts_per_revolution", 1056.0)
        self.declare_parameter("wheel_diameter_m", 0.060)
        self.declare_parameter("distance_calibration", 0.8701)
        self.declare_parameter("motor_a_forward_sign", -1.0)
        self.declare_parameter("motor_b_forward_sign", 1.0)
        self.declare_parameter("motor_a_is_right_wheel", True)
        self.declare_parameter("heading_sign", -1.0)
        self.declare_parameter("odom_frame", "odom")
        self.declare_parameter("base_frame", "base_link")
        self.declare_parameter("publish_tf", True)
        self.declare_parameter("require_imu_ready", True)

        self.counts_per_revolution = float(
            self.get_parameter("counts_per_revolution").value
        )
        self.wheel_diameter_m = float(
            self.get_parameter("wheel_diameter_m").value
        )
        self.distance_calibration = float(
            self.get_parameter("distance_calibration").value
        )
        self.motor_a_forward_sign = float(
            self.get_parameter("motor_a_forward_sign").value
        )
        self.motor_b_forward_sign = float(
            self.get_parameter("motor_b_forward_sign").value
        )
        self.motor_a_is_right_wheel = bool(
            self.get_parameter("motor_a_is_right_wheel").value
        )
        self.heading_sign = float(
            self.get_parameter("heading_sign").value
        )
        self.odom_frame = str(
            self.get_parameter("odom_frame").value
        )
        self.base_frame = str(
            self.get_parameter("base_frame").value
        )
        self.publish_tf = bool(
            self.get_parameter("publish_tf").value
        )
        self.require_imu_ready = bool(
            self.get_parameter("require_imu_ready").value
        )

        if self.counts_per_revolution <= 0.0:
            raise ValueError("counts_per_revolution must be positive")

        if self.wheel_diameter_m <= 0.0:
            raise ValueError("wheel_diameter_m must be positive")

        self.metres_per_count = (
            math.pi
            * self.wheel_diameter_m
            * self.distance_calibration
            / self.counts_per_revolution
        )

        # cmd_vel serial TX state.
        self.cmd_vel_seq = 0
        self.last_cmd_vel_time = time.monotonic()
        self.cmd_vel_stopped = True

        # odometry state.
        self.last_sequence = None
        self.last_esp_ms = None
        self.last_count_a = None
        self.last_count_b = None
        self.last_raw_yaw = None

        self.x = 0.0
        self.y = 0.0
        self.yaw = 0.0

        self.odom_packet_count = 0
        self.bad_odom_packet_count = 0

        self.odom_pub = self.create_publisher(Odometry, "/odom", 20)

        self.tf_broadcaster = (
            TransformBroadcaster(self) if self.publish_tf else None
        )

        self.cmd_vel_sub = self.create_subscription(
            Twist,
            self.cmd_topic,
            self.on_cmd_vel,
            10,
        )

        self.watchdog_timer = self.create_timer(0.05, self.watchdog_callback)
        self.status_timer = self.create_timer(5.0, self.print_status)

        self.open_serial()
        self.send_stop("startup")

        self.get_logger().info(
            f"Serial robot bridge started: {self.cmd_topic} <-> {self.port} @ {self.baud}"
        )
        self.get_logger().info(
            f"Distance per encoder count: {self.metres_per_count:.9f} m"
        )

    def open_serial(self) -> None:
        if serial is None:
            self.get_logger().fatal("pyserial missing. Install with: sudo apt install python3-serial")
            raise RuntimeError("pyserial not installed")

        try:
            self.serial = serial.Serial(
                port=self.port,
                baudrate=self.baud,
                timeout=0.02,
                write_timeout=0.02,
            )
        except SerialException as exc:
            self.get_logger().fatal(f"Cannot open serial port {self.port}: {exc}")
            raise

        self.get_logger().info(f"Opened serial port {self.port} at {self.baud} baud")

        # Opening USB serial can reset ESP32.
        time.sleep(3.0)

        try:
            self.serial.reset_input_buffer()
            self.serial.reset_output_buffer()
        except SerialException:
            pass

    def write_serial_line(self, line: str) -> None:
        if self.serial is None:
            return

        if not line.endswith("\n"):
            line += "\n"

        self.serial.write(line.encode("ascii"))
        self.serial.flush()

    def send_stop(self, reason: str = "") -> None:
        try:
            self.write_serial_line("STOP")
            self.cmd_vel_stopped = True

            if reason:
                self.get_logger().info(f"Sent STOP to ESP32: {reason}")
        except SerialException as exc:
            self.get_logger().error(f"Failed to send STOP: {exc}")

    def on_cmd_vel(self, msg: Twist) -> None:
        now = time.monotonic()
        now_ms = int(time.time() * 1000.0) & 0xFFFFFFFF

        self.cmd_vel_seq = (self.cmd_vel_seq + 1) & 0xFFFFFFFF
        self.last_cmd_vel_time = now
        self.cmd_vel_stopped = False

        packet = format_cmd_vel(
            self.cmd_vel_seq,
            now_ms,
            float(msg.linear.x),
            float(msg.angular.z),
        )

        try:
            self.write_serial_line(packet)
            self.get_logger().debug(f"Sent serial cmd_vel: {packet.strip()}")
        except SerialException as exc:
            self.get_logger().error(f"Failed to send cmd_vel: {exc}")

    def watchdog_callback(self) -> None:
        if self.cmd_vel_stopped:
            return

        now = time.monotonic()

        if now - self.last_cmd_vel_time > self.timeout:
            self.send_stop("cmd_vel timeout")

    def process_serial_input(self) -> None:
        if self.serial is None:
            return

        try:
            while self.serial.in_waiting > 0:
                line = self.serial.readline().decode(
                    "ascii",
                    errors="ignore",
                ).strip()

                if not line:
                    continue

                self.parse_serial_line(line)

        except SerialException as exc:
            self.get_logger().error(f"Serial read error: {exc}")

    def parse_serial_line(self, line: str) -> None:
        # ESP32 may print debug text. Ignore anything that is not odometry.
        if not line.startswith("ODOM,"):
            return

        try:
            fields = line.split(",")

            if len(fields) != 7:
                raise ValueError("unexpected ODOM packet format")

            sequence = int(fields[1])
            esp_ms = int(fields[2])
            count_a = int(fields[3])
            count_b = int(fields[4])
            heading_deg = float(fields[5])
            imu_ready = int(fields[6])

            self.process_odom_packet(
                sequence,
                esp_ms,
                count_a,
                count_b,
                heading_deg,
                imu_ready,
            )

            self.odom_packet_count += 1

        except (ValueError, IndexError) as exc:
            self.bad_odom_packet_count += 1

            if self.bad_odom_packet_count <= 5:
                self.get_logger().warning(
                    f"Ignored invalid serial ODOM packet: {exc}, line={line}"
                )

    def reset_packet_baseline(
        self,
        sequence: int,
        esp_ms: int,
        count_a: int,
        count_b: int,
        raw_yaw: float,
    ) -> None:
        self.last_sequence = sequence
        self.last_esp_ms = esp_ms
        self.last_count_a = count_a
        self.last_count_b = count_b
        self.last_raw_yaw = raw_yaw

    def process_odom_packet(
        self,
        sequence: int,
        esp_ms: int,
        count_a: int,
        count_b: int,
        heading_deg: float,
        imu_ready: int,
    ) -> None:
        raw_yaw = math.radians(self.heading_sign * heading_deg)

        if self.require_imu_ready and imu_ready == 0:
            self.reset_packet_baseline(
                sequence,
                esp_ms,
                count_a,
                count_b,
                raw_yaw,
            )
            return

        if self.last_sequence is None:
            self.reset_packet_baseline(
                sequence,
                esp_ms,
                count_a,
                count_b,
                raw_yaw,
            )
            self.yaw = 0.0
            return

        if sequence < self.last_sequence or esp_ms < self.last_esp_ms:
            self.get_logger().warning(
                "ESP32 odometry stream restarted; resetting packet baseline."
            )
            self.reset_packet_baseline(
                sequence,
                esp_ms,
                count_a,
                count_b,
                raw_yaw,
            )
            return

        delta_ms = (esp_ms - self.last_esp_ms) & 0xFFFFFFFF

        if delta_ms == 0 or delta_ms > 2000:
            self.reset_packet_baseline(
                sequence,
                esp_ms,
                count_a,
                count_b,
                raw_yaw,
            )
            return

        delta_a_counts = int32_delta(count_a, self.last_count_a)
        delta_b_counts = int32_delta(count_b, self.last_count_b)

        distance_a = (
            delta_a_counts
            * self.motor_a_forward_sign
            * self.metres_per_count
        )
        distance_b = (
            delta_b_counts
            * self.motor_b_forward_sign
            * self.metres_per_count
        )

        if self.motor_a_is_right_wheel:
            distance_right = distance_a
            distance_left = distance_b
        else:
            distance_left = distance_a
            distance_right = distance_b

        # Same sign as your old UDP odometry node.
        delta_distance = -0.5 * (distance_left + distance_right)
        delta_yaw = normalize_angle(raw_yaw - self.last_raw_yaw)

        midpoint_yaw = self.yaw + 0.5 * delta_yaw

        self.x += delta_distance * math.cos(midpoint_yaw)
        self.y += delta_distance * math.sin(midpoint_yaw)
        self.yaw = normalize_angle(self.yaw + delta_yaw)

        dt = delta_ms / 1000.0
        linear_velocity = delta_distance / dt
        angular_velocity = delta_yaw / dt

        self.publish_odometry(linear_velocity, angular_velocity)

        self.reset_packet_baseline(
            sequence,
            esp_ms,
            count_a,
            count_b,
            raw_yaw,
        )

    def publish_odometry(
        self,
        linear_velocity: float,
        angular_velocity: float,
    ) -> None:
        stamp = self.get_clock().now().to_msg()

        half_yaw = 0.5 * self.yaw
        qz = math.sin(half_yaw)
        qw = math.cos(half_yaw)

        odom = Odometry()
        odom.header.stamp = stamp
        odom.header.frame_id = self.odom_frame
        odom.child_frame_id = self.base_frame

        odom.pose.pose.position.x = self.x
        odom.pose.pose.position.y = self.y
        odom.pose.pose.orientation.z = qz
        odom.pose.pose.orientation.w = qw

        odom.twist.twist.linear.x = linear_velocity
        odom.twist.twist.angular.z = angular_velocity

        odom.pose.covariance[0] = 0.02
        odom.pose.covariance[7] = 0.02
        odom.pose.covariance[35] = 0.03
        odom.twist.covariance[0] = 0.05
        odom.twist.covariance[35] = 0.08

        self.odom_pub.publish(odom)

        if self.tf_broadcaster is not None:
            transform = TransformStamped()
            transform.header.stamp = stamp
            transform.header.frame_id = self.odom_frame
            transform.child_frame_id = self.base_frame
            transform.transform.translation.x = self.x
            transform.transform.translation.y = self.y
            transform.transform.rotation.z = qz
            transform.transform.rotation.w = qw

            self.tf_broadcaster.sendTransform(transform)

    def print_status(self) -> None:
        self.get_logger().info(
            f"Serial ODOM packets={self.odom_packet_count}, "
            f"bad={self.bad_odom_packet_count}, "
            f"pose=({self.x:.3f}, {self.y:.3f}, "
            f"{math.degrees(self.yaw):.1f} deg)"
        )

    def close_serial(self) -> None:
        if self.serial is None:
            return

        try:
            self.send_stop("shutdown")
            self.serial.close()
            self.get_logger().info("Serial port closed")
        except Exception as exc:
            self.get_logger().error(f"Error closing serial: {exc}")

    def destroy_node(self) -> bool:
        self.close_serial()
        return super().destroy_node()


def main(argv=None) -> None:
    parser = argparse.ArgumentParser(
        description="ROS2 serial bridge for ESP32 robot cmd_vel and odometry"
    )
    parser.add_argument(
        "--port",
        default="/dev/ttyACM0",
        help="Serial port path",
    )
    parser.add_argument(
        "--baud",
        type=int,
        default=115200,
        help="Serial baud rate",
    )
    parser.add_argument(
        "--cmd-topic",
        default="/cmd_vel",
        help="ROS2 cmd_vel topic",
    )
    parser.add_argument(
        "--timeout",
        type=float,
        default=0.4,
        help="cmd_vel watchdog timeout in seconds",
    )

    args = parser.parse_args(argv)

    rclpy.init(args=None)

    node = None

    try:
        node = SerialRobotBridge(
            port=args.port,
            baud=args.baud,
            cmd_topic=args.cmd_topic,
            timeout=args.timeout,
        )

        executor = rclpy.executors.SingleThreadedExecutor()
        executor.add_node(node)

        while rclpy.ok():
            executor.spin_once(timeout_sec=0.01)
            node.process_serial_input()

    except KeyboardInterrupt:
        pass

    finally:
        if node is not None:
            node.destroy_node()

        if rclpy.ok():
            rclpy.shutdown()


if __name__ == "__main__":
    main()

