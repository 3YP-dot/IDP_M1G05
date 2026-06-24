#!/usr/bin/env python3

import argparse
import json
import sys
import time

import cv2
import rclpy
from rclpy.node import Node
from rclpy.utilities import remove_ros_args
from std_msgs.msg import String


class LaptopHumanDetector(Node):
    def __init__(self, args):
        super().__init__("laptop_human_detector")

        self.args = args

        self.publisher = self.create_publisher(
            String,
            "/human_detection_json",
            10,
        )

        self.get_logger().info("Loading YOLO model...")

        try:
            from ultralytics import YOLO
        except Exception as e:
            self.get_logger().error(
                "Cannot import ultralytics. Install with: pip install ultralytics"
            )
            raise e

        self.model = YOLO(args.model)

        self.get_logger().info(
            f"Human detector ready. Source={args.source}"
        )

    def publish_detection(
        self,
        confidence,
        cx,
        cy,
        x1,
        y1,
        x2,
        y2,
        image_width,
        image_height,
    ):
        normalized_x = (
            cx - image_width * 0.5
        ) / (image_width * 0.5)

        bearing_deg = normalized_x * (
            self.args.camera_hfov_deg * 0.5
        )

        data = {
            "label": "human",
            "confidence": float(confidence),
            "cx": float(cx),
            "cy": float(cy),
            "x1": float(x1),
            "y1": float(y1),
            "x2": float(x2),
            "y2": float(y2),
            "image_width": int(image_width),
            "image_height": int(image_height),
            "bearing_deg": float(bearing_deg),
            "stamp_sec": time.time(),
        }

        msg = String()
        msg.data = json.dumps(data)
        self.publisher.publish(msg)

        self.get_logger().info(
            f"Human detected conf={confidence:.2f}, bearing={bearing_deg:.1f} deg"
        )


def parse_source(source_text):
    if source_text.isdigit():
        return int(source_text)

    return source_text


def main():
    clean_args = remove_ros_args(args=sys.argv)

    parser = argparse.ArgumentParser(
        description="Laptop human detector for SAR robot."
    )

    parser.add_argument(
        "--source",
        default="0",
        help="Camera source. Use 0 for webcam, or stream URL from cam-start/rf-all.",
    )

    parser.add_argument(
        "--model",
        default="yolov8n.pt",
        help="YOLO model file.",
    )

    parser.add_argument(
        "--confidence",
        type=float,
        default=0.50,
        help="Minimum human confidence.",
    )

    parser.add_argument(
        "--camera-hfov-deg",
        type=float,
        default=62.0,
        help="Camera horizontal field of view in degrees.",
    )

    parser.add_argument(
        "--show",
        action="store_true",
        help="Show detection window.",
    )

    args = parser.parse_args(clean_args[1:])

    rclpy.init()

    node = LaptopHumanDetector(args)

    source = parse_source(args.source)
    cap = cv2.VideoCapture(source)

    if not cap.isOpened():
        node.get_logger().error(
            f"Cannot open camera source: {args.source}"
        )
        node.destroy_node()
        rclpy.shutdown()
        return

    try:
        while rclpy.ok():
            ok, frame = cap.read()

            if not ok:
                node.get_logger().warn("No frame received.")
                time.sleep(0.1)
                rclpy.spin_once(node, timeout_sec=0.01)
                continue

            image_height, image_width = frame.shape[:2]

            results = node.model(
                frame,
                verbose=False,
                conf=args.confidence,
            )

            best = None

            for result in results:
                if result.boxes is None:
                    continue

                for box in result.boxes:
                    class_id = int(box.cls[0])
                    confidence = float(box.conf[0])

                    class_name = node.model.names.get(
                        class_id,
                        str(class_id),
                    )

                    if class_name != "person":
                        continue

                    if confidence < args.confidence:
                        continue

                    x1, y1, x2, y2 = box.xyxy[0].tolist()
                    area = (x2 - x1) * (y2 - y1)

                    if best is None or area > best["area"]:
                        best = {
                            "confidence": confidence,
                            "x1": x1,
                            "y1": y1,
                            "x2": x2,
                            "y2": y2,
                            "area": area,
                        }

            if best is not None:
                cx = (best["x1"] + best["x2"]) * 0.5
                cy = (best["y1"] + best["y2"]) * 0.5

                node.publish_detection(
                    best["confidence"],
                    cx,
                    cy,
                    best["x1"],
                    best["y1"],
                    best["x2"],
                    best["y2"],
                    image_width,
                    image_height,
                )

                if args.show:
                    cv2.rectangle(
                        frame,
                        (int(best["x1"]), int(best["y1"])),
                        (int(best["x2"]), int(best["y2"])),
                        (0, 255, 0),
                        2,
                    )
                    cv2.putText(
                        frame,
                        f"human {best['confidence']:.2f}",
                        (int(best["x1"]), int(best["y1"]) - 8),
                        cv2.FONT_HERSHEY_SIMPLEX,
                        0.6,
                        (0, 255, 0),
                        2,
                    )

            if args.show:
                cv2.imshow("SAR Human Detector", frame)

                if cv2.waitKey(1) & 0xFF == ord("q"):
                    break

            rclpy.spin_once(node, timeout_sec=0.01)

    except KeyboardInterrupt:
        pass

    cap.release()
    cv2.destroyAllWindows()

    node.destroy_node()
    rclpy.shutdown()


if __name__ == "__main__":
    main()
