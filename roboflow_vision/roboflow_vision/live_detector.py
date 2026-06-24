#!/usr/bin/env python3

import json
import math
import os
import time
from typing import Any

import cv2
import numpy as np
import rclpy

from inference_sdk import InferenceHTTPClient
from rclpy.node import Node
from rclpy.qos import qos_profile_sensor_data
from sensor_msgs.msg import CompressedImage
from std_msgs.msg import Bool, Float32, String


class RoboflowDetector(Node):
    def __init__(self) -> None:
        super().__init__("roboflow_detector")

        self.declare_parameter(
            "input_topic",
            "/camera/image_raw/compressed",
        )
        self.declare_parameter(
            "server_url",
            "http://127.0.0.1:9001",
        )
        self.declare_parameter(
            "model_id",
            os.environ.get(
                "ROBOFLOW_MODEL_ID",
                "human-dataset-v2/6",
            ),
        )
        self.declare_parameter("confidence", 0.50)
        self.declare_parameter("maximum_fps", 10.0)
        self.declare_parameter("show_window", True)

        # Distance = distance_calibration_constant / bounding_box_height_pixels
        #
        # Calibrate this value using:
        # distance_calibration_constant =
        # known_distance_metres * detected_person_box_height_pixels
        self.declare_parameter(
            "distance_calibration_constant",
            600.0,
        )

        self.input_topic = str(
            self.get_parameter("input_topic").value
        )
        self.server_url = str(
            self.get_parameter("server_url").value
        )
        self.model_id = str(
            self.get_parameter("model_id").value
        )
        self.confidence = float(
            self.get_parameter("confidence").value
        )
        self.maximum_fps = float(
            self.get_parameter("maximum_fps").value
        )
        self.show_window = bool(
            self.get_parameter("show_window").value
        )
        self.distance_calibration_constant = float(
            self.get_parameter(
                "distance_calibration_constant"
            ).value
        )

        api_key = os.environ.get("ROBOFLOW_API_KEY")

        if not api_key:
            raise RuntimeError(
                "ROBOFLOW_API_KEY is not loaded. Run: "
                "source ~/.config/roboflow/env"
            )

        self.client = InferenceHTTPClient(
            api_url=self.server_url,
            api_key=api_key,
        )

        self.latest_image: CompressedImage | None = None
        self.processing = False

        self.subscription = self.create_subscription(
            CompressedImage,
            self.input_topic,
            self.image_callback,
            qos_profile_sensor_data,
        )

        self.annotated_publisher = self.create_publisher(
            CompressedImage,
            "/vision/annotated/compressed",
            5,
        )

        self.detections_publisher = self.create_publisher(
            String,
            "/vision/detections",
            10,
        )

        self.human_publisher = self.create_publisher(
            Bool,
            "/vision/human_detected",
            10,
        )

        self.distance_publisher = self.create_publisher(
            Float32,
            "/vision/person_distance_m",
            10,
        )

        period = 1.0 / max(self.maximum_fps, 0.1)

        self.timer = self.create_timer(
            period,
            self.process_latest_image,
        )

        self.get_logger().info(
            f"Input topic: {self.input_topic}"
        )
        self.get_logger().info(
            f"Server: {self.server_url}"
        )
        self.get_logger().info(
            f"Model: {self.model_id}"
        )
        self.get_logger().info(
            f"Maximum inference FPS: {self.maximum_fps}"
        )
        self.get_logger().info(
            "Distance calibration constant: "
            f"{self.distance_calibration_constant:.2f} px*m"
        )

    def image_callback(
        self,
        message: CompressedImage,
    ) -> None:
        # Keep only the newest frame to avoid delay accumulation.
        self.latest_image = message

    def process_latest_image(self) -> None:
        if self.processing or self.latest_image is None:
            return

        self.processing = True
        message = self.latest_image
        self.latest_image = None

        start_time = time.perf_counter()

        try:
            image_array = np.frombuffer(
                message.data,
                dtype=np.uint8,
            )

            frame = cv2.imdecode(
                image_array,
                cv2.IMREAD_COLOR,
            )

            if frame is None:
                self.get_logger().error(
                    "Unable to decode compressed camera frame."
                )
                return

            result = self.client.infer(
                frame,
                model_id=self.model_id,
            )

            result_data = self.normalize_result(result)
            predictions = result_data.get("predictions", [])

            accepted_predictions: list[dict[str, Any]] = []
            human_detected = False
            person_distances: list[float] = []
            annotated = frame.copy()

            for prediction in predictions:
                confidence = float(
                    prediction.get("confidence", 0.0)
                )

                if confidence < self.confidence:
                    continue

                class_name = str(
                    prediction.get(
                        "class",
                        prediction.get(
                            "class_name",
                            "object",
                        ),
                    )
                )

                prediction_copy = dict(prediction)
                distance_m: float | None = None

                if self.is_human_class(class_name):
                    human_detected = True

                    box_height_px = float(
                        prediction.get("height", 0.0)
                    )

                    if box_height_px > 1.0:
                        distance_m = (
                            self.distance_calibration_constant
                            / box_height_px
                        )

                        if math.isfinite(distance_m):
                            person_distances.append(distance_m)
                            prediction_copy["distance_m"] = round(
                                distance_m,
                                3,
                            )

                accepted_predictions.append(prediction_copy)

                self.draw_box(
                    annotated,
                    prediction,
                    class_name,
                    confidence,
                    distance_m,
                )

            nearest_person_distance = (
                min(person_distances)
                if person_distances
                else -1.0
            )

            elapsed = time.perf_counter() - start_time
            processing_fps = (
                1.0 / elapsed if elapsed > 0 else 0.0
            )

            if nearest_person_distance >= 0.0:
                distance_text = (
                    f"Nearest person: "
                    f"{nearest_person_distance:.2f} m"
                )
            else:
                distance_text = "Nearest person: not detected"

            status = (
                f"Objects: {len(accepted_predictions)} | "
                f"{elapsed * 1000:.0f} ms | "
                f"{processing_fps:.1f} FPS"
            )

            cv2.putText(
                annotated,
                status,
                (10, 28),
                cv2.FONT_HERSHEY_SIMPLEX,
                0.62,
                (0, 255, 255),
                2,
                cv2.LINE_AA,
            )

            cv2.putText(
                annotated,
                distance_text,
                (10, 56),
                cv2.FONT_HERSHEY_SIMPLEX,
                0.62,
                (0, 255, 255),
                2,
                cv2.LINE_AA,
            )

            self.publish_results(
                message,
                annotated,
                accepted_predictions,
                human_detected,
                nearest_person_distance,
                elapsed,
            )

            if self.show_window:
                cv2.imshow(
                    "Roboflow Real-Time Detection",
                    annotated,
                )

                if cv2.waitKey(1) & 0xFF == ord("q"):
                    rclpy.shutdown()

            self.get_logger().info(
                f"detections={len(accepted_predictions)}, "
                f"human={human_detected}, "
                f"nearest_distance={nearest_person_distance:.2f}m, "
                f"time={elapsed:.3f}s, "
                f"fps={processing_fps:.2f}"
            )

        except Exception as error:
            self.get_logger().error(
                f"Inference failed: {error}"
            )

        finally:
            self.processing = False

    def publish_results(
        self,
        source_message: CompressedImage,
        annotated: np.ndarray,
        predictions: list[dict[str, Any]],
        human_detected: bool,
        nearest_person_distance: float,
        elapsed: float,
    ) -> None:
        result_message = String()
        result_message.data = json.dumps({
            "model_id": self.model_id,
            "human_detected": human_detected,
            "nearest_person_distance_m": (
                nearest_person_distance
            ),
            "prediction_count": len(predictions),
            "inference_seconds": elapsed,
            "predictions": predictions,
        })

        self.detections_publisher.publish(result_message)

        human_message = Bool()
        human_message.data = human_detected
        self.human_publisher.publish(human_message)

        distance_message = Float32()
        distance_message.data = float(
            nearest_person_distance
        )
        self.distance_publisher.publish(distance_message)

        success, encoded = cv2.imencode(
            ".jpg",
            annotated,
            [cv2.IMWRITE_JPEG_QUALITY, 90],
        )

        if not success:
            return

        image_message = CompressedImage()
        image_message.header = source_message.header
        image_message.format = "jpeg"
        image_message.data = encoded.tobytes()

        self.annotated_publisher.publish(image_message)

    @staticmethod
    def normalize_result(result: Any) -> dict[str, Any]:
        if isinstance(result, list):
            if not result:
                return {}

            result = result[0]

        return result if isinstance(result, dict) else {}

    @staticmethod
    def is_human_class(class_name: str) -> bool:
        return class_name.strip().lower() in {
            "human",
            "person",
            "people",
        }

    @staticmethod
    def draw_box(
        frame: np.ndarray,
        prediction: dict[str, Any],
        class_name: str,
        confidence: float,
        distance_m: float | None,
    ) -> None:
        try:
            center_x = float(prediction["x"])
            center_y = float(prediction["y"])
            width = float(prediction["width"])
            height = float(prediction["height"])
        except (KeyError, TypeError, ValueError):
            return

        left = int(center_x - width / 2)
        top = int(center_y - height / 2)
        right = int(center_x + width / 2)
        bottom = int(center_y + height / 2)

        image_height, image_width = frame.shape[:2]

        left = max(0, min(left, image_width - 1))
        right = max(0, min(right, image_width - 1))
        top = max(0, min(top, image_height - 1))
        bottom = max(0, min(bottom, image_height - 1))

        cv2.rectangle(
            frame,
            (left, top),
            (right, bottom),
            (0, 255, 0),
            2,
        )

        label = (
            f"{class_name} {confidence:.2f} | "
            f"h={height:.0f}px"
        )

        if distance_m is not None:
            label += f" | {distance_m:.2f}m"

        cv2.putText(
            frame,
            label,
            (left, max(20, top - 8)),
            cv2.FONT_HERSHEY_SIMPLEX,
            0.52,
            (0, 255, 0),
            2,
            cv2.LINE_AA,
        )


def main(args=None) -> None:
    rclpy.init(args=args)
    node = None

    try:
        node = RoboflowDetector()
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        cv2.destroyAllWindows()

        if node is not None:
            node.destroy_node()

        if rclpy.ok():
            rclpy.shutdown()


if __name__ == "__main__":
    main()