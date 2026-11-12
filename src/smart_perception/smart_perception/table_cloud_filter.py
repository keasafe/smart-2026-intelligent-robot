#!/usr/bin/env python3
"""Publish points belonging to square objects, excluding round objects."""

import copy
import time

import cv2
import numpy as np
import rclpy
from cv_bridge import CvBridge
from message_filters import ApproximateTimeSynchronizer, Subscriber
from rclpy.node import Node
from rclpy.qos import qos_profile_sensor_data
from sensor_msgs.msg import Image, PointCloud2


class TableCloudFilter(Node):
    def __init__(self) -> None:
        super().__init__("table_cloud_filter")

        self.declare_parameter("model", "yolo11n-seg.pt")
        self.declare_parameter("filter_mode", "quadrilateral")
        self.declare_parameter("target_classes", ["desk"])
        self.declare_parameter("excluded_classes", ["sports ball", "ball", "sphere"])
        self.declare_parameter("confidence", 0.35)
        self.declare_parameter("device", "")
        self.declare_parameter("max_inference_rate", 5.0)
        self.declare_parameter("sync_queue_size", 10)
        self.declare_parameter("sync_slop", 0.15)
        self.declare_parameter("minimum_shape_area", 400.0)
        self.declare_parameter("maximum_shape_area_ratio", 0.70)
        self.declare_parameter("square_aspect_tolerance", 0.80)
        self.declare_parameter("maximum_circularity", 0.82)
        self.declare_parameter("minimum_saturation", 20)

        self._filter_mode = str(self.get_parameter("filter_mode").value).lower()
        if self._filter_mode not in {"quadrilateral", "yolo"}:
            raise ValueError("filter_mode은 'quadrilateral' 또는 'yolo'여야 합니다.")

        model_path = str(self.get_parameter("model").value)
        self._model = None
        if self._filter_mode == "yolo":
            try:
                from ultralytics import YOLO
            except ImportError as error:
                raise RuntimeError(
                    "YOLO 모드에 필요한 ultralytics가 설치되지 않았습니다."
                ) from error
            self._model = YOLO(model_path)
        self._target_classes = {
            str(name).strip().lower()
            for name in self.get_parameter("target_classes").value
        }
        self._excluded_classes = {
            str(name).strip().lower()
            for name in self.get_parameter("excluded_classes").value
        }
        self._confidence = float(self.get_parameter("confidence").value)
        self._device = str(self.get_parameter("device").value)
        self._minimum_period = 1.0 / max(
            float(self.get_parameter("max_inference_rate").value), 0.1
        )
        self._last_inference_time = 0.0
        self._minimum_shape_area = float(
            self.get_parameter("minimum_shape_area").value
        )
        self._maximum_shape_area_ratio = float(
            self.get_parameter("maximum_shape_area_ratio").value
        )
        self._square_aspect_tolerance = float(
            self.get_parameter("square_aspect_tolerance").value
        )
        self._maximum_circularity = float(
            self.get_parameter("maximum_circularity").value
        )
        self._minimum_saturation = int(
            self.get_parameter("minimum_saturation").value
        )
        self._bridge = CvBridge()

        self._cloud_publisher = self.create_publisher(
            PointCloud2, "/smart/desk/points", qos_profile_sensor_data
        )
        self._mask_publisher = self.create_publisher(
            Image, "/smart/desk/mask", qos_profile_sensor_data
        )
        self._debug_publisher = self.create_publisher(
            Image, "/smart/desk/debug_image", qos_profile_sensor_data
        )
        self._segmentation_debug_publisher = self.create_publisher(
            Image, "/smart/segmentation/debug_image", qos_profile_sensor_data
        )

        self._image_subscriber = Subscriber(
            self,
            Image,
            "/smart/d435i/image",
            qos_profile=qos_profile_sensor_data,
        )
        self._cloud_subscriber = Subscriber(
            self,
            PointCloud2,
            "/smart/d435i/depth/points",
            qos_profile=qos_profile_sensor_data,
        )
        self._synchronizer = ApproximateTimeSynchronizer(
            [self._image_subscriber, self._cloud_subscriber],
            queue_size=int(self.get_parameter("sync_queue_size").value),
            slop=float(self.get_parameter("sync_slop").value),
        )
        self._synchronizer.registerCallback(self._synchronized_callback)

        self.get_logger().info(
            f"정사각형 point-cloud filter 준비 완료: mode={self._filter_mode}, "
            f"include={sorted(self._target_classes)}, "
            f"exclude={sorted(self._excluded_classes)}"
        )

    def _synchronized_callback(self, image_message: Image, cloud: PointCloud2) -> None:
        now = time.monotonic()
        if now - self._last_inference_time < self._minimum_period:
            return
        self._last_inference_time = now

        if cloud.height <= 1:
            self.get_logger().error(
                "입력 PointCloud2가 organized cloud가 아닙니다(height <= 1).",
                throttle_duration_sec=5.0,
            )
            return

        image = self._bridge.imgmsg_to_cv2(image_message, desired_encoding="bgr8")
        result = None
        if self._filter_mode == "quadrilateral":
            shape_mask = self._make_quadrilateral_mask(image)
        else:
            predict_arguments = {
                "source": image,
                "conf": self._confidence,
                "verbose": False,
            }
            if self._device:
                predict_arguments["device"] = self._device
            result = self._model.predict(**predict_arguments)[0]
            shape_mask = self._make_class_mask(result, image.shape[:2])

        cloud_mask = cv2.resize(
            shape_mask,
            (cloud.width, cloud.height),
            interpolation=cv2.INTER_NEAREST,
        ).astype(bool)

        filtered_cloud = self._mask_cloud(cloud, cloud_mask)
        self._cloud_publisher.publish(filtered_cloud)
        self._publish_debug_images(image_message, image, shape_mask)
        if result is not None:
            self._publish_segmentation_debug(image_message, result)

    def _make_class_mask(self, result, image_shape: tuple[int, int]) -> np.ndarray:
        combined = np.zeros(image_shape, dtype=np.uint8)
        if result.masks is None or result.boxes is None:
            return combined

        masks = result.masks.data.cpu().numpy()
        class_ids = result.boxes.cls.int().cpu().tolist()
        for mask, class_id in zip(masks, class_ids):
            class_name = str(result.names[int(class_id)]).strip().lower()
            if (
                class_name in self._excluded_classes
                or class_name not in self._target_classes
            ):
                continue
            resized = cv2.resize(
                mask.astype(np.float32),
                (image_shape[1], image_shape[0]),
                interpolation=cv2.INTER_NEAREST,
            )
            combined[resized >= 0.5] = 255

        return combined

    def _make_quadrilateral_mask(self, image: np.ndarray) -> np.ndarray:
        """Select saturated angular objects and reject circular objects."""
        hsv = cv2.cvtColor(image, cv2.COLOR_BGR2HSV)
        saturation = cv2.GaussianBlur(hsv[:, :, 1], (5, 5), 0)
        _, object_regions = cv2.threshold(
            saturation,
            self._minimum_saturation,
            255,
            cv2.THRESH_BINARY,
        )
        kernel = np.ones((5, 5), np.uint8)
        object_regions = cv2.morphologyEx(
            object_regions, cv2.MORPH_OPEN, kernel, iterations=1
        )
        object_regions = cv2.morphologyEx(
            object_regions, cv2.MORPH_CLOSE, kernel, iterations=2
        )
        contours, _ = cv2.findContours(
            object_regions, cv2.RETR_EXTERNAL, cv2.CHAIN_APPROX_SIMPLE
        )

        mask = np.zeros(saturation.shape, dtype=np.uint8)
        maximum_area = saturation.size * self._maximum_shape_area_ratio
        for contour in contours:
            area = cv2.contourArea(contour)
            if area < self._minimum_shape_area or area > maximum_area:
                continue
            perimeter = cv2.arcLength(contour, True)
            if perimeter <= 0.0:
                continue
            circularity = 4.0 * np.pi * area / (perimeter * perimeter)
            if circularity > self._maximum_circularity:
                continue
            corners = cv2.approxPolyDP(contour, 0.035 * perimeter, True)
            # A cube normally appears as a 4--8 corner polygon under
            # perspective. A sphere keeps a highly circular contour and was
            # rejected by the circularity test above.
            if not 4 <= len(corners) <= 8 or not cv2.isContourConvex(corners):
                continue
            _, (width, height), _ = cv2.minAreaRect(corners)
            if min(width, height) <= 0.0:
                continue
            aspect_ratio = max(width, height) / min(width, height)
            if aspect_ratio > 1.0 + self._square_aspect_tolerance:
                continue
            # Keep the original contour so the point cloud follows the actual
            # visible cube surface rather than the simplified polygon.
            cv2.drawContours(mask, [contour], -1, 255, thickness=cv2.FILLED)
        return mask

    @staticmethod
    def _mask_cloud(cloud: PointCloud2, keep_mask: np.ndarray) -> PointCloud2:
        if keep_mask.shape != (cloud.height, cloud.width):
            raise ValueError("PointCloud2 크기와 segmentation mask 크기가 다릅니다.")

        xyz_offsets = {
            field.name: field.offset
            for field in cloud.fields
            if field.name in {"x", "y", "z"}
        }
        if set(xyz_offsets) != {"x", "y", "z"}:
            raise ValueError("PointCloud2에 x/y/z 필드가 없습니다.")

        output = copy.deepcopy(cloud)
        mutable_data = bytearray(output.data)
        float_dtype = ">f4" if cloud.is_bigendian else "<f4"
        for coordinate in ("x", "y", "z"):
            values = np.ndarray(
                shape=(cloud.height, cloud.width),
                dtype=float_dtype,
                buffer=mutable_data,
                offset=xyz_offsets[coordinate],
                strides=(cloud.row_step, cloud.point_step),
            )
            values[~keep_mask] = np.nan

        output.data = bytes(mutable_data)
        output.is_dense = False
        return output

    def _publish_debug_images(
        self, source_message: Image, image: np.ndarray, mask: np.ndarray
    ) -> None:
        mask_message = self._bridge.cv2_to_imgmsg(mask, encoding="mono8")
        mask_message.header = source_message.header
        self._mask_publisher.publish(mask_message)

        overlay = image.copy()
        selected = mask.astype(bool)
        if np.any(selected):
            green = np.zeros_like(image)
            green[:, :, 1] = 255
            blended = cv2.addWeighted(image, 0.45, green, 0.55, 0.0)
            overlay[selected] = blended[selected]
        debug_message = self._bridge.cv2_to_imgmsg(overlay, encoding="bgr8")
        debug_message.header = source_message.header
        self._debug_publisher.publish(debug_message)

    def _publish_segmentation_debug(self, source_message: Image, result) -> None:
        """모든 YOLO instance mask와 class/confidence를 색상별로 표시합니다."""
        annotated_image = result.plot(
            boxes=True,
            labels=True,
            conf=True,
            masks=True,
        )
        debug_message = self._bridge.cv2_to_imgmsg(
            annotated_image,
            encoding="bgr8",
        )
        debug_message.header = source_message.header
        self._segmentation_debug_publisher.publish(debug_message)


def main(args=None) -> None:
    rclpy.init(args=args)
    node = None
    try:
        node = TableCloudFilter()
        rclpy.spin(node)
    except (KeyboardInterrupt, RuntimeError, ValueError) as error:
        if node is not None:
            node.get_logger().error(str(error))
        else:
            print(f"[ERROR] {error}")
    finally:
        if node is not None:
            node.destroy_node()
        rclpy.shutdown()


if __name__ == "__main__":
    main()
