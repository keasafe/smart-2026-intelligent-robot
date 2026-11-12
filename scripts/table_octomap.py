#!/usr/bin/env python3
"""Publish every depth point inside a YOLO table/desk segmentation mask."""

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


class TableOctomap(Node):
    """Convert YOLO table/desk instance masks into an OctoMap input cloud."""

    def __init__(self) -> None:
        super().__init__("table_octomap")
        self.declare_parameter("model", "yolo11n-seg.pt")
        self.declare_parameter("target_classes", ["dining table", "table", "desk"])
        self.declare_parameter("confidence", 0.35)
        self.declare_parameter("device", "")
        self.declare_parameter("max_inference_rate", 5.0)
        self.declare_parameter("sync_queue_size", 10)
        self.declare_parameter("sync_slop", 0.15)
        self.declare_parameter("image_topic", "/camera/camera/color/image_raw")
        self.declare_parameter(
            "point_cloud_topic", "/camera/camera/depth/color/points"
        )
        self.declare_parameter("output_topic", "/smart/desk/points")
        self.declare_parameter("mask_topic", "/smart/desk/yolo_mask")
        self.declare_parameter("debug_image_topic", "/smart/desk/debug_image")

        try:
            from ultralytics import YOLO
        except ImportError as error:
            raise RuntimeError(
                "table_octomap 실행에 필요한 ultralytics가 설치되지 않았습니다."
            ) from error

        self._model = YOLO(str(self.get_parameter("model").value))
        self._target_classes = {
            str(name).strip().lower()
            for name in self.get_parameter("target_classes").value
        }
        self._confidence = float(self.get_parameter("confidence").value)
        self._device = str(self.get_parameter("device").value)
        self._minimum_period = 1.0 / max(
            float(self.get_parameter("max_inference_rate").value), 0.1
        )
        self._last_inference_time = 0.0
        self._bridge = CvBridge()

        image_topic = str(self.get_parameter("image_topic").value)
        cloud_topic = str(self.get_parameter("point_cloud_topic").value)
        output_topic = str(self.get_parameter("output_topic").value)
        self._cloud_publisher = self.create_publisher(
            PointCloud2, output_topic, qos_profile_sensor_data
        )
        self._mask_publisher = self.create_publisher(
            Image, str(self.get_parameter("mask_topic").value), qos_profile_sensor_data
        )
        self._debug_publisher = self.create_publisher(
            Image,
            str(self.get_parameter("debug_image_topic").value),
            qos_profile_sensor_data,
        )
        self._image_subscriber = Subscriber(
            self, Image, image_topic, qos_profile=qos_profile_sensor_data
        )
        self._cloud_subscriber = Subscriber(
            self, PointCloud2, cloud_topic, qos_profile=qos_profile_sensor_data
        )
        self._synchronizer = ApproximateTimeSynchronizer(
            [self._image_subscriber, self._cloud_subscriber],
            queue_size=int(self.get_parameter("sync_queue_size").value),
            slop=float(self.get_parameter("sync_slop").value),
        )
        self._synchronizer.registerCallback(self._synchronized_callback)
        self.get_logger().info(
            f"YOLO table OctoMap 준비 완료: image={image_topic}, "
            f"cloud={cloud_topic}, output={output_topic}, "
            f"classes={sorted(self._target_classes)}"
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
        arguments = {"source": image, "conf": self._confidence, "verbose": False}
        if self._device:
            arguments["device"] = self._device
        result = self._model.predict(**arguments)[0]
        mask, detected_classes = self._combined_table_mask(result, image.shape[:2])
        cloud_mask = cv2.resize(
            mask, (cloud.width, cloud.height), interpolation=cv2.INTER_NEAREST
        ).astype(bool)
        self._cloud_publisher.publish(self._mask_cloud(cloud, cloud_mask))
        self._publish_debug(image_message, image, mask, result)

        if not detected_classes:
            self.get_logger().warn(
                "YOLO에서 table/desk 객체를 찾지 못했습니다.",
                throttle_duration_sec=5.0,
            )
        else:
            self.get_logger().debug(
                f"OctoMap classes={detected_classes}, "
                f"pixels={int(np.count_nonzero(mask))}"
            )

    def _combined_table_mask(
        self, result, image_shape: tuple[int, int]
    ) -> tuple[np.ndarray, list[str]]:
        combined = np.zeros(image_shape, dtype=np.uint8)
        detected_classes = []
        if result.masks is None or result.boxes is None:
            return combined, detected_classes
        masks = result.masks.data.cpu().numpy()
        class_ids = result.boxes.cls.int().cpu().tolist()
        for instance_mask, class_id in zip(masks, class_ids):
            class_name = str(result.names[int(class_id)]).strip().lower()
            if class_name not in self._target_classes:
                continue
            resized = cv2.resize(
                instance_mask.astype(np.float32),
                (image_shape[1], image_shape[0]),
                interpolation=cv2.INTER_NEAREST,
            )
            combined[resized >= 0.5] = 255
            detected_classes.append(class_name)
        return combined, detected_classes

    def _publish_debug(self, header_source, image, mask, result) -> None:
        mask_message = self._bridge.cv2_to_imgmsg(mask, encoding="mono8")
        mask_message.header = header_source.header
        self._mask_publisher.publish(mask_message)
        debug = result.plot()
        overlay = np.zeros_like(image)
        overlay[:, :, 1] = mask
        debug = cv2.addWeighted(debug, 0.75, overlay, 0.25, 0.0)
        debug_message = self._bridge.cv2_to_imgmsg(debug, encoding="bgr8")
        debug_message.header = header_source.header
        self._debug_publisher.publish(debug_message)

    @staticmethod
    def _mask_cloud(cloud: PointCloud2, keep_mask: np.ndarray) -> PointCloud2:
        if keep_mask.shape != (cloud.height, cloud.width):
            raise ValueError("PointCloud2 크기와 YOLO mask 크기가 다릅니다.")
        offsets = {
            field.name: field.offset
            for field in cloud.fields
            if field.name in {"x", "y", "z"}
        }
        if set(offsets) != {"x", "y", "z"}:
            raise ValueError("PointCloud2에 x/y/z 필드가 없습니다.")
        output = copy.deepcopy(cloud)
        mutable_data = bytearray(output.data)
        dtype = ">f4" if cloud.is_bigendian else "<f4"
        for coordinate in ("x", "y", "z"):
            values = np.ndarray(
                shape=(cloud.height, cloud.width),
                dtype=dtype,
                buffer=mutable_data,
                offset=offsets[coordinate],
                strides=(cloud.row_step, cloud.point_step),
            )
            values[~keep_mask] = np.nan
        output.data = bytes(mutable_data)
        output.is_dense = False
        return output


def main(args=None) -> None:
    rclpy.init(args=args)
    node = TableOctomap()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        rclpy.shutdown()


if __name__ == "__main__":
    main()
