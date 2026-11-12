#!/usr/bin/env python3
"""Republish the complete camera point cloud for MoveIt OctoMap input."""

import rclpy
from rclpy.node import Node
from rclpy.qos import qos_profile_sensor_data
from sensor_msgs.msg import PointCloud2


class TableOctomap(Node):
    """Forward every incoming depth point without segmentation or filtering."""

    def __init__(self) -> None:
        super().__init__("table_octomap")
        self.declare_parameter(
            "point_cloud_topic", "/smart/d435i/depth/points"
        )
        self.declare_parameter("output_topic", "/smart/desk/points")

        input_topic = str(self.get_parameter("point_cloud_topic").value)
        output_topic = str(self.get_parameter("output_topic").value)

        self._cloud_publisher = self.create_publisher(
            PointCloud2, output_topic, qos_profile_sensor_data
        )
        self._cloud_subscriber = self.create_subscription(
            PointCloud2,
            input_topic,
            self._cloud_callback,
            qos_profile_sensor_data,
        )

        self.get_logger().info(
            f"전체 PointCloud OctoMap 전달 준비 완료: "
            f"input={input_topic}, output={output_topic}"
        )

    def _cloud_callback(self, cloud: PointCloud2) -> None:
        self._cloud_publisher.publish(cloud)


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
