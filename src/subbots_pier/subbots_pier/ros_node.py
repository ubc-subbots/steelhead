"""ROS 2 image subscriber with a JSON result topic and optional operator view."""

import json
import time
import cv2 as cv

from .ros_io import RosAdapter, fill_image


def main(args=None):
    try:
        import rclpy
        from rclpy.node import Node
        from rclpy.qos import QoSProfile, ReliabilityPolicy, HistoryPolicy
        from sensor_msgs.msg import Image, CompressedImage
        from std_msgs.msg import String
    except ImportError as exc:
        raise SystemExit(
            "Source a ROS 2 environment with rclpy, sensor_msgs and std_msgs."
        ) from exc

    class PierNode(Node):
        def __init__(self):
            super().__init__("subbots_pier")

            def param(key, default):
                return self.declare_parameter(key, default).value

            transport = param("transport", "raw")
            self.adapter = RosAdapter(transport)
            self.panel = param("panel", False)
            publish_image = param("publish_image", False)
            self.out = self.create_publisher(String, "detections", 1)
            self.view = self.create_publisher(Image, "annotated", 1) if publish_image else None
            qos = QoSProfile(
                history=HistoryPolicy.KEEP_LAST,
                depth=1,
                reliability=ReliabilityPolicy.BEST_EFFORT,
            )
            msg_type = Image if transport == "raw" else CompressedImage
            self.sub = self.create_subscription(msg_type, "image", self.on_frame, qos)
            self.warn_at = 0.0
            self.get_logger().info(
                f"Reading {self.sub.topic_name} ({transport}). Results on {self.out.topic_name}"
            )

        def on_frame(self, msg):
            try:
                record = self.adapter.process(
                    msg, publish_image=self.view is not None, panel=self.panel
                )
            except (ValueError, TypeError, cv.error) as exc:
                if time.monotonic() >= self.warn_at:
                    self.get_logger().warning(f"Dropped invalid camera frame. {exc}")
                    self.warn_at = time.monotonic() + 2
                return
            if record is None:
                return
            payload, view = record
            self.out.publish(
                String(data=json.dumps(payload, allow_nan=False, separators=(",", ":")))
            )
            if self.view is not None:
                self.view.publish(fill_image(Image(), msg.header, view))

    cv.setNumThreads(2)
    rclpy.init(args=args)
    node = None
    try:
        node = PierNode()
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        if node is not None:
            node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()
