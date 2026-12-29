"""Loop the simulated left-to-right wall sweep on a dedicated bench topic."""

from .demo import sweep, FPS
from .ros_io import fill_image


def main(args=None):
    import rclpy
    from rclpy.node import Node
    from sensor_msgs.msg import Image
    from std_msgs.msg import Header

    rclpy.init(args=args)
    node = Node("subbots_pier_demo_source")
    out = node.create_publisher(Image, "pier_demo/image", 1)
    frames = sweep()

    def tick():
        nonlocal frames
        try:
            bgr, _, _ = next(frames)
        except StopIteration:
            frames = sweep()
            bgr, _, _ = next(frames)
        header = Header(stamp=node.get_clock().now().to_msg(), frame_id="synthetic_pier")
        out.publish(fill_image(Image(), header, bgr))

    timer = node.create_timer(1 / FPS, tick)
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        timer.cancel()
        node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()
