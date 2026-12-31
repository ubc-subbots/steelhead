"""Shared start and stop code for the nodes."""

import rclpy
from rclpy.executors import ExternalShutdownException


# Create a node and keep it running until someone stops it.
def run_node(node_class, args=None):
    rclpy.init(args=args)
    node = node_class()
    try:
        rclpy.spin(node)
    except (KeyboardInterrupt, ExternalShutdownException):
        pass
    except RuntimeError:
        # rclpy can also raise this when Ctrl+C arrives between two callbacks
        if rclpy.ok():
            raise
    finally:
        node.destroy_node()
        rclpy.try_shutdown()
