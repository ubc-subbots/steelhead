"""Launch tests for depth_pose_publisher lever-arm compensation and bounds checks."""

import math
import time
import unittest

import launch_testing
import launch_testing.actions
import pytest
import rclpy
from geometry_msgs.msg import PoseWithCovarianceStamped, TransformStamped
from launch import LaunchDescription
from launch_ros.actions import Node
from rclpy.qos import DurabilityPolicy, QoSProfile, ReliabilityPolicy
from sensor_msgs.msg import Imu
from tf2_msgs.msg import TFMessage

from steelhead_interfaces.msg import PressureSensor


def _pitch_to_quat(pitch_rad):
    """Convert pure pitch angle (radians) around +Y to quaternion (x, y, z, w)."""
    return (0.0, math.sin(pitch_rad * 0.5), 0.0, math.cos(pitch_rad * 0.5))


@pytest.mark.rostest
def generate_test_description():
    """Launch depth_pose_publisher in the steelhead namespace."""
    depth_pose_node = Node(
        package="steelhead_sensors",
        executable="depth_pose_publisher",
        name="depth_pose_publisher",
        namespace="steelhead",
        parameters=[
            {
                "depth_offset": 0.0,
                "min_valid_depth": -1.0,
                "max_valid_depth": 20.0,
                "imu_timeout_sec": 0.5,
            }
        ],
    )

    ld = LaunchDescription()
    ld.add_action(depth_pose_node)
    ld.add_action(launch_testing.actions.ReadyToTest())
    return ld


class TestDepthPosePublisher(unittest.TestCase):
    """Verify tilt-aware lever-arm math and invalid depth rejection."""

    @classmethod
    def setUpClass(cls):
        """Initialize ROS test node and broadcast static sensor transforms."""
        rclpy.init()
        cls.node = rclpy.create_node("test_depth_pose_client")

        cls.poses = []
        cls.pose_sub = cls.node.create_subscription(
            PoseWithCovarianceStamped,
            "/steelhead/drivers/depth/pose",
            cls._on_pose,
            10,
        )
        cls.pressure_pub = cls.node.create_publisher(
            PressureSensor, "/steelhead/drivers/pressure_sensor", 10
        )
        cls.imu_pub = cls.node.create_publisher(
            Imu, "/steelhead/drivers/imu/out", 10
        )

        tf_qos = QoSProfile(
            depth=10,
            durability=DurabilityPolicy.TRANSIENT_LOCAL,
            reliability=ReliabilityPolicy.RELIABLE,
        )
        cls.tf_static_pub = cls.node.create_publisher(TFMessage, "/tf_static", tf_qos)

        stamp = cls.node.get_clock().now().to_msg()
        depth_tf = TransformStamped()
        depth_tf.header.stamp = stamp
        depth_tf.header.frame_id = "base_link"
        depth_tf.child_frame_id = "depth_sensor_link"
        depth_tf.transform.translation.x = -0.15
        depth_tf.transform.translation.y = 0.0
        depth_tf.transform.translation.z = -0.05
        depth_tf.transform.rotation.w = 1.0

        imu_tf = TransformStamped()
        imu_tf.header.stamp = stamp
        imu_tf.header.frame_id = "base_link"
        imu_tf.child_frame_id = "imu_link"
        imu_tf.transform.rotation.w = 1.0

        cls.tf_static_pub.publish(TFMessage(transforms=[depth_tf, imu_tf]))
        cls._pump(0.4)

    @classmethod
    def tearDownClass(cls):
        """Destroy test node and shut down rclpy."""
        cls.node.destroy_node()
        rclpy.shutdown()

    @classmethod
    def _on_pose(cls, msg):
        cls.poses.append(msg)

    @classmethod
    def _pump(cls, duration):
        end = time.monotonic() + duration
        while time.monotonic() < end:
            rclpy.spin_once(cls.node, timeout_sec=0.02)

    def _publish_imu(self, pitch_rad):
        msg = Imu()
        msg.header.stamp = self.node.get_clock().now().to_msg()
        msg.header.frame_id = "imu_link"
        qx, qy, qz, qw = _pitch_to_quat(pitch_rad)
        msg.orientation.x = qx
        msg.orientation.y = qy
        msg.orientation.z = qz
        msg.orientation.w = qw
        self.imu_pub.publish(msg)

    def _publish_pressure(self, depth):
        msg = PressureSensor()
        msg.header.stamp = self.node.get_clock().now().to_msg()
        msg.header.frame_id = "depth_sensor_link"
        msg.depth = float(depth)
        self.pressure_pub.publish(msg)

    def _wait_for_pose(self, prev_count, timeout=1.0):
        end = time.monotonic() + timeout
        while time.monotonic() < end:
            rclpy.spin_once(self.node, timeout_sec=0.02)
            if len(self.poses) > prev_count:
                return self.poses[-1]
        return None

    def test_level_lever_arm_compensation(self):
        """Level reading at sensor depth 1.05m maps to base_link z=-1.00m."""
        self._publish_imu(0.0)
        self._pump(0.1)
        prev = len(self.poses)
        self._publish_pressure(1.05)
        pose = self._wait_for_pose(prev)
        assert pose is not None
        assert pose.header.frame_id == "odom"
        assert pose.pose.pose.position.z == pytest.approx(-1.00, abs=1e-4)

    def test_pitched_lever_arm_compensation(self):
        """Nose-up pitch (-30 deg) rotates (-0.15, 0, -0.05) sensor offset properly."""
        pitch = -math.pi / 6.0
        sensor_depth = 1.075
        offset_x = -0.15
        offset_z = -0.05
        expected_offset_world_z = -offset_x * math.sin(pitch) + offset_z * math.cos(
            pitch
        )
        expected_z = -(sensor_depth + expected_offset_world_z)

        self._publish_imu(pitch)
        self._pump(0.1)
        prev = len(self.poses)
        self._publish_pressure(sensor_depth)
        pose = self._wait_for_pose(prev)
        assert pose is not None
        assert pose.pose.pose.position.z == pytest.approx(expected_z, abs=1e-4)

    def test_invalid_depths_are_dropped(self):
        """NaN and out-of-range depths publish no pose messages."""
        prev = len(self.poses)
        for bad_depth in (float("nan"), -5.0, 50.0):
            self._publish_pressure(bad_depth)
        self._pump(0.25)
        assert len(self.poses) == prev


@launch_testing.post_shutdown_test()
class TestDepthPosePublisherExit(unittest.TestCase):
    """Ensure depth_pose_publisher exited cleanly."""

    def test_exit_code(self, proc_info):
        """Assert zero/signal exit code."""
        launch_testing.asserts.assertExitCodes(proc_info)
