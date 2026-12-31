"""Launch tests for control_mux, pid_controller, and assisted_teleop_controller."""

import math
import os
import time
import unittest

import launch_testing
import launch_testing.actions
import pytest
import rclpy
from ament_index_python.packages import get_package_share_directory
from geometry_msgs.msg import Pose, PoseWithCovarianceStamped, Twist, Vector3, Wrench
from launch import LaunchDescription
from launch_ros.actions import Node
from marine_acoustic_msgs.msg import Dvl
from nav_msgs.msg import Odometry
from rclpy.qos import DurabilityPolicy, QoSProfile, ReliabilityPolicy

from steelhead_interfaces.msg import AssistState, ControlMode, ControlSetpoint
from steelhead_interfaces.srv import SetAssistMode


def _yaw_pitch_roll_to_quat(roll, pitch, yaw):
    """Convert ZYX Euler angles (radians) to quaternion (x, y, z, w)."""
    cr = math.cos(roll * 0.5)
    sr = math.sin(roll * 0.5)
    cp = math.cos(pitch * 0.5)
    sp = math.sin(pitch * 0.5)
    cy = math.cos(yaw * 0.5)
    sy = math.sin(yaw * 0.5)
    return (
        sr * cp * cy - cr * sp * sy,
        cr * sp * cy + sr * cp * sy,
        cr * cp * sy - sr * sp * cy,
        cr * cp * cy + sr * sp * sy,
    )


@pytest.mark.rostest
def generate_test_description():
    """Launch control_mux, unified pid_controller, and assisted_teleop_controller."""
    pid_config = os.path.join(
        get_package_share_directory("steelhead_controls"),
        "robots",
        "piranha",
        "pid_config.yaml",
    )

    control_mux = Node(
        package="steelhead_controls",
        executable="control_mux",
        name="control_mux",
        namespace="/steelhead/controls",
        parameters=[
            {
                "initial_mode": int(ControlMode.ASSISTED),
                "command_timeout_sec": 0.25,
                "watchdog_rate_hz": 20.0,
            }
        ],
    )

    pid_controller = Node(
        package="steelhead_controls",
        executable="pid_controller",
        name="pid_controller",
        namespace="/steelhead/controls",
        parameters=[
            pid_config,
            {
                "use_control_mode": True,
                "output_forces_topic": "/steelhead/controls/pid/input_forces",
            },
        ],
    )

    assisted_controller = Node(
        package="steelhead_controls",
        executable="assisted_teleop_controller",
        name="assisted_teleop_controller",
        namespace="/steelhead",
        parameters=[
            {
                "use_ukf_velocity_fallback": True,
                "min_depth": 0.0,
                "max_depth": 5.0,
                "min_altitude": 0.25,
                "max_altitude": 5.0,
                "pos_hold_settle_speed": 0.05,
                "dvl_timeout_sec": 0.3,
                "sensor_timeout_sec": 0.5,
                "cmd_timeout_sec": 0.5,
            }
        ],
    )

    ld = LaunchDescription()
    ld.add_action(control_mux)
    ld.add_action(pid_controller)
    ld.add_action(assisted_controller)
    ld.add_action(launch_testing.actions.ReadyToTest())
    return ld


class TestAssistedNav(unittest.TestCase):
    """Integration tests covering safety clamps, fallbacks, braking, and mux rules."""

    @classmethod
    def setUpClass(cls):
        """Initialize ROS test node, publishers, subscribers, and service client."""
        rclpy.init()
        cls.node = rclpy.create_node("test_assisted_nav_client")

        cls.latest_setpoint = None
        cls.setpoint_count = 0
        cls.latest_state = None
        cls.latest_wrench = None
        cls.latest_active_mode = None

        cls.odom_pub = cls.node.create_publisher(
            Odometry, "/steelhead/controls/ukf/odometry/filtered", 10
        )
        cls.depth_pub = cls.node.create_publisher(
            PoseWithCovarianceStamped, "/steelhead/drivers/depth/pose", 10
        )
        cls.dvl_pub = cls.node.create_publisher(
            Dvl, "/steelhead/drivers/dvl/velocity_report", 10
        )
        cls.cmd_pub = cls.node.create_publisher(
            Twist, "/steelhead/teleop/cmd_vel", 10
        )
        cls.mode_pub = cls.node.create_publisher(
            ControlMode, "/steelhead/controls/mode", 10
        )
        cls.manual_pub = cls.node.create_publisher(
            Wrench, "/steelhead/controls/manual/input_forces", 10
        )

        cls.pose_pub = cls.node.create_publisher(
            Pose, "/steelhead/controls/input_pose", 10
        )
        cls.auto_setpoint_pub = cls.node.create_publisher(
            ControlSetpoint, "/steelhead/controls/auto/setpoint", 10
        )

        cls.setpoint_sub = cls.node.create_subscription(
            ControlSetpoint,
            "/steelhead/controls/assisted/setpoint",
            cls._on_setpoint,
            10,
        )
        cls.state_sub = cls.node.create_subscription(
            AssistState,
            "/steelhead/controls/assisted/state",
            cls._on_state,
            10,
        )
        cls.wrench_sub = cls.node.create_subscription(
            Wrench,
            "/steelhead/controls/input_forces",
            cls._on_wrench,
            10,
        )
        mode_qos = QoSProfile(
            depth=1,
            reliability=ReliabilityPolicy.RELIABLE,
            durability=DurabilityPolicy.TRANSIENT_LOCAL,
        )
        cls.active_mode_sub = cls.node.create_subscription(
            ControlMode,
            "/steelhead/controls/active_mode",
            cls._on_active_mode,
            mode_qos,
        )

        cls.set_mode_cli = cls.node.create_client(
            SetAssistMode, "/steelhead/controls/assisted/set_mode"
        )
        assert cls.set_mode_cli.wait_for_service(timeout_sec=10.0)
        cls._pump(duration=0.4)

    @classmethod
    def tearDownClass(cls):
        """Destroy test node and shut down rclpy."""
        cls.node.destroy_node()
        rclpy.shutdown()

    @classmethod
    def _on_setpoint(cls, msg):
        cls.latest_setpoint = msg
        cls.setpoint_count += 1

    @classmethod
    def _on_state(cls, msg):
        cls.latest_state = msg

    @classmethod
    def _on_wrench(cls, msg):
        cls.latest_wrench = msg

    @classmethod
    def _on_active_mode(cls, msg):
        cls.latest_active_mode = msg.mode

    @classmethod
    def _pump(cls, duration, publish_fn=None, period=0.02):
        """Spin the test node for duration seconds, optionally calling publish_fn."""
        end = time.monotonic() + duration
        while time.monotonic() < end:
            if publish_fn is not None:
                publish_fn()
            rclpy.spin_once(cls.node, timeout_sec=period)

    @classmethod
    def _publish_sensors(
        cls,
        x=0.0,
        y=0.0,
        depth=1.0,
        vx=0.0,
        vy=0.0,
        vz=0.0,
        roll=0.0,
        pitch=0.0,
        yaw=0.0,
        cmd_x=0.0,
        cmd_z=0.0,
        altitude=None,
    ):
        """Publish one cycle of synthetic odometry, depth, cmd_vel, and DVL."""
        now = cls.node.get_clock().now().to_msg()
        qx, qy, qz, qw = _yaw_pitch_roll_to_quat(roll, pitch, yaw)

        odom = Odometry()
        odom.header.stamp = now
        odom.header.frame_id = "odom"
        odom.pose.pose.position.x = float(x)
        odom.pose.pose.position.y = float(y)
        odom.pose.pose.position.z = float(-depth)
        odom.pose.pose.orientation.x = qx
        odom.pose.pose.orientation.y = qy
        odom.pose.pose.orientation.z = qz
        odom.pose.pose.orientation.w = qw
        odom.twist.twist.linear.x = float(vx)
        odom.twist.twist.linear.y = float(vy)
        odom.twist.twist.linear.z = float(vz)
        cls.odom_pub.publish(odom)

        depth_msg = PoseWithCovarianceStamped()
        depth_msg.header.stamp = now
        depth_msg.header.frame_id = "odom"
        depth_msg.pose.pose.position.z = float(-depth)
        depth_msg.pose.pose.orientation.w = 1.0
        cls.depth_pub.publish(depth_msg)

        cmd = Twist()
        cmd.linear.x = float(cmd_x)
        cmd.linear.z = float(cmd_z)
        cls.cmd_pub.publish(cmd)

        if altitude is not None:
            dvl = Dvl(beam_unit_vec=[Vector3() for _ in range(4)])
            dvl.header.stamp = now
            dvl.header.frame_id = "dvl_link"
            dvl.beam_ranges_valid = True
            dvl.num_good_beams = 4
            dvl.altitude = float(altitude)
            cls.dvl_pub.publish(dvl)

    @classmethod
    def _set_control_mode(cls, mode):
        """Switch control_mux mode and wait until active_mode reflects it."""
        msg = ControlMode()
        msg.mode = int(mode)
        end = time.monotonic() + 2.0
        while time.monotonic() < end:
            cls.mode_pub.publish(msg)
            rclpy.spin_once(cls.node, timeout_sec=0.02)
            if cls.latest_active_mode == int(mode):
                return
        raise AssertionError(f"Timed out waiting for active_mode={mode}")

    @classmethod
    def _call_set_assist(cls, req):
        """Call SetAssistMode synchronously while spinning the test node."""
        future = cls.set_mode_cli.call_async(req)
        rclpy.spin_until_future_complete(cls.node, future, timeout_sec=5.0)
        assert future.done() and future.result() is not None
        return future.result()

    def _reset_to_assisted_defaults(self):
        """Ensure ASSISTED mode with depth lock, heading lock, and pos hold."""
        self._set_control_mode(ControlMode.ASSISTED)
        req = SetAssistMode.Request()
        req.vertical_mode = SetAssistMode.Request.VERTICAL_DEPTH_LOCK
        req.set_heading_lock = True
        req.heading_lock = True
        req.set_position_hold = True
        req.position_hold = True
        req.set_velocity_assist = True
        req.velocity_assist = True
        self._call_set_assist(req)

    def test_01_depth_clamp_and_nudge_preserves_integrators(self):
        """Depth limit zeros velocity feedforward and nudges do not reset PIDs."""
        self._reset_to_assisted_defaults()
        self._pump(0.15, lambda: self._publish_sensors(depth=5.0, cmd_z=-0.5))

        req = SetAssistMode.Request()
        req.set_target_depth = True
        req.target_depth = 5.0
        res = self._call_set_assist(req)
        assert res.success

        self._pump(0.2, lambda: self._publish_sensors(depth=5.0, cmd_z=-0.5))
        sp = self.latest_setpoint
        assert sp is not None
        assert sp.pose_error.position.z == pytest.approx(0.0, abs=1e-4)
        assert sp.velocity_target.linear.z == pytest.approx(0.0, abs=1e-4)

        saw_reset = False

        def watch_reset():
            nonlocal saw_reset
            if self.latest_setpoint is not None and self.latest_setpoint.reset_integrators:
                saw_reset = True

        nudge = SetAssistMode.Request()
        nudge.set_target_depth = True
        nudge.target_depth = 1.5
        nudge_res = self._call_set_assist(nudge)
        assert nudge_res.success
        end = time.monotonic() + 0.2
        while time.monotonic() < end:
            self._publish_sensors(depth=1.5, cmd_z=0.0)
            rclpy.spin_once(self.node, timeout_sec=0.02)
            watch_reset()
        assert not saw_reset

    def test_02_altitude_clamp_and_dvl_dropout_fallback(self):
        """Altitude limit zeros velocity ff and DVL loss falls back to depth lock."""
        self._reset_to_assisted_defaults()
        self._pump(
            0.2, lambda: self._publish_sensors(depth=2.0, altitude=0.25, cmd_z=0.0)
        )

        req = SetAssistMode.Request()
        req.vertical_mode = SetAssistMode.Request.VERTICAL_ALTITUDE_LOCK
        req.set_target_altitude = True
        req.target_altitude = 0.25
        res = self._call_set_assist(req)
        assert res.success

        self._pump(
            0.2, lambda: self._publish_sensors(depth=2.0, altitude=0.25, cmd_z=-0.5)
        )
        sp = self.latest_setpoint
        assert sp is not None
        assert sp.pose_error.position.z == pytest.approx(0.0, abs=1e-4)
        assert sp.velocity_target.linear.z == pytest.approx(0.0, abs=1e-4)

        # Stop publishing DVL altitude reports beyond dvl_timeout_sec (0.3s).
        self._pump(0.55, lambda: self._publish_sensors(depth=2.0, altitude=None))
        assert self.latest_state is not None
        assert self.latest_state.vertical_mode == AssistState.VERTICAL_DEPTH_LOCK

    def test_03_position_hold_brakes_before_latching(self):
        """XY hold brakes in MODE_VELOCITY until settled, then latches MODE_CASCADED."""
        self._reset_to_assisted_defaults()

        # Drive forward actively.
        self._pump(
            0.15, lambda: self._publish_sensors(x=1.0, y=0.5, vx=0.4, cmd_x=0.5)
        )
        assert self.latest_setpoint.x_mode == ControlSetpoint.MODE_VELOCITY

        # Release stick while still moving above settle threshold (0.05 m/s).
        self._pump(
            0.15, lambda: self._publish_sensors(x=1.5, y=0.5, vx=0.4, cmd_x=0.0)
        )
        assert self.latest_setpoint.x_mode == ControlSetpoint.MODE_VELOCITY
        assert self.latest_setpoint.y_mode == ControlSetpoint.MODE_VELOCITY
        assert self.latest_setpoint.velocity_target.linear.x == pytest.approx(
            0.0, abs=1e-4
        )
        assert self.latest_setpoint.velocity_target.linear.y == pytest.approx(
            0.0, abs=1e-4
        )

        # Slow below settle speed -> latch current XY (x=2.0, y=0.5) in MODE_CASCADED.
        self._pump(
            0.15, lambda: self._publish_sensors(x=2.0, y=0.5, vx=0.02, cmd_x=0.0)
        )
        assert self.latest_setpoint.x_mode == ControlSetpoint.MODE_CASCADED
        assert self.latest_setpoint.y_mode == ControlSetpoint.MODE_CASCADED
        assert self.latest_setpoint.pose_error.position.x == pytest.approx(
            0.0, abs=1e-4
        )

        # Drift forward past latched point -> negative body X error pulls back.
        self._pump(
            0.1, lambda: self._publish_sensors(x=2.4, y=0.5, vx=0.0, cmd_x=0.0)
        )
        assert self.latest_setpoint.pose_error.position.x == pytest.approx(
            -0.4, abs=1e-3
        )

    def test_04_yaw_180_roll_leveling_sign(self):
        """Positive roll at yaw=pi produces negative stabilizing torque.x."""
        self._reset_to_assisted_defaults()
        self._pump(0.15, lambda: self._publish_sensors(roll=0.2, yaw=math.pi))
        assert self.latest_wrench is not None
        assert self.latest_wrench.torque.x < -0.5

    def test_05_manual_suppresses_setpoints_and_watchdog_estop(self):
        """MANUAL stops assisted setpoints; timeout and ESTOP zero output wrench."""
        self._set_control_mode(ControlMode.MANUAL)
        self._pump(0.15, lambda: self._publish_sensors(depth=1.0, cmd_x=0.5))

        count_before = self.setpoint_count
        manual = Wrench()
        manual.force.x = 7.5
        self._pump(
            0.15,
            lambda: (
                self._publish_sensors(depth=1.0, cmd_x=0.5),
                self.manual_pub.publish(manual),
            ),
        )
        assert self.setpoint_count == count_before
        assert self.latest_wrench.force.x == pytest.approx(7.5, abs=1e-3)

        # Stop manual commands beyond command_timeout_sec (0.25s).
        self._pump(0.45)
        assert self.latest_wrench.force.x == pytest.approx(0.0, abs=1e-4)

        # ESTOP blocks manual wrenches and keeps output zeroed.
        self._set_control_mode(ControlMode.ESTOP)
        self._pump(0.15, lambda: self.manual_pub.publish(manual))
        assert self.latest_wrench.force.x == pytest.approx(0.0, abs=1e-4)

    def test_06_auto_accepts_pose_or_setpoint(self):
        """AUTO follows input_pose or auto/setpoint, whichever is published."""
        self._set_control_mode(ControlMode.AUTO)
        pose = Pose()
        pose.position.x = 0.5
        self._pump(0.3, lambda: self.pose_pub.publish(pose))
        # force_x_p of piranha is 15.0
        assert self.latest_wrench.force.x == pytest.approx(7.5, abs=0.1)

        setpoint = ControlSetpoint()
        setpoint.x_mode = ControlSetpoint.MODE_VELOCITY
        setpoint.velocity_target.linear.x = -0.5
        setpoint.velocity_measured_valid = True
        self._pump(0.3, lambda: self.auto_setpoint_pub.publish(setpoint))
        # vel_x_p of piranha is 20.0, and the integral adds a little
        assert self.latest_wrench.force.x == pytest.approx(-10.0, abs=1.0)

    def test_07_auto_setpoint_is_ignored_outside_auto(self):
        """A leftover auto/setpoint does not move the robot in ASSISTED."""
        self._reset_to_assisted_defaults()
        setpoint = ControlSetpoint()
        setpoint.x_mode = ControlSetpoint.MODE_VELOCITY
        setpoint.velocity_target.linear.x = 0.5
        setpoint.velocity_measured_valid = True
        self._pump(
            0.3,
            lambda: (
                self._publish_sensors(),
                self.auto_setpoint_pub.publish(setpoint),
            ),
        )
        assert self.latest_wrench.force.x == pytest.approx(0.0, abs=0.1)


@launch_testing.post_shutdown_test()
class TestAssistedNavExit(unittest.TestCase):
    """Ensure all launched nodes exited cleanly."""

    def test_exit_code(self, proc_info):
        """Assert zero/signal exit codes for launched processes."""
        launch_testing.asserts.assertExitCodes(proc_info)
