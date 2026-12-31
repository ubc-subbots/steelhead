"""Check that the autonomy node never overrules the pilot."""

import pytest
import rclpy
from geometry_msgs.msg import TwistWithCovarianceStamped
from nav_msgs.msg import Odometry
from rclpy.duration import Duration
from std_srvs.srv import Trigger
from steelhead_uwr.autonomy import DEPTH_SENSOR, DVL, ODOMETRY, Autonomy
from steelhead_uwr.pool_depth import Dvl

from steelhead_interfaces.msg import ControlMode, PressureSensor
from steelhead_uwr import autonomy

MANUAL, ASSISTED = ControlMode.MANUAL, ControlMode.ASSISTED
AUTO, ESTOP = ControlMode.AUTO, ControlMode.ESTOP


# An autonomy node in ASSISTED with working sensors, whose requests are listed.
@pytest.fixture
def node(monkeypatch):
    rclpy.init(domain_id=87)
    node = Autonomy()
    node.requests = []
    monkeypatch.setattr(
        node.mode_pub, "publish", lambda message: node.requests.append(message.mode)
    )
    monkeypatch.setattr(node, "_find_start_problem", lambda name: None)
    monkeypatch.setattr(node, "_find_sensor_problem", lambda: None)
    report(node, ASSISTED)
    yield node
    node.destroy_node()
    rclpy.shutdown()


# An autonomy node on a robot with a DVL, 1 m down in a pool of 4.5 m.
@pytest.fixture
def node_with_dvl(monkeypatch):
    rclpy.init(args=["--ros-args", "-p", "has_dvl:=true"], domain_id=88)
    node = Autonomy()
    monkeypatch.setattr(node.setpoint_pub, "get_subscription_count", lambda: 1)
    report(node, ASSISTED)
    odometry = Odometry()
    odometry.pose.pose.orientation.w = 1.0
    node._on_sensor(ODOMETRY, odometry)
    node._on_sensor(DEPTH_SENSOR, PressureSensor(depth=1.0))
    node._on_sensor(DVL, TwistWithCovarianceStamped())
    for _ in range(5):
        node._on_dvl_report(
            Dvl(altitude=3.45, num_good_beams=4, beam_ranges_valid=True)
        )
    yield node
    node.destroy_node()
    rclpy.shutdown()


# Send mode feedback of the control mux.
def report(node, mode):
    node._on_mode(ControlMode(mode=mode))


# Call the start service.
def start(node):
    assert node._on_start("drive_test", Trigger.Response()).success


def test_run_starts_in_auto_and_stop_returns_to_assisted(node):
    start(node)
    report(node, AUTO)
    assert node.route
    node._on_stop(None, Trigger.Response())
    report(node, ASSISTED)
    assert node.route is None
    assert node.requests == [AUTO, ASSISTED]


@pytest.mark.parametrize("mode", [MANUAL, ASSISTED, ESTOP])
def test_pilot_takeover_is_final(node, mode):
    start(node)
    report(node, AUTO)
    report(node, mode)
    assert node.route is None
    assert node.requests == [AUTO]


@pytest.mark.parametrize("mode", [MANUAL, ESTOP])
def test_pilot_wins_while_a_run_starts(node, mode):
    start(node)
    report(node, mode)
    assert node.route is None
    report(node, AUTO)
    assert node.requests == [AUTO, mode]


def test_emergency_stop_wins_while_a_run_ends(node):
    start(node)
    report(node, AUTO)
    node._on_stop(None, Trigger.Response())
    report(node, ESTOP)
    report(node, ASSISTED)
    assert node.requests == [AUTO, ASSISTED, ESTOP]


def test_a_real_dvl_message_arrives(node_with_dvl):
    publisher = node_with_dvl.create_publisher(
        Dvl, "/steelhead/drivers/dvl/velocity_report", 10
    )
    node_with_dvl.pool_depth_meter.readings.clear()
    message = Dvl(altitude=3.0, num_good_beams=4, beam_ranges_valid=True)
    for _ in range(100):
        publisher.publish(message)
        rclpy.spin_once(node_with_dvl, timeout_sec=0.05)
        if node_with_dvl.pool_depth_meter.readings:
            break
    assert node_with_dvl.pool_depth_meter.readings[0] == pytest.approx(4.05)


def test_run_uses_the_measured_pool_depth(node_with_dvl):
    start(node_with_dvl)
    assert node_with_dvl.settings.pool_depth == pytest.approx(4.5)


def test_run_needs_a_pid_controller_that_listens(node_with_dvl, monkeypatch):
    publisher = node_with_dvl.setpoint_pub
    monkeypatch.setattr(publisher, "get_subscription_count", lambda: 0)
    response = node_with_dvl._on_start("drive_test", Trigger.Response())
    assert not response.success
    assert "PID controller" in response.message


def test_run_stops_when_the_dvl_goes_silent(node_with_dvl):
    node = node_with_dvl
    start(node)
    report(node, AUTO)
    node._update()
    assert node.is_driving
    a_while_ago = node.get_clock().now() - Duration(seconds=1.1)
    node.received_at[DVL] = a_while_ago
    node._update()
    assert node.route is None
    assert "no data from the DVL" in node.last_status
    assert not node._on_start("drive_test", Trigger.Response()).success


def test_every_sensor_has_a_timeout(node_with_dvl):
    route_cameras = {autonomy.FRONT_CAMERA, autonomy.BOTTOM_CAMERA}
    sensors = route_cameras | set(node_with_dvl.position_sensors)
    assert sensors == set(autonomy.SENSOR_TIMEOUTS)


def test_later_pilot_modes_are_left_alone(node):
    start(node)
    report(node, AUTO)
    node._on_stop(None, Trigger.Response())
    for mode in (ASSISTED, ESTOP, ASSISTED, MANUAL):
        report(node, mode)
    assert node.requests == [AUTO, ASSISTED]
