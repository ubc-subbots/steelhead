"""Unit tests for pure Joy input mapping helpers in controller_bindings."""

import pytest
from sensor_msgs.msg import Joy
from steelhead_teleop.controller_bindings import (
    DEFAULT_AXIS_MAP,
    DEFAULT_BUTTON_MAP,
    JoyInputMapper,
    apply_deadzone,
)


def _make_joy(axes=None, buttons=None):
    """Build a sensor_msgs/msg/Joy message with default 6 axes and 13 buttons."""
    msg = Joy()
    msg.axes = [0.0] * 6 if axes is None else list(axes)
    msg.buttons = [0] * 13 if buttons is None else list(buttons)
    return msg


def test_apply_deadzone_bounds_and_rescaling():
    """Verify deadzone zeroes inner values and linearly rescales outer range."""
    assert apply_deadzone(0.0, 0.12) == 0.0
    assert apply_deadzone(0.11, 0.12) == 0.0
    assert apply_deadzone(-0.12, 0.12) == 0.0
    assert apply_deadzone(0.56, 0.12) == pytest.approx(0.5)
    assert apply_deadzone(-0.56, 0.12) == pytest.approx(-0.5)
    assert apply_deadzone(1.0, 0.12) == pytest.approx(1.0)
    assert apply_deadzone(-1.0, 0.12) == pytest.approx(-1.0)
    assert apply_deadzone(0.8, 1.0) == 0.0
    assert apply_deadzone(0.8, 1.5) == 0.0


def test_button_rising_edges_and_short_array():
    """Verify initial seeding, rising-edge dispatch, hold suppression, short lists."""
    mapper = JoyInputMapper(deadzone=0.12)

    # First message seeds prior state without firing held buttons.
    held = [0] * 13
    held[0] = 1
    assert mapper.update(_make_joy(buttons=held)) == []

    # Holding button 0 does not re-fire; pressing button 10 fires once.
    held[10] = 1
    assert mapper.update(_make_joy(buttons=held)) == [DEFAULT_BUTTON_MAP[10]]
    assert mapper.update(_make_joy(buttons=held)) == []

    # Short button list must not raise IndexError.
    assert mapper.update(_make_joy(buttons=[0, 1])) == [DEFAULT_BUTTON_MAP[1]]


def test_build_cmd_vel_zero_to_one_triggers():
    """Verify REP-103 signs for cmd_vel with game_controller_node trigger scaling."""
    mapper = JoyInputMapper(deadzone=0.1, trigger_mode="zero_to_one")
    axes = [0.0] * 6
    axes[DEFAULT_AXIS_MAP["lx"]] = 0.55  # left (+Y) -> +0.5 after deadzone
    axes[DEFAULT_AXIS_MAP["ly"]] = 1.0  # forward (+X) -> +1.0
    axes[DEFAULT_AXIS_MAP["rx"]] = -1.0  # right (CW yaw) -> -1.0
    axes[DEFAULT_AXIS_MAP["lt"]] = -0.25  # descend (game_controller_node emits <= 0)
    axes[DEFAULT_AXIS_MAP["rt"]] = -0.75  # ascend
    mapper.update(_make_joy(axes=axes))

    cmd = mapper.build_cmd_vel(1.0, 0.8, 0.5, 1.2)
    assert cmd.linear.x == pytest.approx(1.0)
    assert cmd.linear.y == pytest.approx(0.4)
    assert cmd.linear.z == pytest.approx((0.75 - 0.25) * 0.5)
    assert cmd.angular.z == pytest.approx(-1.2)


def test_build_manual_wrench_one_to_neg_one_triggers():
    """Verify manual wrench mapping with raw joy_node trigger scaling."""
    mapper = JoyInputMapper(deadzone=0.0, trigger_mode="one_to_neg_one")
    axes = [0.0] * 6
    axes[DEFAULT_AXIS_MAP["lx"]] = -0.5  # right (-Y)
    axes[DEFAULT_AXIS_MAP["ly"]] = 0.5  # forward (+X)
    axes[DEFAULT_AXIS_MAP["rx"]] = 0.25  # CCW (+yaw)
    axes[DEFAULT_AXIS_MAP["ry"]] = -0.4  # pitch
    axes[DEFAULT_AXIS_MAP["lt"]] = 1.0  # released -> 0.0
    axes[DEFAULT_AXIS_MAP["rt"]] = -1.0  # fully pressed -> 1.0
    mapper.update(_make_joy(axes=axes))

    wrench = mapper.build_manual_wrench([10.0, 20.0, 30.0], [5.0, 15.0, 25.0])
    assert wrench.force.x == pytest.approx(5.0)
    assert wrench.force.y == pytest.approx(-10.0)
    assert wrench.force.z == pytest.approx(30.0)
    assert wrench.torque.y == pytest.approx(-6.0)
    assert wrench.torque.z == pytest.approx(6.25)
