"""Check the keyboard program with made-up key presses."""

import time
from types import SimpleNamespace

import pytest
import rclpy
from steelhead_uwr.keyboard_drive import (
    SECONDS_UNTIL_LET_GO,
    SPEED,
    TURN_SPEED,
    KeyboardDrive,
)

from steelhead_interfaces.msg import ControlMode


# A normal key, as pynput reports it.
def letter(char):
    return SimpleNamespace(char=char)


LEFT_ARROW = SimpleNamespace(name="left")


# A keyboard node without a real keyboard, that lists what it sends.
@pytest.fixture
def node(monkeypatch):
    monkeypatch.setattr(KeyboardDrive, "_start_listening", lambda self: None)
    rclpy.init(domain_id=88)
    node = KeyboardDrive()
    node.speeds, node.modes = [], []
    monkeypatch.setattr(node.speed_pub, "publish", node.speeds.append)
    monkeypatch.setattr(node.mode_pub, "publish", lambda m: node.modes.append(m.mode))
    yield node
    node.destroy_node()
    rclpy.shutdown()


def test_robot_stops_when_the_key_is_let_go(node):
    node._on_press(letter("w"))
    node._send_speed()
    assert node.speeds[-1].linear.x == SPEED
    node._on_release(letter("w"))
    time.sleep(2 * SECONDS_UNTIL_LET_GO)
    node._send_speed()
    assert node.speeds[-1].linear.x == 0.0
    # One stop message is enough, after that we stay quiet
    node._send_speed()
    assert len(node.speeds) == 2


def test_holding_a_key_does_not_stutter(node):
    node._on_press(letter("w"))
    for _ in range(20):
        node._on_release(letter("w"))
        node._send_speed()
        node._on_press(letter("w"))
        node._send_speed()
    assert {speed.linear.x for speed in node.speeds} == {SPEED}


def test_two_keys_at_once(node):
    node._on_press(letter("w"))
    node._on_press(LEFT_ARROW)
    node._send_speed()
    assert node.speeds[-1].linear.x == SPEED
    assert node.speeds[-1].angular.z == TURN_SPEED


@pytest.mark.parametrize(
    "char,axis,sign", [("s", "x", -1), ("a", "y", 1), ("D", "y", -1), ("q", "z", 1)]
)
def test_directions(node, char, axis, sign):
    node._on_press(letter(char))
    node._send_speed()
    assert getattr(node.speeds[-1].linear, axis) == sign * SPEED


def test_other_keys_do_nothing(node):
    for key in (letter("x"), letter(None), SimpleNamespace(name="shift")):
        node._on_press(key)
        node._on_release(key)
    node._send_speed()
    assert not node.speeds


@pytest.mark.parametrize("mode", [ControlMode.AUTO, ControlMode.ESTOP])
def test_a_task_or_emergency_stop_is_left_alone(node, mode):
    node._on_mode(ControlMode(mode=mode))
    node._on_mode(ControlMode(mode=ControlMode.MANUAL))
    assert not node.modes


def test_manual_is_left_at_the_start(node):
    node._on_mode(ControlMode(mode=ControlMode.MANUAL))
    assert node.modes == [ControlMode.ASSISTED]
