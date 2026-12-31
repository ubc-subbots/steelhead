"""
Drive the robot with the keyboard while the Gazebo window is selected.

Hold a key to move. When you let go, the robot stops and holds its position. The keys
are the same ones as in keyboard_teleop, see steelhead_teleop/key_bindings.py.
"""

import time

from geometry_msgs.msg import Twist
from rclpy.node import Node
from rclpy.qos import DurabilityPolicy, QoSProfile
from steelhead_teleop.key_bindings import WRENCH_BINDINGS

from steelhead_interfaces.msg import ControlMode
from steelhead_uwr.run import run_node

SPEED = 0.3  # m/s
TURN_SPEED = 0.5  # rad/s
MESSAGES_PER_SECOND = 20.0

# Holding a key can look like lots of quick presses and releases, so a key only counts
# as let go once it has been up for this many seconds
SECONDS_UNTIL_LET_GO = 0.05


# Turns the keys you hold into a speed for the assisted controller.
class KeyboardDrive(Node):
    def __init__(self):
        super().__init__("keyboard_drive", namespace="/steelhead/uwr")
        self.held_keys = set()
        self.key_went_up_at = {}
        self.was_moving = False
        self.checked_mode = False

        self.speed_pub = self.create_publisher(Twist, "/steelhead/teleop/cmd_vel", 10)
        self.mode_pub = self.create_publisher(
            ControlMode, "/steelhead/controls/mode", 10
        )
        # Gives us the current mode right away, even if it was sent before we started
        keep_last = QoSProfile(depth=1, durability=DurabilityPolicy.TRANSIENT_LOCAL)
        self.create_subscription(
            ControlMode, "/steelhead/controls/active_mode", self._on_mode, keep_last
        )
        self.create_timer(1.0 / MESSAGES_PER_SECOND, self._send_speed)
        self._start_listening()

        self.get_logger().info(
            "Click the Gazebo window, then hold w/s (forward/back), a/d (left/right), "
            "q/z (up/down) or the left/right arrows (turn)"
        )

    # Call _on_press and _on_release from now on.
    def _start_listening(self):
        # pynput can't even be imported without a screen, so don't do that at the top
        from pynput import keyboard

        self.listener = keyboard.Listener(
            on_press=self._on_press, on_release=self._on_release
        )
        self.listener.daemon = True
        self.listener.start()

    def _on_press(self, key):
        key_name = self._get_key_name(key)
        if key_name in WRENCH_BINDINGS:
            self.held_keys.add(key_name)
            self.key_went_up_at.pop(key_name, None)

    def _on_release(self, key):
        key_name = self._get_key_name(key)
        if key_name in self.held_keys:
            self.key_went_up_at[key_name] = time.monotonic()

    # Get the name used in key_bindings.py, like "w" or "left".
    def _get_key_name(self, key):
        letter = getattr(key, "char", None)
        if letter:
            return letter.lower()  # so it still works with Caps Lock on
        return getattr(key, "name", None)

    # Leave manual mode once at the start, the robot can't hold still in it.
    def _on_mode(self, message):
        if not self.checked_mode and message.mode == ControlMode.MANUAL:
            self.mode_pub.publish(ControlMode(mode=ControlMode.ASSISTED))
        self.checked_mode = True

    # Send the speed while a key is held, and one zero when we let go.
    def _send_speed(self):
        self._forget_released_keys()
        is_moving = bool(self.held_keys)
        if is_moving or self.was_moving:
            self.speed_pub.publish(self._get_speed())
        self.was_moving = is_moving

    # Drop the keys that have been up for long enough.
    def _forget_released_keys(self):
        now = time.monotonic()
        for key_name, went_up_at in list(self.key_went_up_at.items()):
            if now - went_up_at > SECONDS_UNTIL_LET_GO:
                self.held_keys.discard(key_name)
                self.key_went_up_at.pop(key_name, None)

    # Add up all the keys we're holding, so you can turn while driving.
    def _get_speed(self):
        speed = Twist()
        for key_name in list(self.held_keys):
            kind, axis, direction = WRENCH_BINDINGS[key_name]
            if (kind, axis) == ("force", "x"):
                speed.linear.x += direction * SPEED
            elif (kind, axis) == ("force", "y"):
                speed.linear.y += direction * SPEED
            elif (kind, axis) == ("force", "z"):
                speed.linear.z += direction * SPEED
            elif (kind, axis) == ("torque", "z"):
                speed.angular.z += direction * TURN_SPEED
            # The robot keeps itself level, so the roll and pitch keys do nothing
        return speed


# Run the node.
def main(args=None):
    run_node(KeyboardDrive, args)


if __name__ == "__main__":
    main()
