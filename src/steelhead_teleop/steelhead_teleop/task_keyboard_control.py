"""Keyboard interface for triggering and preempting reactive AUV tasks."""

import threading

import rclpy
from rclpy.executors import SingleThreadedExecutor
from rclpy.node import Node
from rclpy.qos import DurabilityPolicy, QoSProfile, ReliabilityPolicy
from sshkeyboard import listen_keyboard
from std_msgs.msg import String

from steelhead_interfaces.msg import ControlMode

TASK_BINDINGS = {
    "1": "dive_3m_forward_2m",
    "2": "sway_right_3_2m",
    "3": "forward_4m_sway_right_3m",
    "4": "return_to_origin_and_surface",
}

MODE_NAMES = {
    ControlMode.MANUAL: "MANUAL",
    ControlMode.ASSISTED: "ASSISTED",
    ControlMode.AUTO: "AUTO",
    ControlMode.ESTOP: "ESTOP",
}


class TaskKeyboardControl(Node):
    """Publishes reactive task trigger and abort commands from keyboard input."""

    def __init__(self):
        """Initializes ROS publishers, status subscriptions, and cached state."""
        super().__init__("task_keyboard_control")

        self.task_pub = self.create_publisher(String, "/steelhead/mission/task", 10)
        self.mode_pub = self.create_publisher(
            ControlMode, "/steelhead/controls/mode", 10
        )

        mode_qos = QoSProfile(
            depth=1,
            reliability=ReliabilityPolicy.RELIABLE,
            durability=DurabilityPolicy.TRANSIENT_LOCAL,
        )
        self.active_mode_sub = self.create_subscription(
            ControlMode,
            "/steelhead/controls/active_mode",
            self._active_mode_callback,
            mode_qos,
        )
        self.mission_state_sub = self.create_subscription(
            String,
            "/steelhead/mission/state",
            self._mission_state_callback,
            10,
        )

        self.last_mode = None
        self.last_mission_state = None

    def handle_key(self, key):
        """
        Processes a single keypress and publishes the corresponding task or abort.

        :param key: Key string emitted by sshkeyboard (e.g., "1", "space", "x").
        """
        key_lower = key.lower()

        if key_lower in TASK_BINDINGS:
            task_id = TASK_BINDINGS[key_lower]
            self.task_pub.publish(String(data=task_id))
            self.get_logger().info(f"Triggered task [{key_lower}]: {task_id}")
            return

        if key_lower in ("space", "0"):
            self.task_pub.publish(String(data="abort"))
            self._publish_mode(ControlMode.ASSISTED)
            self.get_logger().info("Aborted task -> requesting ASSISTED mode.")
            return

        if key_lower == "x":
            self.task_pub.publish(String(data="abort"))
            self._publish_mode(ControlMode.ESTOP)
            self.get_logger().warning("Aborted task -> requesting ESTOP mode.")
            return

    def _active_mode_callback(self, msg):
        """Prints active control mode transitions from control_mux."""
        if msg.mode != self.last_mode:
            self.last_mode = msg.mode
            mode_name = MODE_NAMES.get(msg.mode, f"UNKNOWN({msg.mode})")
            self.get_logger().info(f"[mode] Active mode: {mode_name}")

    def _mission_state_callback(self, msg):
        """Prints deduplicated mission runner status updates."""
        if msg.data != self.last_mission_state:
            self.last_mission_state = msg.data
            self.get_logger().info(f"[mission] {msg.data}")

    def _publish_mode(self, mode):
        """Publishes a ControlMode switch request to control_mux."""
        msg = ControlMode()
        msg.mode = int(mode)
        self.mode_pub.publish(msg)


def _print_controls():
    """Prints the interactive keyboard task legend to stdout."""
    print(
        "\nReactive Task Keyboard Control\n"
        "------------------------------\n"
        "  1         : dive_3m_forward_2m\n"
        "  2         : sway_right_3_2m\n"
        "  3         : forward_4m_sway_right_3m\n"
        "  4         : return_to_origin_and_surface\n"
        "  space / 0 : abort active task -> ASSISTED\n"
        "  x         : abort active task -> ESTOP\n"
        "  Ctrl+C    : quit\n",
        flush=True,
    )


def main(args=None):
    """Entry point for the task_keyboard_control node."""
    rclpy.init(args=args)
    node = TaskKeyboardControl()
    executor = SingleThreadedExecutor()
    executor.add_node(node)
    spin_thread = threading.Thread(target=executor.spin, daemon=True)
    spin_thread.start()

    _print_controls()

    try:
        listen_keyboard(on_press=node.handle_key)
    except KeyboardInterrupt:
        pass
    finally:
        executor.shutdown()
        spin_thread.join(timeout=1.0)
        node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()


if __name__ == "__main__":
    main()
