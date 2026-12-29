"""Keyboard interface for triggering reactive tasks and backup AUV driving."""

import threading

import rclpy
from geometry_msgs.msg import Twist, Wrench
from rclpy.exceptions import InvalidHandle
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

DRIVE_BINDINGS = {
    "w": ("x", 1.0),
    "s": ("x", -1.0),
    "a": ("y", 1.0),
    "d": ("y", -1.0),
    "up": ("z", 1.0),
    "down": ("z", -1.0),
    "left": ("yaw", 1.0),
    "right": ("yaw", -1.0),
}

MODE_NAMES = {
    ControlMode.MANUAL: "MANUAL",
    ControlMode.ASSISTED: "ASSISTED",
    ControlMode.AUTO: "AUTO",
    ControlMode.ESTOP: "ESTOP",
}


class TaskKeyboardControl(Node):
    """Publishes reactive task commands and backup keyboard drive commands."""

    def __init__(self):
        """Initializes parameters, ROS interfaces, status tracking, and drive timer."""
        super().__init__("task_keyboard_control")

        self.vel_x = float(self.declare_parameter("vel_x", 0.7).value)
        self.vel_y = float(self.declare_parameter("vel_y", 0.6).value)
        self.vel_z = float(self.declare_parameter("vel_z", 0.4).value)
        self.yaw_rate = float(self.declare_parameter("yaw_rate", 0.8).value)
        self.force_mags = list(
            self.declare_parameter("force_mags", [15.0, 15.0, 15.0]).value
        )
        self.torque_z = float(self.declare_parameter("torque_z", 15.0).value)
        publish_rate_hz = float(self.declare_parameter("publish_rate_hz", 20.0).value)

        self.task_pub = self.create_publisher(String, "/steelhead/mission/task", 10)
        self.mode_pub = self.create_publisher(
            ControlMode, "/steelhead/controls/mode", 10
        )
        self.cmd_vel_pub = self.create_publisher(Twist, "/steelhead/teleop/cmd_vel", 10)
        self.manual_force_pub = self.create_publisher(
            Wrench, "/steelhead/controls/manual/input_forces", 10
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
        self._drive_lock = threading.Lock()
        self._active_drive_keys = set()

        rate = publish_rate_hz if publish_rate_hz > 0.0 else 20.0
        self._drive_timer = self.create_timer(1.0 / rate, self._drive_timer_callback)

    def handle_key(self, key):
        """
        Processes a keypress for drive control, reactive task trigger, or abort.

        :param key: Key string emitted by sshkeyboard (e.g., "w", "up", "1", "space").
        """
        key_lower = key.lower()

        if key_lower in DRIVE_BINDINGS:
            with self._drive_lock:
                self._active_drive_keys.add(key_lower)
                active_keys = set(self._active_drive_keys)

            if self.last_mode == ControlMode.AUTO:
                self.get_logger().info(
                    f"Keyboard drive [{key_lower}] in AUTO; preempting to ASSISTED."
                )
                self.task_pub.publish(String(data="abort"))
                self._publish_mode(ControlMode.ASSISTED)

            self._publish_drive_command(active_keys)
            return

        if key_lower in TASK_BINDINGS:
            self._clear_drive_keys()
            task_id = TASK_BINDINGS[key_lower]
            self.task_pub.publish(String(data=task_id))
            self.get_logger().info(f"Triggered task [{key_lower}]: {task_id}")
            return

        if key_lower in ("space", "0"):
            self._clear_drive_keys()
            self.task_pub.publish(String(data="abort"))
            self._publish_mode(ControlMode.ASSISTED)
            self.get_logger().info("Aborted task -> requesting ASSISTED mode.")
            return

        if key_lower == "x":
            self._clear_drive_keys()
            self.task_pub.publish(String(data="abort"))
            self._publish_mode(ControlMode.ESTOP)
            self.get_logger().warning("Aborted task -> requesting ESTOP mode.")
            return

    def handle_key_release(self, key):
        """
        Processes a key release and stops publishing once all drive keys are released.

        :param key: Key string emitted by sshkeyboard.
        """
        key_lower = key.lower()
        if key_lower not in DRIVE_BINDINGS:
            return

        with self._drive_lock:
            if key_lower not in self._active_drive_keys:
                return
            self._active_drive_keys.discard(key_lower)
            active_keys = set(self._active_drive_keys)

        if active_keys:
            self._publish_drive_command(active_keys)
        else:
            self._publish_zero_drive()

    def destroy_node(self):
        """Clears held drive keys and sends zero commands before node teardown."""
        if rclpy.ok():
            try:
                self._clear_drive_keys()
            except InvalidHandle as exc:
                self.get_logger().debug(f"Could not zero drive on shutdown: {exc}")
        super().destroy_node()

    def _drive_timer_callback(self):
        """Republishes active drive commands only while at least one key is held."""
        with self._drive_lock:
            if not self._active_drive_keys:
                return
            active_keys = set(self._active_drive_keys)
        self._publish_drive_command(active_keys)

    def _clear_drive_keys(self):
        """Releases all held drive keys and publishes a single zero command."""
        with self._drive_lock:
            had_keys = bool(self._active_drive_keys)
            self._active_drive_keys.clear()
        if had_keys:
            self._publish_zero_drive()

    def _publish_drive_command(self, active_keys):
        """Combines held drive keys into a Twist (ASSISTED) or Wrench (MANUAL)."""
        if self.last_mode == ControlMode.ESTOP:
            return

        axes = {"x": 0.0, "y": 0.0, "z": 0.0, "yaw": 0.0}
        for key in active_keys:
            axis, sign = DRIVE_BINDINGS[key]
            axes[axis] += sign

        for axis, value in axes.items():
            axes[axis] = max(-1.0, min(1.0, value))

        if self.last_mode == ControlMode.MANUAL:
            wrench = Wrench()
            wrench.force.x = axes["x"] * self.force_mags[0]
            wrench.force.y = axes["y"] * self.force_mags[1]
            wrench.force.z = axes["z"] * self.force_mags[2]
            wrench.torque.z = axes["yaw"] * self.torque_z
            self.manual_force_pub.publish(wrench)
            return

        twist = Twist()
        twist.linear.x = axes["x"] * self.vel_x
        twist.linear.y = axes["y"] * self.vel_y
        twist.linear.z = axes["z"] * self.vel_z
        twist.angular.z = axes["yaw"] * self.yaw_rate
        self.cmd_vel_pub.publish(twist)

    def _publish_zero_drive(self):
        """Publishes a single zero Twist (and zero Wrench when in MANUAL)."""
        self.cmd_vel_pub.publish(Twist())
        if self.last_mode == ControlMode.MANUAL:
            self.manual_force_pub.publish(Wrench())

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
    """Prints the interactive keyboard task and drive legend to stdout."""
    print(
        "\nReactive Task & Backup Keyboard Control\n"
        "---------------------------------------\n"
        "  w / s     : forward / backward (X)\n"
        "  a / d     : sway left / right (Y)\n"
        "  up / down : heave up / down (Z)\n"
        "  left/right: yaw left / right\n"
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
        listen_keyboard(on_press=node.handle_key, on_release=node.handle_key_release)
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
