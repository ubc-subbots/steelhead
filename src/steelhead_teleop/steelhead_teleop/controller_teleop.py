import time

import rclpy
from geometry_msgs.msg import Twist, Wrench
from rclpy.exceptions import InvalidHandle
from rclpy.node import Node
from rclpy.qos import DurabilityPolicy, QoSProfile, ReliabilityPolicy
from sensor_msgs.msg import Joy

from steelhead_interfaces.msg import AssistState, ControlMode
from steelhead_interfaces.srv import SetAssistMode
from steelhead_teleop.controller_bindings import (
    DEFAULT_AXIS_MAP,
    DEFAULT_BUTTON_MAP,
    JoyInputMapper,
)


class ControllerTeleop(Node):
    """
    Gamepad teleop node consuming standardized sensor_msgs/msg/Joy messages.

    Supports both ASSISTED mode (velocity commands and lock toggles via
    assisted_teleop_controller) and raw MANUAL wrench mode (routed through
    control_mux).
    """

    def __init__(self):
        """Initializes parameters, ROS interfaces, Joy mapper, and output timer."""
        super().__init__("controller_teleop")

        joy_topic = str(self.declare_parameter("joy_topic", "/joy").value)
        publish_rate_hz = float(self.declare_parameter("publish_rate_hz", 50.0).value)
        self.joy_timeout_sec = float(
            self.declare_parameter("joy_timeout_sec", 0.5).value
        )
        deadzone = float(self.declare_parameter("deadzone", 0.12).value)
        trigger_mode = str(
            self.declare_parameter("trigger_mode", "zero_to_one").value
        )
        initial_mode_str = str(
            self.declare_parameter("initial_mode", "assisted").value
        )
        manual_wrench_topic = self.declare_parameter(
            "manual_wrench_topic", "/steelhead/controls/manual/input_forces"
        ).value
        self.depth_nudge_step = float(
            self.declare_parameter("depth_nudge_step", 0.1).value
        )
        self.stick_override_auto = bool(
            self.declare_parameter("stick_override_auto", True).value
        )

        self.force_mags = list(
            self.declare_parameter("force_mags", [15.0, 15.0, 15.0]).value
        )
        self.torque_mags = list(
            self.declare_parameter("torque_mags", [15.0, 15.0, 15.0]).value
        )
        self.max_vel_x = float(self.declare_parameter("max_vel_x", 1.0).value)
        self.max_vel_y = float(self.declare_parameter("max_vel_y", 0.8).value)
        self.max_vel_z = float(self.declare_parameter("max_vel_z", 0.5).value)
        self.max_yaw_rate = float(self.declare_parameter("max_yaw_rate", 1.0).value)

        axis_map = {
            name: int(self.declare_parameter(f"axis_{name}", idx).value)
            for name, idx in DEFAULT_AXIS_MAP.items()
        }
        button_map = {
            int(self.declare_parameter(f"button_{action}", idx).value): action
            for idx, action in DEFAULT_BUTTON_MAP.items()
        }

        self.mapper = JoyInputMapper(
            deadzone=deadzone,
            axis_map=axis_map,
            button_map=button_map,
            trigger_mode=trigger_mode,
        )

        self.current_mode = self._parse_mode(initial_mode_str)
        self.assist_state = AssistState()
        self.assist_state.vertical_mode = AssistState.VERTICAL_DEPTH_LOCK
        self.assist_state.heading_lock = True
        self.assist_state.position_hold = True
        self.assist_state.velocity_assist = True

        self.has_joy = False
        self.joy_timed_out = False
        self.last_joy_time = 0.0

        self.cmd_vel_pub = self.create_publisher(Twist, "/steelhead/teleop/cmd_vel", 10)
        self.force_pub = self.create_publisher(Wrench, manual_wrench_topic, 10)
        self.mode_pub = self.create_publisher(
            ControlMode, "/steelhead/controls/mode", 10
        )

        self.joy_sub = self.create_subscription(
            Joy, joy_topic, self._joy_callback, 10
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
        self.assist_state_sub = self.create_subscription(
            AssistState,
            "/steelhead/controls/assisted/state",
            self._assist_state_callback,
            10,
        )

        self.assist_cli = self.create_client(
            SetAssistMode, "/steelhead/controls/assisted/set_mode"
        )

        rate = publish_rate_hz if publish_rate_hz > 0.0 else 50.0
        self.loop_timer = self.create_timer(1.0 / rate, self._timer_callback)

        self.get_logger().info(
            f"Controller teleop started (joy_topic={joy_topic}, "
            f"mode={self._mode_name(self.current_mode)}, rate={rate:.1f}Hz, "
            f"trigger_mode={trigger_mode})."
        )

    def handle_action(self, action):
        """
        Executes a discrete controller button or D-pad action.

        :param action: Action name string from JoyInputMapper.
        """
        if action == "toggle_control_mode":
            next_mode = (
                ControlMode.MANUAL
                if self.current_mode == ControlMode.ASSISTED
                else ControlMode.ASSISTED
            )
            self._publish_mode(next_mode)
            return

        if action == "estop":
            self._publish_mode(ControlMode.ESTOP)
            self._publish_zero_outputs()
            return

        if action == "assisted_hover_takeover":
            req = SetAssistMode.Request()
            req.vertical_mode = SetAssistMode.Request.VERTICAL_DEPTH_LOCK
            req.set_heading_lock = True
            req.heading_lock = True
            req.set_position_hold = True
            req.position_hold = True
            req.set_velocity_assist = True
            req.velocity_assist = True
            req.latch_current_depth = True
            req.latch_current_heading = True
            req.latch_current_position = True
            self._call_assist_service(
                req, action, on_success=self._complete_hover_takeover
            )
            return

        if action == "toggle_depth_lock":
            req = SetAssistMode.Request()
            if self.assist_state.vertical_mode == AssistState.VERTICAL_DEPTH_LOCK:
                req.vertical_mode = SetAssistMode.Request.VERTICAL_MANUAL
            else:
                req.vertical_mode = SetAssistMode.Request.VERTICAL_DEPTH_LOCK
                req.latch_current_depth = True
            self._call_assist_service(req, action)
            return

        if action == "toggle_altitude_lock":
            req = SetAssistMode.Request()
            if self.assist_state.vertical_mode == AssistState.VERTICAL_ALTITUDE_LOCK:
                req.vertical_mode = SetAssistMode.Request.VERTICAL_DEPTH_LOCK
                req.latch_current_depth = True
            else:
                req.vertical_mode = SetAssistMode.Request.VERTICAL_ALTITUDE_LOCK
                req.latch_current_altitude = True
            self._call_assist_service(req, action)
            return

        if action == "toggle_heading_lock":
            req = SetAssistMode.Request()
            req.set_heading_lock = True
            req.heading_lock = not self.assist_state.heading_lock
            if req.heading_lock:
                req.latch_current_heading = True
            self._call_assist_service(req, action)
            return

        if action == "toggle_position_hold":
            req = SetAssistMode.Request()
            req.set_position_hold = True
            req.position_hold = not self.assist_state.position_hold
            if req.position_hold:
                req.latch_current_position = True
            self._call_assist_service(req, action)
            return

        if action == "toggle_velocity_assist":
            req = SetAssistMode.Request()
            req.set_velocity_assist = True
            req.velocity_assist = not self.assist_state.velocity_assist
            self._call_assist_service(req, action)
            return

        if action in ("nudge_up", "nudge_down"):
            direction = 1.0 if action == "nudge_up" else -1.0
            req = SetAssistMode.Request()
            if self.assist_state.vertical_mode == AssistState.VERTICAL_DEPTH_LOCK:
                req.set_target_depth = True
                # Upward nudge decreases depth below the surface.
                req.target_depth = float(
                    max(
                        0.0,
                        self.assist_state.target_depth
                        - direction * self.depth_nudge_step,
                    )
                )
                self._call_assist_service(req, action)
            elif self.assist_state.vertical_mode == AssistState.VERTICAL_ALTITUDE_LOCK:
                req.set_target_altitude = True
                req.target_altitude = float(
                    max(
                        0.0,
                        self.assist_state.target_altitude
                        + direction * self.depth_nudge_step,
                    )
                )
                self._call_assist_service(req, action)
            return

    def destroy_node(self):
        """Publishes zero outputs on shutdown before destroying the node."""
        if rclpy.ok():
            try:
                self._publish_zero_outputs()
            except InvalidHandle as exc:
                self.get_logger().debug(f"Could not zero outputs on shutdown: {exc}")
        super().destroy_node()

    def _joy_callback(self, msg):
        """Updates controller state and dispatches discrete rising-edge actions."""
        self.last_joy_time = time.monotonic()
        self.has_joy = True
        if self.joy_timed_out:
            self.get_logger().info("Joy stream resumed.")
            self.joy_timed_out = False

        for action in self.mapper.update(msg):
            self.handle_action(action)

        if (
            self.stick_override_auto
            and self.current_mode == ControlMode.AUTO
            and self.mapper.has_active_motion()
        ):
            self.get_logger().info(
                "Operator stick/trigger motion detected in AUTO; "
                "preempting to ASSISTED."
            )
            self._publish_mode(ControlMode.ASSISTED)

    def _timer_callback(self):
        """Publishes active control output while the /joy stream is fresh."""
        if not self.has_joy:
            return

        if time.monotonic() - self.last_joy_time > self.joy_timeout_sec:
            if not self.joy_timed_out:
                self.get_logger().warning(
                    f"No Joy message received for > {self.joy_timeout_sec:.2f}s; "
                    "zeroing outputs."
                )
                self._publish_zero_outputs()
                self.joy_timed_out = True
            return

        if self.current_mode == ControlMode.ASSISTED:
            cmd = self.mapper.build_cmd_vel(
                self.max_vel_x, self.max_vel_y, self.max_vel_z, self.max_yaw_rate
            )
            self.cmd_vel_pub.publish(cmd)
        elif self.current_mode == ControlMode.MANUAL:
            wrench = self.mapper.build_manual_wrench(self.force_mags, self.torque_mags)
            self.force_pub.publish(wrench)

    def _active_mode_callback(self, msg):
        """Synchronizes local mode with control_mux."""
        if msg.mode != self.current_mode:
            self.get_logger().info(
                f"Active mode updated: {self._mode_name(self.current_mode)} "
                f"-> {self._mode_name(msg.mode)}"
            )
            self.current_mode = msg.mode

    def _assist_state_callback(self, msg):
        """Synchronizes local assist state with assisted_teleop_controller."""
        prev = self.assist_state
        self.assist_state = msg
        if (
            prev.vertical_mode != msg.vertical_mode
            or prev.heading_lock != msg.heading_lock
            or prev.position_hold != msg.position_hold
            or prev.velocity_assist != msg.velocity_assist
        ):
            self.get_logger().info(
                f"Assist state: vertical={msg.vertical_mode}, "
                f"heading={msg.heading_lock}, pos_hold={msg.position_hold}, "
                f"vel_assist={msg.velocity_assist}, dvl_valid={msg.dvl_valid}"
            )

    def _publish_mode(self, mode):
        """Publishes a ControlMode switch request to control_mux."""
        msg = ControlMode()
        msg.mode = int(mode)
        self.current_mode = int(mode)
        self.mode_pub.publish(msg)
        self.get_logger().info(f"Requested control mode: {self._mode_name(mode)}")

    def _publish_zero_outputs(self):
        """Publishes zero Twist and Wrench commands."""
        self.cmd_vel_pub.publish(Twist())
        self.force_pub.publish(Wrench())

    def _call_assist_service(self, request, action_name, on_success=None):
        """Calls SetAssistMode asynchronously without blocking the event loop."""
        if not self.assist_cli.service_is_ready():
            self.get_logger().warning(
                f"SetAssistMode service unavailable for action '{action_name}'."
            )
            return
        future = self.assist_cli.call_async(request)
        future.add_done_callback(
            lambda fut, name=action_name, cb=on_success: self._on_assist_response(
                fut, name, cb
            )
        )

    def _on_assist_response(self, future, action_name, on_success=None):
        """Logs completion or rejection of a SetAssistMode call."""
        exc = future.exception()
        if exc is not None:
            self.get_logger().warning(f"Action '{action_name}' failed: {exc}")
            return

        response = future.result()
        if response is None:
            return
        if not response.success:
            self.get_logger().warning(
                f"Action '{action_name}' rejected: {response.message}"
            )
            return
        self.assist_state = response.state
        self.get_logger().info(f"Action '{action_name}' applied: {response.message}")
        if on_success is not None:
            on_success()

    def _complete_hover_takeover(self):
        """Switches to ASSISTED after hover locks succeed unless ESTOP is active."""
        if self.current_mode == ControlMode.ESTOP:
            self.get_logger().warning(
                "Skipping assisted_hover_takeover mode switch while ESTOP is active."
            )
            return
        self._publish_mode(ControlMode.ASSISTED)

    def _parse_mode(self, mode_str):
        """Converts a mode name parameter string to a ControlMode constant."""
        normalized = mode_str.strip().lower()
        mapping = {
            "manual": ControlMode.MANUAL,
            "assisted": ControlMode.ASSISTED,
            "auto": ControlMode.AUTO,
            "estop": ControlMode.ESTOP,
        }
        return mapping.get(normalized, ControlMode.ASSISTED)

    def _mode_name(self, mode):
        """Formats a ControlMode constant as a readable string."""
        names = {
            ControlMode.MANUAL: "MANUAL",
            ControlMode.ASSISTED: "ASSISTED",
            ControlMode.AUTO: "AUTO",
            ControlMode.ESTOP: "ESTOP",
        }
        return names.get(mode, f"UNKNOWN({mode})")


def main(args=None):
    """Entry point for the controller_teleop node."""
    rclpy.init(args=args)
    controller_teleop = ControllerTeleop()
    try:
        rclpy.spin(controller_teleop)
    except KeyboardInterrupt:
        pass
    finally:
        controller_teleop.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()


if __name__ == "__main__":
    main()
