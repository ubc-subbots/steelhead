"""Pure standardized sensor_msgs/msg/Joy mapping helpers for controller_teleop."""

from geometry_msgs.msg import Twist, Wrench

# Standardized layout emitted by `joy`'s `game_controller_node` (SDL2 GameController).
DEFAULT_AXIS_MAP = {
    "lx": 0,  # SDL LEFTX (+1 left, -1 right)
    "ly": 1,  # SDL LEFTY (+1 up/forward, -1 down/backward)
    "rx": 2,  # SDL RIGHTX (+1 left/CCW yaw, -1 right/CW yaw)
    "ry": 3,  # SDL RIGHTY (+1 up, -1 down)
    "lt": 4,  # SDL TRIGGERLEFT (0.0 released, -1.0 pressed)
    "rt": 5,  # SDL TRIGGERRIGHT (0.0 released, -1.0 pressed)
}

DEFAULT_BUTTON_MAP = {
    0: "toggle_depth_lock",  # A / Cross
    1: "toggle_altitude_lock",  # B / Circle
    2: "toggle_heading_lock",  # X / Square
    3: "toggle_position_hold",  # Y / Triangle
    4: "estop",  # Back / Share
    6: "assisted_hover_takeover",  # Start / Options
    9: "toggle_velocity_assist",  # LB / L1
    10: "toggle_control_mode",  # RB / R1
    11: "nudge_up",  # D-Pad Up
    12: "nudge_down",  # D-Pad Down
}


def apply_deadzone(value, deadzone):
    """
    Applies a symmetric deadzone and linearly rescales the remaining range.

    :param value: Raw normalized axis value in [-1.0, 1.0].
    :param deadzone: Deadzone half-width in [0.0, 1.0).
    :return: Deadzone-adjusted value in [-1.0, 1.0].
    """
    if abs(value) <= deadzone or deadzone >= 1.0:
        return 0.0
    sign = 1.0 if value > 0.0 else -1.0
    scaled = (abs(value) - deadzone) / (1.0 - deadzone)
    return sign * min(1.0, max(0.0, scaled))


class JoyInputMapper:
    """
    Tracks standardized sensor_msgs/msg/Joy state and produces commands and actions.
    """

    def __init__(
        self,
        deadzone=0.12,
        axis_map=None,
        button_map=None,
        trigger_mode="zero_to_one",
    ):
        """
        Initializes the Joy input mapper.

        :param deadzone: Symmetric stick deadzone in [0.0, 1.0).
        :param axis_map: Optional override dict mapping logical names to axis indices.
        :param button_map: Optional override dict mapping button indices to actions.
        :param trigger_mode: Trigger normalization mode: "zero_to_one" (for
            game_controller_node) or "one_to_neg_one" (for raw joy_node).
        """
        self.deadzone = float(deadzone)
        self.axis_map = dict(DEFAULT_AXIS_MAP)
        if axis_map:
            self.axis_map.update(axis_map)
        self.button_map = dict(DEFAULT_BUTTON_MAP)
        if button_map:
            self.button_map.update(button_map)
        self.trigger_mode = str(trigger_mode).strip().lower()

        self.axes = []
        self.prev_buttons = None

    def update(self, joy_msg):
        """
        Updates axis and button state from a sensor_msgs/msg/Joy message.

        Returns discrete action strings for any button rising edges. The first
        message seeds prior button state without firing held buttons.

        :param joy_msg: Incoming sensor_msgs.msg.Joy message.
        :return: List of triggered action names.
        """
        self.axes = [float(v) for v in joy_msg.axes]
        buttons = [int(b) for b in joy_msg.buttons]

        if self.prev_buttons is None:
            self.prev_buttons = buttons
            return []

        actions = []
        for idx, action in self.button_map.items():
            cur = buttons[idx] if idx < len(buttons) else 0
            prev = self.prev_buttons[idx] if idx < len(self.prev_buttons) else 0
            if cur == 1 and prev == 0:
                actions.append(action)

        self.prev_buttons = buttons
        return actions

    def build_cmd_vel(self, max_vel_x, max_vel_y, max_vel_z, max_yaw_rate):
        """
        Builds a body-frame Twist velocity command for assisted_teleop_controller.

        Uses ROS REP-103 sign convention emitted by game_controller_node
        (+1 left / up / CCW).

        :param max_vel_x: Maximum surge velocity (m/s).
        :param max_vel_y: Maximum sway velocity (m/s).
        :param max_vel_z: Maximum heave velocity (m/s).
        :param max_yaw_rate: Maximum yaw angular rate (rad/s).
        :return: geometry_msgs.msg.Twist in FLU base_link frame.
        """
        lx, ly, rx, _ry, lt, rt = self._read_controls()

        msg = Twist()
        msg.linear.x = ly * max_vel_x
        msg.linear.y = lx * max_vel_y
        msg.linear.z = (rt - lt) * max_vel_z
        msg.angular.z = rx * max_yaw_rate
        return msg

    def build_manual_wrench(self, force_mags, torque_mags):
        """
        Builds a raw Wrench command for direct MANUAL teleoperation.

        :param force_mags: Sequence of [x, y, z] force magnitudes (N).
        :param torque_mags: Sequence of [x, y, z] torque magnitudes (Nm).
        :return: geometry_msgs.msg.Wrench in FLU base_link frame.
        """
        lx, ly, rx, ry, lt, rt = self._read_controls()

        msg = Wrench()
        msg.force.x = ly * force_mags[0]
        msg.force.y = lx * force_mags[1]
        msg.force.z = (rt - lt) * force_mags[2]
        msg.torque.y = ry * torque_mags[1]
        msg.torque.z = rx * torque_mags[2]
        return msg

    def has_active_motion(self, trigger_threshold=0.05):
        """
        Returns True if any drive stick or trigger exceeds the active threshold.

        :param trigger_threshold: Minimum normalized trigger value considered active.
        :return: True when the operator is commanding motion on sticks or triggers.
        """
        lx, ly, rx, ry, lt, rt = self._read_controls()
        return (
            lx != 0.0
            or ly != 0.0
            or rx != 0.0
            or ry != 0.0
            or lt > trigger_threshold
            or rt > trigger_threshold
        )

    def _read_controls(self):
        """
        Returns deadzone-filtered sticks and normalized triggers.

        :return: Tuple of (lx, ly, rx, ry, lt, rt).
        """
        lx = self._read_stick(self.axis_map["lx"])
        ly = self._read_stick(self.axis_map["ly"])
        rx = self._read_stick(self.axis_map["rx"])
        ry = self._read_stick(self.axis_map["ry"])
        lt = self._read_trigger(self.axis_map["lt"])
        rt = self._read_trigger(self.axis_map["rt"])
        return lx, ly, rx, ry, lt, rt

    def _read_stick(self, axis_index):
        """
        Reads a stick axis and applies symmetric deadzone filtering.

        :param axis_index: Index into the Joy axes array.
        :return: Filtered axis value in [-1.0, 1.0].
        """
        if axis_index < 0 or axis_index >= len(self.axes):
            return 0.0
        raw = max(-1.0, min(1.0, self.axes[axis_index]))
        return apply_deadzone(raw, self.deadzone)

    def _read_trigger(self, axis_index):
        """
        Reads a trigger axis normalized to [0.0, 1.0].

        :param axis_index: Index into the Joy axes array.
        :return: Trigger value in [0.0, 1.0].
        """
        if axis_index < 0 or axis_index >= len(self.axes):
            return 0.0
        raw = self.axes[axis_index]
        if self.trigger_mode == "one_to_neg_one":
            return min(1.0, max(0.0, (1.0 - raw) / 2.0))
        return min(1.0, max(0.0, abs(raw)))
