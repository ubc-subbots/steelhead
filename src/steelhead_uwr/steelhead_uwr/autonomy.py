"""
The main program. Waits for a start command, then drives one route by itself.

It only drives while the robot is in AUTO mode. If the mode changes to anything else,
such as when the pilot takes over or hits the emergency stop, the run ends at once.
"""

import math

import cv2
from geometry_msgs.msg import TwistWithCovarianceStamped
from nav_msgs.msg import Odometry
from rclpy.duration import Duration
from rclpy.node import Node
from rclpy.qos import DurabilityPolicy, QoSProfile, qos_profile_sensor_data
from sensor_msgs.msg import Image
from std_msgs.msg import String
from std_srvs.srv import Trigger

from steelhead_interfaces.msg import ControlMode, ControlSetpoint, PressureSensor
from steelhead_uwr.camera import (
    BOTTOM_CAMERA_DIRECTIONS,
    FRONT_CAMERA_DIRECTIONS,
    straighten_image,
)
from steelhead_uwr.geometry import (
    quaternion_to_roll_pitch_yaw,
    roll_pitch_yaw_to_quaternion,
    turn_between,
    xy_to_forward_left,
)
from steelhead_uwr.pool_depth import Dvl, PoolDepthMeter
from steelhead_uwr.run import run_node
from steelhead_uwr.steps import (
    BOTTOM_CAMERA,
    FRONT_CAMERA,
    RobotState,
    Route,
    Settings,
    StepFailed,
)
from steelhead_uwr.tasks import ROUTES
from steelhead_uwr.vision import decode_image, remove_water_tint

UPDATES_PER_SECOND = 50.0
LONGEST_UPDATE = 0.2  # seconds
TIME_BETWEEN_IMAGES = Duration(seconds=0.1)

ODOMETRY = "odometry"
DEPTH_SENSOR = "depth sensor"
DVL = "DVL"

# A sensor counts as broken when we haven't heard from it for this long
SENSOR_TIMEOUTS = {
    ODOMETRY: Duration(seconds=0.5),
    DEPTH_SENSOR: Duration(seconds=0.5),
    DVL: Duration(seconds=1.0),
    FRONT_CAMERA: Duration(seconds=1.0),
    BOTTOM_CAMERA: Duration(seconds=1.0),
}

# How long the robot gets to change its mode after we ask for it
MODE_TIMEOUT = Duration(seconds=1.0)

MAGENTA = (255, 0, 255)


# Runs a route and tells the PID controller how far the robot is off.
class Autonomy(Node):
    def __init__(self):
        super().__init__("autonomy", namespace="/steelhead/uwr")
        self.settings = self._load_settings()
        self.pool_depth_meter = PoolDepthMeter(self.settings)

        # The DVL measures our speed over the floor. Without it, the position is a guess
        self.position_sensors = [ODOMETRY, DEPTH_SENSOR]
        if self.settings.has_dvl:
            self.position_sensors.append(DVL)

        self.route = None
        self.route_name = ""
        self.is_driving = False
        self.is_first_setpoint = False
        self.last_update_time = None
        self.last_image_time = None

        self.mode = None
        self.requested_mode = None
        self.requested_at = None
        self.mode_from_pilot = None

        self.newest_message = {}
        self.received_at = {}
        self.last_status = None

        self._create_services()
        self._create_publishers()
        self._create_subscriptions()
        self.create_timer(1.0 / UPDATES_PER_SECOND, self._update)

        self._publish_status("ready")
        self.get_logger().info(f"Ready. Routes: {', '.join(ROUTES)}")

    # Read the settings from the files in config.
    def _load_settings(self):
        settings = Settings()
        for name, default in vars(settings).items():
            if name != "colours":
                setattr(settings, name, self.declare_parameter(name, default).value)
        for colour, default in settings.colours.items():
            limits = self.declare_parameter(f"colours.{colour}", default).value
            settings.colours[colour] = list(limits)
        return settings

    # Give every route a start command, and add one stop command for all.
    def _create_services(self):
        for name, make_steps in ROUTES.items():
            make_steps(self.settings)  # so a mistake in a task shows up at launch
            self.create_service(
                Trigger,
                f"{name}/start",
                lambda request, response, name=name: self._on_start(name, response),
            )
        self.create_service(Trigger, "stop", self._on_stop)

    def _create_publishers(self):
        # Someone who starts listening later still gets the last message
        keep_last = QoSProfile(depth=1, durability=DurabilityPolicy.TRANSIENT_LOCAL)
        self.setpoint_pub = self.create_publisher(
            ControlSetpoint, "/steelhead/controls/auto/setpoint", 10
        )
        self.mode_pub = self.create_publisher(
            ControlMode, "/steelhead/controls/mode", 10
        )
        self.status_pub = self.create_publisher(String, "status", keep_last)
        self.debug_pub = self.create_publisher(Image, "debug_image", 1)

    def _create_subscriptions(self):
        keep_last = QoSProfile(depth=1, durability=DurabilityPolicy.TRANSIENT_LOCAL)
        self.create_subscription(
            ControlMode, "/steelhead/controls/active_mode", self._on_mode, keep_last
        )

        for sensor, message_type, topic in (
            (ODOMETRY, Odometry, "/steelhead/controls/ukf/odometry/filtered"),
            (DEPTH_SENSOR, PressureSensor, "/steelhead/drivers/pressure_sensor"),
            (DVL, TwistWithCovarianceStamped, "/steelhead/drivers/dvl/twist"),
            (FRONT_CAMERA, Image, "/steelhead/drivers/front_camera/image_raw"),
            (BOTTOM_CAMERA, Image, "/steelhead/drivers/bottom_camera/image_raw"),
        ):
            self.create_subscription(
                message_type,
                topic,
                lambda message, sensor=sensor: self._on_sensor(sensor, message),
                qos_profile_sensor_data,
            )
        if self.settings.has_dvl:
            self.create_subscription(
                Dvl,
                "/steelhead/drivers/dvl/velocity_report",
                self._on_dvl_report,
                qos_profile_sensor_data,
            )

    # Remember the newest message of each sensor.
    def _on_sensor(self, sensor, message):
        self.newest_message[sensor] = message
        self.received_at[sensor] = self.get_clock().now()

    # Measure how deep the pool is.
    def _on_dvl_report(self, message):
        if self._heard_from(ODOMETRY) and self._heard_from(DEPTH_SENSOR):
            depth = self.newest_message[DEPTH_SENSOR].depth
            roll, pitch, _ = self._get_rotation()
            self.pool_depth_meter.add(message, depth, roll, pitch)

    # Start a route, if nothing is in the way.
    def _on_start(self, name, response):
        problem = self._find_start_problem(name)
        if problem:
            self.get_logger().warning(f"Cannot start {name}: {problem}")
            response.success = False
            response.message = problem
            return response

        if self.settings.has_dvl:
            self.settings.pool_depth = self.pool_depth_meter.pool_depth
            self.get_logger().info(f"The pool is {self.settings.pool_depth:.2f} m deep")

        self.route = Route(ROUTES[name](self.settings))
        self.route_name = name
        self.is_driving = False
        self.last_image_time = None
        self._request_mode(ControlMode.AUTO)
        response.success = True
        response.message = f"started {name}"
        return response

    # Stop the route that is running.
    def _on_stop(self, request, response):
        if self.route:
            self._end_run("stopped by request", hold_position=True)
            response.success = True
            response.message = "stopped"
        else:
            response.success = False
            response.message = "nothing is running"
        return response

    # React to a new mode. Any mode that isn't ours comes from the pilot.
    def _on_mode(self, message):
        self.mode = message.mode
        is_waiting = self._is_waiting_for_mode()

        if is_waiting and self.mode == self.requested_mode:
            self.requested_mode = None
            if self.mode_from_pilot is not None:
                # The pilot chose a mode just before ours came through, so give it back
                self._request_mode(self.mode_from_pilot)
            return

        if is_waiting:
            self.mode_from_pilot = self.mode
        if self.route and self.mode != ControlMode.AUTO:
            self._end_run("stopped, the pilot took over", hold_position=False)

    # Say why a route can't start, or return None if it can.
    def _find_start_problem(self, name):
        if self.route:
            return f"{self.route_name} is still running"
        if self.mode is None:
            return "the control mux is not running"
        if self.mode == ControlMode.ESTOP:
            return "the emergency stop is active"
        if self.setpoint_pub.get_subscription_count() == 0:
            return "the PID controller doesn't listen to us, rebuild steelhead_controls"

        sensor_problem = self._find_sensor_problem()
        if sensor_problem:
            return sensor_problem

        for camera in Route(ROUTES[name](self.settings)).cameras:
            if not self._heard_from(camera):
                return f"no images from the {camera} camera"

        if self.settings.has_dvl:
            return self.pool_depth_meter.find_problem()
        return None

    # Say which sensor stopped working, or return None if all is well.
    def _find_sensor_problem(self):
        for sensor in self.position_sensors:
            if not self._heard_from(sensor):
                return f"no data from the {sensor}"
        return None

    # Check that a sensor sent something recently.
    def _heard_from(self, sensor):
        if sensor not in self.received_at:
            return False
        silence = self.get_clock().now() - self.received_at[sensor]
        return silence < SENSOR_TIMEOUTS[sensor]

    # Runs 50 times per second. Drives if there is a route.
    def _update(self):
        if self.route is None:
            return
        now = self.get_clock().now()
        if self.is_driving:
            self._drive(now)
        elif self.mode == ControlMode.AUTO:
            self.is_driving = True
            self.is_first_setpoint = True
            self.last_update_time = now
        elif not self._is_waiting_for_mode():
            self._end_run(
                "stopped, the control mux did not switch to AUTO", hold_position=True
            )

    # See where the robot is, ask the route where it should be, and send that.
    def _drive(self, now):
        problem = self._find_sensor_problem()
        if problem:
            self._end_run(f"stopped, {problem}", hold_position=True)
            return

        seconds = (now - self.last_update_time).nanoseconds * 1e-9
        if seconds <= 0.0:
            return
        self.last_update_time = now

        try:
            robot = self._read_sensors(min(seconds, LONGEST_UPDATE))
            target = self.route.update(robot)
        except (StepFailed, ValueError) as error:
            self._end_run(f"stopped, {error}", hold_position=True)
            return

        self._publish_setpoint(robot, target, now)
        self._publish_debug_image(robot, now)
        if self.route.finished:
            self._end_run("finished", hold_position=True)
        else:
            self._publish_status(self.route.status)

    # Work out where the robot is and what it sees.
    def _read_sensors(self, seconds_since_update):
        position = self.newest_message[ODOMETRY].pose.pose.position
        x, y = position.x, position.y
        roll, pitch, yaw = self._get_rotation()
        depth = float(self.newest_message[DEPTH_SENSOR].depth)
        if not all(math.isfinite(number) for number in (x, y, yaw, depth)):
            raise StepFailed("the position is not a number")

        new_image = self._get_new_image(roll, pitch)
        return RobotState(
            seconds_since_update, x, y, depth, roll, pitch, yaw, new_image
        )

    # Get how far the robot leans, and which way it faces.
    def _get_rotation(self):
        rotation = self.newest_message[ODOMETRY].pose.pose.orientation
        return quaternion_to_roll_pitch_yaw(
            rotation.x, rotation.y, rotation.z, rotation.w
        )

    # Get an image for the current step, or None if there is no new one.
    def _get_new_image(self, roll, pitch):
        step = self.route.current_step
        if step is None or step.camera is None:
            return None
        if not self._heard_from(step.camera):
            return None

        image_time = self.received_at[step.camera]
        if self.last_image_time is not None:
            if image_time <= self.last_image_time + TIME_BETWEEN_IMAGES:
                return None
        self.last_image_time = image_time

        image = decode_image(self.newest_message[step.camera])
        if step.camera == FRONT_CAMERA:
            directions = FRONT_CAMERA_DIRECTIONS
            field_of_view_deg = self.settings.front_camera_fov_deg
            distortion = self.settings.front_camera_distortion
        else:
            directions = BOTTOM_CAMERA_DIRECTIONS
            field_of_view_deg = self.settings.bottom_camera_fov_deg
            distortion = self.settings.bottom_camera_distortion
        image = straighten_image(
            image, directions, field_of_view_deg, distortion, roll, pitch
        )
        return remove_water_tint(image)

    # Tell the PID controller how far the robot is from the target.
    def _publish_setpoint(self, robot, target, now):
        message = ControlSetpoint()
        message.header.stamp = now.to_msg()
        message.header.frame_id = "base_link"

        # Changing the mode also makes the controller forget old pushes. Without that,
        # an earlier move could still push the robot off the pipe
        if target.speed_only:
            message.x_mode = ControlSetpoint.MODE_VELOCITY
            message.y_mode = ControlSetpoint.MODE_VELOCITY
        else:
            message.x_mode = ControlSetpoint.MODE_CASCADED
            message.y_mode = ControlSetpoint.MODE_CASCADED
        message.z_mode = ControlSetpoint.MODE_CASCADED
        message.yaw_mode = ControlSetpoint.MODE_POSITION
        message.stabilize_roll_pitch = True
        message.reset_integrators = self.is_first_setpoint
        self.is_first_setpoint = False

        forward, left = xy_to_forward_left(
            target.x - robot.x, target.y - robot.y, robot.yaw
        )
        message.pose_error.position.x = forward
        message.pose_error.position.y = left
        message.pose_error.position.z = robot.depth - target.depth

        x, y, z, w = roll_pitch_yaw_to_quaternion(
            -robot.roll, -robot.pitch, turn_between(robot.yaw, target.yaw)
        )
        message.pose_error.orientation.x = x
        message.pose_error.orientation.y = y
        message.pose_error.orientation.z = z
        message.pose_error.orientation.w = w

        forward_speed, left_speed = xy_to_forward_left(
            target.speed_x, target.speed_y, robot.yaw
        )
        message.velocity_target.linear.x = forward_speed
        message.velocity_target.linear.y = left_speed
        message.velocity_measured = self.newest_message[ODOMETRY].twist.twist.linear
        message.velocity_measured_valid = True
        self.setpoint_pub.publish(message)

    # Show what the current step found, if anyone is watching.
    def _publish_debug_image(self, robot, now):
        step = self.route.current_step
        someone_is_watching = self.debug_pub.get_subscription_count() > 0
        if robot.new_image is None or step is None or not someone_is_watching:
            return

        image = robot.new_image.copy()
        for column, row in step.pixels_to_show:
            cv2.drawMarker(image, (round(column), round(row)), MAGENTA, thickness=2)
        cv2.putText(
            image, step.measurement, (10, 30), cv2.FONT_HERSHEY_SIMPLEX, 0.8, MAGENTA, 2
        )

        rows, columns = image.shape[:2]
        message = Image()
        message.header.stamp = now.to_msg()
        message.encoding = "rgb8"
        message.height = rows
        message.width = columns
        message.step = 3 * columns
        message.data = image.tobytes()
        self.debug_pub.publish(message)

    # End the route. ASSISTED mode makes the robot stay where it is.
    def _end_run(self, reason, hold_position):
        if self.route.finished:
            self.get_logger().info(f"{self.route_name} finished")
        else:
            self.get_logger().warning(
                f"{self.route_name} {reason} (step: {self.route.status})"
            )
        self.route = None
        self.is_driving = False
        if hold_position:
            self._request_mode(ControlMode.ASSISTED)
        self._publish_status(reason)

    # Ask the control mux for a mode. It only answers if the mode changes.
    def _request_mode(self, mode):
        self.mode_from_pilot = None
        if mode != self.mode:
            self.requested_mode = mode
            self.requested_at = self.get_clock().now()
            self.mode_pub.publish(ControlMode(mode=mode))

    # Check whether the control mux still has to answer us.
    def _is_waiting_for_mode(self):
        if self.requested_mode is None:
            return False
        return self.get_clock().now() - self.requested_at < MODE_TIMEOUT

    # Say what we're doing, but only when it changes.
    def _publish_status(self, text):
        if self.route_name:
            text = f"{self.route_name}: {text}"
        if text != self.last_status:
            self.last_status = text
            self.status_pub.publish(String(data=text))


# Run the program.
def main(args=None):
    run_node(Autonomy, args)


if __name__ == "__main__":
    main()
