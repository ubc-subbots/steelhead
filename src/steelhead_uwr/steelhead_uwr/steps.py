"""
The simple steps that all tasks share, and the Route that runs them one by one.

The robot chases a target, which is a point in the water. Each step moves that target a
little on every update, until the step is done. There is no ROS in here, so we can test
it without the simulator.

Distances are in metres, speeds in metres per second and angles in radians.
"""

import math
from dataclasses import dataclass, field

import numpy as np

from steelhead_uwr.geometry import (
    forward_left_to_xy,
    move_toward,
    turn_between,
    wrap_angle,
)

FRONT_CAMERA = "front"
BOTTOM_CAMERA = "bottom"

# The target waits for the robot when the robot is further behind than this
MAX_DISTANCE_BEHIND = 0.4
MAX_ANGLE_BEHIND = math.radians(25.0)

# The robot has arrived once it is this close
CLOSE_ENOUGH = 0.1
CLOSE_ENOUGH_ANGLE = math.radians(3.0)

ACCELERATION = 0.3
SLOWEST_SPEED = 0.02

MAX_SECONDS_WITHOUT_IMAGE = 1.5


# Raised when a step can't finish. The message says why.
class StepFailed(Exception):
    pass


# Get the lens distortion of a perfect lens.
def no_distortion():
    return [0.0, 0.0, 0.0, 0.0, 0.0]


# Sizes of the pool, the props and the robot. See the files in config.
@dataclass
class Settings:
    pool_depth: float = 4.0
    floor_clearance: float = 0.4
    distance_to_gate: float = 1.8
    gate_width: float = 1.93
    wall_length: float = 3.0
    wall_height: float = 1.0
    wall_grid: float = 0.5
    line_contrast: float = 40.0
    pipe_height: float = 0.3
    pipe_diameter: float = 0.05
    has_dvl: bool = False
    dvl_below_depth_sensor: float = 0.05
    front_camera_x: float = 0.24
    bottom_camera_x: float = 0.15
    bottom_camera_z: float = -0.2
    front_camera_fov_deg: float = 80.0
    bottom_camera_fov_deg: float = 80.0
    front_camera_distortion: list = field(default_factory=no_distortion)
    bottom_camera_distortion: list = field(default_factory=no_distortion)
    colours: dict = field(
        default_factory=lambda: {
            "red": [168, 90, 80, 10, 255, 255],
            "green": [45, 120, 60, 90, 255, 255],
            "yellow": [20, 110, 80, 38, 255, 255],
        }
    )

    # The depth where the robot is as close to the floor as it may get.
    @property
    def deepest_allowed(self):
        return self.pool_depth - self.floor_clearance


# The point the robot chases, and how fast that point is moving.
@dataclass
class Target:
    x: float
    y: float
    depth: float
    yaw: float
    speed_x: float = 0.0
    speed_y: float = 0.0
    speed_only: bool = False  # follow the speed and ignore x and y

    # Move to a new place, taking this many seconds.
    def move_to(self, x, y, seconds):
        self.speed_x = (x - self.x) / seconds if seconds > 0.0 else 0.0
        self.speed_y = (y - self.y) / seconds if seconds > 0.0 else 0.0
        self.x = x
        self.y = y

    # Stay at the current place.
    def stand_still(self):
        self.speed_x = 0.0
        self.speed_y = 0.0
        self.speed_only = False


# Where the robot is now and what it sees.
@dataclass
class RobotState:
    seconds_since_update: float
    x: float
    y: float
    depth: float
    roll: float
    pitch: float
    yaw: float
    new_image: np.ndarray | None = None  # from the camera that the step uses

    # Get the distance to the target, not counting depth.
    def distance_to(self, target):
        return math.hypot(target.x - self.x, target.y - self.y)

    # Check that we're not too far behind the target.
    def keeps_up_with(self, target):
        return self.distance_to(target) < MAX_DISTANCE_BEHIND

    # Check that we're at the target.
    def has_reached(self, target):
        return self.distance_to(target) < CLOSE_ENOUGH


# One part of a route, such as a dive or a turn. A step can only run once.
class Step:
    name = "step"
    camera = None
    time_limit = 60.0  # seconds

    def __init__(self, settings):
        self.settings = settings
        self.seconds_running = 0.0
        self.seconds_without_image = 0.0

        # What we found and measured, to show in the debug image
        self.pixels_to_show = []  # (column, row)
        self.measurement = ""

    # Get ready. The target is still where the last step left it.
    def start(self, robot, target):
        pass

    # Move the target a little. Returns True once the step is done.
    def update(self, robot, target):
        raise NotImplementedError


# Stay in place for a while.
class Hold(Step):
    name = "hold"

    def __init__(self, settings, seconds=2.0):
        super().__init__(settings)
        self.seconds = seconds
        self.time_limit = seconds + 5.0

    # Wait until the time is up.
    def update(self, robot, target):
        return self.seconds_running >= self.seconds


# Go up or down, to a height above the floor or a depth below the surface.
class Dive(Step):
    name = "dive"

    def __init__(self, settings, height_above_floor=None, depth=None, speed=0.25):
        super().__init__(settings)
        if (height_above_floor is None) == (depth is None):
            raise ValueError("dive needs either a height above the floor or a depth")
        if depth is None:
            depth = settings.pool_depth - height_above_floor
        self.goal_depth = max(0.0, min(settings.deepest_allowed, depth))
        self.speed = speed

    # Move the target up or down until it's at the right depth.
    def update(self, robot, target):
        if abs(target.depth - robot.depth) < MAX_DISTANCE_BEHIND:
            max_change = self.speed * robot.seconds_since_update
            target.depth = move_toward(target.depth, self.goal_depth, max_change)

        target_arrived = target.depth == self.goal_depth
        robot_arrived = abs(robot.depth - self.goal_depth) < CLOSE_ENOUGH
        return target_arrived and robot_arrived


# Drive in a straight line without turning, for example 2 m forward.
class Move(Step):
    name = "move"

    def __init__(self, settings, forward=0.0, back=0.0, left=0.0, right=0.0, speed=0.3):
        super().__init__(settings)
        self.forward = forward - back
        self.left = left - right
        self.top_speed = speed
        self.total_distance = math.hypot(self.forward, self.left)
        self.time_limit = 15.0 + 2.0 * self.total_distance / speed

        self.distance_done = 0.0
        self.current_speed = 0.0

    # Work out where the line starts and which way it goes.
    def start(self, robot, target):
        self.start_x = target.x
        self.start_y = target.y
        self.line_x, self.line_y = forward_left_to_xy(
            self.forward, self.left, target.yaw
        )

    # Move the target along the line.
    def update(self, robot, target):
        if robot.keeps_up_with(target) and self.distance_done < self.total_distance:
            self._go_further(robot.seconds_since_update)

        fraction_done = 1.0
        if self.total_distance > 0.0:
            fraction_done = self.distance_done / self.total_distance
        x = self.start_x + fraction_done * self.line_x
        y = self.start_y + fraction_done * self.line_y
        target.move_to(x, y, robot.seconds_since_update)

        return fraction_done == 1.0 and robot.has_reached(target)

    # Speed up gently, and slow down in time for the end of the line.
    def _go_further(self, seconds):
        distance_remaining = self.total_distance - self.distance_done
        faster = self.current_speed + ACCELERATION * seconds
        fastest_that_can_still_stop = math.sqrt(2.0 * ACCELERATION * distance_remaining)
        speed = min(self.top_speed, fastest_that_can_still_stop, faster)
        self.current_speed = max(SLOWEST_SPEED, speed)

        self.distance_done = move_toward(
            self.distance_done, self.total_distance, self.current_speed * seconds
        )


# Turn on the spot. The angle is in degrees and the speed in degrees per second.
class Turn(Step):
    name = "turn"

    def __init__(self, settings, left=0.0, right=0.0, speed=30.0):
        super().__init__(settings)
        self.angle_remaining = math.radians(left - right)
        self.speed = math.radians(speed)

    # Turn the target until the whole angle is done.
    def update(self, robot, target):
        angle_behind = abs(turn_between(robot.yaw, target.yaw))
        if angle_behind < MAX_ANGLE_BEHIND:
            max_change = self.speed * robot.seconds_since_update
            remaining_after = move_toward(self.angle_remaining, 0.0, max_change)
            turn_now = self.angle_remaining - remaining_after
            target.yaw = wrap_angle(target.yaw + turn_now)
            self.angle_remaining = remaining_after

        return self.angle_remaining == 0.0 and angle_behind < CLOSE_ENOUGH_ANGLE


# A list of steps that run one after the other.
class Route:
    def __init__(self, steps):
        self.steps = steps
        self.cameras = [step.camera for step in steps if step.camera]
        self.step_index = -1  # not started yet
        self.target = None

    # True when every step is done.
    @property
    def finished(self):
        return self.step_index >= len(self.steps)

    # The step that is running, or None before the start and after the end.
    @property
    def current_step(self):
        if self.step_index < 0 or self.finished:
            return None
        return self.steps[self.step_index]

    # What the robot is doing now, in a word or two.
    @property
    def status(self):
        if self.finished:
            return "finished"
        return (self.current_step or self.steps[0]).name

    # Run the current step for a moment. Returns the target to chase.
    def update(self, robot):
        if self.target is None:
            self.target = Target(robot.x, robot.y, robot.depth, robot.yaw)
            self._start_next_step(robot)
        if self.finished:
            self.target.stand_still()
            return self.target

        step = self.current_step
        step.seconds_running += robot.seconds_since_update
        self._check_camera(step, robot)

        step_is_done = step.update(robot, self.target)
        if step_is_done:
            self.target.stand_still()
            self._start_next_step(robot)
        elif step.seconds_running > step.time_limit:
            raise StepFailed(f"{step.name} took longer than {step.time_limit:.0f} s")
        return self.target

    # Give up if the step needs a camera that stopped sending images.
    def _check_camera(self, step, robot):
        if robot.new_image is None:
            step.seconds_without_image += robot.seconds_since_update
        else:
            step.seconds_without_image = 0.0

        if step.camera and step.seconds_without_image > MAX_SECONDS_WITHOUT_IMAGE:
            raise StepFailed(f"no new images from the {step.camera} camera")

    # Go on to the next step, if there is one.
    def _start_next_step(self, robot):
        self.step_index += 1
        if not self.finished:
            self.current_step.start(robot, self.target)
