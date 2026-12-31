"""
A1: drive out of the launch zone and through the harbour gate.

We look for the red and green posts. We know how far apart they really are, so how far
apart they look tells us how far away the gate is.
"""

import math
from collections import deque

import numpy as np

from steelhead_uwr.camera import Camera
from steelhead_uwr.geometry import (
    forward_left_to_xy,
    move_toward,
    turn_between,
    wrap_angle,
    xy_to_forward_left,
)
from steelhead_uwr.steps import FRONT_CAMERA, Dive, Hold, Step, StepFailed
from steelhead_uwr.vision import find_tallest_bar

# Wait this far in front of the gate until we're this close to its centre line (metres)
LINE_UP_DISTANCE = 1.6
LINE_UP_TOLERANCE = 0.12
FACING_TOLERANCE = math.radians(5)

# Closer than this, the posts are at the edge of the picture (metres)
CLOSEST_VIEW = 1.0
FARTHEST_VIEW = 8.0

SIGHTINGS_NEEDED = 5
SIGHTINGS_TO_REMEMBER = 25

# How far and how fast we look around when we can't see the gate
SEARCH_ANGLE = math.radians(35)
SEARCH_TURN_SPEED = math.radians(15)  # per second
SIDEWAYS_SEARCH_SPEED = 0.15  # m/s

CENTRING_SPEED = 0.2  # m/s


# Start at the surface in the launch zone, facing the gate.
def steps(settings):
    return [
        Dive(settings, height_above_floor=0.8),
        DriveThroughGate(
            settings, distance_past_gate=1.0, remember_distance_to_gate=True
        ),
        Hold(settings, seconds=2.0),
    ]


# Find the two posts, line up with the middle, then drive through.
#
# With remember_distance_to_gate, A5 will know how far it is from the gate back to
# where this step started.
class DriveThroughGate(Step):
    name = "drive through gate"
    camera = FRONT_CAMERA
    time_limit = 90.0

    def __init__(
        self,
        settings,
        red_post_side="left",
        distance_past_gate=1.0,
        speed=0.3,
        search_time=30.0,
        remember_distance_to_gate=False,
    ):
        super().__init__(settings)
        if red_post_side not in ("left", "right"):
            raise ValueError("red_post_side must be left or right")
        self.red_post_side = red_post_side
        self.distance_past_gate = distance_past_gate
        self.speed = speed
        self.search_time = search_time
        self.remember_distance_to_gate = remember_distance_to_gate

        self.gate_sightings = deque(maxlen=SIGHTINGS_TO_REMEMBER)
        self.missing_post = None
        self.is_looking_left = True
        self.is_lined_up = False

    # Remember where we start. We start out facing the gate.
    def start(self, robot, target):
        self.gate_direction = target.yaw
        self.start_x = target.x
        self.start_y = target.y

    # Look for the gate, then drive through it.
    def update(self, robot, target):
        if robot.new_image is not None:
            self._look_for_posts(robot)

        if len(self.gate_sightings) < SIGHTINGS_NEEDED:
            if self.seconds_running > self.search_time:
                raise StepFailed("gate not found")
            self._search(robot, target)
            return False

        # The median ignores the odd bad picture
        gate_x, gate_y = np.median(self.gate_sightings, axis=0)
        is_through = self._drive_through(gate_x, gate_y, robot, target)
        if is_through and self.remember_distance_to_gate:
            self.settings.distance_to_gate, _ = xy_to_forward_left(
                gate_x - self.start_x, gate_y - self.start_y, self.gate_direction
            )
        return is_through

    # Find the posts in the newest image, and the gate if we see both.
    def _look_for_posts(self, robot):
        red_post = find_tallest_bar(robot.new_image, self.settings.colours["red"])
        green_post = find_tallest_bar(robot.new_image, self.settings.colours["green"])
        self.pixels_to_show = [
            (post.column, post.top) for post in (red_post, green_post) if post
        ]

        if self.red_post_side == "left":
            left_post, right_post = red_post, green_post
        else:
            left_post, right_post = green_post, red_post

        self.missing_post = None
        if left_post and not right_post:
            self.missing_post = "right"
        if right_post and not left_post:
            self.missing_post = "left"

        sees_both = left_post and right_post
        if sees_both and left_post.column < right_post.column:
            self._locate_gate(left_post, right_post, robot)

    # Work out where the gate is in the pool, from where the posts are.
    def _locate_gate(self, left_post, right_post, robot):
        camera = Camera.from_image(robot.new_image, self.settings.front_camera_fov_deg)
        robot_angle = turn_between(self.gate_direction, robot.yaw)
        left_angle = robot_angle + camera.angle_to_column(left_post.column)
        right_angle = robot_angle + camera.angle_to_column(right_post.column)

        # tan(angle) is how far something moves to the left for every metre ahead. Both
        # posts are equally far ahead, so the difference comes from the gate's width
        left_slope = math.tan(left_angle)
        right_slope = math.tan(right_angle)
        slope_difference = max(0.001, left_slope - right_slope)
        distance = self.settings.gate_width / slope_difference
        if not CLOSEST_VIEW < distance < FARTHEST_VIEW:
            return
        self.measurement = f"gate {distance:.2f} m in front of the camera"
        middle_to_the_left = distance * (left_slope + right_slope) / 2

        camera_x, camera_y = forward_left_to_xy(
            self.settings.front_camera_x, 0.0, robot.yaw
        )
        gate_x, gate_y = forward_left_to_xy(
            distance, middle_to_the_left, self.gate_direction
        )
        self.gate_sightings.append(
            (robot.x + camera_x + gate_x, robot.y + camera_y + gate_y)
        )

    # Move around until we can see both posts.
    def _search(self, robot, target):
        if self.missing_post:
            self._slide_toward_missing_post(robot, target)
        else:
            target.stand_still()
            if self.seconds_running >= 1.0:
                self._look_left_and_right(robot, target)

    # We only see one post, so go sideways until the other one shows up.
    def _slide_toward_missing_post(self, robot, target):
        if not robot.keeps_up_with(target):
            return
        slide_left = SIDEWAYS_SEARCH_SPEED * robot.seconds_since_update
        if self.missing_post == "right":
            slide_left = -slide_left
        x, y = forward_left_to_xy(0.0, slide_left, self.gate_direction)
        target.move_to(target.x + x, target.y + y, robot.seconds_since_update)

    # We see no posts at all, so turn one way and then the other.
    def _look_left_and_right(self, robot, target):
        angle = turn_between(self.gate_direction, target.yaw)
        if angle >= SEARCH_ANGLE:
            self.is_looking_left = False
        elif angle <= -SEARCH_ANGLE:
            self.is_looking_left = True

        turn = SEARCH_TURN_SPEED * robot.seconds_since_update
        angle += turn if self.is_looking_left else -turn
        target.yaw = wrap_angle(self.gate_direction + angle)

    # Line up with the middle of the gate, then go. Returns True once through.
    def _drive_through(self, gate_x, gate_y, robot, target):
        self._turn_back_to_gate(robot, target)

        # Measure from the middle of the gate. Before the gate, "past" is negative
        robot_past_gate, robot_off_centre = xy_to_forward_left(
            robot.x - gate_x, robot.y - gate_y, self.gate_direction
        )
        target_past_gate, target_off_centre = xy_to_forward_left(
            target.x - gate_x, target.y - gate_y, self.gate_direction
        )

        angle_off = abs(turn_between(self.gate_direction, robot.yaw))
        is_centred = abs(robot_off_centre) < LINE_UP_TOLERANCE
        if is_centred and angle_off < FACING_TOLERANCE:
            self.is_lined_up = True

        # Wait in front of the gate until we're lined up, or we could hit a post
        if self.is_lined_up:
            goal_past_gate = self.distance_past_gate
        else:
            goal_past_gate = -LINE_UP_DISTANCE

        seconds = robot.seconds_since_update
        if robot.keeps_up_with(target):
            target_past_gate = move_toward(
                target_past_gate, goal_past_gate, self.speed * seconds
            )
            target_off_centre = move_toward(
                target_off_centre, 0.0, CENTRING_SPEED * seconds
            )
        x, y = forward_left_to_xy(
            target_past_gate, target_off_centre, self.gate_direction
        )
        target.move_to(gate_x + x, gate_y + y, seconds)

        return self.is_lined_up and robot_past_gate > self.distance_past_gate - 0.1

    # Face the gate again, in case we turned away while searching.
    def _turn_back_to_gate(self, robot, target):
        angle = turn_between(self.gate_direction, target.yaw)
        max_turn = 2 * SEARCH_TURN_SPEED * robot.seconds_since_update
        angle = move_toward(angle, 0.0, max_turn)
        target.yaw = wrap_angle(self.gate_direction + angle)
