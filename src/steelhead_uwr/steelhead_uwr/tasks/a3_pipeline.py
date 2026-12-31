"""
A3: follow the yellow pipeline around its bend and stop just past the valve.

We steer toward whatever yellow is just ahead of us, so there is no special code for the
bend. The pipe is 5 cm thick, so how thick it looks tells us how high above it we are.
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
from steelhead_uwr.steps import BOTTOM_CAMERA, Hold, Move, Step, StepFailed
from steelhead_uwr.vision import (
    colour_mask,
    has_patch_of_colour,
    keep_long_patches,
    locate_pixels_below,
    measure_strip_width,
)

# The black joints, number plates and red band hide up to 0.3 m of yellow. Only when we
# see none for longer than this, the pipe has really ended (metres)
LONGEST_GAP = 0.5

# How far to go after that, so the red valve handle is low in the picture
DISTANCE_PAST_PIPE = 0.15

# We only look at the pipe between these two distances from the camera (metres)
NEAREST_LOOK = 0.25
FARTHEST_LOOK = 0.45

# Pipe that is further around than this is behind us, so we've already done that part
AHEAD_ANGLE = math.radians(110)

# Anything yellow that is shorter than this isn't the pipe. There is an orange socket
# next to the valve that can look yellow, and it's 8 cm wide (metres)
SHORTEST_PIECE = 0.2

MIN_PIPE_PIXELS = 5
MIN_GREEN_PIXELS = 100
SECONDS_TO_FIND_START = 2.0

TURN_SPEED = math.radians(25)  # per second

# Only turn part of the way after each picture, so one bad picture doesn't matter much
TURN_PER_PICTURE = 0.4

LOWEST_HEIGHT = 0.3  # m above the pipe, in case we measure wrong
MAX_DEPTH_CHANGE = 0.5  # m up or down from the start, in case we measure wrong
DEPTH_SPEED = 0.1  # m/s


# Start about 1 m above the green strip, facing along the pipe.
def steps(settings):
    return [
        FollowPipeline(settings),
        Move(settings, forward=DISTANCE_PAST_PIPE, speed=0.2),
        Hold(settings, seconds=3.0),
    ]


# Follow the pipe until it ends.
#
# The pipe can't end before shortest_pipe, so if the yellow stops earlier than that,
# something went wrong.
class FollowPipeline(Step):
    name = "follow pipeline"
    camera = BOTTOM_CAMERA
    time_limit = 120.0

    def __init__(self, settings, height_above_pipe=1.0, speed=0.2, shortest_pipe=5.0):
        super().__init__(settings)
        self.height_above_pipe = height_above_pipe
        self.speed = speed
        self.shortest_pipe = shortest_pipe

        self.saw_start = False
        self.sees_pipe = False
        self.distance_done = 0.0
        self.distance_when_last_seen = 0.0
        self.measured_pipe_depths = deque(maxlen=20)

    # Start off in the direction we're facing.
    def start(self, robot, target):
        self.pipe_direction = target.yaw
        self.start_depth = target.depth
        self.last_x = robot.x
        self.last_y = robot.y

    # Follow the pipe. Returns True once we're past the end of it.
    def update(self, robot, target):
        if robot.new_image is not None:
            self._look_for_pipe(robot)

        if not self.saw_start:
            if self.seconds_running > SECONDS_TO_FIND_START:
                raise StepFailed("start with the green strip and the pipe in view")
            return False

        self._measure_distance_done(robot)
        if self.sees_pipe:
            self.distance_when_last_seen = self.distance_done

        gap = self.distance_done - self.distance_when_last_seen
        if gap > LONGEST_GAP:
            if self.distance_when_last_seen < self.shortest_pipe:
                raise StepFailed("lost the pipe")
            return True  # no more yellow, so this is the valve

        self._steer(robot, target)
        self._keep_height(robot, target)
        return False

    # Find the pipe in the newest image and work out which way it goes.
    def _look_for_pipe(self, robot):
        image = robot.new_image
        camera = Camera.from_image(image, self.settings.bottom_camera_fov_deg)
        yellow = colour_mask(image, self.settings.colours["yellow"])
        shortest_piece_in_pixels = (
            camera.focal_length * SHORTEST_PIECE / self._height_above_pipe(robot)
        )
        yellow = keep_long_patches(yellow, shortest_piece_in_pixels)

        self._measure_pipe_depth(yellow, camera, robot)
        height = self._height_above_pipe(robot)
        self.measurement = f"pipe {height:.2f} m below the camera"

        turns = self._turns_to_nearby_pipe(yellow, camera, height, robot)
        pixels_ahead = np.count_nonzero(np.abs(turns) < AHEAD_ANGLE)
        self.sees_pipe = pixels_ahead >= MIN_PIPE_PIXELS
        if not self.sees_pipe:
            return

        if self.saw_start:
            turn = TURN_PER_PICTURE * self._smallest_turn(turns)
            self.pipe_direction = wrap_angle(self.pipe_direction + turn)
        else:
            green = self.settings.colours["green"]
            self.saw_start = has_patch_of_colour(image, green, MIN_GREEN_PIXELS)

        self._show_direction(camera, height, robot)

    # Work out how deep the pipe is, from how thick it looks.
    def _measure_pipe_depth(self, yellow, camera, robot):
        width_in_pixels = measure_strip_width(yellow)
        if width_in_pixels:
            height = camera.distance_to(self.settings.pipe_diameter, width_in_pixels)
            camera_depth = robot.depth - self.settings.bottom_camera_z
            self.measured_pipe_depths.append(camera_depth + height)

    # Get how far the camera is above the pipe, in metres.
    def _height_above_pipe(self, robot):
        if self.measured_pipe_depths:
            pipe_depth = float(np.median(self.measured_pipe_depths))
        else:
            pipe_depth = self.settings.pool_depth - self.settings.pipe_height
        camera_depth = robot.depth - self.settings.bottom_camera_z
        return max(LOWEST_HEIGHT, pipe_depth - camera_depth)

    # For each yellow pixel near us, get how far we'd have to turn to face it.
    def _turns_to_nearby_pipe(self, yellow, camera, height, robot):
        points = locate_pixels_below(yellow, camera, height)
        forward, left = points[:, 0], points[:, 1]
        distance = np.hypot(forward, left)
        is_nearby = (distance > NEAREST_LOOK) & (distance < FARTHEST_LOOK)

        angle_from_robot = np.arctan2(left[is_nearby], forward[is_nearby])
        turns = angle_from_robot + robot.yaw - self.pipe_direction
        return np.arctan2(np.sin(turns), np.cos(turns))  # between -180 and 180 degrees

    # Pick the piece of pipe that is closest to straight ahead.
    def _smallest_turn(self, turns):
        smallest = turns[np.argmin(np.abs(turns))]
        same_piece = np.abs(turns - smallest) < 0.3
        return float(turns[same_piece].mean())

    # Mark the middle of the debug image, and the point we're steering toward.
    def _show_direction(self, camera, height, robot):
        angle = self.pipe_direction - robot.yaw
        length = camera.focal_length * FARTHEST_LOOK / height
        self.pixels_to_show = [
            (camera.centre_column, camera.centre_row),
            (
                camera.centre_column - length * math.sin(angle),
                camera.centre_row - length * math.cos(angle),
            ),
        ]

    # Add up how far we've gone along the pipe, not counting sideways drift.
    def _measure_distance_done(self, robot):
        moved_along_pipe, _ = xy_to_forward_left(
            robot.x - self.last_x, robot.y - self.last_y, self.pipe_direction
        )
        self.distance_done += moved_along_pipe
        self.last_x = robot.x
        self.last_y = robot.y

    # Turn toward the pipe and drive, slower if we still have to turn a lot.
    def _steer(self, robot, target):
        max_turn = TURN_SPEED * robot.seconds_since_update
        turn = turn_between(target.yaw, self.pipe_direction)
        turn = max(-max_turn, min(max_turn, turn))
        target.yaw = wrap_angle(target.yaw + turn)

        turn_remaining = turn_between(robot.yaw, self.pipe_direction)
        speed = self.speed * max(0.3, math.cos(turn_remaining))

        # We don't know where the pipe goes, so follow a speed instead of a position
        target.speed_only = True
        target.x = robot.x
        target.y = robot.y
        target.speed_x, target.speed_y = forward_left_to_xy(
            speed, 0.0, self.pipe_direction
        )

    # Slowly go up or down until we're the right height above the pipe.
    def _keep_height(self, robot, target):
        if not self.measured_pipe_depths:
            return
        pipe_depth = float(np.median(self.measured_pipe_depths))
        camera_depth = pipe_depth - self.height_above_pipe
        depth = camera_depth + self.settings.bottom_camera_z

        highest = max(0.0, self.start_depth - MAX_DEPTH_CHANGE)
        lowest = min(self.settings.deepest_allowed, self.start_depth + MAX_DEPTH_CHANGE)
        depth = max(highest, min(lowest, depth))
        target.depth = move_toward(
            target.depth, depth, DEPTH_SPEED * robot.seconds_since_update
        )
