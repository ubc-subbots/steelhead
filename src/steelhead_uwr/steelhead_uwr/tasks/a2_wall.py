"""
A2: film the pier wall from the green mark to the red mark.

The robot faces the wall and slides to the right, until the red mark is on the left side
of the picture. The grid lines on the wall are 0.5 m apart, so the closer together they
look, the farther away we are.
"""

from collections import deque

import numpy as np

from steelhead_uwr.camera import Camera
from steelhead_uwr.geometry import (
    forward_left_to_xy,
    move_toward,
    xy_to_forward_left,
)
from steelhead_uwr.steps import FRONT_CAMERA, Hold, Step, StepFailed
from steelhead_uwr.vision import find_grid_lines, find_tallest_bar

# Where the red mark is in the picture when we stop (0 = left edge, 1 = right edge)
RED_MARK_STOP_POSITION = 0.15

# The picture has to show the whole height of the wall, and this much more. If it
# doesn't, we stay farther away (metres)
SPACE_ABOVE_AND_BELOW = 0.2

SECONDS_TO_FIND_GREEN = 2.0

# How far and how fast we may move toward the wall or away from it
MAX_CORRECTION = 0.6  # m
CORRECTION_SPEED = 0.1  # m/s

# Ignore a measured distance that is this much off from what we expect (0.3 is 30%)
MAX_SURPRISE = 0.3


# Start square to the wall, with the green mark in view and the red one not.
def steps(settings):
    return [
        SlideAlongWall(settings, distance_to_wall=1.3),
        Hold(settings, seconds=3.0),
    ]


# Slide to the right along the wall, always staying equally far away from it.
class SlideAlongWall(Step):
    name = "slide along wall"
    camera = FRONT_CAMERA
    time_limit = 90.0

    def __init__(self, settings, distance_to_wall=1.3, speed=0.2):
        super().__init__(settings)
        self.wanted_distance = distance_to_wall
        self.longest_slide = settings.wall_length
        self.speed = speed

        self.saw_green_mark = False
        self.reached_red_mark = False
        self.distance_slid = 0.0
        self.moved_closer = 0.0  # negative if we moved away from the wall
        self.wanted_corrections = deque(maxlen=10)
        self.last_distance = None

    # Remember where we start. We keep facing the same way the whole time.
    def start(self, robot, target):
        self.wall_direction = target.yaw
        self.start_x = target.x
        self.start_y = target.y

    # Slide right until the red mark is on the left side of the picture.
    def update(self, robot, target):
        if robot.new_image is not None:
            self._look_at_wall(robot)

        if not self.saw_green_mark and self.seconds_running > SECONDS_TO_FIND_GREEN:
            raise StepFailed("start with the green mark in view and the red one not")

        is_sliding = self.saw_green_mark and not self.reached_red_mark
        if is_sliding and robot.keeps_up_with(target):
            self.distance_slid += self.speed * robot.seconds_since_update
            if self.distance_slid > self.longest_slide:
                raise StepFailed("red end mark not found")

        self._correct_distance(robot.seconds_since_update)

        x, y = forward_left_to_xy(
            self.moved_closer, -self.distance_slid, self.wall_direction
        )
        target.move_to(self.start_x + x, self.start_y + y, robot.seconds_since_update)
        return self.reached_red_mark and robot.has_reached(target)

    # Check which marks we can see and how far away the wall is.
    def _look_at_wall(self, robot):
        image = robot.new_image
        self._fit_wall_in_picture(image)
        green_mark = find_tallest_bar(image, self.settings.colours["green"])
        red_mark = find_tallest_bar(image, self.settings.colours["red"])

        if green_mark and not red_mark:
            self.saw_green_mark = True
        if self.saw_green_mark and red_mark and not green_mark:
            image_width = image.shape[1]
            if red_mark.column / image_width < RED_MARK_STOP_POSITION:
                self.reached_red_mark = True

        marks = [mark for mark in (green_mark, red_mark) if mark]
        distance = self._measure_distance(image, marks)
        if distance:
            self.measurement = f"wall {distance:.2f} m in front of the camera"
            self._remember_correction(distance, robot)

    # Make sure we stay far enough away, and may slide far enough.
    def _fit_wall_in_picture(self, image):
        image_height, image_width = image.shape[:2]
        camera = Camera.from_image(image, self.settings.front_camera_fov_deg)

        height_to_show = self.settings.wall_height + SPACE_ABOVE_AND_BELOW
        closest_distance = camera.distance_to(height_to_show, image_height)
        self.wanted_distance = max(self.wanted_distance, closest_distance)

        # At the start the green mark can be on the right side of the picture, and at
        # the end the red one is on the left. So we may slide the length of the wall and
        # one more picture
        picture_width = image_width * self.wanted_distance / camera.focal_length
        self.longest_slide = self.settings.wall_length + picture_width

    # Get the distance to the wall in metres, or None if we can't tell.
    def _measure_distance(self, image, marks):
        camera = Camera.from_image(image, self.settings.front_camera_fov_deg)
        lines = find_grid_lines(image, self.settings.line_contrast)
        lines = [line for line in lines if not self._belongs_to_mark(line, marks)]
        self.pixels_to_show = [(bar.column, bar.top) for bar in marks + lines]

        distance_from_marks = self._distance_from_marks(camera, marks)
        expected = distance_from_marks or self.last_distance or self.wanted_distance
        distance_from_lines = self._distance_from_lines(camera, lines, expected)

        distance = distance_from_lines or distance_from_marks
        if distance:
            self.last_distance = distance
        return distance

    # Check for the dark edge of a coloured mark, which can look like a line.
    def _belongs_to_mark(self, line, marks):
        return any(
            abs(line.column - mark.column) <= 0.1 * mark.height for mark in marks
        )

    # The marks are as tall as the wall, so their height tells us the distance.
    def _distance_from_marks(self, camera, marks):
        heights = [mark.height for mark in marks if mark.fully_visible]
        if not heights:
            return None
        return camera.distance_to(self.settings.wall_height, max(heights))

    # The space between two grid lines also tells us the distance.
    def _distance_from_lines(self, camera, lines, expected):
        distances = []
        for line, next_line in zip(lines, lines[1:]):
            space = max(1.0, next_line.column - line.column)
            distance = camera.distance_to(self.settings.wall_grid, space)
            # If we miss a line, the space looks twice as wide and the distance is wrong
            if abs(distance - expected) < MAX_SURPRISE * expected:
                distances.append(distance)
        return float(np.median(distances)) if distances else None

    # Work out how much closer than at the start we should be.
    def _remember_correction(self, distance, robot):
        already_closer, _ = xy_to_forward_left(
            robot.x - self.start_x, robot.y - self.start_y, self.wall_direction
        )
        self.wanted_corrections.append(already_closer + distance - self.wanted_distance)

    # Drift slowly toward the right distance from the wall.
    def _correct_distance(self, seconds):
        if not self.wanted_corrections:
            return
        correction = float(np.median(self.wanted_corrections))
        correction = max(-MAX_CORRECTION, min(MAX_CORRECTION, correction))
        self.moved_closer = move_toward(
            self.moved_closer, correction, CORRECTION_SPEED * seconds
        )
