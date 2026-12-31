"""
Knows how our cameras see the world.

A lens bends straight lines, and a robot that leans makes everything else look tilted.
straighten_image undoes both, so the tasks never have to think about either.
"""

import math
from dataclasses import dataclass

import cv2
import numpy as np

# Which way the right side, the bottom and the middle of a picture point. Each one says
# how far forward, left and up that is, as seen from the robot
FRONT_CAMERA_DIRECTIONS = np.array([[0, -1, 0], [0, 0, -1], [1, 0, 0]], float)
BOTTOM_CAMERA_DIRECTIONS = np.array([[0, -1, 0], [-1, 0, 0], [0, 0, -1]], float)


# Knows how sizes and positions in an image relate to the real world.
@dataclass(frozen=True)
class Camera:
    focal_length: float  # pixels
    centre_column: float
    centre_row: float

    # Work out the camera from one of its images and how wide it can see.
    @classmethod
    def from_image(cls, image, field_of_view_deg):
        rows, columns = image.shape[:2]
        half_view = math.radians(field_of_view_deg) / 2.0
        focal_length = columns / 2.0 / math.tan(half_view)
        return cls(focal_length, columns / 2.0, rows / 2.0)

    # Get the distance to something, from its real size and how big it looks.
    def distance_to(self, real_size, size_in_pixels):
        return self.focal_length * real_size / size_in_pixels

    # Get the angle to something in this column, positive if it's to the left.
    def angle_to_column(self, column):
        return math.atan2(self.centre_column - column, self.focal_length)


# Redraw an image as if the robot was level and its lens was perfect.
#
# lens_distortion is what a camera calibration calls the distortion coefficients.
def straighten_image(
    image, camera_directions, field_of_view_deg, lens_distortion, roll, pitch
):
    rows, columns = image.shape[:2]
    camera = Camera.from_image(image, field_of_view_deg)
    camera_matrix = np.array(
        [
            [camera.focal_length, 0.0, camera.centre_column],
            [0.0, camera.focal_length, camera.centre_row],
            [0.0, 0.0, 1.0],
        ]
    )
    turn_level = camera_directions @ _tilt_matrix(roll, pitch) @ camera_directions.T
    from_columns, from_rows = cv2.initUndistortRectifyMap(
        camera_matrix,
        np.array(lens_distortion, float),
        turn_level,
        camera_matrix,
        (columns, rows),
        cv2.CV_32FC1,
    )

    # Where the camera saw nothing we repeat the edge of the image. That way a post that
    # is cut off by the edge still runs to the edge
    return cv2.remap(
        image,
        from_columns,
        from_rows,
        cv2.INTER_LINEAR,
        borderMode=cv2.BORDER_REPLICATE,
    )


# Get the matrix that turns directions seen by a tilted robot into level ones.
def _tilt_matrix(roll, pitch):
    cos_roll, sin_roll = math.cos(roll), math.sin(roll)
    cos_pitch, sin_pitch = math.cos(pitch), math.sin(pitch)
    return np.array(
        [
            [cos_pitch, sin_pitch * sin_roll, sin_pitch * cos_roll],
            [0.0, cos_roll, -sin_roll],
            [-sin_pitch, cos_pitch * sin_roll, cos_pitch * cos_roll],
        ]
    )
