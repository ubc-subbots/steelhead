"""Check that straighten_image undoes a tilt of the robot and the bend of the lens."""

import math

import cv2
import numpy as np
import pytest
from steelhead_uwr.camera import (
    BOTTOM_CAMERA_DIRECTIONS,
    FRONT_CAMERA_DIRECTIONS,
    Camera,
    straighten_image,
)

ROWS, COLUMNS = 360, 640
FIELD_OF_VIEW = 97.6
PERFECT_LENS = [0.0] * 5
REAL_LENS = [-0.285612, 0.074357, 0.001040, 0.000544, -0.008095]

# Things around the robot, as (forward, left, up) in metres
POST_AHEAD = [(2.0, 0.5, height) for height in np.linspace(-0.6, 0.6, 400)]
PIPE_BELOW = [(forward, 0.2, -1.0) for forward in np.linspace(-0.5, 0.5, 400)]


# Draw points the way a robot sees them that leans and has a bent lens.
def take_picture(points, directions, distortion, roll, pitch):
    lean = cv2.Rodrigues(np.array([0.0, pitch, 0.0]))[0]
    lean = lean @ cv2.Rodrigues(np.array([roll, 0.0, 0.0]))[0]
    seen_by_camera = np.array(points) @ lean @ directions.T

    focal_length = COLUMNS / 2 / math.tan(math.radians(FIELD_OF_VIEW / 2))
    camera_matrix = np.array(
        [[focal_length, 0, COLUMNS / 2], [0, focal_length, ROWS / 2], [0, 0, 1.0]]
    )
    pixels, _ = cv2.projectPoints(
        seen_by_camera, np.zeros(3), np.zeros(3), camera_matrix, np.array(distortion)
    )
    image = np.zeros((ROWS, COLUMNS, 3), np.uint8)
    for column, row in pixels.reshape(-1, 2):
        cv2.circle(image, (round(column), round(row)), 2, (255, 255, 255), -1)
    return image


@pytest.mark.parametrize("lens", [PERFECT_LENS, REAL_LENS])
@pytest.mark.parametrize("roll", [-0.2, 0.0, 0.2])
@pytest.mark.parametrize("pitch", [-0.1, 0.0, 0.1])
@pytest.mark.parametrize(
    "points,directions",
    [(POST_AHEAD, FRONT_CAMERA_DIRECTIONS), (PIPE_BELOW, BOTTOM_CAMERA_DIRECTIONS)],
)
def test_straight_picture_looks_like_a_level_robot_took_it(
    points, directions, roll, pitch, lens
):
    image = take_picture(points, directions, lens, roll, pitch)
    straight = straighten_image(image, directions, FIELD_OF_VIEW, lens, roll, pitch)
    rows, columns = np.nonzero(straight[..., 0] > 128)

    # Both the post and the pipe run straight up in the picture
    assert columns.max() - columns.min() < 9
    camera = Camera.from_image(image, FIELD_OF_VIEW)
    forward, left, up = points[0]
    distance = forward if directions is FRONT_CAMERA_DIRECTIONS else -up
    expected_column = camera.centre_column - camera.focal_length * left / distance
    assert columns.mean() == pytest.approx(expected_column, abs=1.5)


def test_a_post_that_is_cut_off_still_runs_to_the_edge():
    image = np.zeros((ROWS, COLUMNS, 3), np.uint8)
    cv2.rectangle(image, (100, 0), (110, ROWS), (255, 255, 255), -1)
    straight = straighten_image(
        image, FRONT_CAMERA_DIRECTIONS, FIELD_OF_VIEW, PERFECT_LENS, 0.1, 0.0
    )
    assert straight[0].max() == 255 and straight[-1].max() == 255
