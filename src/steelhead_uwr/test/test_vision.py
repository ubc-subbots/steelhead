from types import SimpleNamespace

import cv2
import numpy as np
import pytest
from steelhead_uwr.camera import Camera
from steelhead_uwr.geometry import (
    quaternion_to_roll_pitch_yaw,
    roll_pitch_yaw_to_quaternion,
)
from steelhead_uwr.steps import Settings
from steelhead_uwr.vision import (
    decode_image,
    find_tallest_bar,
    locate_pixels_below,
    measure_strip_width,
    remove_water_tint,
)

COLOURS = Settings().colours


# Build something that looks like a sensor_msgs Image.
def message(encoding, array):
    rows, columns = array.shape[:2]
    return SimpleNamespace(
        encoding=encoding,
        height=rows,
        width=columns,
        step=array.strides[0],
        data=array.tobytes(),
    )


def test_decode_image_formats_agree():
    image = np.zeros((20, 40, 3), np.uint8)
    image[:, 20:] = (200, 40, 30)
    yuyv = np.zeros((20, 40, 2), np.uint8)
    yuv = cv2.cvtColor(image, cv2.COLOR_RGB2YUV)
    yuyv[..., 0] = yuv[..., 0]
    yuyv[:, 0::2, 1], yuyv[:, 1::2, 1] = yuv[:, 0::2, 1], yuv[:, 0::2, 2]
    assert (decode_image(message("rgb8", image)) == image).all()
    assert (decode_image(message("bgr8", image[..., ::-1].copy())) == image).all()
    decoded = decode_image(message("yuv422_yuy2", yuyv)).astype(int)
    assert decoded[10, 30, 0] > 150 and decoded[10, 30, 1] < 90
    with pytest.raises(ValueError, match="mono8"):
        decode_image(message("mono8", image[..., 0].copy()))


def test_find_tallest_bar_ignores_squares_and_takes_both_ends_of_red():
    image = np.full((480, 640, 3), (170, 190, 200), np.uint8)
    cv2.rectangle(image, (300, 200), (344, 244), (170, 50, 40), -1)
    assert find_tallest_bar(image, COLOURS["red"]) is None
    cv2.rectangle(image, (100, 50), (116, 350), (170, 40, 50), -1)
    bar = find_tallest_bar(image, COLOURS["red"])
    assert bar.column == pytest.approx(108, abs=1)
    assert bar.fully_visible and bar.height == pytest.approx(300, abs=4)


# How much red, green and blue is left, from clear water to a green pool
WATERS = [(1.0, 1.0, 1.0), (0.5, 1.2, 1.6), (0.07, 0.7, 1.1), (0.4, 1.1, 0.7)]


@pytest.mark.parametrize("water", WATERS)
def test_colours_are_found_in_any_water(water):
    image = np.full((480, 640, 3), (120, 125, 130), np.uint8)
    cv2.rectangle(image, (100, 50), (116, 350), (170, 50, 40), -1)
    cv2.rectangle(image, (500, 50), (516, 350), (30, 100, 65), -1)
    cv2.rectangle(image, (300, 50), (303, 350), (30, 35, 40), -1)
    in_water = np.clip(image * np.array(water), 0, 255).astype(np.uint8)
    fixed = remove_water_tint(in_water)
    assert find_tallest_bar(fixed, COLOURS["red"]).column == pytest.approx(108, abs=1)
    assert find_tallest_bar(fixed, COLOURS["green"]).column == pytest.approx(508, abs=1)


def test_a_black_picture_stays_black():
    assert remove_water_tint(np.zeros((48, 64, 3), np.uint8)).max() == 0


@pytest.mark.parametrize("angle", [0, 20, 45, 90])
def test_strip_width_is_the_same_at_any_angle(angle):
    mask = np.zeros((480, 640), np.uint8)
    corners = cv2.boxPoints(((320, 240), (400, 19), angle))
    cv2.fillPoly(mask, [np.round(corners).astype(int)], 255)
    drawn = cv2.countNonZero(mask) / 400
    assert measure_strip_width(mask) == pytest.approx(drawn, abs=1.5)
    assert measure_strip_width(np.zeros_like(mask)) is None


def test_locate_pixels_below():
    camera = Camera(400.0, 320.0, 240.0)
    mask = np.zeros((480, 640), np.uint8)
    cv2.circle(mask, (320 - 100, 240 - 40), 6, 255, -1)
    points = locate_pixels_below(mask, camera, 2.0)
    assert points.mean(axis=0) == pytest.approx((0.2, 0.5), abs=0.01)


def test_quaternions_round_trip():
    angles = (0.2, -0.3, 2.5)
    assert quaternion_to_roll_pitch_yaw(
        *roll_pitch_yaw_to_quaternion(*angles)
    ) == pytest.approx(angles)
