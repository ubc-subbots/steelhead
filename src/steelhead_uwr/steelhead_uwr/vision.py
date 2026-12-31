"""
Finds the gate posts, wall marks, grid lines and pipe in camera images.

Images are RGB arrays. A mask is a black image that is white where we found something.
"""

from dataclasses import dataclass

import cv2
import numpy as np

# A bar has to be this tall compared with the image, and with its own width
MIN_BAR_HEIGHT_IN_IMAGE = 0.2
MIN_BAR_HEIGHT_PER_WIDTH = 4.0

# A bar that gets this close to the top or bottom of the image may be cut off (pixels)
IMAGE_EDGE = 3

HIGHEST_HUE = 180

# How bright each colour of the background gets once the tint of the water is gone
GREY = 128.0
MOST_BRIGHTENING = 40.0


# A tall upright bar in an image, such as a gate post. All in pixels.
@dataclass(frozen=True)
class Bar:
    column: float
    top: float
    bottom: float
    fully_visible: bool

    # How tall the bar looks.
    @property
    def height(self):
        return self.bottom - self.top


# Turn a ROS image message into an RGB array.
def decode_image(message):
    rows, columns = message.height, message.width
    data = np.frombuffer(message.data, np.uint8).reshape(rows, message.step)

    if message.encoding == "rgb8":
        return data[:, : columns * 3].reshape(rows, columns, 3)
    if message.encoding == "bgr8":
        blue_green_red = data[:, : columns * 3].reshape(rows, columns, 3)
        return blue_green_red[..., ::-1].copy()
    if message.encoding in ("yuv422_yuy2", "yuyv"):
        yuyv = data[:, : columns * 2].reshape(rows, columns, 2)
        return cv2.cvtColor(yuyv, cv2.COLOR_YUV2RGB_YUY2)
    raise ValueError(f"unsupported image encoding '{message.encoding}'")


# Make colours look like they do in clear water.
#
# Water makes everything blue or green, and also darker. Most of a picture is
# background, which would be grey without the water. So we find the change that turns
# the background grey again, and change the whole picture the same way.
def remove_water_tint(image):
    # There is very little red under water. Making it much brighter also makes its noise
    # much worse, so smooth that out first
    image = cv2.GaussianBlur(image, (3, 3), 0)

    some_pixels = image[::4, ::4].reshape(-1, 3)
    background = np.maximum(1.0, np.median(some_pixels, axis=0))  # red, green, blue
    brightening = np.minimum(MOST_BRIGHTENING, GREY / background)
    return np.clip(image * brightening, 0, 255).astype(np.uint8)


# Find all pixels of one colour.
#
# colour_limits is the lowest hue, saturation and value, then the highest ones.
def colour_mask(image, colour_limits):
    hsv_image = cv2.cvtColor(image, cv2.COLOR_RGB2HSV)
    low_hue, low_saturation, low_value = colour_limits[:3]
    high_hue, high_saturation, high_value = colour_limits[3:]

    def pixels_with_hue(lowest, highest):
        low = np.array([lowest, low_saturation, low_value])
        high = np.array([highest, high_saturation, high_value])
        return cv2.inRange(hsv_image, low, high)

    if low_hue <= high_hue:
        return pixels_with_hue(low_hue, high_hue)

    # Hue is a circle and red sits where it starts over, so red needs both ends
    return cv2.bitwise_or(
        pixels_with_hue(low_hue, HIGHEST_HUE), pixels_with_hue(0, high_hue)
    )


# Find the tallest upright bar of one colour, or None if there isn't one.
def find_tallest_bar(image, colour_limits):
    bars = _find_upright_bars(colour_mask(image, colour_limits))
    return max(bars, key=lambda bar: bar.height, default=None)


# Find thin dark upright lines, from left to right.
#
# min_contrast is how much darker than the wall a line has to be, from 0 to 255.
def find_grid_lines(image, min_contrast):
    grey_image = cv2.cvtColor(image, cv2.COLOR_RGB2GRAY)
    widest_line = np.ones((1, 21), np.uint8)
    how_much_darker = cv2.morphologyEx(grey_image, cv2.MORPH_BLACKHAT, widest_line)
    line_mask = (how_much_darker > min_contrast).astype(np.uint8) * 255
    return sorted(_find_upright_bars(line_mask), key=lambda line: line.column)


# Check whether there is one patch of a colour that is big enough.
def has_patch_of_colour(image, colour_limits, min_pixels):
    mask = colour_mask(image, colour_limits)
    label_count, _, stats, _ = cv2.connectedComponentsWithStats(mask)
    patch_areas = stats[1:, cv2.CC_STAT_AREA]  # the first one is the background
    return label_count > 1 and patch_areas.max() >= min_pixels


# Remove the patches from a mask that are shorter than this many pixels.
def keep_long_patches(mask, shortest_length):
    _, patch_of_pixel, stats, _ = cv2.connectedComponentsWithStats(mask)
    widths = stats[:, cv2.CC_STAT_WIDTH]
    heights = stats[:, cv2.CC_STAT_HEIGHT]
    is_long = np.hypot(widths, heights) >= shortest_length
    is_long[0] = False  # the background
    return mask * is_long[patch_of_pixel]


# Measure how wide a long strip looks, such as a pipe, whichever way it runs.
#
# Returns None if there is no clear strip.
def measure_strip_width(mask):
    # In the middle of the strip, the distance to its edge is half its width. The median
    # makes sure that corners and number plates don't matter.
    distance_to_edge = cv2.distanceTransform(mask, cv2.DIST_L2, 5)
    highest_nearby = cv2.dilate(distance_to_edge, np.ones((5, 5), np.uint8))
    is_middle = (distance_to_edge > 3.0) & (distance_to_edge >= highest_nearby - 1e-3)
    half_widths = distance_to_edge[is_middle]
    if half_widths.size <= 20:
        return None
    return 2.0 * float(np.median(half_widths)) - 0.5


# Work out where the white pixels of a mask are, for the camera that looks down.
#
# height is how far the camera is above the thing it sees. Returns a list of
# (forward, left) distances from the camera, in the same unit as height.
def locate_pixels_below(mask, camera, height):
    # One in four rows and columns is plenty, and a lot faster
    spacing = 4
    rows, columns = np.nonzero(mask[::spacing, ::spacing])

    size_of_one_pixel = height / camera.focal_length
    forward = (camera.centre_row - rows * spacing) * size_of_one_pixel
    left = (camera.centre_column - columns * spacing) * size_of_one_pixel
    return np.stack([forward, left], axis=1)


# Find all patches in a mask that are tall and thin.
def _find_upright_bars(mask):
    close_small_gaps = np.ones((9, 3), np.uint8)
    mask = cv2.morphologyEx(mask, cv2.MORPH_CLOSE, close_small_gaps)
    label_count, _, stats, centres = cv2.connectedComponentsWithStats(mask)
    image_height = mask.shape[0]

    bars = []
    for label in range(1, label_count):  # label 0 is the background
        _, top, width, height, _ = stats[label]
        bottom = top + height
        is_tall = height >= MIN_BAR_HEIGHT_IN_IMAGE * image_height
        is_thin = height >= MIN_BAR_HEIGHT_PER_WIDTH * width
        if is_tall and is_thin:
            fully_visible = top > IMAGE_EDGE and bottom < image_height - IMAGE_EDGE
            column = centres[label][0]
            bars.append(Bar(float(column), float(top), float(bottom), fully_visible))
    return bars
