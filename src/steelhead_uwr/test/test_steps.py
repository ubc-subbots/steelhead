"""Run the steps with a simple robot model and drawn camera images."""

import math
from dataclasses import replace

import cv2
import numpy as np
import pytest
from steelhead_uwr.geometry import forward_left_to_xy, xy_to_forward_left
from steelhead_uwr.steps import (
    Dive,
    Move,
    RobotState,
    Route,
    Settings,
    StepFailed,
    Turn,
)
from steelhead_uwr.tasks import ROUTES, a1_gate_hard_coded, a2_wall_hard_coded
from steelhead_uwr.tasks.a1_gate import DriveThroughGate
from steelhead_uwr.tasks.a2_wall import SlideAlongWall
from steelhead_uwr.tasks.a3_pipeline import FollowPipeline
from steelhead_uwr.vision import find_tallest_bar

SETTINGS = Settings()
DT = 0.05
ROWS, COLUMNS = 480, 640
FOCAL = COLUMNS / 2.0 / math.tan(math.radians(SETTINGS.front_camera_fov_deg) / 2.0)
WATER = (170, 190, 200)
RED, GREEN, YELLOW = (170, 50, 40), (30, 100, 65), (220, 180, 40)
BLACK = (30, 30, 30)


# A robot that follows the target with a short delay.
class Robot:
    def __init__(self, x=0.0, y=0.0, depth=3.2, yaw=0.0):
        self.x, self.y, self.depth, self.yaw = x, y, depth, yaw
        self.path = []

    # Run a route to the end.
    def run(self, steps, draw=None, seconds=200.0):
        route = Route(steps)
        for number in range(int(seconds / DT)):
            state = RobotState(DT, self.x, self.y, self.depth, 0.0, 0.0, self.yaw)
            if draw and number % 2 == 0:
                state.new_image = draw(self)
            target = route.update(state)
            if route.finished:
                return route
            self.x += DT * (target.speed_x + 1.2 * (target.x - self.x))
            self.y += DT * (target.speed_y + 1.2 * (target.y - self.y))
            self.depth += DT * (target.depth - self.depth)
            turn = math.remainder(target.yaw - self.yaw, 2.0 * math.pi)
            self.yaw += DT * 3.0 * turn
            self.path.append((self.x, self.y))
        raise AssertionError("route did not finish")


# Draw upright bars given as (x, y, bottom height, top height, width, colour).
def draw_bars(robot, bars, rows=ROWS, focal=FOCAL):
    image = np.full((rows, COLUMNS, 3), WATER, np.uint8)
    for x, y, bottom, top, width, colour in bars:
        ahead, left = xy_to_forward_left(x - robot.x, y - robot.y, robot.yaw)
        ahead -= SETTINGS.front_camera_x
        if ahead < 0.1:
            continue
        height = SETTINGS.pool_depth - robot.depth
        u = COLUMNS / 2 - focal * left / ahead
        half = max(1.0, focal * width / ahead / 2.0)
        ends = [rows / 2 - focal * (z - height) / ahead for z in (top, bottom)]
        corners = [(round(u - half), round(ends[0])), (round(u + half), round(ends[1]))]
        cv2.rectangle(image, *corners, colour, -1)
    return image


# Return a function that draws a gate standing across the x axis.
def gate_view(x, y, red_y=0.965):
    posts = [
        (x, y + red_y, 0.0, 1.45, 0.027, RED),
        (x, y - red_y, 0.0, 1.45, 0.027, GREEN),
    ]
    return lambda robot: draw_bars(robot, posts)


# Draw the edge marks and grid lines of a wall along the x axis at y = 0.
def wall_view(robot, rows=ROWS, focal=FOCAL):
    lines = [(0.5 * column, 0.0, 0.6, 1.6, 0.01, BLACK) for column in range(1, 6)]
    marks = [(0.03, 0.0, 0.6, 1.6, 0.06, GREEN), (2.97, 0.0, 0.6, 1.6, 0.06, RED)]
    return draw_bars(robot, lines + marks, rows, focal)


# Return a function that draws a pipe through the corners, with a green start.
def pipe_view(corners, pipe_height=SETTINGS.pipe_height):
    corners = np.array(corners, float)

    def draw(robot):
        lens = forward_left_to_xy(SETTINGS.bottom_camera_x, 0.0, robot.yaw)
        lens_depth = robot.depth - SETTINGS.bottom_camera_z
        height = SETTINGS.pool_depth - pipe_height - lens_depth
        image = np.full((ROWS, COLUMNS, 3), WATER, np.uint8)
        start = corners[0] + 0.1 * (corners[1] - corners[0]) / math.dist(*corners[:2])
        # OpenCV draws a line of even thickness one pixel wider
        width = 2 * round((FOCAL * SETTINGS.pipe_diameter / height - 1.0) / 2.0)
        for points, colour in ((corners, YELLOW), ([corners[0], start], GREEN)):
            pixels = []
            for x, y in points:
                ahead, left = xy_to_forward_left(
                    x - robot.x - lens[0], y - robot.y - lens[1], robot.yaw
                )
                pixels.append(
                    (
                        round(COLUMNS / 2 - FOCAL * left / height),
                        round(ROWS / 2 - FOCAL * ahead / height),
                    )
                )
            cv2.polylines(image, [np.array(pixels)], False, colour, width)
        return image

    return draw


# Paint over a piece of the pipe between two points.
def cover(image, robot, points, width, colour):
    lens = forward_left_to_xy(SETTINGS.bottom_camera_x, 0.0, robot.yaw)
    lens_depth = robot.depth - SETTINGS.bottom_camera_z
    height = SETTINGS.pool_depth - SETTINGS.pipe_height - lens_depth
    (start_x, start_y), (end_x, end_y) = points
    length = math.dist(*points)
    side_x = -(end_y - start_y) / length * width / 2.0
    side_y = (end_x - start_x) / length * width / 2.0
    corners = []
    for x, y in (
        (start_x + side_x, start_y + side_y),
        (end_x + side_x, end_y + side_y),
        (end_x - side_x, end_y - side_y),
        (start_x - side_x, start_y - side_y),
    ):
        ahead, left = xy_to_forward_left(
            x - robot.x - lens[0], y - robot.y - lens[1], robot.yaw
        )
        column = round(COLUMNS / 2 - FOCAL * left / height)
        corners.append((column, round(ROWS / 2 - FOCAL * ahead / height)))
    cv2.fillPoly(image, [np.array(corners)], colour)


def test_move_is_relative_to_heading():
    robot = Robot(x=1.0, y=2.0, yaw=math.pi / 2.0)
    robot.run([Move(SETTINGS, forward=2.0, left=0.5)])
    assert (robot.x, robot.y) == pytest.approx((0.5, 4.0), abs=0.12)


def test_square_returns_to_start():
    robot = Robot()
    sides = [(Move(SETTINGS, forward=1.0), Turn(SETTINGS, right=90)) for _ in range(4)]
    robot.run([step for side in sides for step in side])
    assert (robot.x, robot.y) == pytest.approx((0.0, 0.0), abs=0.12)
    assert math.cos(robot.yaw) == pytest.approx(1.0, abs=0.01)


def test_dive_uses_height_and_stays_off_the_floor():
    robot = Robot(depth=0.0)
    robot.run([Dive(SETTINGS, height_above_floor=0.8)])
    assert robot.depth == pytest.approx(3.2, abs=0.11)
    robot.run([Dive(SETTINGS, height_above_floor=0.0)])
    assert robot.depth < SETTINGS.deepest_allowed + 0.01


@pytest.mark.parametrize("offset", [-0.9, -0.4, 0.0, 0.4, 0.9])
@pytest.mark.parametrize("turned", [-8.0, 0.0, 8.0])
def test_gate_is_crossed_near_the_middle(offset, turned):
    robot = Robot(yaw=math.radians(turned))
    robot.run([DriveThroughGate(SETTINGS)], gate_view(2.5, offset))
    crossing = [y for x, y in robot.path if abs(x - 2.5) < 0.05]
    assert crossing and max(abs(y - offset) for y in crossing) < 0.35
    assert robot.x > 3.2


def test_gate_from_the_other_side_has_red_on_the_right():
    robot = Robot()
    robot.run(
        [DriveThroughGate(SETTINGS, red_post_side="right")], gate_view(2.5, 0.3, -0.965)
    )
    crossing = [y for x, y in robot.path if abs(x - 2.5) < 0.05]
    assert max(abs(y - 0.3) for y in crossing) < 0.2


@pytest.mark.parametrize("distance", [1.6, 2.1, 2.6])
def test_return_goes_as_far_as_the_gate_run_came_from(distance):
    settings = replace(SETTINGS)
    outward = Robot(depth=0.0)
    outward.run(ROUTES["gate"](settings), gate_view(distance, 0.0))
    assert settings.distance_to_gate == pytest.approx(distance, abs=0.1)

    back = Robot(x=distance + 2.0, depth=3.0)
    back.run(ROUTES["return"](settings), gate_view(distance, 0.0))
    assert (back.x, back.y) == pytest.approx((0.0, 0.0), abs=0.2)
    assert settings.distance_to_gate == pytest.approx(distance, abs=0.1)


def test_missing_gate_fails_in_place():
    robot = Robot()
    with pytest.raises(StepFailed, match="gate not found"):
        robot.run([DriveThroughGate(SETTINGS)], lambda _: draw_bars(robot, []))
    assert math.hypot(robot.x, robot.y) < 0.2


def test_hard_coded_gate_needs_no_camera():
    robot = Robot(depth=0.0)
    robot.run(a1_gate_hard_coded.steps(SETTINGS))
    assert (robot.x, robot.y) == pytest.approx((2.8, 0.0), abs=0.12)
    assert robot.depth == pytest.approx(3.2, abs=0.11)


def test_hard_coded_wall_slides_right_without_a_camera():
    robot = Robot(yaw=math.pi / 2.0)
    robot.run(a2_wall_hard_coded.steps(SETTINGS))
    assert (robot.x, robot.y) == pytest.approx((2.9, 0.0), abs=0.12)


@pytest.mark.parametrize("start", [1.1, 1.3, 1.66])
@pytest.mark.parametrize("turned", [-5.0, 0.0, 5.0])
def test_wall_ends_with_red_on_the_left_and_keeps_its_distance(start, turned):
    y = -start - SETTINGS.front_camera_x
    robot = Robot(x=0.9, y=y, depth=2.9, yaw=math.radians(90.0 + turned))
    robot.run([SlideAlongWall(SETTINGS)], wall_view)
    red = find_tallest_bar(wall_view(robot), SETTINGS.colours["red"])
    assert 0.05 < red.column / COLUMNS < 0.2
    settled = [-y - SETTINGS.front_camera_x for x, y in robot.path if x > 1.7]
    # A crooked robot only sees the nearer or farther side of the wall near the end
    limit = 0.17 if turned else 0.05
    assert max(abs(distance - 1.3) for distance in settled) < limit


@pytest.mark.parametrize("field_of_view", [69.0, 80.0, 97.6])
def test_wall_fits_in_the_picture_of_any_camera(field_of_view):
    settings = replace(SETTINGS, front_camera_fov_deg=field_of_view)
    focal = COLUMNS / 2.0 / math.tan(math.radians(field_of_view / 2.0))
    robot = Robot(x=0.2, y=-1.3 - 0.24, depth=2.9, yaw=math.pi / 2.0)
    robot.run([SlideAlongWall(settings)], lambda r: wall_view(r, 360, focal))
    red = find_tallest_bar(wall_view(robot, 360, focal), settings.colours["red"])
    assert red.fully_visible
    assert 0.05 < red.column / COLUMNS < 0.2


def test_wall_that_never_ends_stops_the_run():
    robot = Robot(x=0.9, y=-1.3 - 0.24, depth=2.9, yaw=math.pi / 2.0)
    green_mark = [(0.03, 0.0, 0.6, 1.6, 0.06, GREEN)]
    with pytest.raises(StepFailed, match="red end mark not found"):
        robot.run([SlideAlongWall(SETTINGS)], lambda r: draw_bars(r, green_mark))
    assert robot.x < 0.9 + 3.0 + 2.5


def test_wall_distance_comes_from_the_lines_without_a_mark():
    wall = SlideAlongWall(SETTINGS)
    robot = Robot(x=1.5, y=-1.5 - SETTINGS.front_camera_x, depth=2.9, yaw=math.pi / 2.0)
    lines = [(0.5 * column, 0.0, 0.6, 1.6, 0.01, BLACK) for column in range(1, 6)]
    distance = wall._measure_distance(draw_bars(robot, lines), [])
    assert distance == pytest.approx(1.5, abs=0.05)
    # Without line 3, one space looks twice as wide and must not count
    del lines[2]
    distance = wall._measure_distance(draw_bars(robot, lines), [])
    assert distance == pytest.approx(1.5, abs=0.05)


def test_wall_needs_the_green_mark():
    robot = Robot(x=1.5, y=-1.0, depth=2.9, yaw=math.pi / 2.0)
    with pytest.raises(StepFailed, match="green mark"):
        robot.run([SlideAlongWall(SETTINGS)], wall_view)


@pytest.mark.parametrize("side", [-1.0, 1.0])
@pytest.mark.parametrize("offset", [-0.2, 0.2])
def test_pipeline_follows_the_bend_either_way(side, offset):
    corners = [(0.0, 0.0), (4.0, 0.0), (4.0, 3.0 * side)]
    robot = Robot(x=-0.05, y=offset, depth=2.5)
    route = robot.run([FollowPipeline(SETTINGS)], pipe_view(corners))
    assert not route.target.speed_only
    lens = forward_left_to_xy(SETTINGS.bottom_camera_x, 0.0, robot.yaw)
    end = (robot.x + lens[0], robot.y + lens[1])
    assert math.dist(end, (4.0, 3.2 * side)) < 0.25
    settled = [(x, y) for x, y in robot.path if 1.5 < x < 3.0]
    assert max(abs(y) for _, y in settled) < 0.1


def test_pipeline_route_ends_past_the_valve():
    robot = Robot(depth=2.5)
    draw = pipe_view([(0.0, 0.0), (4.0, 0.0), (4.0, -3.0)])
    robot.run(ROUTES["pipeline"](SETTINGS), draw)
    lens = forward_left_to_xy(SETTINGS.bottom_camera_x, 0.0, robot.yaw)
    # The valve is at the end of the pipe and has to be behind the camera, but in view
    assert 0.2 < -3.0 - (robot.y + lens[1]) < 0.55
    assert robot.x == pytest.approx(4.0, abs=0.1)


@pytest.mark.parametrize("faulty_joint", range(6))
@pytest.mark.parametrize("joint_length", [0.10, 0.16])
def test_pipeline_does_not_stop_at_a_joint(faulty_joint, joint_length):
    corners = [(0.0, 0.0), (4.0, 0.0), (4.0, -3.0)]
    draw_pipe = pipe_view(corners)

    def point_on_pipe(distance):
        return (distance, 0.0) if distance < 4.0 else (4.0, 4.0 - distance)

    def draw(robot):
        image = draw_pipe(robot)
        for number, middle in enumerate((0.68, 2.0, 3.32, 4.8, 5.7, 6.6)):
            start = middle - joint_length / 2.0
            end = middle + joint_length / 2.0
            joint = (point_on_pipe(start), point_on_pipe(end))
            cover(image, robot, joint, 0.07, BLACK)
            if number == faulty_joint:
                red_band = (point_on_pipe(end), point_on_pipe(end + 0.1))
                cover(image, robot, red_band, 0.054, RED)
        return image

    robot = Robot(x=-0.05, depth=2.5)
    robot.run([FollowPipeline(SETTINGS)], draw)
    lens = forward_left_to_xy(SETTINGS.bottom_camera_x, 0.0, robot.yaw)
    assert robot.y + lens[1] < -3.0


@pytest.mark.parametrize("socket", [(3.5, -3.0), (4.4, -3.3), (4.0, -3.5)])
def test_pipeline_ignores_the_socket_next_to_the_valve(socket):
    draw_pipe = pipe_view([(0.0, 0.0), (4.0, 0.0), (4.0, -3.0)])
    left_side = (socket[0] - 0.04, socket[1])
    right_side = (socket[0] + 0.04, socket[1])

    def draw(robot):
        image = draw_pipe(robot)
        cover(image, robot, (left_side, right_side), 0.08, YELLOW)
        return image

    robot = Robot(depth=2.5)
    robot.run(ROUTES["pipeline"](SETTINGS), draw)
    lens = forward_left_to_xy(SETTINGS.bottom_camera_x, 0.0, robot.yaw)
    assert 0.2 < -3.0 - (robot.y + lens[1]) < 0.55
    assert robot.x == pytest.approx(4.0, abs=0.1)


@pytest.mark.parametrize("pipe_height", [0.1, 0.3, 0.5])
def test_pipeline_keeps_its_height_above_a_pipe_of_any_height(pipe_height):
    corners = [(0.0, 0.0), (4.0, 0.0), (4.0, -3.0)]
    robot = Robot(x=-0.05, y=0.0, depth=2.3)
    robot.run(
        [FollowPipeline(SETTINGS, height_above_pipe=1.0)],
        pipe_view(corners, pipe_height),
    )
    lens_height = SETTINGS.pool_depth - robot.depth + SETTINGS.bottom_camera_z
    assert lens_height - pipe_height == pytest.approx(1.0, abs=0.1)


def test_pipeline_never_goes_far_from_its_first_depth():
    corners = [(0.0, 0.0), (4.0, 0.0), (4.0, -3.0)]
    robot = Robot(x=-0.05, y=0.0, depth=2.5)
    robot.run([FollowPipeline(SETTINGS, height_above_pipe=0.3)], pipe_view(corners))
    assert robot.depth == pytest.approx(3.0, abs=0.05)


def test_pipeline_fails_when_the_pipe_stops_early():
    robot = Robot(x=0.0, y=0.0, depth=2.5)
    with pytest.raises(StepFailed, match="lost the pipe"):
        robot.run([FollowPipeline(SETTINGS)], pipe_view([(0.0, 0.0), (2.0, 0.0)]))


def test_losing_the_camera_stops_the_run():
    draw = pipe_view([(0.0, 0.0), (4.0, 0.0)])
    robot = Robot(x=-0.05, depth=2.5)
    with pytest.raises(StepFailed, match="no new images"):
        robot.run([FollowPipeline(SETTINGS)], lambda r: draw(r) if r.x < 1.0 else None)
    assert robot.x < 1.5


@pytest.mark.parametrize("name", ROUTES)
def test_every_task_can_start_again(name):
    first, second = ROUTES[name](SETTINGS), ROUTES[name](SETTINGS)
    assert [step.name for step in first] == [step.name for step in second]
    assert not set(map(id, first)) & set(map(id, second))
