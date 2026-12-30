import math
import time
from collections import deque

import cv2
import numpy as np
import rclpy
from geometry_msgs.msg import PoseStamped
from nav_msgs.msg import Odometry, Path
from rclpy.node import Node
from rclpy.qos import DurabilityPolicy, QoSProfile, ReliabilityPolicy
from sensor_msgs.msg import Image

from steelhead_interfaces.msg import ControlMode

# UAE competition pool & course geometry in odom (FLU, meters).
POOL_X_MIN = -1.3
POOL_X_MAX = 8.7
POOL_Y_MIN = -1.3
POOL_Y_MAX = 4.7
POOL_CENTER_X = 3.7
POOL_CENTER_Y = 1.7
POOL_DEPTH_M = 4.0

LAUNCH_HALF_SIZE = 1.0125
GATE_X = 1.8
GATE_Y_HALF = 0.9635

PIER_START = (-0.8, 4.35)
PIER_END = (2.2, 4.35)
PIER_DAMAGE_POINTS = [
    (-0.05, 4.35),
    (0.45, 4.35),
    (0.95, 4.35),
    (1.45, 4.35),
    (1.922, 4.35),
]
HULL_START = (2.8, 4.35)
HULL_END = (3.8, 4.35)

GRID_X0 = 3.3
GRID_Y0 = -0.85
GRID_SIZE = 3.0
GRID_CELLS = 3

PROPS = [
    ("toolbox", 3.8, 1.65, (80, 165, 255)),
    ("pipe", 4.8, 1.65, (0, 215, 255)),
    ("buoy", 4.8, 0.65, (60, 80, 255)),
    ("can", 4.8, -0.35, (235, 195, 80)),
    ("anchor", 5.8, 0.65, (185, 190, 195)),
]

PIPELINE_POINTS = [(4.3, 3.9), (8.3, 3.9), (8.3, 0.9)]
VALVE_POS = (8.3, 0.9)
SOCKET_POS = (7.8, 0.9)

MODE_STYLES = {
    0: ("MANUAL", (60, 165, 255)),
    1: ("ASSISTED", (110, 210, 80)),
    2: ("AUTO", (235, 110, 215)),
    3: ("ESTOP", (65, 65, 245)),
}

# BGR palette styled after GTA V radar.
COLOR_OUTSIDE = (22, 26, 32)
COLOR_WATER = (56, 42, 28)
COLOR_GRID = (74, 58, 42)
COLOR_WALL = (195, 205, 215)
COLOR_LAUNCH_FILL = (60, 120, 68)
COLOR_LAUNCH_BORDER = (165, 225, 175)
COLOR_GATE_BAR = (210, 218, 224)
COLOR_GREEN = (75, 195, 65)
COLOR_RED = (55, 65, 235)
COLOR_PIER = (225, 230, 235)
COLOR_HULL = (115, 125, 138)
COLOR_SEARCH_GRID = (155, 170, 180)
COLOR_PIPELINE = (0, 210, 255)
COLOR_VALVE = (30, 140, 255)
COLOR_SOCKET = (170, 135, 255)
COLOR_TRAIL = (235, 190, 75)
COLOR_ROUTE = (235, 95, 215)
COLOR_ROUTE_OUTLINE = (95, 25, 85)
COLOR_HUD_BG = (16, 19, 24)
COLOR_HUD_DIVIDER = (52, 60, 72)
COLOR_TEXT = (232, 238, 244)
COLOR_TEXT_DIM = (148, 160, 174)


def _quat_to_yaw(x, y, z, w):
    """Extract yaw angle (radians) from a unit quaternion."""
    siny_cosp = 2.0 * (w * z + x * y)
    cosy_cosp = 1.0 - 2.0 * (y * y + z * z)
    return math.atan2(siny_cosp, cosy_cosp)


def _clamp_int_pt(pt, limit=16000):
    """Clamp floating-point pixel coordinates to safe int range for OpenCV."""
    u = round(max(-limit, min(limit, pt[0])))
    v = round(max(-limit, min(limit, pt[1])))
    return (u, v)


def _clamp_to_rim(pt, width, map_h, margin=16):
    """Clamp a pixel point onto the inner radar rectangle along its ray from center."""
    cx = width * 0.5
    cy = map_h * 0.5
    dx = pt[0] - cx
    dy = pt[1] - cy
    half_w = max(1.0, width * 0.5 - margin)
    half_h = max(1.0, map_h * 0.5 - margin)
    scale = max(abs(dx) / half_w, abs(dy) / half_h, 1.0)
    return (round(cx + dx / scale), round(cy + dy / scale))


class CourseMinimapRenderer:
    """Renders a GTA V-style radar image of the UAE competition course."""

    def __init__(
        self,
        width=480,
        height=480,
        hud_height=64,
        pixels_per_meter=52.0,
        heading_up=True,
        show_labels=True,
        show_props=True,
    ):
        """Initialize minimap renderer geometry and styling options."""
        self.width = max(160, int(width))
        self.height = max(160, int(height))
        self.hud_height = max(0, min(self.height // 2, int(hud_height)))
        self.map_h = self.height - self.hud_height
        self.ppm = max(5.0, float(pixels_per_meter))
        self.heading_up = bool(heading_up)
        self.show_labels = bool(show_labels)
        self.show_props = bool(show_props)

    def render(
        self,
        robot_pose=None,
        trail=(),
        goal_pos=None,
        path_points=(),
        active_mode=None,
    ):
        """
        Render a BGR image frame of the minimap.

        :param robot_pose: Optional (x, y, z, yaw) tuple in odom FLU coordinates.
        :param trail: Iterable of (x, y) breadcrumb points.
        :param goal_pos: Optional (x, y, z) active waypoint target.
        :param path_points: Iterable of (x, y) active waypoint path points.
        :param active_mode: Optional integer ControlMode value (0..3).
        :return: numpy uint8 array of shape (height, width, 3) in BGR order.
        """
        has_odom = robot_pose is not None
        rx, ry, rz, yaw = robot_pose if has_odom else (0.0, 0.0, 0.0, 0.0)

        canvas = np.full((self.height, self.width, 3), COLOR_OUTSIDE, dtype=np.uint8)
        map_view = canvas[: self.map_h, :]

        self._draw_pool(map_view, rx, ry, yaw)
        self._draw_launch_zone(map_view, rx, ry, yaw)
        self._draw_search_grid(map_view, rx, ry, yaw)
        self._draw_pier_and_hull(map_view, rx, ry, yaw)
        self._draw_gate(map_view, rx, ry, yaw)
        self._draw_pipeline(map_view, rx, ry, yaw)
        self._draw_trail(map_view, trail, rx, ry, yaw)
        self._draw_route(map_view, path_points, rx, ry, yaw)
        self._draw_home_badge(map_view, rx, ry, yaw)
        self._draw_goal_blip(map_view, goal_pos, rx, ry, yaw)
        self._draw_robot(map_view, rx, ry, yaw)
        self._draw_compass_blip(map_view, yaw)
        self._draw_radar_frame(map_view, has_odom)

        if self.hud_height > 0:
            self._draw_hud(canvas, has_odom, rx, ry, rz, yaw, goal_pos, active_mode)

        return canvas

    def _world_to_pixel(self, wx, wy, rx, ry, yaw):
        """Project odom (wx, wy) coordinates into map viewport pixel (u, v)."""
        if self.heading_up:
            cx = self.width * 0.5
            cy = self.map_h * 0.56
            dx = wx - rx
            dy = wy - ry
            cos_y = math.cos(yaw)
            sin_y = math.sin(yaw)
            fwd = dx * cos_y + dy * sin_y
            left = -dx * sin_y + dy * cos_y
            return (cx - left * self.ppm, cy - fwd * self.ppm)

        ppm = min(self.width / 11.6, self.map_h / 7.6)
        u = self.width * 0.5 + (wx - POOL_CENTER_X) * ppm
        v = self.map_h * 0.5 - (wy - POOL_CENTER_Y) * ppm
        return (u, v)

    def _in_view(self, pt, margin=8):
        """Return True if pixel point lies within the map viewport."""
        return (
            margin <= pt[0] <= self.width - margin
            and margin <= pt[1] <= self.map_h - margin
        )

    def _draw_pool(self, img, rx, ry, yaw):
        """Draw pool water fill, 1m grid lines, and crisp outer wall border."""
        corners = [
            (POOL_X_MIN, POOL_Y_MIN),
            (POOL_X_MAX, POOL_Y_MIN),
            (POOL_X_MAX, POOL_Y_MAX),
            (POOL_X_MIN, POOL_Y_MAX),
        ]
        poly = np.array(
            [_clamp_int_pt(self._world_to_pixel(x, y, rx, ry, yaw)) for x, y in corners],
            dtype=np.int32,
        )
        cv2.fillPoly(img, [poly], COLOR_WATER, cv2.LINE_AA)

        # Subtle 1m pool grid lines clipped to the pool interior.
        grid_layer = img.copy()
        for gx in range(math.ceil(POOL_X_MIN), math.floor(POOL_X_MAX) + 1):
            p0 = _clamp_int_pt(self._world_to_pixel(gx, POOL_Y_MIN, rx, ry, yaw))
            p1 = _clamp_int_pt(self._world_to_pixel(gx, POOL_Y_MAX, rx, ry, yaw))
            cv2.line(grid_layer, p0, p1, COLOR_GRID, 1, cv2.LINE_AA)
        for gy in range(math.ceil(POOL_Y_MIN), math.floor(POOL_Y_MAX) + 1):
            p0 = _clamp_int_pt(self._world_to_pixel(POOL_X_MIN, gy, rx, ry, yaw))
            p1 = _clamp_int_pt(self._world_to_pixel(POOL_X_MAX, gy, rx, ry, yaw))
            cv2.line(grid_layer, p0, p1, COLOR_GRID, 1, cv2.LINE_AA)
        mask = np.zeros(img.shape[:2], dtype=np.uint8)
        cv2.fillPoly(mask, [poly], 255)
        img[mask > 0] = grid_layer[mask > 0]

        cv2.polylines(img, [poly], True, COLOR_WALL, 3, cv2.LINE_AA)

    def _draw_launch_zone(self, img, rx, ry, yaw):
        """Draw the floating 2.025m launch box centered at the origin."""
        h = LAUNCH_HALF_SIZE
        corners = [(-h, -h), (h, -h), (h, h), (-h, h)]
        poly = np.array(
            [_clamp_int_pt(self._world_to_pixel(x, y, rx, ry, yaw)) for x, y in corners],
            dtype=np.int32,
        )
        overlay = img.copy()
        cv2.fillPoly(overlay, [poly], COLOR_LAUNCH_FILL, cv2.LINE_AA)
        cv2.addWeighted(overlay, 0.35, img, 0.65, 0.0, img)
        cv2.polylines(img, [poly], True, COLOR_LAUNCH_BORDER, 2, cv2.LINE_AA)

    def _draw_search_grid(self, img, rx, ry, yaw):
        """Draw Zone 2's 3x3 search grid and recovery prop markers."""
        for i in range(GRID_CELLS + 1):
            offset = i * (GRID_SIZE / GRID_CELLS)
            x0 = GRID_X0 + offset
            p0 = _clamp_int_pt(self._world_to_pixel(x0, GRID_Y0, rx, ry, yaw))
            p1 = _clamp_int_pt(
                self._world_to_pixel(x0, GRID_Y0 + GRID_SIZE, rx, ry, yaw)
            )
            cv2.line(img, p0, p1, COLOR_SEARCH_GRID, 1, cv2.LINE_AA)

            y0 = GRID_Y0 + offset
            q0 = _clamp_int_pt(self._world_to_pixel(GRID_X0, y0, rx, ry, yaw))
            q1 = _clamp_int_pt(
                self._world_to_pixel(GRID_X0 + GRID_SIZE, y0, rx, ry, yaw)
            )
            cv2.line(img, q0, q1, COLOR_SEARCH_GRID, 1, cv2.LINE_AA)

        if self.show_props:
            for name, px, py, color in PROPS:
                pt = _clamp_int_pt(self._world_to_pixel(px, py, rx, ry, yaw))
                if not self._in_view(pt, margin=4):
                    continue
                cv2.circle(img, pt, 5, (18, 20, 24), -1, cv2.LINE_AA)
                cv2.circle(img, pt, 4, color, -1, cv2.LINE_AA)
                if self.show_labels:
                    self._draw_label(img, (pt[0] + 6, pt[1] + 3), name, scale=0.33)

    def _draw_pier_and_hull(self, img, rx, ry, yaw):
        """Draw Zone 1's pier wall (with damage pips) and hull panel."""
        p0 = _clamp_int_pt(self._world_to_pixel(*PIER_START, rx, ry, yaw))
        p1 = _clamp_int_pt(self._world_to_pixel(*PIER_END, rx, ry, yaw))
        cv2.line(img, p0, p1, (20, 22, 26), 7, cv2.LINE_AA)
        cv2.line(img, p0, p1, COLOR_PIER, 4, cv2.LINE_AA)
        cv2.circle(img, p0, 4, COLOR_GREEN, -1, cv2.LINE_AA)
        cv2.circle(img, p1, 4, COLOR_RED, -1, cv2.LINE_AA)

        for dx, dy in PIER_DAMAGE_POINTS:
            dp = _clamp_int_pt(self._world_to_pixel(dx, dy, rx, ry, yaw))
            cv2.circle(img, dp, 2, (55, 195, 255), -1, cv2.LINE_AA)

        h0 = _clamp_int_pt(self._world_to_pixel(*HULL_START, rx, ry, yaw))
        h1 = _clamp_int_pt(self._world_to_pixel(*HULL_END, rx, ry, yaw))
        cv2.line(img, h0, h1, (20, 22, 26), 7, cv2.LINE_AA)
        cv2.line(img, h0, h1, COLOR_HULL, 4, cv2.LINE_AA)

        if self.show_labels:
            mid_pier = _clamp_int_pt(
                self._world_to_pixel(0.7, PIER_START[1] - 0.35, rx, ry, yaw)
            )
            if self._in_view(mid_pier, margin=12):
                self._draw_label(img, (mid_pier[0] - 14, mid_pier[1]), "PIER")
            mid_hull = _clamp_int_pt(
                self._world_to_pixel(3.3, HULL_START[1] - 0.35, rx, ry, yaw)
            )
            if self._in_view(mid_hull, margin=12):
                self._draw_label(img, (mid_hull[0] - 14, mid_hull[1]), "HULL")

    def _draw_gate(self, img, rx, ry, yaw):
        """Draw the harbour gate with green starboard and red port posts."""
        p_green = _clamp_int_pt(
            self._world_to_pixel(GATE_X, -GATE_Y_HALF, rx, ry, yaw)
        )
        p_red = _clamp_int_pt(self._world_to_pixel(GATE_X, GATE_Y_HALF, rx, ry, yaw))
        cv2.line(img, p_green, p_red, (20, 22, 26), 5, cv2.LINE_AA)
        cv2.line(img, p_green, p_red, COLOR_GATE_BAR, 2, cv2.LINE_AA)

        for pt, color in ((p_green, COLOR_GREEN), (p_red, COLOR_RED)):
            cv2.circle(img, pt, 6, (18, 20, 24), -1, cv2.LINE_AA)
            cv2.circle(img, pt, 4, color, -1, cv2.LINE_AA)

        if self.show_labels:
            mid = _clamp_int_pt(self._world_to_pixel(GATE_X + 0.15, 0.0, rx, ry, yaw))
            if self._in_view(mid, margin=12):
                self._draw_label(img, (mid[0] + 4, mid[1] + 4), "GATE")

    def _draw_pipeline(self, img, rx, ry, yaw):
        """Draw Zone 3's yellow pipeline, valve ring, and socket marker."""
        pts = np.array(
            [
                _clamp_int_pt(self._world_to_pixel(x, y, rx, ry, yaw))
                for x, y in PIPELINE_POINTS
            ],
            dtype=np.int32,
        )
        cv2.polylines(img, [pts], False, (20, 22, 26), 7, cv2.LINE_AA)
        cv2.polylines(img, [pts], False, COLOR_PIPELINE, 4, cv2.LINE_AA)

        start = tuple(int(v) for v in pts[0])
        cv2.circle(img, start, 5, (18, 20, 24), -1, cv2.LINE_AA)
        cv2.circle(img, start, 3, COLOR_GREEN, -1, cv2.LINE_AA)

        valve = _clamp_int_pt(self._world_to_pixel(*VALVE_POS, rx, ry, yaw))
        cv2.circle(img, valve, 7, (18, 20, 24), -1, cv2.LINE_AA)
        cv2.circle(img, valve, 5, COLOR_VALVE, 2, cv2.LINE_AA)

        socket = _clamp_int_pt(self._world_to_pixel(*SOCKET_POS, rx, ry, yaw))
        cv2.rectangle(
            img,
            (socket[0] - 4, socket[1] - 4),
            (socket[0] + 4, socket[1] + 4),
            COLOR_SOCKET,
            -1,
        )

        if self.show_labels:
            mid = _clamp_int_pt(self._world_to_pixel(6.3, 4.12, rx, ry, yaw))
            if self._in_view(mid, margin=12):
                self._draw_label(img, (mid[0] - 18, mid[1]), "PIPE")
            if self._in_view(valve, margin=18):
                self._draw_label(img, (valve[0] - 16, valve[1] + 18), "VALVE")

    def _draw_trail(self, img, trail, rx, ry, yaw):
        """Draw the robot's recent breadcrumb path with fading intensity."""
        points = list(trail)
        if len(points) < 2:
            return
        total = len(points) - 1
        for i in range(total):
            alpha = 0.2 + 0.75 * (i / total)
            p0 = _clamp_int_pt(self._world_to_pixel(*points[i], rx, ry, yaw))
            p1 = _clamp_int_pt(self._world_to_pixel(*points[i + 1], rx, ry, yaw))
            color = tuple(
                int(COLOR_WATER[c] * (1.0 - alpha) + COLOR_TRAIL[c] * alpha)
                for c in range(3)
            )
            cv2.line(img, p0, p1, color, 2, cv2.LINE_AA)

    def _draw_route(self, img, path_points, rx, ry, yaw):
        """Draw the active waypoint path as a GTA-style GPS route line."""
        points = list(path_points)
        if len(points) < 2:
            return
        poly = np.array(
            [_clamp_int_pt(self._world_to_pixel(x, y, rx, ry, yaw)) for x, y in points],
            dtype=np.int32,
        )
        cv2.polylines(img, [poly], False, COLOR_ROUTE_OUTLINE, 6, cv2.LINE_AA)
        cv2.polylines(img, [poly], False, COLOR_ROUTE, 3, cv2.LINE_AA)

    def _draw_goal_blip(self, img, goal_pos, rx, ry, yaw):
        """Draw the active waypoint target diamond (clamped to rim if off-screen)."""
        if goal_pos is None:
            return
        raw_pt = self._world_to_pixel(goal_pos[0], goal_pos[1], rx, ry, yaw)
        on_screen = self._in_view(raw_pt, margin=14)
        pt = (
            _clamp_int_pt(raw_pt)
            if on_screen
            else _clamp_to_rim(raw_pt, self.width, self.map_h, margin=16)
        )
        r = 7 if on_screen else 6
        diamond = np.array(
            [
                (pt[0], pt[1] - r),
                (pt[0] + r, pt[1]),
                (pt[0], pt[1] + r),
                (pt[0] - r, pt[1]),
            ],
            dtype=np.int32,
        )
        cv2.circle(img, pt, r + 3, (18, 20, 24), -1, cv2.LINE_AA)
        cv2.circle(img, pt, r + 2, COLOR_ROUTE, 1, cv2.LINE_AA)
        cv2.fillPoly(img, [diamond], (255, 225, 95), cv2.LINE_AA)
        cv2.polylines(img, [diamond], True, (25, 25, 30), 1, cv2.LINE_AA)

    def _draw_home_badge(self, img, rx, ry, yaw):
        """Draw the H home badge over the launch center, or clamped to the rim."""
        home_pt = self._world_to_pixel(0.0, 0.0, rx, ry, yaw)
        if self._in_view(home_pt, margin=12):
            self._draw_badge(img, _clamp_int_pt(home_pt), "H", COLOR_GREEN, radius=9)
            return
        if not self.heading_up:
            return
        rim_pt = _clamp_to_rim(home_pt, self.width, self.map_h, margin=16)
        self._draw_badge(img, rim_pt, "H", COLOR_GREEN, radius=9)

    def _draw_robot(self, img, rx, ry, yaw):
        """Draw the player chevron with forward FOV cone."""
        if self.heading_up:
            center = (self.width * 0.5, self.map_h * 0.56)
            screen_heading = -math.pi * 0.5
        else:
            center = self._world_to_pixel(rx, ry, rx, ry, yaw)
            screen_heading = -yaw

        cx, cy = center
        fx, fy = math.cos(screen_heading), math.sin(screen_heading)
        rx_v, ry_v = -fy, fx

        # Translucent forward FOV cone (subtle GTA V situational cue).
        cone_len = 56.0
        half_ang = math.radians(32.0)
        cone_pts = [(cx, cy)]
        for step in range(-4, 5):
            a = screen_heading + (step / 4.0) * half_ang
            cone_pts.append((cx + math.cos(a) * cone_len, cy + math.sin(a) * cone_len))
        cone_poly = np.array([_clamp_int_pt(p) for p in cone_pts], dtype=np.int32)
        overlay = img.copy()
        cv2.fillPoly(overlay, [cone_poly], (235, 240, 245), cv2.LINE_AA)
        cv2.addWeighted(overlay, 0.16, img, 0.84, 0.0, img)

        # Crisp directional chevron.
        tip = (cx + fx * 12.0, cy + fy * 12.0)
        left_wing = (cx - fx * 8.5 - rx_v * 8.5, cy - fy * 8.5 - ry_v * 8.5)
        notch = (cx - fx * 4.0, cy - fy * 4.0)
        right_wing = (cx - fx * 8.5 + rx_v * 8.5, cy - fy * 8.5 + ry_v * 8.5)
        chev = np.array(
            [_clamp_int_pt(p) for p in (tip, left_wing, notch, right_wing)],
            dtype=np.int32,
        )
        cv2.fillPoly(img, [chev], (250, 252, 255), cv2.LINE_AA)
        cv2.polylines(img, [chev], True, (18, 22, 28), 2, cv2.LINE_AA)

    def _draw_compass_blip(self, img, yaw):
        """Draw the +X (North/forward-pool) compass pill sliding along the border."""
        if self.heading_up:
            # Direction of world +X in screen coordinates relative to viewport center.
            ang_u = math.sin(yaw)
            ang_v = -math.cos(yaw)
            far_pt = (
                self.width * 0.5 + ang_u * 1000.0,
                self.map_h * 0.5 + ang_v * 1000.0,
            )
            pt = _clamp_to_rim(far_pt, self.width, self.map_h, margin=15)
        else:
            pt = (self.width - 20, 20)
        self._draw_badge(img, pt, "+X", (36, 42, 50), radius=10, text_scale=0.32)

    def _draw_radar_frame(self, img, has_odom):
        """Draw dark outer radar frame and waiting badge if odom is absent."""
        cv2.rectangle(img, (0, 0), (self.width - 1, self.map_h - 1), (10, 12, 16), 4)
        cv2.rectangle(
            img, (2, 2), (self.width - 3, self.map_h - 3), COLOR_HUD_DIVIDER, 1
        )
        if not has_odom:
            label = "WAITING FOR ODOM"
            (tw, th), _ = cv2.getTextSize(label, cv2.FONT_HERSHEY_SIMPLEX, 0.44, 1)
            bx = (self.width - tw) // 2
            by = 28
            cv2.rectangle(
                img,
                (bx - 8, by - th - 5),
                (bx + tw + 8, by + 6),
                (16, 19, 24),
                -1,
            )
            cv2.rectangle(
                img,
                (bx - 8, by - th - 5),
                (bx + tw + 8, by + 6),
                (90, 100, 115),
                1,
            )
            cv2.putText(
                img,
                label,
                (bx, by),
                cv2.FONT_HERSHEY_SIMPLEX,
                0.44,
                (165, 215, 255),
                1,
                cv2.LINE_AA,
            )

    def _draw_hud(self, canvas, has_odom, rx, ry, rz, yaw, goal_pos, active_mode):
        """Draw GTA V-style bottom telemetry bar with mode badge and depth gauge."""
        y0 = self.map_h
        cv2.rectangle(canvas, (0, y0), (self.width - 1, self.height - 1), COLOR_HUD_BG, -1)
        cv2.line(canvas, (0, y0), (self.width - 1, y0), COLOR_HUD_DIVIDER, 1)

        if has_odom and active_mode in MODE_STYLES:
            mode_label, mode_color = MODE_STYLES[active_mode]
        elif has_odom:
            mode_label, mode_color = ("UNKNOWN", (130, 140, 155))
        else:
            mode_label, mode_color = ("NO ODOM", (120, 130, 145))

        # Row 1: mode pill + depth bar.
        badge_x0, badge_y0 = 10, y0 + 8
        badge_x1, badge_y1 = 106, y0 + 30
        cv2.rectangle(
            canvas, (badge_x0, badge_y0), (badge_x1, badge_y1), mode_color, -1
        )
        (mw, mh), _ = cv2.getTextSize(mode_label, cv2.FONT_HERSHEY_SIMPLEX, 0.44, 1)
        cv2.putText(
            canvas,
            mode_label,
            (badge_x0 + (badge_x1 - badge_x0 - mw) // 2, badge_y0 + (22 + mh) // 2),
            cv2.FONT_HERSHEY_SIMPLEX,
            0.44,
            (15, 18, 22),
            1,
            cv2.LINE_AA,
        )

        bar_label_x = 122
        cv2.putText(
            canvas,
            "DEPTH",
            (bar_label_x, y0 + 23),
            cv2.FONT_HERSHEY_SIMPLEX,
            0.38,
            COLOR_TEXT_DIM,
            1,
            cv2.LINE_AA,
        )
        depth_m = max(0.0, -rz)
        frac = max(0.0, min(1.0, depth_m / POOL_DEPTH_M))
        bar_x0 = 172
        bar_x1 = self.width - 88
        bar_y0 = y0 + 13
        bar_y1 = y0 + 25
        cv2.rectangle(canvas, (bar_x0, bar_y0), (bar_x1, bar_y1), (36, 44, 54), -1)
        fill_x = bar_x0 + round((bar_x1 - bar_x0) * frac)
        if fill_x > bar_x0:
            cv2.rectangle(
                canvas, (bar_x0, bar_y0), (fill_x, bar_y1), (225, 175, 55), -1
            )
        cv2.rectangle(canvas, (bar_x0, bar_y0), (bar_x1, bar_y1), (86, 98, 114), 1)
        cv2.putText(
            canvas,
            f"Z {rz:+.2f}m",
            (bar_x1 + 8, y0 + 23),
            cv2.FONT_HERSHEY_SIMPLEX,
            0.38,
            COLOR_TEXT,
            1,
            cv2.LINE_AA,
        )

        # Row 2: compact coordinates, heading, home distance, and active goal distance.
        hdg_deg = (math.degrees(-yaw)) % 360.0
        home_dist = math.hypot(rx, ry)
        telemetry = f"X:{rx:+.2f}  Y:{ry:+.2f}  HDG:{hdg_deg:03.0f}  HOME:{home_dist:.1f}m"
        if goal_pos is not None:
            goal_dist = math.hypot(goal_pos[0] - rx, goal_pos[1] - ry)
            telemetry += f"  GOAL:{goal_dist:.1f}m"
        cv2.putText(
            canvas,
            telemetry,
            (12, y0 + 50),
            cv2.FONT_HERSHEY_SIMPLEX,
            0.39,
            COLOR_TEXT,
            1,
            cv2.LINE_AA,
        )

    def _draw_badge(self, img, center, text, bg_color, radius=9, text_scale=0.38):
        """Draw a small bordered circular HUD badge with centered text."""
        cv2.circle(img, center, radius + 1, (16, 18, 22), -1, cv2.LINE_AA)
        cv2.circle(img, center, radius, bg_color, -1, cv2.LINE_AA)
        cv2.circle(img, center, radius, (235, 240, 245), 1, cv2.LINE_AA)
        (tw, th), _ = cv2.getTextSize(text, cv2.FONT_HERSHEY_SIMPLEX, text_scale, 1)
        cv2.putText(
            img,
            text,
            (center[0] - tw // 2, center[1] + th // 2),
            cv2.FONT_HERSHEY_SIMPLEX,
            text_scale,
            (250, 252, 255),
            1,
            cv2.LINE_AA,
        )

    def _draw_label(self, img, org, text, scale=0.35):
        """Draw readable light text with a thin dark drop shadow."""
        cv2.putText(
            img, text, (org[0] + 1, org[1] + 1), cv2.FONT_HERSHEY_SIMPLEX,
            scale, (10, 12, 16), 2, cv2.LINE_AA,
        )
        cv2.putText(
            img, text, org, cv2.FONT_HERSHEY_SIMPLEX,
            scale, (220, 228, 236), 1, cv2.LINE_AA,
        )


class CourseMinimap(Node):
    """ROS 2 node publishing a GTA V-style course minimap Image for RViz."""

    def __init__(self):
        """Declare parameters, initialize renderer, subscriptions, and timer."""
        super().__init__("course_minimap")

        odom_topic = self.declare_parameter(
            "odom_topic", "/steelhead/controls/ukf/odometry/filtered"
        ).value
        goal_topic = self.declare_parameter(
            "goal_topic", "/steelhead/controls/waypoint_marker/goal_pose"
        ).value
        path_topic = self.declare_parameter(
            "path_topic", "/steelhead/controls/waypoint_marker/path"
        ).value
        mode_topic = self.declare_parameter(
            "mode_topic", "/steelhead/controls/active_mode"
        ).value
        image_topic = self.declare_parameter(
            "image_topic", "/steelhead/teleop/course_minimap"
        ).value

        heading_up = bool(self.declare_parameter("heading_up", True).value)
        width = int(self.declare_parameter("width", 480).value)
        height = int(self.declare_parameter("height", 480).value)
        hud_height = int(self.declare_parameter("hud_height", 64).value)
        pixels_per_meter = float(
            self.declare_parameter("pixels_per_meter", 52.0).value
        )
        publish_rate = max(1.0, float(self.declare_parameter("publish_rate", 15.0).value))
        trail_max_points = max(
            2, int(self.declare_parameter("trail_max_points", 400).value)
        )
        self._trail_min_dist = max(
            0.0, float(self.declare_parameter("trail_min_dist", 0.08).value)
        )
        self._goal_timeout_sec = max(
            0.0, float(self.declare_parameter("goal_timeout_sec", 2.0).value)
        )
        show_labels = bool(self.declare_parameter("show_labels", True).value)
        show_props = bool(self.declare_parameter("show_props", True).value)

        self._renderer = CourseMinimapRenderer(
            width=width,
            height=height,
            hud_height=hud_height,
            pixels_per_meter=pixels_per_meter,
            heading_up=heading_up,
            show_labels=show_labels,
            show_props=show_props,
        )

        self._robot_pose = None
        self._trail = deque(maxlen=trail_max_points)
        self._goal_pos = None
        self._goal_stamp = 0.0
        self._path_points = []
        self._path_stamp = 0.0
        self._active_mode = None

        mode_qos = QoSProfile(
            depth=1,
            reliability=ReliabilityPolicy.RELIABLE,
            durability=DurabilityPolicy.TRANSIENT_LOCAL,
        )

        self.create_subscription(Odometry, odom_topic, self._odom_callback, 10)
        self.create_subscription(PoseStamped, goal_topic, self._goal_callback, 10)
        self.create_subscription(Path, path_topic, self._path_callback, 10)
        self.create_subscription(ControlMode, mode_topic, self._mode_callback, mode_qos)
        self._image_pub = self.create_publisher(Image, image_topic, 5)
        self._timer = self.create_timer(1.0 / publish_rate, self._publish_frame)

    def _odom_callback(self, msg):
        """Update robot pose and append breadcrumb trail point if valid."""
        pos = msg.pose.pose.position
        ori = msg.pose.pose.orientation
        values = (pos.x, pos.y, pos.z, ori.x, ori.y, ori.z, ori.w)
        if not all(math.isfinite(v) for v in values):
            return
        norm_sq = ori.x * ori.x + ori.y * ori.y + ori.z * ori.z + ori.w * ori.w
        if norm_sq < 1e-12:
            return
        inv_norm = 1.0 / math.sqrt(norm_sq)
        yaw = _quat_to_yaw(
            ori.x * inv_norm, ori.y * inv_norm, ori.z * inv_norm, ori.w * inv_norm
        )
        self._robot_pose = (pos.x, pos.y, pos.z, yaw)

        if not self._trail or (
            math.hypot(pos.x - self._trail[-1][0], pos.y - self._trail[-1][1])
            >= self._trail_min_dist
        ):
            self._trail.append((pos.x, pos.y))

    def _goal_callback(self, msg):
        """Store latest finite waypoint goal position and monotonic timestamp."""
        pos = msg.pose.position
        if not all(math.isfinite(v) for v in (pos.x, pos.y, pos.z)):
            return
        self._goal_pos = (pos.x, pos.y, pos.z)
        self._goal_stamp = time.monotonic()

    def _path_callback(self, msg):
        """Store latest finite waypoint path polyline and monotonic timestamp."""
        pts = []
        for pose_stamped in msg.poses:
            pos = pose_stamped.pose.position
            if math.isfinite(pos.x) and math.isfinite(pos.y):
                pts.append((pos.x, pos.y))
        if pts:
            self._path_points = pts
            self._path_stamp = time.monotonic()

    def _mode_callback(self, msg):
        """Store active ControlMode value from control_mux."""
        self._active_mode = int(msg.mode)

    def _publish_frame(self):
        """Render and publish the current minimap image message."""
        now = time.monotonic()
        goal = self._goal_pos
        path = self._path_points
        if self._goal_timeout_sec > 0.0:
            if goal is not None and (now - self._goal_stamp) > self._goal_timeout_sec:
                goal = None
            if path and (now - self._path_stamp) > self._goal_timeout_sec:
                path = []

        frame = self._renderer.render(
            robot_pose=self._robot_pose,
            trail=self._trail,
            goal_pos=goal,
            path_points=path,
            active_mode=self._active_mode,
        )

        msg = Image()
        msg.header.stamp = self.get_clock().now().to_msg()
        msg.header.frame_id = "odom"
        msg.height = int(frame.shape[0])
        msg.width = int(frame.shape[1])
        msg.encoding = "bgr8"
        msg.is_bigendian = 0
        msg.step = int(frame.shape[1] * 3)
        msg.data = frame.tobytes()
        self._image_pub.publish(msg)


def main(args=None):
    """Run the course_minimap ROS 2 node."""
    rclpy.init(args=args)
    node = CourseMinimap()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        rclpy.try_shutdown()


if __name__ == "__main__":
    main()
