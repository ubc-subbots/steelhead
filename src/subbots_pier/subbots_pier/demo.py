"""Deterministic wall sweep shared by the CLI, tests and ROS demo publisher."""

from . import pier_grid_v3 as core

FPS = 15
COUNT = 120


def sweep():
    wall, _ = core.demo(None)
    for i in range(COUNT):
        x = 50 + round(360 * min(1, max(0, (i - 45) / 30)))
        yield wall[:, x : x + 800].copy(), i / FPS, False
