"""
A2, hard-coded: slide along the pier wall without looking at it.

The robot has to start 1.3 m from the wall and perfectly square to it, with the green
mark in the picture. Nothing fixes a bad start. a2_wall.py uses the camera instead.
"""

from steelhead_uwr.steps import Hold, Move

# Far enough to get the red mark on the left side of the picture (metres)
SLIDE_RIGHT = 2.9


# Slide right, stop.
def steps(settings):
    return [
        Move(settings, right=SLIDE_RIGHT, speed=0.2),
        Hold(settings, seconds=3.0),
    ]
