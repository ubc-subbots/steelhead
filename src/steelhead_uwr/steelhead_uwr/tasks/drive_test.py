"""
First thing to run in a real pool: drive 2 m forward and back, no cameras needed.

Check the 2 m with a tape measure. We dive first so we don't hit the floating frame
around the launch zone.
"""

from steelhead_uwr.steps import Dive, Hold, Move


# Start anywhere with 2 m of free water ahead, 1 m down.
def steps(settings):
    return [
        Dive(settings, depth=1.0),
        Hold(settings, seconds=2.0),
        Move(settings, forward=2.0),
        Hold(settings, seconds=2.0),
        Move(settings, back=2.0),
    ]
