"""
A1, hard-coded: dive and drive straight through the gate without looking for it.

The robot has to start in the middle of the launch zone, pointing right at the middle of
the gate. If it starts crooked it drives crooked. a1_gate.py uses the camera instead.

How far the gate is comes from distance_to_gate in config/autonomy.yaml. Measure that
again at the pool!
"""

from steelhead_uwr.steps import Dive, Hold, Move

DISTANCE_PAST_GATE = 1.0  # m


# Dive, drive forward, stop.
def steps(settings):
    return [
        Dive(settings, height_above_floor=0.8),
        Move(settings, forward=settings.distance_to_gate + DISTANCE_PAST_GATE),
        Hold(settings, seconds=2.0),
    ]
