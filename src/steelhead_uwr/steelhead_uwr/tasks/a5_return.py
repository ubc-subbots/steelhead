"""
A5: go back through the harbour gate and come up in the launch zone.

It finds the gate like A1 does, but from this side the red post is on the right.

A1 measures how far the gate is from where it started, which is inside the launch zone.
A5 goes the same distance back. If A1 hasn't run yet, that distance comes from
distance_to_gate in config/autonomy.yaml.
"""

from steelhead_uwr.steps import Dive, Hold, Turn
from steelhead_uwr.tasks.a1_gate import DriveThroughGate


# Start about 2 m beyond the gate, facing away from it with a prop in view.
#
# Any closer and the camera can't see both posts after turning around.
def steps(settings):
    return [
        Dive(settings, height_above_floor=0.8),
        Turn(settings, left=180.0),
        DriveThroughGate(
            settings,
            red_post_side="right",
            distance_past_gate=settings.distance_to_gate,
        ),
        Dive(settings, depth=0.0),
        Hold(settings, seconds=2.0),
    ]
