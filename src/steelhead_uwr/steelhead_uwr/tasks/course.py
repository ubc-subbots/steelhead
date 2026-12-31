"""
A1, A2 and A3 in one go.

The moves in between are hard-coded for uae_competition.world, so they need to be
measured again for any other pool.
"""

from steelhead_uwr.steps import Dive, Hold, Move, Turn
from steelhead_uwr.tasks.a1_gate import DriveThroughGate
from steelhead_uwr.tasks.a2_wall import SlideAlongWall
from steelhead_uwr.tasks.a3_pipeline import DISTANCE_PAST_PIPE, FollowPipeline


# Start at the surface in the launch zone, facing the gate.
def steps(settings):
    go_through_the_gate = [
        Dive(settings, height_above_floor=0.8),
        DriveThroughGate(settings, distance_past_gate=1.0),
    ]
    go_to_the_green_end_of_the_wall = [
        Dive(settings, height_above_floor=1.2),
        Move(settings, left=2.8),
        Turn(settings, left=90.0),
        Move(settings, left=2.75),
    ]
    film_the_wall = [
        SlideAlongWall(settings, distance_to_wall=1.3),
        Hold(settings, seconds=2.0),
    ]
    go_to_the_start_of_the_pipe = [
        Turn(settings, right=90.0),
        Dive(settings, height_above_floor=1.5),
        Move(settings, forward=1.45),
        Move(settings, left=1.1),
    ]
    film_the_pipe = [
        FollowPipeline(settings),
        Move(settings, forward=DISTANCE_PAST_PIPE, speed=0.2),
        Hold(settings, seconds=3.0),
    ]
    return (
        go_through_the_gate
        + go_to_the_green_end_of_the_wall
        + film_the_wall
        + go_to_the_start_of_the_pipe
        + film_the_pipe
    )
