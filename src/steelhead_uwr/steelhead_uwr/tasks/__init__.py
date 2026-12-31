"""
One file per task. Each has a steps function that lists what the robot does, in order.

ROUTES gives every task its name, which is also the name of its start service.
"""

from steelhead_uwr.tasks import (
    a1_gate,
    a1_gate_hard_coded,
    a2_wall,
    a2_wall_hard_coded,
    a3_pipeline,
    a5_return,
    course,
    drive_test,
)

ROUTES = {
    "drive_test": drive_test.steps,
    "gate": a1_gate.steps,
    "gate_hard_coded": a1_gate_hard_coded.steps,
    "wall": a2_wall.steps,
    "wall_hard_coded": a2_wall_hard_coded.steps,
    "pipeline": a3_pipeline.steps,
    "return": a5_return.steps,
    "course": course.steps,
}
