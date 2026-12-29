"""Verify the running ROS 2 bench node against the synthetic sweep.

Run this subscriber with the example node and publisher from docs/ROS2.md.
No camera or vehicle is used. Never run this synthetic test on a scoring feed.
"""

import json
import sys
import time
import rclpy
from rclpy.node import Node
from std_msgs.msg import String

EXPECTED = {"Dent": "B1", "Rust": "D2", "Marine Growth": "C2", "Missing Bolt": "E1"}


def main():
    rclpy.init()
    node = Node("pier_bench_check")
    observed = set()
    errors = []

    def check(msg):
        data = json.loads(msg.data)
        if data.get("ros", {}).get("frame_id") != "synthetic_pier":
            return
        for d in data["detections"]:
            if d["cell"] is None:
                continue
            if EXPECTED.get(d["label"]) != d["cell"]:
                errors.append((d["label"], d["cell"]))
            else:
                observed.add(d["label"])

    node.create_subscription(String, "/pier_bench/detections", check, 1)
    end = time.monotonic() + 30
    try:
        while (
            rclpy.ok() and time.monotonic() < end and not errors and observed != set(EXPECTED)
        ):
            rclpy.spin_once(node, timeout_sec=0.3)
    finally:
        node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()
    print("Confirmed", sorted(observed))
    if errors or observed != set(EXPECTED):
        print(
            "Unexpected pairs",
            errors,
            "Missing",
            sorted(set(EXPECTED) - observed),
            file=sys.stderr,
        )
        return 1
    print("PASS   ROS demo detections matched all four expected cells.")
    return 0


if __name__ == "__main__":
    sys.exit(main())
