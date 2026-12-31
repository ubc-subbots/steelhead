"""
Measures how deep the pool is.

The DVL points down and hears how far away the floor is. The depth sensor knows how far
away the surface is. Together that is the depth of the pool.
"""

import math
from collections import deque

import numpy as np
from geometry_msgs.msg import Vector3
from marine_acoustic_msgs.msg import Dvl

# ROS 2 Lyrical has a bug: Python can't make or receive a Dvl message. It needs range()
# to fill in beam_unit_vec, but the message has a field that is also called range. It
# does work when beam_unit_vec has a default value
Dvl.__init__.__kwdefaults__["beam_unit_vec"] = [Vector3() for _ in range(4)]

READINGS_NEEDED = 5
READINGS_TO_REMEMBER = 20
BEAMS_NEEDED = 3  # out of 4

# If we're further off than this, the DVL probably heard an echo or a prop (metres)
MAX_DIFFERENCE = 1.0


# Remembers the latest measurements of the pool depth.
class PoolDepthMeter:
    def __init__(self, settings):
        self.dvl_below_depth_sensor = settings.dvl_below_depth_sensor
        self.expected_depth = settings.pool_depth
        self.readings = deque(maxlen=READINGS_TO_REMEMBER)

    # Use a new report of the DVL, unless it can't hear the floor.
    def add(self, dvl_report, robot_depth, roll, pitch):
        height = dvl_report.altitude
        hears_floor = (
            dvl_report.beam_ranges_valid and dvl_report.num_good_beams >= BEAMS_NEEDED
        )
        if not hears_floor or not math.isfinite(height) or height <= 0.0:
            return

        # A robot that leans measures at an angle, which is longer than straight down
        height *= math.cos(roll) * math.cos(pitch)
        self.readings.append(robot_depth + self.dvl_below_depth_sensor + height)

    # The measured depth in metres, or None if we don't know it yet.
    @property
    def pool_depth(self):
        if len(self.readings) < READINGS_NEEDED:
            return None
        return float(np.median(self.readings))

    # Say why we can't trust the measurement, or return None if we can.
    def find_problem(self):
        if self.pool_depth is None:
            return "the DVL can't hear the floor"
        if abs(self.pool_depth - self.expected_depth) > MAX_DIFFERENCE:
            return (
                f"the DVL says the pool is {self.pool_depth:.1f} m deep, but the "
                f"settings say {self.expected_depth:.1f} m"
            )
        return None
