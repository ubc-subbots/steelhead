"""
Small maths helpers for angles and directions.

x and y are a position in the pool, and yaw is the direction something faces. Angles are
in radians, and a positive angle is a turn to the left.
"""

import math


# Turn any angle into the same angle between -180 and 180 degrees (in radians).
def wrap_angle(angle):
    return math.atan2(math.sin(angle), math.cos(angle))


# Get the shortest turn that takes you from one angle to the other.
def turn_between(start_angle, end_angle):
    return wrap_angle(end_angle - start_angle)


# Turn "this far forward and left" into x and y, for something that faces yaw.
def forward_left_to_xy(forward, left, yaw):
    x = forward * math.cos(yaw) - left * math.sin(yaw)
    y = forward * math.sin(yaw) + left * math.cos(yaw)
    return x, y


# Turn x and y into "this far forward and left", for something that faces yaw.
def xy_to_forward_left(x, y, yaw):
    forward = x * math.cos(yaw) + y * math.sin(yaw)
    left = y * math.cos(yaw) - x * math.sin(yaw)
    return forward, left


# Move a value toward a goal, but never past it.
def move_toward(value, goal, max_change):
    change = max(-max_change, min(max_change, goal - value))
    return value + change


# Turn a quaternion, which is how ROS stores a rotation, into three angles.
def quaternion_to_roll_pitch_yaw(x, y, z, w):
    roll = math.atan2(2.0 * (w * x + y * z), 1.0 - 2.0 * (x * x + y * y))
    pitch = math.asin(max(-1.0, min(1.0, 2.0 * (w * y - z * x))))
    yaw = math.atan2(2.0 * (w * z + x * y), 1.0 - 2.0 * (y * y + z * z))
    return roll, pitch, yaw


# Turn three angles into a quaternion (x, y, z, w).
def roll_pitch_yaw_to_quaternion(roll, pitch, yaw):
    cos_roll, sin_roll = math.cos(roll / 2.0), math.sin(roll / 2.0)
    cos_pitch, sin_pitch = math.cos(pitch / 2.0), math.sin(pitch / 2.0)
    cos_yaw, sin_yaw = math.cos(yaw / 2.0), math.sin(yaw / 2.0)
    x = sin_roll * cos_pitch * cos_yaw - cos_roll * sin_pitch * sin_yaw
    y = cos_roll * sin_pitch * cos_yaw + sin_roll * cos_pitch * sin_yaw
    z = cos_roll * cos_pitch * sin_yaw - sin_roll * sin_pitch * cos_yaw
    w = cos_roll * cos_pitch * cos_yaw + sin_roll * sin_pitch * sin_yaw
    return x, y, z, w
