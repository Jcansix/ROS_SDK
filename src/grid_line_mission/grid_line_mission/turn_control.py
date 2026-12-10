import math


def yaw_from_quaternion(x, y, z, w):
    """Return planar yaw from a normalized ROS quaternion."""
    return math.atan2(
        2.0 * (w * z + x * y),
        1.0 - 2.0 * (y * y + z * z))


def angle_delta(current, previous):
    """Return the signed shortest angular change from previous to current."""
    return (current - previous + math.pi) % (2.0 * math.pi) - math.pi
