"""2D rigid transforms (x, y, yaw): the poses of the pose graph."""
import math


def wrap(a):
    """Angle in (-pi, pi]."""
    return math.atan2(math.sin(a), math.cos(a))


def compose(a, b):
    """a then b: the pose b, given in a's frame, expressed in a's parent frame."""
    c, s = math.cos(a[2]), math.sin(a[2])
    return (a[0] + c * b[0] - s * b[1], a[1] + s * b[0] + c * b[1], wrap(a[2] + b[2]))


def inverse(a):
    c, s = math.cos(a[2]), math.sin(a[2])
    return (-c * a[0] - s * a[1], s * a[0] - c * a[1], wrap(-a[2]))


def between(a, b):
    """b expressed in a's frame (the relative motion from a to b)."""
    return compose(inverse(a), b)


def apply(pose, p):
    """Point p (x, y) in the pose's frame -> parent frame."""
    c, s = math.cos(pose[2]), math.sin(pose[2])
    return (pose[0] + c * p[0] - s * p[1], pose[1] + s * p[0] + c * p[1])
