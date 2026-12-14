"""Necessary single-axis bounds for a rest-to-rest transfer (jerk and obstacles omitted)."""
from math import isfinite, sqrt


def _validate(v, a, value):
    if not all(map(isfinite, (v, a, value))) or min(v, a) <= 0 or value < 0:
        raise ValueError('expected positive finite caps and nonnegative finite demand')


def reach(duration, velocity, acceleration):
    _validate(velocity, acceleration, duration)
    if duration <= 2 * velocity / acceleration:
        return acceleration * duration**2 / 4
    return velocity * (duration - velocity / acceleration)


def minimum_duration(start, goal, below, above, velocity, acceleration):
    if not all(map(isfinite, (start, goal, below, above))) or min(below, above) < 0:
        raise ValueError('invalid joint goal interval')
    distance = max(0., goal - below - start, start - goal - above)
    _validate(velocity, acceleration, distance)
    if distance <= velocity**2 / acceleration:
        return 2 * sqrt(distance / acceleration)
    return distance / velocity + velocity / acceleration
