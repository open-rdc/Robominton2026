"""Analytic toy ball throw, gravity only, stops at first ground contact.

Only the camera fixture imports this. It is not part of perception/control.
"""
import math
import numpy as np


def thrown_ball(origin, velocity, elapsed, radius=.025, gravity=9.81, time_scale=1.):
    origin, velocity = np.asarray(origin, dtype=float), np.asarray(velocity, dtype=float)
    if (origin.shape != (3,) or velocity.shape != (3,) or
            not np.all(np.isfinite(origin)) or not np.all(np.isfinite(velocity)) or
            not math.isfinite(elapsed) or not math.isfinite(time_scale) or not 0 < time_scale <= 1 or radius <= 0 or gravity <= 0 or origin[2] < radius):
        raise ValueError('Invalid throw geometry or time')
    landing_time = (velocity[2]+math.sqrt(velocity[2]**2+2*gravity*(origin[2]-radius)))/gravity
    # Fixture-only slow motion: wall time remains unchanged for camera and robot.
    t = min(max(elapsed*time_scale, 0.), landing_time)
    position = origin+velocity*t
    position[2] -= .5*gravity*t*t
    landed = elapsed*time_scale >= landing_time
    if landed:
        position[2] = radius
    return position, landed, landing_time/time_scale
