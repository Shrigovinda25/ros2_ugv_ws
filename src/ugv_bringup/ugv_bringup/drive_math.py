"""Small pure helpers for differential-drive kinematics (testable without hardware)."""

import math


def wheel_speeds(linear_x, angular_z, wheel_base, max_wheel_speed):
    """Differential-drive inverse kinematics with proportional saturation.

    If either wheel would exceed max_wheel_speed, both are scaled by the same
    factor so the turning radius is preserved instead of being distorted.
    """
    half = wheel_base / 2.0
    left = linear_x - angular_z * half
    right = linear_x + angular_z * half
    peak = max(abs(left), abs(right))
    if peak > max_wheel_speed > 0.0:
        k = max_wheel_speed / peak
        left *= k
        right *= k
    return left, right


def encoder_step(ticks_left, ticks_right, counts_per_rev, wheel_radius, wheel_base):
    """Distance travelled and heading change for one odometry step.

    counts_per_rev must be the number of counted edges per wheel revolution
    (e.g. PPR * 2 when counting both edges of channel A).
    """
    dist_per_tick = 2.0 * math.pi * wheel_radius / counts_per_rev
    dl = ticks_left * dist_per_tick
    dr = ticks_right * dist_per_tick
    return (dl + dr) / 2.0, (dr - dl) / wheel_base
