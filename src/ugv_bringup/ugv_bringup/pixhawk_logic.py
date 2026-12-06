"""
Pure (ROS-free) conversions from Pixhawk/MAVLink messages to a UGV command
(linear m/s forward, angular rad/s counter-clockwise, ROS convention).

MAVLink body frames are FRD/NED (z down), so a positive MAVLink yaw rate is
clockwise and must be negated for ROS (z up).
"""

import math

# MAV_FRAME values that are attached to the vehicle body.
BODY_FRAMES = {8, 9, 12}  # BODY_NED, BODY_OFFSET_NED, BODY_FRD

# POSITION_TARGET_TYPEMASK bits
IGNORE_VX, IGNORE_VY, IGNORE_VZ = 8, 16, 32
IGNORE_YAW_RATE = 2048

RC_INVALID = (0, 65535)


def from_set_position_target(type_mask, frame, vx, yaw_rate):
    """SET_POSITION_TARGET_LOCAL_NED with body-frame velocity -> (lin, ang) or None.

    Only body frames are accepted: a world-frame (LOCAL_NED) velocity cannot be
    turned into a forward speed without a trustworthy heading, which this UGV
    does not have yet.
    """
    if frame not in BODY_FRAMES:
        return None
    if type_mask & IGNORE_VX and type_mask & IGNORE_YAW_RATE:
        return None
    lin = 0.0 if type_mask & IGNORE_VX else float(vx)
    ang = 0.0 if type_mask & IGNORE_YAW_RATE else -float(yaw_rate)
    if not (math.isfinite(lin) and math.isfinite(ang)):
        return None
    return lin, ang


def from_manual_control(x, r, max_linear, max_angular):
    """MANUAL_CONTROL: x = forward [-1000, 1000], r = yaw (+ = turn right)."""
    xn = max(-1.0, min(1.0, x / 1000.0))
    rn = max(-1.0, min(1.0, r / 1000.0))
    return xn * max_linear, -rn * max_angular


def _rc_norm(pwm, deadband=50, center=1500, span=500):
    if pwm in RC_INVALID:
        return None
    d = pwm - center
    if abs(d) <= deadband:
        return 0.0
    d = d - deadband if d > 0 else d + deadband
    return max(-1.0, min(1.0, d / (span - deadband)))


def from_rc_channels(channels, throttle_ch, steering_ch, max_linear, max_angular, deadband=50):
    """RC_CHANNELS (pwm list, 1-indexed channel numbers) -> (lin, ang) or None if invalid.

    Stick right (pwm > 1500) on the steering channel = turn right = negative ROS yaw.
    """
    try:
        t = _rc_norm(channels[throttle_ch - 1], deadband)
        s = _rc_norm(channels[steering_ch - 1], deadband)
    except IndexError:
        return None
    if t is None or s is None:
        return None
    return t * max_linear, -s * max_angular


# Built-in dummy pattern: (linear m/s, angular rad/s, seconds)
DUMMY_PATTERN = [
    (0.20, 0.0, 6.0),
    (0.15, 0.4, 3.0),
    (0.20, 0.0, 6.0),
    (0.15, -0.4, 3.0),
]


def dummy_command(profile, lin, ang, t):
    """Dummy-Pixhawk command at time t (s since dummy mode started)."""
    if profile == 'pattern':
        total = sum(d for _, _, d in DUMMY_PATTERN)
        t = t % total
        for pl, pa, d in DUMMY_PATTERN:
            if t < d:
                return pl, pa
            t -= d
        return 0.0, 0.0
    if profile == 'stop':
        return 0.0, 0.0
    return lin, ang  # 'constant'
