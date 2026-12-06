from ugv_bringup.pixhawk_logic import (
    from_set_position_target, from_manual_control, from_rc_channels, dummy_command, DUMMY_PATTERN,
)

BODY_NED = 8
LOCAL_NED = 1


def test_body_velocity_converted_and_yaw_sign_flipped():
    lin, ang = from_set_position_target(0, BODY_NED, 0.3, 0.5)
    assert lin == 0.3 and ang == -0.5   # MAVLink + yaw = clockwise -> ROS negative


def test_world_frame_rejected():
    assert from_set_position_target(0, LOCAL_NED, 0.3, 0.5) is None


def test_type_mask_ignores():
    assert from_set_position_target(8 | 2048, BODY_NED, 1.0, 1.0) is None
    assert from_set_position_target(2048, BODY_NED, 0.2, 9.0) == (0.2, 0.0)


def test_manual_control():
    lin, ang = from_manual_control(1000, 500, 0.35, 1.5)
    assert lin == 0.35 and ang == -0.75


def test_rc_channels():
    ch = [1500] * 18
    ch[2] = 2000   # throttle full forward
    ch[0] = 1000   # steering full left
    lin, ang = from_rc_channels(ch, 3, 1, 0.35, 1.5)
    assert lin == 0.35 and ang == 1.5
    ch[2] = 1520   # inside deadband
    assert from_rc_channels(ch, 3, 1, 0.35, 1.5)[0] == 0.0
    ch[2] = 0      # invalid / no RC
    assert from_rc_channels(ch, 3, 1, 0.35, 1.5) is None


def test_dummy_profiles():
    assert dummy_command('constant', 0.2, 0.1, 5.0) == (0.2, 0.1)
    assert dummy_command('stop', 0.2, 0.1, 5.0) == (0.0, 0.0)
    assert dummy_command('pattern', 0, 0, 0.0) == DUMMY_PATTERN[0][:2]
    assert dummy_command('pattern', 0, 0, 7.0) == DUMMY_PATTERN[1][:2]
