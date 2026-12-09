import math

from lab3_arm_control.servo_mapping import arm_joint_to_servo, encode_frame, gripper_to_servo


def test_arm_zero_is_servo_middle():
    assert arm_joint_to_servo(0.0) == 90.0


def test_arm_limits_map_to_servo_ends():
    assert arm_joint_to_servo(math.pi / 2) == 180.0
    assert arm_joint_to_servo(-math.pi / 2) == 0.0


def test_arm_is_clamped():
    assert arm_joint_to_servo(2.0) == 180.0
    assert arm_joint_to_servo(-2.0) == 0.0


def test_arm_direction_and_offset():
    assert math.isclose(arm_joint_to_servo(math.radians(30), direction=-1.0), 60.0)
    assert math.isclose(arm_joint_to_servo(0.0, offset_deg=5.0), 95.0)


def test_gripper_maps_closed_to_open():
    assert gripper_to_servo(0.0, 0.015, 90.0, 150.0) == 90.0
    assert gripper_to_servo(0.015, 0.015, 90.0, 150.0) == 150.0
    assert math.isclose(gripper_to_servo(0.0075, 0.015, 90.0, 150.0), 120.0)
    assert gripper_to_servo(0.03, 0.015, 90.0, 150.0) == 150.0


def test_frame_format():
    assert encode_frame([90.0, 179.6, 0.4, 45.0]) == "J,90,180,0,45\n"
