"""Joint values (URDF units) -> servo angles (degrees), and the text frame sent to the microcontroller.

Arm joints: all zero = arm straight up = the middle of the servo travel, so servo_deg = 90 + direction * degrees(q)
+ offset. Gripper: gripper_joint is the opening of each finger in metres (0 = closed .. gripper_max_m = open),
mapped linearly onto gripper_closed_deg .. gripper_open_deg.

Frame format (one ASCII line per command, 115200 baud by default):
    J,<servo0>,<servo1>,...,<servoN-1>\n      integer degrees 0..180, in the bridge's joint_order
"""
import math

SERVO_MIN_DEG = 0
SERVO_MAX_DEG = 180


def clamp(value, low, high):
    return max(low, min(high, value))


def arm_joint_to_servo(q_rad, direction=1.0, offset_deg=0.0):
    """Revolute joint angle (rad, 0 = arm straight up) -> servo angle in degrees, clamped to 0..180."""
    return clamp(90.0 + direction * math.degrees(q_rad) + offset_deg, SERVO_MIN_DEG, SERVO_MAX_DEG)


def gripper_to_servo(opening_m, max_m, closed_deg, open_deg):
    """Finger opening (m, 0 = closed) -> gripper servo angle in degrees, clamped to the closed..open range."""
    fraction = clamp(opening_m / max_m, 0.0, 1.0)
    return clamp(closed_deg + fraction * (open_deg - closed_deg), SERVO_MIN_DEG, SERVO_MAX_DEG)


def encode_frame(servo_degrees):
    """Servo angles -> 'J,a,b,c\\n' (rounded to whole degrees)."""
    return "J," + ",".join(str(int(round(a))) for a in servo_degrees) + "\n"
