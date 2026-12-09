"""Forward and inverse kinematics of the Lab 3 arm (see docs/kinematics.md for the derivation).

Joint angles q = [q1, q2, q3, q4] in radians, as in the URDF: all zero = arm straight up, q1 = base yaw about z,
q2..q4 tilt the arm forward (+x) when positive. Positions are of the fingertip centre (URDF link ee_tip) in the
base_link frame, in metres.

Denavit-Hartenberg table (standard convention), frame 0 = base_link:

    i | theta_i       | d_i       | a_i | alpha_i
    1 | q1            | BASE + L1 | 0   | -pi/2
    2 | q2 - pi/2     | 0         | L2  | 0
    3 | q3            | 0         | L3  | 0
    4 | q4            | 0         | 0   | 0
    E | tool: translation EE along x4

FK:  T = T01 T12 T23 T34 T4E
"""
import math

import numpy as np

# Link lengths in metres (assignment Lab 3, Section 1); they match the joint origins in lab3_arm.urdf.xacro
BASE = 0.071   # working plane -> joint1 (joint1 sits on top of the base)
L1 = 0.100     # joint1 -> joint2 (shoulder)
L2 = 0.128     # joint2 -> joint3 (elbow)
L3 = 0.070     # joint3 -> joint4 (wrist)
EE = 0.110     # joint4 -> fingertip centre (ee_tip)

JOINT_LIMIT = math.pi / 2  # every arm joint: -90 .. +90 deg

SHOULDER_HEIGHT = BASE + L1


def dh(theta, d, a, alpha):
    """Standard DH transform: Rot_z(theta) Trans_z(d) Trans_x(a) Rot_x(alpha)."""
    ct, st, ca, sa = math.cos(theta), math.sin(theta), math.cos(alpha), math.sin(alpha)
    return np.array([
        [ct, -st * ca, st * sa, a * ct],
        [st, ct * ca, -ct * sa, a * st],
        [0.0, sa, ca, d],
        [0.0, 0.0, 0.0, 1.0],
    ])


def dh_table(q):
    q1, q2, q3, q4 = q
    return [
        (q1, SHOULDER_HEIGHT, 0.0, -math.pi / 2),
        (q2 - math.pi / 2, 0.0, L2, 0.0),
        (q3, 0.0, L3, 0.0),
        (q4, 0.0, 0.0, 0.0),
    ]


def forward_transform(q):
    """4x4 pose of the fingertip in base_link: T01 T12 T23 T34 T4E."""
    t = np.eye(4)
    for row in dh_table(q):
        t = t @ dh(*row)
    t4e = np.eye(4)
    t4e[0, 3] = EE
    return t @ t4e


def forward_kinematics(q):
    """Joint angles -> fingertip position (x, y, z) in metres."""
    return tuple(float(v) for v in forward_transform(q)[:3, 3])


def within_limits(q, tol=1e-9):
    return all(abs(a) <= JOINT_LIMIT + tol for a in q)


def _plane_ik(r, z, pitch, elbow):
    """Joint angles q2..q4 that put the fingertip at (r, z) in the arm plane with the given pitch.

    r: horizontal distance from the base axis (may be negative = behind the base), z: height above the working plane,
    pitch: angle of the gripper from straight up (0 = up, pi/2 = horizontal forward, pi = pointing down),
    elbow: +1 or -1 to pick one of the two elbow solutions. Returns None if the wrist point is out of reach.
    """
    # Wrist centre (joint4) relative to the shoulder (joint2)
    rw = r - EE * math.sin(pitch)
    zw = z - SHOULDER_HEIGHT - EE * math.cos(pitch)
    cos_q3 = (rw * rw + zw * zw - L2 * L2 - L3 * L3) / (2.0 * L2 * L3)
    if abs(cos_q3) > 1.0:
        return None
    q3 = elbow * math.acos(cos_q3)
    # Angles are measured from the vertical, positive towards +r
    q2 = math.atan2(rw, zw) - math.atan2(L3 * math.sin(q3), L2 + L3 * math.cos(q3))
    q4 = pitch - q2 - q3
    return q2, q3, q4


def wrap(angle):
    return math.atan2(math.sin(angle), math.cos(angle))


def ik_solutions(x, y, z, pitch):
    """Every joint solution (within the limits) that puts the fingertip at (x, y, z) with the given gripper pitch.

    pitch is the gripper angle in the arm plane, measured from straight up (0 = up, pi/2 = pointing away from the
    base, pi = pointing down); it equals q2 + q3 + q4 (mod 2 pi).
    """
    rho = math.hypot(x, y)
    if rho < 1e-9:
        q1, r = 0.0, 0.0
    else:
        q1, r = math.atan2(y, x), rho
        if abs(q1) > JOINT_LIMIT:  # behind the base: turn the other way and lean backwards
            q1, r = wrap(q1 + math.pi), -rho
    solutions = []
    for elbow in (1.0, -1.0):
        plane = _plane_ik(r, z, pitch, elbow)
        if plane is not None:
            q = [q1, *(wrap(a) for a in plane)]
            if within_limits(q):
                solutions.append(q)
    return solutions


def inverse_kinematics(x, y, z, pitch=None):
    """Fingertip position (m) -> joint angles [q1, q2, q3, q4] (rad), or None if unreachable within the joint limits.

    The arm has 4 joints but a position has 3 coordinates, so one choice is free: the gripper pitch. If pitch is
    None the gripper points as close to straight down as the workspace allows (best for picking): pitches are tried
    from 180 deg (down) outwards in 1 deg steps, all the way round. Of the two elbow solutions the one closer to the
    home pose is preferred.
    """
    if pitch is not None:
        pitches = [pitch]
    else:
        pitches = [math.radians(180 + sign * step) for step in range(0, 181) for sign in ((1,) if step == 0 else (-1, 1))]
    for p in pitches:
        solutions = ik_solutions(x, y, z, p)
        if solutions:
            return min(solutions, key=lambda q: sum(a * a for a in q))
    return None


def distance(a, b):
    return math.dist(a, b)
