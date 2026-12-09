import math
import random

import pytest

from lab3_pick_place.kinematics import (BASE, EE, L1, L2, L3, JOINT_LIMIT, forward_kinematics, ik_solutions,
                                        inverse_kinematics, within_limits)


def plane_fk(q):
    """Independent FK straight from the geometry (angles from vertical), to check the DH version."""
    q1, q2, q3, q4 = q
    a2, a3, a4 = q2, q2 + q3, q2 + q3 + q4
    r = L2 * math.sin(a2) + L3 * math.sin(a3) + EE * math.sin(a4)
    z = BASE + L1 + L2 * math.cos(a2) + L3 * math.cos(a3) + EE * math.cos(a4)
    return r * math.cos(q1), r * math.sin(q1), z


def test_home_is_straight_up():
    x, y, z = forward_kinematics([0.0, 0.0, 0.0, 0.0])
    assert x == pytest.approx(0.0, abs=1e-12)
    assert y == pytest.approx(0.0, abs=1e-12)
    assert z == pytest.approx(BASE + L1 + L2 + L3 + EE)  # 0.479 m


def test_known_pose():
    # Shoulder forward 90 deg: everything after joint2 lies horizontally along +x
    assert forward_kinematics([0.0, math.pi / 2, 0.0, 0.0]) == pytest.approx((L2 + L3 + EE, 0.0, BASE + L1))
    # Base turned 90 deg: same reach along +y
    assert forward_kinematics([math.pi / 2, math.pi / 2, 0.0, 0.0]) == pytest.approx((0.0, L2 + L3 + EE, BASE + L1))


def test_dh_matches_geometry():
    rng = random.Random(1)
    for _ in range(500):
        q = [rng.uniform(-JOINT_LIMIT, JOINT_LIMIT) for _ in range(4)]
        assert forward_kinematics(q) == pytest.approx(plane_fk(q), abs=1e-12)


def test_ik_of_fk_reaches_the_same_point():
    # IK may pick another of the many joint solutions for a point, so compare positions, not angles
    rng = random.Random(2)
    for _ in range(500):
        q = [rng.uniform(-JOINT_LIMIT, JOINT_LIMIT) for _ in range(4)]
        target = forward_kinematics(q)
        solution = inverse_kinematics(*target)
        assert solution is not None, f"no IK solution for reachable {target} (from {q})"
        assert within_limits(solution)
        assert forward_kinematics(solution) == pytest.approx(target, abs=1e-6)


def test_ik_of_fk_returns_the_original_angles():
    # The assignment's check IK(FK(q)) == q: with the pitch of q given, q is one of the (at most two) IK solutions
    rng = random.Random(3)
    for _ in range(500):
        q = [rng.uniform(-JOINT_LIMIT, JOINT_LIMIT) for _ in range(4)]
        solutions = ik_solutions(*forward_kinematics(q), pitch=q[1] + q[2] + q[3])
        assert any(s == pytest.approx(q, abs=1e-7) for s in solutions), f"{q} not in {solutions}"


def test_prefers_gripper_pointing_down():
    q = inverse_kinematics(0.15, 0.0, 0.05)
    assert q is not None
    assert q[1] + q[2] + q[3] == pytest.approx(math.pi, abs=1e-9)


def test_assignment_example_goal_is_reachable():
    for target in [(0.1, 0.0, 0.2), (0.2, 0.1, 0.05)]:
        q = inverse_kinematics(*target)
        assert q is not None
        assert forward_kinematics(q) == pytest.approx(target, abs=1e-6)


def test_unreachable_targets():
    assert inverse_kinematics(0.5, 0.0, 0.2) is None    # farther than the arm is long
    assert inverse_kinematics(0.0, 0.0, 0.6) is None    # above the fully stretched arm
    assert inverse_kinematics(0.0, 0.0, -0.3) is None   # far below the working plane


def test_behind_the_base_is_reached_by_leaning_back():
    target = (-0.15, 0.05, 0.1)
    q = inverse_kinematics(*target)
    assert q is not None and within_limits(q)
    assert forward_kinematics(q) == pytest.approx(target, abs=1e-6)
