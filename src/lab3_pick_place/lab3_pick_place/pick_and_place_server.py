"""PickAndPlace action server: /pick_and_place drives the arm through a full pick-and-place cycle on its own.

    ros2 run lab3_pick_place pick_and_place_server

State machine (feedback.status):
    0  moving to object   IK(pick_pose) -> /arm_controller/joint_trajectory (gripper open), wait until FK says arrived
    1  gripping           close the gripper, wait until it is closed
    2  moving the object  IK(drop_pose) -> /arm_controller/joint_trajectory, wait until arrived
    3  dropping           open the gripper, wait until it is open
    done                  result.success = True

Arrival is detected with FK on /joint_states: the fingertip must be within tolerance_mm of the target. Feedback
(status and distance in mm) is published at feedback_rate Hz the whole time. An unreachable pose, a timeout or a
cancel ends the goal with success = False.
"""
import signal
import threading
import time

import rclpy
from builtin_interfaces.msg import Duration
from rclpy.action import ActionServer, CancelResponse, GoalResponse
from rclpy.callback_groups import ReentrantCallbackGroup
from rclpy.executors import MultiThreadedExecutor
from rclpy.node import Node
from sensor_msgs.msg import JointState
from trajectory_msgs.msg import JointTrajectory, JointTrajectoryPoint

from lab3_arm_interfaces.action import PickAndPlace
from lab3_pick_place.kinematics import distance, forward_kinematics, inverse_kinematics

ARM_JOINTS = ["joint1", "joint2", "joint3", "joint4"]
GRIPPER_JOINT = "gripper_joint"

MOVING_TO_OBJECT, GRIPPING, MOVING_OBJECT, DROPPING = 0, 1, 2, 3


class GoalEnded(Exception):
    """Stops the state machine early (cancel, timeout or missing data); the message says why."""


class PickAndPlaceServer(Node):
    def __init__(self):
        super().__init__("pick_and_place_server")
        self.move_time = float(self.declare_parameter("move_time", 2.0).value)          # s per arm move
        self.gripper_time = float(self.declare_parameter("gripper_time", 1.0).value)    # s per gripper move
        self.gripper_open = float(self.declare_parameter("gripper_open", 0.015).value)  # m per finger
        self.gripper_closed = float(self.declare_parameter("gripper_closed", 0.0).value)
        self.tolerance_mm = float(self.declare_parameter("tolerance_mm", 5.0).value)
        self.gripper_tolerance = float(self.declare_parameter("gripper_tolerance", 0.0005).value)  # m
        self.timeout = float(self.declare_parameter("timeout", 10.0).value)  # s per phase, on top of the move time
        self.feedback_period = 1.0 / float(self.declare_parameter("feedback_rate", 10.0).value)

        group = ReentrantCallbackGroup()  # lets /joint_states arrive while a goal is executing
        self.joints = {}
        self.joints_lock = threading.Lock()
        self.busy = False
        self.create_subscription(JointState, "/joint_states", self.on_joint_states, 10, callback_group=group)
        self.trajectory_pub = self.create_publisher(JointTrajectory, "/arm_controller/joint_trajectory", 10)
        self.action_server = ActionServer(
            self, PickAndPlace, "/pick_and_place", execute_callback=self.execute,
            goal_callback=self.on_goal, cancel_callback=lambda _goal: CancelResponse.ACCEPT, callback_group=group)
        self.get_logger().info("action server ready on /pick_and_place")

    # --- ROS plumbing -------------------------------------------------------------------------------------------

    def on_joint_states(self, msg):
        with self.joints_lock:
            self.joints.update(zip(msg.name, msg.position))

    def joint(self, name):
        with self.joints_lock:
            return self.joints.get(name)

    def on_goal(self, _goal):
        if self.busy:
            self.get_logger().warn("rejecting goal: another pick-and-place is still running")
            return GoalResponse.REJECT
        return GoalResponse.ACCEPT

    def publish_trajectory(self, names, positions, duration_s):
        point = JointTrajectoryPoint(positions=[float(p) for p in positions],
                                     time_from_start=Duration(sec=int(duration_s),
                                                              nanosec=int((duration_s % 1.0) * 1e9)))
        self.trajectory_pub.publish(JointTrajectory(joint_names=names, points=[point]))

    def hold_position(self):
        """Stop the arm where it is (replaces the trajectory still being executed)."""
        names = [n for n in ARM_JOINTS + [GRIPPER_JOINT] if self.joint(n) is not None]
        self.publish_trajectory(names, [self.joint(n) for n in names], 0.2)

    def tip_position(self):
        q = [self.joint(name) for name in ARM_JOINTS]
        return None if None in q else forward_kinematics(q)

    def send_feedback(self, goal_handle, status, distance_mm):
        feedback = PickAndPlace.Feedback()
        feedback.status = status
        feedback.distance = int(round(distance_mm))
        goal_handle.publish_feedback(feedback)

    def check_cancel(self, goal_handle):
        if goal_handle.is_cancel_requested:
            raise GoalEnded("canceled")

    # --- state machine ------------------------------------------------------------------------------------------

    def execute(self, goal_handle):
        self.busy = True
        result = PickAndPlace.Result(success=False)
        try:
            pick = goal_handle.request.pick_pose.position
            drop = goal_handle.request.drop_pose.position
            pick_target, drop_target = (pick.x, pick.y, pick.z), (drop.x, drop.y, drop.z)
            q_pick, q_drop = inverse_kinematics(*pick_target), inverse_kinematics(*drop_target)
            for name, target, q in (("pick_pose", pick_target, q_pick), ("drop_pose", drop_target, q_drop)):
                if q is None:
                    raise GoalEnded(f"{name} {target} is out of reach")
            self.wait_for_joint_states()

            self.get_logger().info(f"status 0: moving to object at {pick_target}")
            self.publish_trajectory(ARM_JOINTS + [GRIPPER_JOINT], q_pick + [self.gripper_open], self.move_time)
            self.wait_until_arrived(goal_handle, MOVING_TO_OBJECT, pick_target)

            self.get_logger().info("status 1: gripping the object")
            self.publish_trajectory([GRIPPER_JOINT], [self.gripper_closed], self.gripper_time)
            self.wait_for_gripper(goal_handle, GRIPPING, self.gripper_closed)

            self.get_logger().info(f"status 2: moving the object to {drop_target}")
            self.publish_trajectory(ARM_JOINTS, q_drop, self.move_time)
            self.wait_until_arrived(goal_handle, MOVING_OBJECT, drop_target)

            self.get_logger().info("status 3: dropping the object")
            self.publish_trajectory([GRIPPER_JOINT], [self.gripper_open], self.gripper_time)
            self.wait_for_gripper(goal_handle, DROPPING, self.gripper_open)

            result.success = True
            goal_handle.succeed()
            self.get_logger().info("done: success")
        except GoalEnded as reason:
            if str(reason) == "canceled":
                self.hold_position()
                goal_handle.canceled()
            else:
                goal_handle.abort()
            self.get_logger().error(f"goal ended without success: {reason}")
        finally:
            self.busy = False
        return result

    def wait_for_joint_states(self):
        deadline = time.monotonic() + 5.0
        while self.tip_position() is None or self.joint(GRIPPER_JOINT) is None:
            if time.monotonic() > deadline:
                raise GoalEnded("no /joint_states received (is the simulation running?)")
            time.sleep(0.05)

    def wait_until_arrived(self, goal_handle, status, target):
        deadline = time.monotonic() + self.move_time + self.timeout
        while True:
            self.check_cancel(goal_handle)
            distance_mm = distance(self.tip_position(), target) * 1000.0
            self.send_feedback(goal_handle, status, distance_mm)
            if distance_mm <= self.tolerance_mm:
                return
            if time.monotonic() > deadline:
                raise GoalEnded(f"timed out in status {status}, still {distance_mm:.0f} mm from the target")
            time.sleep(self.feedback_period)

    def wait_for_gripper(self, goal_handle, status, target):
        deadline = time.monotonic() + self.gripper_time + self.timeout
        while True:
            self.check_cancel(goal_handle)
            self.send_feedback(goal_handle, status, 0)
            if abs(self.joint(GRIPPER_JOINT) - target) <= self.gripper_tolerance:
                return
            if time.monotonic() > deadline:
                raise GoalEnded(f"timed out in status {status}: gripper did not reach {target} m")
            time.sleep(self.feedback_period)


def main():
    rclpy.init()
    node = PickAndPlaceServer()
    executor = MultiThreadedExecutor()
    executor.add_node(node)
    try:
        executor.spin()
    except KeyboardInterrupt:
        pass
    signal.signal(signal.SIGINT, signal.SIG_IGN)  # ros2 launch forwards a second Ctrl+C; finish cleanup
    node.destroy_node()
    rclpy.try_shutdown()


if __name__ == "__main__":
    main()
