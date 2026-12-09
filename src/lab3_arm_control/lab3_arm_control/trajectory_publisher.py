"""Publishes trajectory_msgs/JointTrajectory on /arm_controller/joint_trajectory.

One pose (radians for joint1..joint4, metres for gripper_joint):
    ros2 run lab3_arm_control trajectory_publisher --ros-args -p positions:="[0.5, -0.4, 0.8, 0.3, 0.01]" -p duration:=2.0
Built-in demo (a few poses one after the other; add -p loop:=true to repeat forever):
    ros2 run lab3_arm_control trajectory_publisher
"""
import signal

import rclpy
from builtin_interfaces.msg import Duration
from rclpy.node import Node
from rclpy.parameter import Parameter
from trajectory_msgs.msg import JointTrajectory, JointTrajectoryPoint

TOPIC = "/arm_controller/joint_trajectory"
JOINTS = ["joint1", "joint2", "joint3", "joint4", "gripper_joint"]

# joint1, joint2, joint3, joint4 (rad), gripper_joint (m)
DEMO_POSES = [
    [0.0, 0.0, 0.0, 0.0, 0.0],      # home: straight up, gripper closed
    [0.8, 0.5, 0.6, 0.4, 0.015],    # turn left, reach forward, open gripper
    [0.8, 0.9, 0.5, 0.2, 0.0],      # lower and close (grab)
    [-0.8, 0.3, 0.7, 0.5, 0.0],     # swing to the right
    [-0.8, 0.6, 0.6, 0.3, 0.015],   # lower and open (release)
    [0.0, 0.0, 0.0, 0.0, 0.0],      # back home
]


def make_trajectory(joint_names, positions, duration_s):
    point = JointTrajectoryPoint()
    point.positions = [float(p) for p in positions]
    point.time_from_start = Duration(sec=int(duration_s), nanosec=int((duration_s % 1.0) * 1e9))
    msg = JointTrajectory()
    msg.joint_names = list(joint_names)
    msg.points = [point]
    return msg


class TrajectoryPublisher(Node):
    def __init__(self):
        super().__init__("trajectory_publisher")
        self.joint_names = self.declare_parameter("joint_names", JOINTS).value
        positions = self.declare_parameter("positions", Parameter.Type.DOUBLE_ARRAY).value  # None if not given
        self.duration = float(self.declare_parameter("duration", 2.0).value)
        self.loop = bool(self.declare_parameter("loop", False).value)

        if positions is None:
            self.poses = DEMO_POSES
        elif len(positions) == len(self.joint_names):
            self.poses = [list(positions)]
        else:
            raise ValueError(f"positions needs {len(self.joint_names)} values, one per joint in {self.joint_names}")

        self.pub = self.create_publisher(JointTrajectory, TOPIC, 10)
        self.index = 0
        self.timer = self.create_timer(0.2, self.wait_for_controller)

    def wait_for_controller(self):
        if self.pub.get_subscription_count() == 0:
            self.get_logger().info(f"waiting for a subscriber on {TOPIC} ...", throttle_duration_sec=2.0)
            return
        self.timer.cancel()
        self.send_next()
        # wait for the move to finish plus a short pause before the next pose
        self.timer = self.create_timer(self.duration + 0.5, self.send_next)

    def send_next(self):
        if self.index >= len(self.poses):
            if not self.loop:
                self.get_logger().info("done")
                self.timer.cancel()
                raise SystemExit
            self.index = 0
        pose = self.poses[self.index]
        self.pub.publish(make_trajectory(self.joint_names, pose, self.duration))
        self.get_logger().info(f"pose {self.index + 1}/{len(self.poses)}: {pose}")
        self.index += 1


def main():
    rclpy.init()
    node = TrajectoryPublisher()
    try:
        rclpy.spin(node)
    except (SystemExit, KeyboardInterrupt):
        pass
    signal.signal(signal.SIGINT, signal.SIG_IGN)  # ros2 launch forwards a second Ctrl+C; finish cleanup
    node.destroy_node()
    rclpy.try_shutdown()


if __name__ == "__main__":
    main()
