"""Hardware bridge: /arm_controller/joint_trajectory -> USB serial -> microcontroller -> servos.

    ros2 run lab3_arm_control hardware_bridge --ros-args -p port:=/dev/ttyUSB0
    ros2 run lab3_arm_control hardware_bridge                  # no port: dry run, prints the frames it would send

Each trajectory point is sent at its time_from_start, as one line 'J,<deg>,<deg>,...\n' with one servo angle per
joint in joint_order (see servo_mapping.py). Joints a message does not name keep their last angle. A new message
replaces the points of the previous one that have not been sent yet, like joint_trajectory_controller does.
"""
import signal
import time

import rclpy
from rclpy.node import Node
from trajectory_msgs.msg import JointTrajectory

from lab3_arm_control.servo_mapping import arm_joint_to_servo, encode_frame, gripper_to_servo
from lab3_arm_control.trajectory_publisher import JOINTS, TOPIC


class HardwareBridge(Node):
    def __init__(self):
        super().__init__("hardware_bridge")
        self.port = self.declare_parameter("port", "").value
        self.baud = int(self.declare_parameter("baud", 115200).value)
        self.joint_order = list(self.declare_parameter("joint_order", JOINTS).value)
        # Per-joint calibration for the real servos (same order as joint_order; the gripper entry is ignored)
        self.directions = list(self.declare_parameter("directions", [1.0] * len(self.joint_order)).value)
        self.offsets = list(self.declare_parameter("offsets_deg", [0.0] * len(self.joint_order)).value)
        self.gripper_joint = self.declare_parameter("gripper_joint", "gripper_joint").value
        self.gripper_max_m = float(self.declare_parameter("gripper_max_m", 0.015).value)
        self.gripper_closed_deg = float(self.declare_parameter("gripper_closed_deg", 90.0).value)
        self.gripper_open_deg = float(self.declare_parameter("gripper_open_deg", 150.0).value)

        self.positions = {name: 0.0 for name in self.joint_order}  # last commanded value per joint (URDF units)
        self.pending_timers = []
        self.serial = self.open_serial()
        self.create_subscription(JointTrajectory, TOPIC, self.on_trajectory, 10)
        self.get_logger().info(f"listening on {TOPIC}; servo order {self.joint_order}")

    def open_serial(self):
        if not self.port:
            self.get_logger().warn("no port given: dry run, frames are only printed")
            return None
        import serial  # pyserial; only needed with real hardware
        link = serial.Serial(self.port, self.baud, timeout=0)
        time.sleep(2.0)  # most Arduino boards reset when the port opens
        self.get_logger().info(f"opened {self.port} at {self.baud} baud")
        self.create_timer(0.05, self.read_serial)
        return link

    def on_trajectory(self, msg):
        for timer in self.pending_timers:
            timer.cancel()
            self.destroy_timer(timer)
        self.pending_timers = []
        for point in msg.points:
            values = dict(zip(msg.joint_names, point.positions))
            delay = point.time_from_start.sec + point.time_from_start.nanosec * 1e-9
            if delay <= 0.0:
                self.send(values)
            else:
                self.pending_timers.append(self.send_later(delay, values))

    def send_later(self, delay, values):
        """One-shot timer: send values once, delay seconds from now."""
        def fire():
            timer.cancel()
            self.send(values)
        timer = self.create_timer(delay, fire)
        return timer

    def servo_angles(self):
        angles = []
        for i, name in enumerate(self.joint_order):
            value = self.positions[name]
            if name == self.gripper_joint:
                angles.append(gripper_to_servo(value, self.gripper_max_m, self.gripper_closed_deg, self.gripper_open_deg))
            else:
                angles.append(arm_joint_to_servo(value, self.directions[i], self.offsets[i]))
        return angles

    def send(self, values):
        for name, value in values.items():
            if name in self.positions:
                self.positions[name] = value
        frame = encode_frame(self.servo_angles())
        if self.serial is None:
            self.get_logger().info(f"[dry run] {frame.strip()}")
        else:
            self.serial.write(frame.encode("ascii"))
            self.get_logger().debug(f"sent {frame.strip()}")

    def read_serial(self):
        # Print whatever the board writes back (e.g. 'OK' or error lines from the firmware)
        while self.serial.in_waiting:
            line = self.serial.readline().decode("ascii", errors="replace").strip()
            if line:
                self.get_logger().info(f"board: {line}")


def main():
    rclpy.init()
    node = HardwareBridge()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    signal.signal(signal.SIGINT, signal.SIG_IGN)  # ros2 launch forwards a second Ctrl+C; finish cleanup
    if node.serial is not None:
        node.serial.close()
    node.destroy_node()
    rclpy.try_shutdown()


if __name__ == "__main__":
    main()
