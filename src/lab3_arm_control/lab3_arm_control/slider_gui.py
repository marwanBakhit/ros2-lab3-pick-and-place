"""Slider GUI: one slider per joint; moving a slider publishes a JointTrajectory on /arm_controller/joint_trajectory.

    ros2 run lab3_arm_control slider_gui

Joint names and limits are read from /robot_description (published by robot_state_publisher), so the GUI matches the
URDF. Arm joints are shown in degrees, the gripper in millimetres; messages are sent in radians / metres.
"""
import math
import signal
import threading
import tkinter as tk
import xml.etree.ElementTree as ET

import rclpy
from rclpy.executors import ExternalShutdownException
from rclpy.node import Node
from rclpy.qos import DurabilityPolicy, QoSProfile
from std_msgs.msg import String
from trajectory_msgs.msg import JointTrajectory

from lab3_arm_control.trajectory_publisher import TOPIC, make_trajectory


def movable_joints(urdf_xml):
    """[(name, type, lower, upper)] for every revolute/prismatic joint that is not a mimic joint."""
    joints = []
    for joint in ET.fromstring(urdf_xml).iter("joint"):
        if joint.get("type") not in ("revolute", "prismatic") or joint.find("mimic") is not None:
            continue
        limit = joint.find("limit")
        joints.append((joint.get("name"), joint.get("type"), float(limit.get("lower")), float(limit.get("upper"))))
    return joints


class SliderNode(Node):
    def __init__(self):
        super().__init__("slider_gui")
        self.move_time = float(self.declare_parameter("move_time", 0.5).value)  # s per command
        self.pub = self.create_publisher(JointTrajectory, TOPIC, 10)
        self.joints = None
        latched = QoSProfile(depth=1, durability=DurabilityPolicy.TRANSIENT_LOCAL)
        self.create_subscription(String, "/robot_description", self.on_description, latched)

    def on_description(self, msg):
        if self.joints is None:
            self.joints = movable_joints(msg.data)

    def send(self, names, positions):
        self.pub.publish(make_trajectory(names, positions, self.move_time))


class SliderWindow:
    def __init__(self, node):
        self.node = node
        self.root = tk.Tk()
        self.root.title("lab3_arm joint sliders")
        self.scales = {}
        self.pending = False
        self.status = tk.Label(self.root, text="waiting for /robot_description ...")
        self.status.pack(padx=10, pady=10)
        self.root.after(100, self.build_when_ready)
        self.keep_python_awake()

    def keep_python_awake(self):
        # Tk's main loop runs in C; return to Python regularly so a Ctrl+C handler gets the chance to run.
        self.root.after(200, self.keep_python_awake)

    def build_when_ready(self):
        if self.node.joints is None:
            self.root.after(100, self.build_when_ready)
            return
        self.status.config(text=f"publishing on {TOPIC}")
        for name, jtype, lower, upper in self.node.joints:
            revolute = jtype == "revolute"
            scale = tk.Scale(self.root, label=f"{name} ({'deg' if revolute else 'mm'})", orient=tk.HORIZONTAL,
                             length=400, resolution=1 if revolute else 0.5,
                             from_=math.degrees(lower) if revolute else lower * 1000,
                             to=math.degrees(upper) if revolute else upper * 1000,
                             command=lambda _value: self.schedule_send())
            scale.set(0)
            scale.pack(padx=10, fill=tk.X)
            self.scales[name] = (scale, revolute)
        tk.Button(self.root, text="Home (all zero)", command=self.home).pack(pady=10)

    def schedule_send(self):
        # Sliders fire on every pixel; send at most 10 commands per second.
        if not self.pending:
            self.pending = True
            self.root.after(100, self.send)

    def send(self):
        self.pending = False
        names, positions = [], []
        for name, (scale, revolute) in self.scales.items():
            names.append(name)
            positions.append(math.radians(scale.get()) if revolute else scale.get() / 1000.0)
        self.node.send(names, positions)

    def home(self):
        for scale, _ in self.scales.values():
            scale.set(0)
        self.schedule_send()


def spin(node):
    try:
        rclpy.spin(node)
    except ExternalShutdownException:
        pass


def main():
    rclpy.init()
    node = SliderNode()
    spinner = threading.Thread(target=spin, args=(node,), daemon=True)
    spinner.start()
    window = SliderWindow(node)
    signal.signal(signal.SIGINT, lambda *_: window.root.quit())  # Ctrl+C (or launch shutdown) closes the window
    window.root.mainloop()
    # Stop the ROS thread before destroying the node it is spinning
    rclpy.try_shutdown()
    spinner.join(timeout=2.0)
    node.destroy_node()


if __name__ == "__main__":
    main()
