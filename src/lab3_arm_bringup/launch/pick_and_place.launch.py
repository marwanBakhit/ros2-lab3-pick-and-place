"""Lab 3 demo: Gazebo + RViz2 + the PickAndPlace action server + the hardware bridge.

    ros2 launch lab3_arm_bringup pick_and_place.launch.py                    # bridge in dry run (prints frames)
    ros2 launch lab3_arm_bringup pick_and_place.launch.py port:=/dev/ttyUSB0 # bridge talks to the board

Then send a goal from another terminal (see the README):
    ros2 action send_goal /pick_and_place lab3_arm_interfaces/action/PickAndPlace "{...}" --feedback
"""
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, IncludeLaunchDescription
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import LaunchConfiguration, PathJoinSubstitution
from launch_ros.actions import Node
from launch_ros.substitutions import FindPackageShare


def generate_launch_description():
    simulation = IncludeLaunchDescription(
        PythonLaunchDescriptionSource(PathJoinSubstitution([FindPackageShare("lab3_arm_bringup"), "launch",
                                                            "gazebo.launch.py"])),
        launch_arguments={"gui": LaunchConfiguration("gui"), "rviz": LaunchConfiguration("rviz")}.items(),
    )
    return LaunchDescription([
        DeclareLaunchArgument("port", default_value="", description="Serial port of the board; empty = dry run"),
        DeclareLaunchArgument("gui", default_value="true", description="Open the Gazebo GUI"),
        DeclareLaunchArgument("rviz", default_value="true", description="Open RViz2"),
        simulation,
        Node(package="lab3_pick_place", executable="pick_and_place_server", output="screen"),
        Node(package="lab3_arm_control", executable="hardware_bridge", output="screen",
             parameters=[{"port": LaunchConfiguration("port")}]),
    ])
