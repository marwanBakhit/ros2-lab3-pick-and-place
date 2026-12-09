"""lab3_arm in Gazebo (gz sim) and RViz2, driven by /arm_controller/joint_trajectory.

    ros2 launch lab3_arm_bringup gazebo.launch.py            # Gazebo GUI + RViz2
    ros2 launch lab3_arm_bringup gazebo.launch.py gui:=false # headless Gazebo (RViz2 still opens)

Gazebo runs gz_ros2_control, which starts arm_controller (joint_trajectory_controller) and joint_state_broadcaster.
The broadcaster publishes /joint_states, so robot_state_publisher and RViz2 follow the simulated arm.
"""
import os

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import (AppendEnvironmentVariable, DeclareLaunchArgument, IncludeLaunchDescription,
                            RegisterEventHandler)
from launch.conditions import IfCondition
from launch.event_handlers import OnProcessExit
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import Command, LaunchConfiguration, PathJoinSubstitution, PythonExpression
from launch_ros.actions import Node
from launch_ros.parameter_descriptions import ParameterValue
from launch_ros.substitutions import FindPackageShare


def generate_launch_description():
    bringup = FindPackageShare("lab3_arm_bringup")
    description = FindPackageShare("lab3_arm_description")
    gui = LaunchConfiguration("gui")
    rviz = LaunchConfiguration("rviz")
    world = LaunchConfiguration("world")

    robot_description = ParameterValue(
        Command(["xacro ", PathJoinSubstitution([bringup, "urdf", "lab3_arm_gazebo.urdf.xacro"])]), value_type=str)

    # Lets Gazebo resolve package://lab3_arm_description/meshes/... (Fortress and Harmonic use different variables)
    meshes_root = os.path.dirname(get_package_share_directory("lab3_arm_description"))
    resource_paths = [AppendEnvironmentVariable(var, meshes_root)
                      for var in ("GZ_SIM_RESOURCE_PATH", "IGN_GAZEBO_RESOURCE_PATH")]

    gz_sim = IncludeLaunchDescription(
        PythonLaunchDescriptionSource(PathJoinSubstitution([FindPackageShare("ros_gz_sim"), "launch", "gz_sim.launch.py"])),
        launch_arguments={"gz_args": [PythonExpression(["'' if '", gui, "' == 'true' else '-s '"]), "-r -v 2 ", world]}.items(),
    )

    robot_state_publisher = Node(
        package="robot_state_publisher", executable="robot_state_publisher", output="screen",
        parameters=[{"robot_description": robot_description, "use_sim_time": True}],
    )

    spawn = Node(
        package="ros_gz_sim", executable="create", output="screen",
        arguments=["-topic", "robot_description", "-name", "lab3_arm", "-z", "0.0"],
    )

    clock_bridge = Node(
        package="ros_gz_bridge", executable="parameter_bridge", output="screen",
        arguments=["/clock@rosgraph_msgs/msg/Clock[gz.msgs.Clock"],
    )

    def spawner(name):
        return Node(package="controller_manager", executable="spawner", output="screen",
                    arguments=[name, "--controller-manager", "/controller_manager"])

    # Controllers can only be loaded once the robot (and so gz_ros2_control) exists in Gazebo.
    start_controllers = RegisterEventHandler(OnProcessExit(
        target_action=spawn,
        on_exit=[spawner("joint_state_broadcaster"), spawner("arm_controller")],
    ))

    rviz_node = Node(
        package="rviz2", executable="rviz2", output="log", condition=IfCondition(rviz),
        arguments=["-d", PathJoinSubstitution([description, "rviz", "display.rviz"])],
        parameters=[{"use_sim_time": True}],
    )

    return LaunchDescription([
        DeclareLaunchArgument("gui", default_value="true", description="Open the Gazebo GUI"),
        DeclareLaunchArgument("rviz", default_value="true", description="Open RViz2"),
        DeclareLaunchArgument("world", default_value=PathJoinSubstitution([bringup, "worlds", "arm_world.sdf"])),
        *resource_paths,
        gz_sim,
        robot_state_publisher,
        clock_bridge,
        spawn,
        start_controllers,
        rviz_node,
    ])
