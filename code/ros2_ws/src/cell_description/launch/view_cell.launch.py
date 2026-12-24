"""View the cell in RViz with joint sliders.

    ros2 launch cell_description view_cell.launch.py ur_type:=ur5e
"""
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument
from launch.substitutions import Command, FindExecutable, LaunchConfiguration, PathJoinSubstitution
from launch_ros.actions import Node
from launch_ros.parameter_descriptions import ParameterValue
from launch_ros.substitutions import FindPackageShare


def generate_launch_description():
    ur_type = LaunchConfiguration("ur_type")
    include_arm = LaunchConfiguration("include_arm")
    description = ParameterValue(
        Command([
            PathJoinSubstitution([FindExecutable(name="xacro")]), " ",
            PathJoinSubstitution([FindPackageShare("cell_description"), "urdf", "cell.urdf.xacro"]),
            " ur_type:=", ur_type, " include_arm:=", include_arm,
        ]),
        value_type=str,
    )
    return LaunchDescription([
        DeclareLaunchArgument("ur_type", default_value="ur5e",
                              description="UR model, e.g. ur3e, ur5e, ur10e (must exist in ur_description/config)"),
        DeclareLaunchArgument("include_arm", default_value="true"),
        Node(package="robot_state_publisher", executable="robot_state_publisher",
             parameters=[{"robot_description": description}]),
        Node(package="joint_state_publisher_gui", executable="joint_state_publisher_gui"),
        Node(package="rviz2", executable="rviz2", arguments=["-d", PathJoinSubstitution(
            [FindPackageShare("cell_description"), "rviz", "view_cell.rviz"])]),
    ])
