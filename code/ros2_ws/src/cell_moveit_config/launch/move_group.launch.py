"""MoveIt move_group (+ RViz) for the printer tending cell.

Start the robot first (mock hardware, URSim or real arm):
    ros2 launch cell_bringup start_robot.launch.py use_mock_hardware:=true
Then:
    ros2 launch cell_moveit_config move_group.launch.py
The robot description comes from the driver's /robot_description topic, so planning always uses the same
model as the controller. Pick tcp_plate / tcp_parts / tcp_clean as the Planning Group in RViz to move that tool.
"""
import os
from pathlib import Path

from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, RegisterEventHandler
from launch.conditions import IfCondition
from launch.event_handlers import OnProcessExit
from launch.substitutions import LaunchConfiguration, PathJoinSubstitution
from launch_ros.actions import Node
from launch_ros.substitutions import FindPackageShare
from moveit_configs_utils import MoveItConfigsBuilder


def generate_launch_description():
    ur_type = LaunchConfiguration("ur_type")
    launch_rviz = LaunchConfiguration("launch_rviz")
    use_sim_time = LaunchConfiguration("use_sim_time")

    moveit_config = (
        MoveItConfigsBuilder(robot_name="ur", package_name="cell_moveit_config")
        .robot_description_semantic(Path("srdf") / "cell.srdf.xacro", {"name": ur_type})
        .robot_description_kinematics(Path("config") / "kinematics.yaml")
        .joint_limits(Path("config") / "joint_limits.yaml")
        .trajectory_execution(Path("config") / "moveit_controllers.yaml")
        .planning_pipelines(pipelines=["ompl", "pilz_industrial_motion_planner"], default_planning_pipeline="ompl")
        .pilz_cartesian_limits(Path("config") / "pilz_cartesian_limits.yaml")
        .to_moveit_configs()
    )
    warehouse = {
        "warehouse_plugin": "warehouse_ros_sqlite::DatabaseConnection",
        "warehouse_host": os.path.expanduser("~/.ros/cell_warehouse.sqlite"),
    }

    wait_robot_description = Node(package="ur_robot_driver", executable="wait_for_robot_description", output="screen")

    move_group = Node(
        package="moveit_ros_move_group",
        executable="move_group",
        output="screen",
        parameters=[moveit_config.to_dict(), warehouse,
                    {"use_sim_time": use_sim_time, "publish_robot_description_semantic": True}],
    )
    rviz = Node(
        package="rviz2",
        executable="rviz2",
        name="rviz2_moveit",
        output="log",
        condition=IfCondition(launch_rviz),
        arguments=["-d", PathJoinSubstitution([FindPackageShare("cell_moveit_config"), "config", "moveit.rviz"])],
        parameters=[moveit_config.robot_description_semantic, moveit_config.robot_description_kinematics,
                    moveit_config.planning_pipelines, moveit_config.joint_limits, warehouse,
                    {"use_sim_time": use_sim_time}],
    )
    return LaunchDescription([
        DeclareLaunchArgument("ur_type", default_value="ur5e", description="must match start_robot.launch.py"),
        DeclareLaunchArgument("launch_rviz", default_value="true"),
        DeclareLaunchArgument("use_sim_time", default_value="false"),
        wait_robot_description,
        RegisterEventHandler(OnProcessExit(target_action=wait_robot_description, on_exit=[move_group, rviz])),
    ])
