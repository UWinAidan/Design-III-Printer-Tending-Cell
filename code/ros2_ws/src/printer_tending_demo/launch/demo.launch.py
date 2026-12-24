from pathlib import Path
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, EmitEvent, RegisterEventHandler
from launch.event_handlers import OnProcessExit
from launch.events import Shutdown
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node


def generate_launch_description():
    controller = Node(package="printer_tending_demo", executable="controller", output="screen",
                      parameters=[{"log_path": LaunchConfiguration("log_path")}])
    return LaunchDescription([
        DeclareLaunchArgument("scenario", default_value="normal"),
        DeclareLaunchArgument("log_path", default_value=str(Path.home() / ".ros/printer_tending/events.jsonl")),
        Node(package="printer_tending_demo", executable="sim_world", output="screen",
             parameters=[{"scenario": LaunchConfiguration("scenario")}]),
        Node(package="printer_tending_demo", executable="printer", output="screen"),
        Node(package="printer_tending_demo", executable="robot", output="screen"),
        Node(package="printer_tending_demo", executable="vision", output="screen"),
        RegisterEventHandler(OnProcessExit(target_action=controller,
                             on_exit=[EmitEvent(event=Shutdown(reason="Controller finished; inspect terminal event for done/fault"))])),
        controller,
    ])
