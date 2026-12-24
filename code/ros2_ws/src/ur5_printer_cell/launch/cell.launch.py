from pathlib import Path
import tempfile
from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, IncludeLaunchDescription
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node
from ur5_printer_cell.presentation import write_presentation


def generate_launch_description():
    world = write_presentation(Path(tempfile.mkdtemp(prefix="ur5_printer_cell_")) / "cell.sdf", for_motion=True)
    ur_share = Path(get_package_share_directory("ur_simulation_gz"))
    moveit_share = Path(get_package_share_directory("ur_moveit_config"))
    # Include control and MoveIt separately: the upstream combined launch does
    # not forward world_file to the Gazebo control launch.
    return LaunchDescription([
        DeclareLaunchArgument("scenario", default_value="normal"),
        DeclareLaunchArgument("gazebo_gui", default_value="true"),
        IncludeLaunchDescription(PythonLaunchDescriptionSource(str(ur_share / "launch/ur_sim_control.launch.py")),
            launch_arguments={"ur_type": "ur5", "world_file": world, "launch_rviz": "false",
                              "gazebo_gui": LaunchConfiguration("gazebo_gui"),
                              "initial_joint_controller": "joint_trajectory_controller"}.items()),
        IncludeLaunchDescription(PythonLaunchDescriptionSource(str(moveit_share / "launch/ur_moveit.launch.py")),
            launch_arguments={"ur_type": "ur5", "use_sim_time": "true", "launch_rviz": "true",
                              "launch_servo": "false"}.items()),
        Node(package="ur5_printer_cell", executable="cell", output="screen",
             parameters=[{"scenario": LaunchConfiguration("scenario")}]),
    ])
