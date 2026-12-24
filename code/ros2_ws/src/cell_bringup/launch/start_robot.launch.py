"""Start the cell with the UR driver.

Mock hardware (no robot, no URSim; joints follow commands instantly):
    ros2 launch cell_bringup start_robot.launch.py use_mock_hardware:=true
URSim or the real arm:
    ros2 launch cell_bringup start_robot.launch.py robot_ip:=<IP>

Then start planning:  ros2 launch cell_moveit_config move_group.launch.py
"""
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, IncludeLaunchDescription
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import LaunchConfiguration, PathJoinSubstitution
from launch_ros.substitutions import FindPackageShare


def generate_launch_description():
    args = [
        DeclareLaunchArgument("ur_type", default_value="ur5e",
                              description="ur5e (e-Series) or ur5 (CB-series)"),
        DeclareLaunchArgument("robot_ip", default_value="192.168.56.101",
                              description="URSim default IP; change for the real arm"),
        DeclareLaunchArgument("use_mock_hardware", default_value="false"),
        DeclareLaunchArgument("launch_rviz", default_value="false",
                              description="The driver's own RViz; use the MoveIt RViz instead"),
        DeclareLaunchArgument("initial_joint_controller", default_value="scaled_joint_trajectory_controller"),
    ]
    driver = IncludeLaunchDescription(
        PythonLaunchDescriptionSource(
            PathJoinSubstitution([FindPackageShare("ur_robot_driver"), "launch", "ur_control.launch.py"])),
        launch_arguments={
            "ur_type": LaunchConfiguration("ur_type"),
            "robot_ip": LaunchConfiguration("robot_ip"),
            "use_mock_hardware": LaunchConfiguration("use_mock_hardware"),
            "launch_rviz": LaunchConfiguration("launch_rviz"),
            "initial_joint_controller": LaunchConfiguration("initial_joint_controller"),
            "tf_prefix": "",
            # narrowed planning ranges (see config/cell_joint_limits.yaml)
            "joint_limit_params_file": PathJoinSubstitution(
                [FindPackageShare("cell_bringup"), "config", "cell_joint_limits.yaml"]),
            # the driver's robot_state_publisher launch builds the description from this file
            "description_file": PathJoinSubstitution(
                [FindPackageShare("cell_bringup"), "urdf", "cell_controlled.urdf.xacro"]),
        }.items(),
    )
    return LaunchDescription(args + [driver])
