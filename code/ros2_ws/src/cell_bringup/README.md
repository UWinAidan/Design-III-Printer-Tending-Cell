# cell_bringup

Starts the printer tending cell with the official UR driver (`ur_robot_driver`), using the cell model from `cell_description` plus the UR `ros2_control` setup.

| File | What it does |
|---|---|
| `urdf/cell_controlled.urdf.xacro` | The cell (`cell_description/urdf/cell_macro.xacro`) + UR `ros2_control`. Based on the driver's own `ur.urdf.xacro`, so it accepts every argument the driver passes. The printer door is fixed fully open (`door_angle`, default −1.75 rad = 100°) because nothing reports its real position |
| `config/cell_joint_limits.yaml` | Planning joint ranges (UR5e values, narrowed): shoulder lift −180…0°, wrists 1 and 2 ±180°, wrist 3 ±360°. Stops the planner using wrist flips near the printer |
| `launch/start_robot.launch.py` | Includes `ur_robot_driver/ur_control.launch.py` with the cell description |

## Run

```bash
# no robot at all: mock hardware (joints follow commands exactly)
ros2 launch cell_bringup start_robot.launch.py use_mock_hardware:=true

# URSim (default IP 192.168.56.101) or the real arm
ros2 launch cell_bringup start_robot.launch.py robot_ip:=<IP>
```

Add `ur_type:=ur5` if the lab arm turns out to be CB-series. Then start MoveIt: see `cell_moveit_config`.

Packages needed (Ubuntu 24.04, ROS 2 Jazzy):
```bash
sudo apt install ros-jazzy-ur ros-jazzy-moveit
```

## Notes

- With URSim or the real arm, the **External Control** program must be running on the pendant before the driver can move the arm.
- Speeds are low by default (10%, set in `cell_moveit_config/config/joint_limits.yaml`). The pendant's speed slider also scales every move.
