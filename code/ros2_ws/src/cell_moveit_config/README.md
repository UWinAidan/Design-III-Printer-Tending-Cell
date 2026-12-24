# cell_moveit_config

MoveIt 2 setup for the printer tending cell: UR5 arm with the three-TCP end effector, planning with collision checking against the printer (walls, door frame, touchscreen, bed), AMS, stations, bins and table.

## Planning groups

All four groups use the same six arm joints; the difference is which frame you position.

| Group | Tip frame | Use |
|---|---|---|
| `tcp_plate` | `tcp_plate` | take the build plate off / put it back |
| `tcp_parts` | `tcp_parts` | remove parts |
| `tcp_clean` | `tcp_clean` | clean the plate |
| `ur_manipulator` | `tool0` (flange) | plain arm moves |

Each group has a `home` state (arm upright).

## Run

Terminal 1 (robot): `ros2 launch cell_bringup start_robot.launch.py use_mock_hardware:=true` (or `robot_ip:=...` for URSim/real arm)

Terminal 2 (MoveIt + RViz): `ros2 launch cell_moveit_config move_group.launch.py`

In RViz's **MotionPlanning** panel pick a Planning Group (e.g. `tcp_plate`), drag the marker at that tool, then **Plan** / **Execute**.

From the command line (useful for scripting and testing poses):

```bash
# plate tool in front of the printer, pointing into it (+X); --rpy is degrees about world X, Y, Z
ros2 run cell_moveit_config plan_to_pose.py --group tcp_plate --xyz 0.48 0 0.25 --rpy 0 90 0 --execute
# parts tool pointing down over the flex station
ros2 run cell_moveit_config plan_to_pose.py --group tcp_parts --xyz 0.05 0.45 0.25 --rpy 180 0 0 --execute
ros2 run cell_moveit_config plan_to_pose.py --group tcp_plate --named home --execute
```

Leave out `--execute` to plan only.

## Collision rules

`srdf/cell_collisions.srdf.xacro` lists link pairs MoveIt may skip. It is **generated** by `scripts/generate_acm.py` (MoveIt Setup Assistant equivalent) and keeps every arm/tool link checked against every cell object. Re-generate it after changing the cell layout or the end effector (command in the script header; needs `pip install trimesh python-fcl`).

## Tested (2026-11-12, mock hardware, UR5e, placeholder tool and layout)

- Move group starts; plans and executes for all three TCP groups and `home`.
- Plate tool reaches the door opening at 250 mm height pointing into the printer; parts and cleaning tools reach their stations pointing down.
- A goal inside the printer's back wall is refused.
- With the door open only 90°, the forearm hits it; at 100° (now the default) the approach works. Plans occasionally clip the open door after smoothing; MoveIt rejects those and `plan_to_pose.py` re-plans.
- With the placeholder tool shapes, the plate tool cannot get down to the plate at bed height (130 mm) without the other tools or the tool body hitting the bed. See the design notes in the PR.
