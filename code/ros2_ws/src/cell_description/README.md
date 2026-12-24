# cell_description

URDF/xacro model of the printer tending cell for RViz, MoveIt 2 and Gazebo: a UR5 arm (`ur_type:=ur5e` by default; use `ur_type:=ur5` if the lab arm is CB-series), the multi-TCP end effector, the Bambu X1C and the stations.

The printer, AMS, end effector and build plate use CAD meshes. The station boxes and their positions are estimates.

## What is in it

| File | What it holds |
|---|---|
| `config/end_effector_tcps.yaml` | **Source of truth for the TCPs**: offset of each TCP from the UR flange (`tool0`), tool mass and centre of gravity |
| `config/cell_layout.yaml` | Positions and sizes of the table, printer, bed, plate holder, flex station, bins and camera |
| `urdf/cell_macro.xacro` | The whole cell as one macro, shared by the viewer and by `cell_bringup` (which adds the UR `ros2_control` setup for MoveIt, URSim and the real arm) |
| `urdf/cell.urdf.xacro` | Top-level model: world, cell objects, UR arm (`ur_type` argument), end effector |
| `urdf/end_effector.xacro` | One rigid tool on `tool0` with a fixed frame per TCP |
| `urdf/cell_objects.xacro` | Table, stations, bins, camera frame; includes the printer |
| `urdf/printer.xacro` | Bambu X1C (CAD meshes, box collision model, hinged front door, bed) and AMS 2 Pro on top |
| `meshes/` | Printer and AMS meshes in the printer frame, AWB-10052 tool meshes in the flange frame, and the centred AWB-10050 plate (metres) |
| `launch/view_cell.launch.py` | RViz viewer with joint sliders |
| `scripts/tcp_table.py` | Prints each TCP as mm/degrees and as the UR pose `p[x,y,z,rx,ry,rz]` for the teach pendant and `set_tcp()` |

Frames: `world` is the centre of the UR base on the table top, +X toward the printer. The printer's open (door) side faces the robot.

## Printer model

From `cad/PRINTER/Printer.stp` and `AMS+2+Pro+Assembly.stp` (Inventor exports). The meshes were converted to metres and placed in the printer frame: origin at the centre of the footprint on the table, +Z up, door facing −X.

- **Visual:** the CAD meshes (body decimated to 60k triangles, within 3 mm of the CAD).
- **Collision:** simple boxes taken from the CAD dimensions: base, side and back walls, top door, the frame around the door opening (opening 322 mm wide, 60–415 mm above the table), touchscreen, spool holder, and the AMS. Boxes keep MoveIt planning fast.
- **Front door:** `printer_front_door_joint`, hinged on the left (seen from the front), 0 = closed, negative = open outward (to −100°). It shows up as a slider in the viewer.
- **Not in the CAD (exterior only):** the bed height and the toolhead park position will be fixed by our custom end G-code, so `bed_height` and `gantry_keepout_height` are placeholders until that G-code is written and measured. The plate's front edge is assumed to be `bed_front_gap` (60 mm) behind the door plane until measured. All three are under `printer:` in `config/cell_layout.yaml`.
- `ams_on_top: false` removes the AMS.
- Viewer arguments: `door_movable:=false door_angle:=-1.75` fixes the door open instead of giving it a slider (this is how `cell_bringup` builds it for planning).

## Multi-TCP end effector

All tools are on one rigid end effector, so the URDF has one body (`ee_body`) and one fixed frame per TCP:

| Frame | Task |
|---|---|
| `tcp_plate` | Take the build plate off and put it back |
| `tcp_parts` | Remove parts from the plate |
| `tcp_clean` | Clean the plate |

Convention: at each TCP, **+Z points in the tool's working direction** (into the plate edge, into the part, onto the plate surface). The placeholder collision box at each TCP sits behind it along −Z.

- **MoveIt:** plan with the TCP frame that matches the task as the end-effector link, e.g. a pose goal for `tcp_parts`. Collisions are checked for the whole tool, so the unused tools are checked too.
- **Real UR / URSim:** enter each TCP in the installation (Installation → General → TCP), or switch in URScript with `set_tcp(...)`. Run `scripts/tcp_table.py` to get the exact values; it converts RPY to the rotation vector UR uses.
- **Adding a TCP:** add it to the YAML and add one `xacro:tcp_frame` line in `urdf/end_effector.xacro`.

The visual meshes come from Aidan Brown's `cad/ASSY_EE_DESIGN_III,AWB-10052.stp` export of 2026-11-25. The tool includes the assembly hardware. The reference wrist housing C-2007038 is supplied by the robot model, and AWB-10050 is a separate payload. The export uses the flange face at STEP Z = 6.5 mm as its origin, rotates the XY coordinates by -145 degrees to point the wedge along +X, and converts millimetres to metres. The CAD plate mesh is centred on its bounding box, oriented as carried by the downward-facing tool. The two tool meshes share the same flange origin.

Measure the TCPs, mass and centre of gravity before replacing the estimates in `end_effector_tcps.yaml`. The existing collision boxes approximate the earlier tool.

## Build and view

From the `code/ros2_ws` workspace (ROS 2 Jazzy, `ur_description` installed: `sudo apt install ros-jazzy-ur-description`):

```bash
source /opt/ros/jazzy/setup.bash
colcon build --packages-select cell_description
source install/setup.bash
ros2 launch cell_description view_cell.launch.py ur_type:=ur5e
```

RViz opens with the saved view (`rviz/view_cell.rviz`): fixed frame `world`, the robot model and the TCP frames. Use the slider window to move the arm and open the printer door.

Try other arms with `ur_type:=ur3e` or `ur_type:=ur10e` to compare reach into the printer. `include_arm:=false` shows only the cell layout.

TCP values for the pendant:

```bash
ros2 run cell_description tcp_table.py
```

## Status and next steps

- Checked so far: the xacro expands to a valid URDF without the arm (`include_arm:=false`) and `tcp_table.py` matches SciPy's rotation conversion. The installed UR5e and layout-only descriptions both expand with the CAD meshes on Ubuntu/ROS Jazzy.
- Next: MoveIt 2 config for this description (MoveIt Setup Assistant), connect to URSim through `ur_robot_driver`, then teach and check the station poses for each TCP.
