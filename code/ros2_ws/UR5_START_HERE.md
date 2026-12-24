# UR5 printer-cell code

For the complete automatic scripted Gazebo walkthrough, open [code/gazebo](../gazebo/) and run [RUN_FULL_GAZEBO_DEMO.cmd](../gazebo/RUN_FULL_GAZEBO_DEMO.cmd). See the [usage guide](../gazebo/GAZEBO_DEMO_GUIDE.md) for launch and playback checks. The instructions below describe the engineering MoveIt mode.

This adds a Gazebo/MoveIt arm adapter to Ben and Aidan's existing two-plate controller. The Python source is editable in `src/ur5_printer_cell/ur5_printer_cell/`.

For the layout scene, see [PROF_DEMO.md](../gazebo/PROF_DEMO.md) or double-click [SHOW_GAZEBO.cmd](../gazebo/SHOW_GAZEBO.cmd) in code/gazebo. That launcher displays the cell and holds the robot at its starting pose.

**Status:** offline sequence, faults, nominal FK/IK and toy PID tests pass. Actual ROS build, launch, paths and visual behaviour had not been verified on hardware at the time of writing.

## Run on Ben's laptop

Close previous Gazebo simulations with Ctrl+C in their launching terminals. Open **Ubuntu 24.04**, then paste:

```bash
cd '/mnt/c/Users/benja/OneDrive - University of Windsor/Engineering year 3, sem 1/Eng Deisgn 3/Design-III-project/code/ros2_ws'
bash scripts/setup_ur5_cell.sh
bash scripts/run_ur5_cell.sh
```

The first script installs dependencies using sudo; use your Ubuntu password. The second builds into `~/design3_ros2_build`, opens Gazebo with the official UR5, an open-front X1C proxy, two plates, rack, flex station and bins, and opens RViz/MoveIt. All ROS nodes use local domain 79; Gazebo uses partition `design3_ur5_79`. Only run one instance at a time. Do not start another copy of the old talker, text demo or UR simulator on this domain.

When the UR5 appears, open a second Ubuntu terminal:

```bash
cd '/mnt/c/Users/benja/OneDrive - University of Windsor/Engineering year 3, sem 1/Eng Deisgn 3/Design-III-project/code/ros2_ws'
bash scripts/ur5_cell_command.sh start
```

No movement is requested before this command. It refuses to start without fresh Gazebo `/clock` and joint feedback, then checks that `joint_trajectory_controller` is active. If Play is paused, resume it before starting.

To inspect/stop:

```bash
bash scripts/ur5_cell_command.sh status
bash scripts/ur5_cell_command.sh events
bash scripts/ur5_cell_command.sh stop
```

`events` runs continuously; Ctrl+C stops watching. `stop` latches the synthetic cell and requests cancellation of the active MoveIt action. Relaunch the full simulation for another run; do not reset only the controller against a partly used scene. Closing Gazebo/launch with Ctrl+C ends the session.

## The programmed cycle

1. Verify both plates synthetically clear.
2. Pick A from its rack and carry it level to the printer front.
3. Insert along a collision-checked Cartesian path, release, withdraw and start synthetic job 1.
4. Wait for synthetic completion/cooling; withdraw A to the flex station.
5. Install B and start job 2 while A is processed.
6. Check A's synthetic labels against the four-part G-code map, calculate a toy flex PID response, and eject the synthetic parts.
7. Pick each represented part and move it into its assigned bin.
8. Verify clear, trace a cleaning path, return A to its rack and alternate plates.
9. Fully clear the last plate; normal sample completion is three jobs / twelve sorted parts.

The node leaves Gazebo open at the end. It writes JSONL events and the last toy flex response CSV under `~/.ros/ur5_printer_cell/<run-id>/`. The CSV is simulated data, not an encoder measurement or hardware tuning result. A fault produces a `run_result` with `state: fault`; a launch window remaining open does not prove success.

## Where to write/change the code

| File | Edit here for |
|---|---|
| `src/ur5_printer_cell/ur5_printer_cell/cycle.py` | Pick/place, printer approach, sorting and cleaning routes |
| `src/ur5_printer_cell/ur5_printer_cell/scene.py` | Printer/rack/bin geometry, grip offset, nominal tool targets, toy flex PID |
| `src/ur5_printer_cell/ur5_printer_cell/motion.py` | MoveIt goals, level payload constraint, Cartesian entry, payload collision objects and Gazebo visual following |
| `src/ur5_printer_cell/ur5_printer_cell/node.py` | Manual start/stop, feedback checks, logging and job execution |
| `src/ur5_printer_cell/ur5_printer_cell/kinematics.py` | Explicit classic UR5 DH FK and damped numerical full-pose IK exercises |
| `../cell_control/cell_control/controller.py` | Existing shared job/plate state machine; retained rather than duplicated |
| `src/printer_tending_demo/config/jobs.json` | Existing sample queue/bin assignments |

After edits, Ctrl+C the launching terminal and run `bash scripts/run_ur5_cell.sh` to rebuild and launch a fresh world.

## What is simulated and what is missing

| Item | Implemented behaviour / remaining work |
|---|---|
| Robot | Official UR5 Gazebo model and MoveIt action execution; actual reach, collision-free solutions and controller compatibility still need runtime validation |
| Printer | Synthetic job/cooling state. Nominal enclosure boxes and a downloaded official Bambu build-plate mesh; no LAN/MQTT connection |
| Gripper | Proxy collision object and kinematic payload following, not a physical gripping/contact simulation |
| Collision checks | Shared enclosure/station boxes in MoveIt, attached payload geometry, complete Cartesian path required before execution; not continuous collision certification |
| Door | Permanently parked open in this scene. No actuator or real interlock sensor |
| Parts | Four small proxy blocks per plate, not the actual CAD shapes from the sample print; deliberately synthetic loose-part coordinates |
| Vision | Existing synthetic label checks; no images, calibration, registration or defect classifier |
| Flex / cleaning | Toy numerical PID model and a wiping route; no plate deformation, adhesion, actuator or cleaning physics |
| FK/IK | Explicit nominal DH module with numerical tests; not calibrated to the lab robot, not substituted for MoveIt's model |
| Hardware | No physical robot/printer adapters, access codes, IPs or real-device launch files |

The design proposal still needs a physical gripper/flex station, measured transforms, real camera/printer integration, hardware PID experiments, kinematics comparisons and course deliverables. Ben confirmed UR5 on 2026-11-12; that supersedes the earlier provisional UFactory simulation choice for this work.

## Tests and troubleshooting

From the repository root, with Python 3 and NumPy:

```bash
python3 -m unittest discover -s code/ros2_ws/src/ur5_printer_cell/tests -v
python3 -m unittest discover -s code/cell_control/tests -v
```

These are offline tests. The motion double acknowledges commands; they do not execute MoveIt or validate collision planning. The existing separate ROS text-demo integration test does not validate this new Gazebo adapter.

Fault injection: `bash scripts/run_ur5_cell.sh missing` (or `stuck`, `hot`, `estop`, `printer-fault`, `unseated`), then manually start. `hot` eventually times out; the 1,800-second wait limit accommodates arm motion and is a demo setting.

- `invalid choice: control`: rerun `setup_ur5_cell.sh`, source `/opt/ros/jazzy/setup.bash` and retry.
- `package not found`: capture the first colcon build error; do not continue past a failed build.
- No robot: capture the launch output; look for `ros_gz_sim create`, robot description or controller errors. The generated world and all models appear in Gazebo's entity tree.
- No start: check `status`; wait for fresh clock/joints and press Play.
- `Straight path blocked/unreachable`: no partial trajectory is sent. Adjust measured geometry/targets in `scene.py` and inspect RViz's collision scene; do not turn off collision checks to get past the error.
- `Display stopped`: Gazebo's set-pose service was missing/rejected the model, or `gz` was unavailable. Capture its printed error. Payloads are kinematically displayed; display failure stops the run.
- Black Gazebo window under WSL: capture graphics errors first; rendering configuration depends on the GPU/WSLg setup.

## Model sources

See `src/ur5_printer_cell/ur5_printer_cell/assets/SOURCES.md` for the included Bambu mesh, its SHA-256 and upstream licence. The downloaded STL is only the build plate; the complete X1C enclosure is authored proxy geometry. A full visual model was located on Sketchfab but its download requires authentication and it is not included.

UR upstream usage and launch sources:
https://github.com/UniversalRobots/Universal_Robots_ROS2_GZ_Simulation

UR5 DH reference:
https://www.universal-robots.com/articles/ur/application-installation/dh-parameters-for-calculations-of-kinematics-and-dynamics/
