# UR5 Gazebo full-cycle demo — user guide

Ben Recker and Aidan Brown | Design III | Branch: `code/aidan-cad-simulation`

## What this demo shows

A complete animated Gazebo walkthrough of the existing two-plate controller: three synthetic print jobs, alternating plates A/B/A, inspection, part release, twelve part transfers into four bins, wiping and plate reuse. The printer, rack, inspection/flex station, bins and classic UR5 stay visible. An in-scene sign identifies the current operation and ends at COMPLETE.

The UR5 carries Aidan Brown's AWB-10052 end effector. The wedge, clamp, part claw and scraper retain their exported assembly pose. The two AWB-10050 plates move between the racks, printer and flex station. Grasp and release are scripted. The route uses the CAD plate offset and estimated part and scraper contacts.

## Fastest way to run on Ben's Windows laptop

1. Close older Gazebo and RViz sessions. If a terminal is running one, press Ctrl+C there first.
2. In File Explorer, open Design-III-project and go to code/gazebo.
3. Double-click `RUN_FULL_GAZEBO_DEMO.cmd` in that folder.
4. Keep its terminal open. The script compiles and checks the entire motion timeline, opens Gazebo and starts playback automatically. No second terminal or `/cell/start` command is needed.
5. Let the whole cycle finish. At 2x speed the shorter route schedules about three to five minutes of playback, depending on the Gazebo connection. Allow time for compilation, clearance checks and rendering. The terminal must print `DEMO COMPLETE: 3 jobs, 12 parts sorted`, and the scene sign must say COMPLETE.
6. Gazebo stays open for discussion. Press Ctrl+C in the launcher terminal to close it. Double-click the launcher again for a fresh run; partial runs are not resumed.

Prerequisites include WSL Ubuntu 24.04, working WSLg graphics, Gazebo Harmonic (`gz sim`), Python 3 with NumPy, and ROS 2 Jazzy with `ur_description` and `xacro`. The walkthrough uses the installed mesh files and a standalone Gazebo playback process.

## PowerShell alternatives

From code/gazebo, start the same demo with this command.

```powershell
.\RUN_FULL_GAZEBO_DEMO.ps1
```

If the scene is black or the graphics driver fails, use the software-rendering option:

```powershell
.\RUN_FULL_GAZEBO_DEMO.cmd -Software
```

For slower presentation motion:

```powershell
.\RUN_FULL_GAZEBO_DEMO.cmd -Speed 1
```

The demo uses a persistent Gazebo connection when the Harmonic Python bindings are installed. If the terminal says `Using CLI playback`, the route and clearance check still apply. On Ubuntu with the Gazebo package repository configured, install `python3-gz-transport13` for up to 30 pose updates per second at the default speed.

The CMD launcher supplies a process-only PowerShell execution-policy option and locates its own folder. It works with spaces in the OneDrive path. Speed may be 0.25–4; this changes playback pacing, not physical robot limits. Use the CMD file if Windows prevents direct execution of PS1 scripts.

## Running from Ubuntu

Open Ubuntu, change into the checkout's `code/ros2_ws` folder, then run:

```bash
bash scripts/run_full_demo.sh
```

Graphics fallback:

```bash
bash scripts/run_full_demo.sh software --speed 1
```

Compile and check the full sequence without opening Gazebo:

```bash
bash scripts/run_full_demo.sh --compile-only
```

If Gazebo is missing, run `bash scripts/setup_ur5_cell.sh` in that folder. If only NumPy is missing, run `sudo apt install python3-numpy`. Enter the Ubuntu password in Ubuntu; do not install Windows Python for this demo.

## What to point out to the professor

1. The clean plate moves from the rack into the printer through its open front.
2. A short synthetic print/cooling interval finishes; the arm removes the plate to the inspection/flex station.
3. The spare plate starts the next job while the previous plate is processed.
4. Synthetic labels are checked against the existing G-code plate map; the rollers illustrate the release step.
5. The arm transfers four represented parts into their assigned bins, checks for an empty plate, traces a wiping path and stores the plate.
6. The controller repeats with A/B/A plate reuse, ending after all three jobs and twelve sorted parts.

Suggested explanation: "This Gazebo animation demonstrates our controller's complete intended workflow. It uses full-pose kinematics for a nominal UR5 and synthetic printer/vision feedback. Physical grasping, collision validation and hardware integration are our next validation steps."

When `code/gazebo/local_cad` is available, the full walkthrough renders the downloaded X1 Carbon CAD with its door open and bed aligned to the scripted plate-transfer height. Other checkouts show the X1C-inspired proxy. Clearance checks use the simplified fixture geometry in either case. The full demo uses Aidan's AWB-10050 plate. The earlier proxy version uses the BambuStudio plate and is available with --proxy-claw. The small blocks represent labels from the sample map.

## Evidence and success checks

The media folder alongside this guide contains Ben's Gazebo run-log screenshot and screen recording. The recording shows the earlier proxy claw.

Each run prints a fresh output directory under `~/.ros/ur5_printer_cell/walkthrough/<timestamp>/` inside Ubuntu. In Windows, paste `\\wsl.localhost\Ubuntu-24.04\home\benja\.ros\ur5_printer_cell\walkthrough` into File Explorer and open the newest folder.

- `plan_summary.json` records the tool model, job and sort counts, and the results of the swept plate, fixture and sampled UR5 checks. The CAD tool surfaces and actuator contacts need separate clearance checks.
- `process_events.jsonl`: planned state transitions, job starts/completions and twelve part-sorted events.
- `joint_targets.csv`: sampled nominal six-axis IK targets in radians, indexed by presentation time and stage. These are simulated targets, not measured feedback.
- `playback_result.json`: actual playback delivery result. Expect `playback_state: done` and `applied_frames` equal to `frames`. This means Gazebo acknowledged every pose batch; also visually check that the robot and payloads moved. An interrupted/faulted run must not be presented as completed.
- `cell.sdf` and `assets/`: generated world and staged visual resources.

## Troubleshooting

- No movement before Gazebo opens: allow timeline compilation to finish. The walkthrough starts automatically after the pose service is ready.
- Gazebo opens but the script reports a pose-service timeout: close it, close other walkthrough windows, rerun once and keep the first error. Ensure the installation is Gazebo Harmonic. The script will not label rejected pose batches as successful.
- If the launcher reports missing UR5 meshes or xacro, run `bash scripts/setup_ur5_cell.sh` from the ROS workspace folder in Ubuntu. The normal Windows launcher uses the classic UR5 mesh set in `ur_description`.
- Missing files: run from the full checkout, not a copied launcher by itself. Keep the assets and `code/cell_control` folder together.
- `wsl: command not found`: run the CMD/PS1 launcher from Windows. Use `bash scripts/run_full_demo.sh` inside Ubuntu.
- Repeat a run: close the current launcher first, then relaunch. Run only one walkthrough at a time; it uses its own Gazebo partition, `design3_full_walkthrough`.
- If a command fails, save its first error. A successful compile or an open Gazebo window alone is not a successful playback.

## Editing and validation

`ur5_printer_cell/walkthrough.py` compiles and plays the visual timeline. `cycle.py` contains the acknowledged cell routes. `scene.py` holds nominal geometry and stations. `presentation.py` builds the detailed surroundings. The shared process state machine is `code/cell_control/cell_control/controller.py`; the demo reuses it rather than duplicating the process logic.

From the repository root, run:

```bash
python3 -m unittest discover -s code/ros2_ws/src/ur5_printer_cell/tests -v
PYTHONPATH=code/cell_control python3 -m unittest discover -s code/cell_control/tests -v
```

The walkthrough compiles with the installed classic UR5 meshes on ROS Jazzy. Gazebo Harmonic loads the staged AWB-10052 tool and AWB-10050 plates. The model checks cover swept payloads and sampled arm links. Physical tool clearances and actuator contacts still require measurement.

## GitHub branch

The CAD integration branch is `code/aidan-cad-simulation`. Follow the repository's teammate review process before merging it into main.
