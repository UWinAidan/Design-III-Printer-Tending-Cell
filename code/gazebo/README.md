# UR5 Gazebo demo

This Design III walkthrough shows a UR5 carrying Aidan Brown's AWB-10052 multi-tool assembly tending a simulated printer. The cycle runs three print jobs, reuses two plates, and sorts twelve parts.

| File | Purpose |
|---|---|
| [RUN_FULL_GAZEBO_DEMO.cmd](RUN_FULL_GAZEBO_DEMO.cmd) | Double-click on Windows to open Gazebo and start the full walkthrough. |
| [RUN_GAZEBO_WITH_SPACEMOUSE.cmd](RUN_GAZEBO_WITH_SPACEMOUSE.cmd) | Run the same walkthrough with six-axis camera input from a Windows SpaceMouse. |
| [RUN_ROS_DEMO_IN_FOXGLOVE.cmd](RUN_ROS_DEMO_IN_FOXGLOVE.cmd) | Start a local Foxglove bridge and run the ROS text simulation once connected. |
| [SHOW_GAZEBO.cmd](SHOW_GAZEBO.cmd) | Open the cell layout with the arm stationary. |
| [Gazebo_Demo_Guide.docx](Gazebo_Demo_Guide.docx) | Word guide for launching and presenting the walkthrough. |
| [GAZEBO_DEMO_GUIDE.md](GAZEBO_DEMO_GUIDE.md) | Setup, launch commands, troubleshooting, and playback checks. |

On Ubuntu, run `bash scripts/run_full_demo.sh` from [code/ros2_ws](../ros2_ws/). The [simulation package](../ros2_ws/src/ur5_printer_cell/) contains the Gazebo scene, claw, and motion code. The demo uses the shared [cell controller](../cell_control/).

## End effector and plate
Both full-demo launchers load the team CAD automatically. The plate clamp, wedge, part claw, scraper, servos and electronics travel together in the exported assembly pose. The AWB-10050 plates move independently. The demo uses the assembled plate offset and estimated claw and scraper contacts. Actuator motion, tool contact and clearance of the complete tool mesh still need validation. To replay the earlier animated box claw, pass `--proxy-claw` to `scripts/run_full_demo.sh` in Ubuntu.

The CAD walkthrough raises the stations by 100 mm and places the printer 100 mm farther along +X than the earlier layout. These are simulated fixture positions. The existing MP4 and Foxglove replay show the earlier geometry.

## SpaceMouse and X1 Carbon CAD

Connect the SpaceMouse to Windows, use the SpaceMouse launcher and focus the Gazebo window. Push, pull or tilt the cap to translate or rotate the camera. The walkthrough uses Windows HID input and the Gazebo Harmonic Python transport bindings (`python3-gz-transport13` in Ubuntu). The regular launcher still works with an ordinary mouse.

On Ben's checkout, either full-demo launcher automatically loads the X1 Carbon visual meshes from `local_cad/`. Other checkouts use the existing proxy if that directory is absent. The local meshes come from the downloaded [Bambu Lab X1 Carbon Combo STEP assembly](https://grabcad.com/library/bambu-lab-x1-carbon-combo-1). The door is shown open and the bed is positioned at the demo's plate-transfer height. The clearance checks use the existing simplified collision geometry.

## Demo captures

- [Screen recording (MP4, 27.3 MiB)](media/UR5_Gazebo_Walkthrough.mp4)
- [Run-log screenshot (PNG)](media/UR5_Gazebo_Run_Log.png)
