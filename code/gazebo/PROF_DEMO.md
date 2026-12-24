# Gazebo scene for the professor

## Open it

From Windows, double-click **SHOW_GAZEBO.cmd** in code/gazebo. It opens your existing Ubuntu 24.04 installation and launches the scene.

Or open the checkout's code/ros2_ws folder in Ubuntu and run this command.

```bash
bash scripts/show_gazebo_scene.sh
```

This mode uses the installed official UR5 Gazebo package directly. It does not need a colcon build, MoveIt, the two-plate controller or a second terminal. It requests no arm trajectories. The robot's simulated controllers can still initialize/hold their starting pose.

If the UR package is missing, the launcher prints the exact apt command. If the scene opens black or crashes with a graphics error under WSL, close it and try:

```bash
bash scripts/show_gazebo_scene.sh software
```

Software rendering can be slower. Do not change rendering settings unless the normal launch fails. Stop the launch with Ctrl+C before retrying.

## What you should see

- Official classic **UR5** arm spawned by `ur_sim_control.launch.py`.
- Recognizable **X1C concept enclosure** with an open door, frame, display, toolhead, guide rails and four-spool AMS representation.
- Downloaded Bambu build-plate visual, with **A in the printer** holding four proxy parts and **B in the rack**.
- Flex rollers, inspection camera/mast, cleaning pad and four open sorting bins.
- A title board and labels identifying the stations.

Camera starts from the open-front side so the build plate is visible. Orbit/zoom with your usual Gazebo camera controls. The entity tree also lists every object. The full cell fits on the tabletop.

The enclosure and stations are authored concept geometry, not measured CAD. The AMS/camera/rollers are visual props. This presentation scene intentionally has no automatic arm motion or plate teleporting; the separate full-cycle adapter remains runtime-unverified.

## A 45-second explanation

1. Point out the UR5 and printer: "This is our proposed printer-tending cell layout in Gazebo."
2. Point out the spare plate: "We use two plates so the next print can start while the finished plate is being processed."
3. Trace the workflow: printer -> flex/inspection station -> sorting bins -> cleaning -> spare-plate rack -> printer.
4. Point out the camera: "The planned vision system compares the plate with the expected objects from the sliced file. This scene shows its location; it is not running real image processing."
5. Explain current progress: "The sequence logic has offline tests. Our next step is validating the arm's planned motions and then adding measured gripper, camera and printer interfaces."

Accurate description: **Gazebo concept-cell visualization with a simulated UR5**. Do not call this a demonstrated autonomous pick-and-place cycle, physical grasp simulation, validated reach/collision study or completed hardware project.

## Capture a backup before presenting

Once the scene is open, capture one wide screenshot and a short screen recording while orbiting from the UR5 to the printer and stations. Keep them as a backup if the laptop's Gazebo graphics fail during the meeting. Record only the simulation window.

## Technical notes

- Scene generator: [presentation.py](../ros2_ws/src/ur5_printer_cell/ur5_printer_cell/presentation.py).
- Runtime world: `~/.ros/ur5_printer_cell/presentation/cell.sdf` (regenerated at launch, with Linux-correct texture/mesh URIs).
- Label textures are included in `assets/`; Pillow is needed only if a developer rebuilds those PNGs using [make_presentation_labels.py](../ros2_ws/scripts/make_presentation_labels.py).
- Local ROS domain 79 and Gazebo partition `design3_ur5_79`; close earlier sessions on that domain/partition before opening this one.
- `show_gazebo_scene.sh` is the presentation scene; `run_ur5_cell.sh` is the separate MoveIt/controller integration. The presentation world starts plate A inside the printer and must **not** be used to start the full-cycle controller, which expects both plates in the rack.

Upstream custom-world launch interface:
https://github.com/UniversalRobots/Universal_Robots_ROS2_GZ_Simulation/blob/ros2/ur_simulation_gz/doc/usage.rst
# Complete moving walkthrough

To run the full three-job scripted Gazebo sequence, double-click `RUN_FULL_GAZEBO_DEMO.cmd` in this folder and follow [GAZEBO_DEMO_GUIDE.md](GAZEBO_DEMO_GUIDE.md). The layout-only instructions above do not start that workflow.
