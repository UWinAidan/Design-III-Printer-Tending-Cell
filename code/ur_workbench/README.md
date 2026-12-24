# UR simulation workbench

First stage of a UR-based simulation. Open `index.html` directly in a browser. No packages, server, internet, WSL, ROS, or robot are needed. This is a six-axis kinematic workbench, not URSim or a replacement for the existing full-cycle controller.

## First five minutes

1. Double-click `index.html`. Leave the provisional model at UR5e unless the lab model is known; UR3e and UR10e are also available.
2. Move Shoulder or Elbow and observe the position and transformation matrix. Drag the drawing to rotate; scroll to zoom.
3. Click **Use current position**, change X by 20 mm, and click **Solve position**. A successful solve updates the joints. Failure leaves the current joints unchanged.
4. Name a pose and click **Save current pose**. Adjust the joints and save a second pose. Click **Play waypoints** to see joint interpolation, or **Pause** to interrupt.
5. Click **Export JSON** to save the poses. Use **Import JSON** in a later session. Unsaved poses are lost when the page closes; changing model clears them.

For the already-existing two-plate process animation, see `../web_demo/`. That older demo uses generic arm geometry and loads Three.js from a CDN; the UR workbench itself is completely offline. The two views are not synchronized.

## Calculations and frames

Standard DH: `A_i = RotZ(q_i) TransZ(d_i) TransX(a_i) RotX(alpha_i)`; `T_06 = A_1 ... A_6`. Internally metres and radians; UI positions in millimetres, joints in degrees. The skeleton joins DH frame origins, not manufacturer collision meshes. The displayed origin is the nominal DH base, not a measured printer/world frame.

Published nominal DH dimensions come from [Universal Robots' parameter tables](https://www.universal-robots.com/articles/ur/application-installation/dh-parameters-for-calculations-of-kinematics-and-dynamics), checked 2026-11-10. The lab model remains unconfirmed. No calibrated gripper/TCP offset is included.

Position-only inverse kinematics uses a finite-difference translational Jacobian and damped least squares, seeded from the current pose, with backtracking and a 0.05 mm numerical convergence threshold. This threshold is solver residual, not predicted hardware accuracy. Tool orientation is unconstrained. Failure from one seed does not prove a target unreachable. The +/-360 degree bounds are exploration limits, not verified model or installation limits.

Playback uses smooth interpolation of joint angles, not a Cartesian straight-line move. It is not a collision planner. JSON exports are simulation waypoints, not executable robot programs.

## Checks

From the repository root with Node.js installed:

```powershell
node code/ur_workbench/test.mjs
```

Checks cover closed-form zero poses for all three models, rotation orthonormality, 60 nearby-seed FK/IK position round trips, distant-target rejection, invalid inputs, imported waypoint validation, and browser script syntax. Tests execute the actual embedded core. No dependencies are installed.

Numerical checks do not establish that every UI interaction renders correctly.

## Remaining simulation stages

1. Confirm the actual UR model and gripper; obtain the tool transform and measured cell layout. Do not replace the team's provisional UFactory choice until confirmed.
2. Set up the real ROS 2 runtime. On Ben's current machine, `wsl --list --verbose` reported WSL not installed on 2026-11-10.
3. Build and launch `code/ros2_ws/`; run its normal and missing-part integration tests. The existing controller and simulator remain the source for cycle logic.
4. Add the selected official UR model to a Gazebo/MoveIt scene with calibrated printer, door, plate, fixtures, and tool. Validate full-pose IK and actual path constraints.
5. Connect the robot adapter to the shared controller. Add a simulated camera pipeline, flex-station plant/PID, explicit grasp/release assumptions, and sorting localization.
6. Measure simulated cycle times and fault responses. Separate simulated results from physical verification in the report.

This workbench does not yet model printer motion, plate flexing, adhesion, grasping, loose parts, sensors, dynamics, collisions, or hardware safety. It makes no physical feasibility claims.
