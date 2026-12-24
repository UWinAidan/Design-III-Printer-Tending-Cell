# Printer clearance in the 3D demo

Updated 2026-11-03 for Ben's X1 Carbon project. UFactory is the tentative robot supplier; the exact arm, gripper and mounting position are undecided.

This HTML is an offline visual simulation. It sends no robot or printer commands. Its generic two-link arm and printer dimensions are conceptual scene geometry, not an X1 Carbon CAD model or a UFactory robot model. Passing these checks does not authorize physical motion.

## Changes

- Align in front of the printer before entry. Insert and remove a plate along a straight path through the front opening. Withdraw the arm before moving sideways. Avoid spline overshoot inside the printer.
- Use the same arm geometry for drawing and clearance checks. Check both arm links and the gripper against inflated side, rear, roof, base and front-sill boxes.
- Include both plates, their tabs, an envelope for attached prints, and a carried part. Include an oriented door envelope covering its frame and handle.
- Keep the simulated door fixed open during normal movement. The separate closed-door scenario demonstrates rejection; there is no real door sensor or door actuator.
- Shift the conceptual rack away from the open door and keep the elbow toward the front of the workcell.
- Precheck each entire proposed operation at 2,049 time samples with an extra clearance allowance. Reject an operation before changing its displayed state or moving the arm if any sample fails. No unchecked fallback motion is used.
- Restore at the start of a scenario rather than jumping directly to an unchecked saved step.

## Validation

All 59 transitions across the normal and stuck-part traces passed 120,891 preflight samples and 59,059 additional trajectory samples. Transition endpoints remain continuous, and the two illustrated arm links retain their fixed lengths. Negative checks reject a closed door, a link crossing a side even when the gripper is clear, out-of-reach and invalid coordinates. Primitive tests cover segment crossings between endpoints, link radius and stationary overlap.

These are dense sampled tests of simplified geometry, not a proof of continuous collision avoidance. The scene-unit clearance is not a measured millimetre clearance. Joint limits, actual tool orientation, robot self-collision, wiring, all workcell fixtures, calibration errors, deflection, braking distance and physical interlocks are not validated here.

## Before connecting a real arm

Choose the exact UFactory model and obtain its robot description and collision geometry. Measure the X1 Carbon, door and opening, arm mounting transform, bed position, gripper and payload. Build a calibrated planning scene with the printer and workcell fixtures. Use the real robot's kinematics, joint limits and collision planner, including the attached tool and plate. Confirm the actual door state and printer readiness before enabling entry. Validate the installation and execute supervised low-speed clearance trials before production use.

MoveIt 2's planning scene is the intended ROS approach to model obstacles and attached payloads: https://moveit.picknik.ai/main/doc/examples/planning_scene_ros_api/planning_scene_ros_api_tutorial.html
