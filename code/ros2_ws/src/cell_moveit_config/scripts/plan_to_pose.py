#!/usr/bin/env python3
"""Plan (and optionally execute) a move for one TCP, from the command line.

Examples (move_group running):
  # put the plate tool 5 mm in front of the plate edge, pointing into the printer (+X), plan only
  ros2 run cell_moveit_config plan_to_pose.py --group tcp_plate --xyz 0.48 0 0.13 --rpy 0 90 0
  # same, and run it on the robot / URSim / mock hardware
  ros2 run cell_moveit_config plan_to_pose.py --group tcp_plate --xyz 0.48 0 0.13 --rpy 0 90 0 --execute
  # named state from the SRDF
  ros2 run cell_moveit_config plan_to_pose.py --group tcp_plate --named home --execute

Positions are metres in the world frame (centre of the UR base on the table, +X toward the printer);
--rpy is the TCP orientation in degrees (roll, pitch, yaw about world X, Y, Z). At each TCP the tool's
+Z points in its working direction, so --rpy 0 90 0 points a tool along +X and --rpy 180 0 0 points it down.
"""
import argparse
import math
import sys

import rclpy
from rclpy.action import ActionClient
from rclpy.node import Node
from geometry_msgs.msg import PoseStamped
from moveit_msgs.action import MoveGroup
from moveit_msgs.msg import Constraints, JointConstraint, MotionPlanRequest, OrientationConstraint, PositionConstraint
from shape_msgs.msg import SolidPrimitive

NAMED = {
    "home": {"shoulder_pan_joint": 0.0, "shoulder_lift_joint": -1.5707, "elbow_joint": 0.0,
             "wrist_1_joint": -1.5707, "wrist_2_joint": 0.0, "wrist_3_joint": 0.0},
}


def quat_from_rpy(r, p, y):
    cr, sr, cp, sp, cy, sy = (math.cos(r / 2), math.sin(r / 2), math.cos(p / 2), math.sin(p / 2),
                              math.cos(y / 2), math.sin(y / 2))
    return (sr * cp * cy - cr * sp * sy, cr * sp * cy + sr * cp * sy, cr * cp * sy - sr * sp * cy,
            cr * cp * cy + sr * sp * sy)


def main():
    ap = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    ap.add_argument("--group", default="tcp_plate", help="tcp_plate, tcp_parts, tcp_clean or ur_manipulator")
    ap.add_argument("--xyz", nargs=3, type=float)
    ap.add_argument("--rpy", nargs=3, type=float, default=[0, 90, 0], help="degrees")
    ap.add_argument("--named", choices=sorted(NAMED))
    ap.add_argument("--tolerance", type=float, default=0.002, help="position tolerance, m")
    ap.add_argument("--angle-tolerance", type=float, default=1.0, help="orientation tolerance, degrees")
    ap.add_argument("--planner", default="", help="OMPL planner id; empty = default (RRTConnect)")
    ap.add_argument("--time", type=float, default=5.0, help="planning time, s")
    ap.add_argument("--speed", type=float, default=0.1, help="velocity and acceleration scaling 0-1")
    ap.add_argument("--execute", action="store_true")
    ap.add_argument("--attempts", type=int, default=3, help="re-plan this many times if a plan is rejected as invalid")
    args = ap.parse_args(rclpy.utilities.remove_ros_args(sys.argv)[1:])
    if not args.named and not args.xyz:
        ap.error("give --xyz (and --rpy) or --named")

    rclpy.init()
    node = Node("plan_to_pose")
    client = ActionClient(node, MoveGroup, "move_action")
    if not client.wait_for_server(timeout_sec=20.0):
        print("move_group is not running (no move_action server)")
        return 2

    req = MotionPlanRequest()
    req.group_name = args.group
    req.start_state.is_diff = True  # start from the robot's current state
    req.num_planning_attempts = 5
    req.allowed_planning_time = args.time
    req.planner_id = args.planner
    req.max_velocity_scaling_factor = args.speed
    req.max_acceleration_scaling_factor = args.speed
    goal = Constraints()
    if args.named:
        for j, v in NAMED[args.named].items():
            goal.joint_constraints.append(JointConstraint(joint_name=j, position=v, tolerance_above=1e-3,
                                                          tolerance_below=1e-3, weight=1.0))
    else:
        tip = args.group if args.group.startswith("tcp_") else "tool0"
        pose = PoseStamped()
        pose.header.frame_id = "world"
        pose.pose.position.x, pose.pose.position.y, pose.pose.position.z = args.xyz
        q = quat_from_rpy(*[math.radians(a) for a in args.rpy])
        pose.pose.orientation.x, pose.pose.orientation.y, pose.pose.orientation.z, pose.pose.orientation.w = q
        pc = PositionConstraint()
        pc.header = pose.header
        pc.link_name = tip
        sphere = SolidPrimitive(type=SolidPrimitive.SPHERE, dimensions=[args.tolerance])
        pc.constraint_region.primitives.append(sphere)
        pc.constraint_region.primitive_poses.append(pose.pose)
        pc.weight = 1.0
        oc = OrientationConstraint()
        oc.header = pose.header
        oc.link_name = tip
        oc.orientation = pose.pose.orientation
        tol = math.radians(args.angle_tolerance)
        oc.absolute_x_axis_tolerance = oc.absolute_y_axis_tolerance = oc.absolute_z_axis_tolerance = tol
        oc.weight = 1.0
        goal.position_constraints.append(pc)
        goal.orientation_constraints.append(oc)
    req.goal_constraints.append(goal)

    msg = MoveGroup.Goal()
    msg.request = req
    msg.planning_options.plan_only = not args.execute
    msg.planning_options.replan = False

    # OMPL's path smoothing can occasionally clip an obstacle; MoveIt then rejects the plan as invalid
    # (error -2) instead of running it. Plan again a few times before giving up.
    for attempt in range(1, args.attempts + 1):
        send = client.send_goal_async(msg)
        rclpy.spin_until_future_complete(node, send)
        handle = send.result()
        if not handle.accepted:
            print("goal rejected")
            return 1
        res_f = handle.get_result_async()
        rclpy.spin_until_future_complete(node, res_f)
        res = res_f.result().result
        if res.error_code.val != -2:
            break
        print(f"attempt {attempt}: plan clipped an obstacle after smoothing, planning again")
    code = res.error_code.val
    traj = res.planned_trajectory.joint_trajectory
    ok = code == 1
    dur = traj.points[-1].time_from_start if traj.points else None
    print(f"{'OK' if ok else 'FAILED'} (MoveIt error code {code}); planning {res.planning_time:.2f} s; "
          f"{len(traj.points)} points" + (f", motion {dur.sec + dur.nanosec * 1e-9:.1f} s" if dur else "")
          + ("; executed" if ok and args.execute else ""))
    if ok and traj.points:
        final = dict(zip(traj.joint_names, traj.points[-1].positions))
        print("final joints (deg): " + ", ".join(f"{j.replace('_joint', '')}={math.degrees(v):.1f}" for j, v in final.items()))
    node.destroy_node()
    rclpy.shutdown()
    return 0 if ok else 1


if __name__ == "__main__":
    sys.exit(main())
