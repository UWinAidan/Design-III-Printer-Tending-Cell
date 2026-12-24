"""MoveIt planning/execution and Gazebo display payloads, simulation only."""
import json
import math
import subprocess
import threading
import time

from action_msgs.msg import GoalStatus
from geometry_msgs.msg import Pose
from moveit_msgs.action import ExecuteTrajectory, MoveGroup
from moveit_msgs.msg import (AttachedCollisionObject, CollisionObject, Constraints,
                             JointConstraint, OrientationConstraint, PlanningSceneComponents)
from moveit_msgs.srv import (ApplyPlanningScene, GetCartesianPath, GetPlanningScene,
                            GetPositionIK)
from rclpy.action import ActionClient
from rclpy.duration import Duration
from rclpy.time import Time
from shape_msgs.msg import SolidPrimitive
from tf2_ros import Buffer, TransformListener
from .scene import BOXES, HOME, PLATE_CENTRES, PLATE_SIZE, TOOL_TO_PLATE, part_offset


def pose(xyz, down=True):
    result = Pose()
    result.position.x, result.position.y, result.position.z = map(float, xyz)
    if down:
        result.orientation.x = 1.0
    else:
        result.orientation.w = 1.0
    return result


def box_object(name, xyz, size, frame="world", down=False):
    obj = CollisionObject()
    obj.id, obj.header.frame_id = name, frame
    obj.operation = CollisionObject.ADD
    primitive = SolidPrimitive(type=SolidPrimitive.BOX, dimensions=list(size))
    obj.primitives, obj.primitive_poses = [primitive], [pose(xyz, down)]
    return obj


class Motion:
    def __init__(self, node):
        self.node = node
        self.move_group = ActionClient(node, MoveGroup, "/move_action")
        self.execute = ActionClient(node, ExecuteTrajectory, "/execute_trajectory")
        self.cartesian = node.create_client(GetCartesianPath, "/compute_cartesian_path")
        self.scene = node.create_client(ApplyPlanningScene, "/apply_planning_scene")
        self.get_scene = node.create_client(GetPlanningScene, "/get_planning_scene")
        self.ik = node.create_client(GetPositionIK, "/compute_ik")
        self.tf = Buffer()
        self.tf_listener = TransformListener(self.tf, node)
        self.active_goal = None
        self.stopped = threading.Event()
        self.display_stop = threading.Event()
        self.lock = threading.RLock()
        self.plates = {p: PLATE_CENTRES[p] for p in ("A", "B")}
        self.parts = {}
        self.completed_parts = []
        self.part_indices = {}
        self.carried = None
        self.io = None
        self.display_error = None
        self.display = threading.Thread(target=self._display_loop, daemon=True)

    def wait(self, future, timeout=30, cancellable=True):
        event = threading.Event()
        future.add_done_callback(lambda _: event.set())
        deadline = time.monotonic() + timeout
        while not event.wait(0.05):
            if time.monotonic() > deadline or (cancellable and self.stopped.is_set()):
                self.stop()
                raise TimeoutError("ROS operation timed out or simulation was stopped")
        if future.exception():
            raise future.exception()
        return future.result()

    def prepare(self):
        for client in (self.move_group, self.execute):
            if not client.wait_for_server(timeout_sec=60):
                raise RuntimeError("MoveIt action server missing. Run the supplied launch script.")
        for client in (self.scene, self.cartesian, self.get_scene, self.ik):
            if not client.wait_for_service(timeout_sec=20):
                raise RuntimeError("MoveIt service missing")
        request = ApplyPlanningScene.Request()
        request.scene.is_diff = True
        request.scene.robot_state.is_diff = True
        request.scene.world.collision_objects = [box_object(b.name, b.xyz, b.size) for b in BOXES]
        request.scene.world.collision_objects += [
            box_object(f"plate_{p}", centre, PLATE_SIZE) for p, centre in self.plates.items()]
        # Deliberately small conceptual end effector; tool0 axes point downward at targets.
        gripper = AttachedCollisionObject()
        gripper.link_name = "tool0"
        gripper.touch_links = ["tool0", "wrist_3_link", "flange"]
        gripper.object = box_object("gripper_proxy", (0, 0, 0.025), (0.045, 0.045, 0.05), "tool0")
        request.scene.robot_state.attached_collision_objects = [gripper]
        if not self.wait(self.scene.call_async(request)).success:
            raise RuntimeError("MoveIt rejected the planning scene")
        self.display.start()
        self.move(HOME)

    def action(self, client, goal, timeout=90):
        if self.stopped.is_set():
            raise RuntimeError("Motion stop is latched")
        # Never cancel the send future itself: a late acceptance must be cancelled.
        sent = client.send_goal_async(goal)
        try:
            handle = self.wait(sent, 10)
        except Exception:
            def cancel_late(future):
                if not future.cancelled() and future.exception() is None:
                    accepted = future.result()
                    if accepted and accepted.accepted:
                        accepted.cancel_goal_async()
            sent.add_done_callback(cancel_late)
            raise
        if not handle.accepted:
            raise RuntimeError("MoveIt rejected the motion goal")
        self.active_goal = handle
        if self.stopped.is_set():
            handle.cancel_goal_async()
            raise RuntimeError("Motion stopped during goal acceptance")
        try:
            result = self.wait(handle.get_result_async(), timeout)
            if result.status != GoalStatus.STATUS_SUCCEEDED or result.result.error_code.val != 1:
                error = result.result.error_code
                raise RuntimeError(f"MoveIt motion failed: status={result.status}, code={error.val}, "
                                   f"message={getattr(error, 'message', '')}, "
                                   f"source={getattr(error, 'source', '')}")
            return result.result
        finally:
            self.active_goal = None

    def joint_target(self, xyz):
        # Use the monitored state (including attached payloads) as the IK seed.
        # A valid IK endpoint is still only a goal: OMPL must validate the route.
        scene_request = GetPlanningScene.Request()
        scene_request.components.components = (PlanningSceneComponents.ROBOT_STATE |
                                                PlanningSceneComponents.ROBOT_STATE_ATTACHED_OBJECTS)
        state = self.wait(self.get_scene.call_async(scene_request)).scene.robot_state
        request = GetPositionIK.Request()
        request.ik_request.group_name = "ur_manipulator"
        request.ik_request.ik_link_name = "tool0"
        request.ik_request.robot_state = state
        request.ik_request.avoid_collisions = True
        request.ik_request.timeout.sec = 3
        request.ik_request.pose_stamped.header.frame_id = "world"
        request.ik_request.pose_stamped.pose = pose(xyz)
        response = self.wait(self.ik.call_async(request))
        if response.error_code.val != 1:
            raise RuntimeError(f"No collision-free IK for {xyz}: {response.error_code}")
        joints = response.solution.joint_state
        required = ("shoulder_pan_joint", "shoulder_lift_joint", "elbow_joint",
                    "wrist_1_joint", "wrist_2_joint", "wrist_3_joint")
        positions = dict(zip(joints.name, joints.position))
        if any(name not in positions or not math.isfinite(positions[name]) for name in required):
            raise RuntimeError("IK returned incomplete or non-finite UR5 joint positions")
        constraints = Constraints()
        constraints.joint_constraints = [JointConstraint(
            joint_name=name, position=positions[name], tolerance_above=0.001,
            tolerance_below=0.001, weight=1.0) for name in required]
        self.node.get_logger().info(f"Collision-free IK goal: {dict((n, round(positions[n], 3)) for n in required)}")
        return constraints

    def move(self, xyz, linear=False):
        self.node.get_logger().info(f"{'LINEAR' if linear else 'PLAN'} tool0 -> {tuple(round(v, 3) for v in xyz)}")
        if linear:
            request = GetCartesianPath.Request()
            request.header.frame_id = "world"
            request.start_state.is_diff = True
            request.group_name, request.link_name = "ur_manipulator", "tool0"
            request.waypoints = [pose(xyz)]
            request.max_step = 0.005
            request.jump_threshold = 1.5
            request.avoid_collisions = True
            # Scale Cartesian retiming where supported by the installed Jazzy messages.
            if hasattr(request, "max_velocity_scaling_factor"):
                request.max_velocity_scaling_factor = 0.15
                request.max_acceleration_scaling_factor = 0.10
            response = self.wait(self.cartesian.call_async(request))
            if response.error_code.val != 1 or response.fraction < 0.999:
                raise RuntimeError(f"Straight path blocked/unreachable ({response.fraction:.1%}); no partial path executed")
            trajectory = response.solution
            if not trajectory.joint_trajectory.points:
                raise RuntimeError("Empty Cartesian trajectory")
            # Slow down a valid timed trajectory without discarding its timing.
            for point in trajectory.joint_trajectory.points:
                seconds = point.time_from_start.sec + point.time_from_start.nanosec / 1e9
                point.time_from_start = Duration(seconds=seconds * 2.0).to_msg()
                point.velocities = [v / 2 for v in point.velocities]
                point.accelerations = [v / 4 for v in point.accelerations]
            if trajectory.joint_trajectory.points[-1].time_from_start.sec == 0 and \
                    trajectory.joint_trajectory.points[-1].time_from_start.nanosec == 0:
                raise RuntimeError("Cartesian trajectory has no timing; MoveIt retiming required")
            self.action(self.execute, ExecuteTrajectory.Goal(trajectory=trajectory))
        else:
            goal = MoveGroup.Goal()
            request = goal.request
            request.group_name = "ur_manipulator"
            request.num_planning_attempts = 10
            request.allowed_planning_time = 20.0
            request.pipeline_id = "ompl"
            request.planner_id = "RRTConnectkConfigDefault"
            request.max_velocity_scaling_factor = 0.15
            request.max_acceleration_scaling_factor = 0.10
            request.start_state.is_diff = True
            constraints = self.joint_target(xyz)
            orientation = OrientationConstraint()
            orientation.header.frame_id, orientation.link_name, orientation.weight = "world", "tool0", 1.0
            orientation.orientation.x = 1.0
            orientation.absolute_x_axis_tolerance = 0.03
            orientation.absolute_y_axis_tolerance = 0.03
            orientation.absolute_z_axis_tolerance = 0.03
            request.goal_constraints = [constraints]
            # Keep a carried plate level during free-space planning, not only at the goal.
            if self.carried and self.carried[0] == "plate":
                request.path_constraints.orientation_constraints = [orientation]
            goal.planning_options.plan_only = False
            goal.planning_options.replan = False
            self.action(self.move_group, goal)
        self.check_display()

    def update_scene(self, world=(), attached=()):
        request = ApplyPlanningScene.Request()
        request.scene.is_diff = request.scene.robot_state.is_diff = True
        request.scene.world.collision_objects = list(world)
        request.scene.robot_state.attached_collision_objects = list(attached)
        if not self.wait(self.scene.call_async(request)).success:
            raise RuntimeError("Failed to update payload collision geometry")

    def _attach(self, name, size, offset):
        removed = CollisionObject(id=name, operation=CollisionObject.REMOVE)
        attached = AttachedCollisionObject(link_name="tool0", touch_links=["tool0", "wrist_3_link", "flange"])
        attached.object = box_object(name, offset, size, "tool0")
        self.update_scene([removed], [attached])

    def _detach(self, name, xyz, size):
        removed = AttachedCollisionObject(link_name="tool0")
        removed.object.id, removed.object.operation = name, CollisionObject.REMOVE
        self.update_scene([box_object(name, xyz, size)], [removed])

    def attach_plate(self, plate):
        # Downward tool quaternion maps local +Z to world -Z.
        self._attach(f"plate_{plate}", PLATE_SIZE, (0.128, 0, 0.08))
        payloads = []
        with self.io.lock:
            labels = sorted(self.io.cell.labels[plate])
        for label in labels:
            index = self.part_indices[(plate, label)]
            offset = part_offset(index)
            attached = AttachedCollisionObject(link_name="tool0", touch_links=["tool0"])
            attached.object = box_object(f"part_{plate}_{index}",
                (0.128 + offset[0], -offset[1], 0.08 - offset[2]), (0.035,0.035,0.03), "tool0")
            payloads.append(attached)
        if payloads:
            self.update_scene(attached=payloads)
        with self.lock:
            self.carried = ("plate", plate)

    def detach_plate(self, plate, centre):
        self._detach(f"plate_{plate}", centre, PLATE_SIZE)
        removed, objects = [], []
        with self.io.lock:
            labels = sorted(self.io.cell.labels[plate])
        for label in labels:
            index = self.part_indices[(plate, label)]
            name = f"part_{plate}_{index}"
            item = AttachedCollisionObject(link_name="tool0")
            item.object.id, item.object.operation = name, CollisionObject.REMOVE
            removed.append(item)
            offset = part_offset(index)
            objects.append(box_object(name, tuple(centre[i]+offset[i] for i in range(3)), (0.035,0.035,0.03)))
        if removed:
            self.update_scene(objects, removed)
        with self.lock:
            self.plates[plate] = centre
            self.carried = None

    def new_job(self, plate, job):
        with self.lock:
            for index, part in enumerate(job.parts):
                self.part_indices[(plate, part.label)] = index
                self.parts.pop((plate, part.label), None)

    def part_position(self, plate, label):
        with self.lock:
            return tuple(self.plates[plate][i] + part_offset(self.part_indices[(plate, label)])[i] for i in range(3))

    def attach_part(self, plate, label):
        self._attach(f"part_{plate}_{self.part_indices[(plate, label)]}", (0.035, 0.035, 0.03), (0, 0, 0.07))
        with self.lock:
            self.carried = ("part", plate, label)

    def detach_part(self, plate, label, xyz):
        name = f"part_{plate}_{self.part_indices[(plate, label)]}"
        removed = AttachedCollisionObject(link_name="tool0")
        removed.object.id, removed.object.operation = name, CollisionObject.REMOVE
        sorted_name = f"sorted_{len(self.completed_parts)}"
        self.update_scene([box_object(sorted_name, xyz, (0.035,0.035,0.03))], [removed])
        with self.lock:
            self.completed_parts.append(xyz)
            self.parts[(plate, label)] = (0, 0, -5-self.part_indices[(plate, label)])
            self.carried = None

    def flex(self, rows):
        # The plant is calculated offline; pacing makes the station step visible.
        if self.stopped.wait(2):
            raise RuntimeError("Stopped during flex demonstration")

    def stop(self):
        self.stopped.set()
        if self.active_goal:
            self.active_goal.cancel_goal_async()

    def check_display(self):
        if self.display_error:
            raise RuntimeError(f"Gazebo display failed: {self.display_error}")

    def _set_pose(self, name, xyz, quaternion=(0, 0, 0, 1)):
        x, y, z = xyz
        qx, qy, qz, qw = quaternion
        request = (f'name: "{name}", position: {{x: {x}, y: {y}, z: {z}}}, '
                   f'orientation: {{x: {qx}, y: {qy}, z: {qz}, w: {qw}}}')
        result = subprocess.run(["gz", "service", "-s", "/world/printer_cell/set_pose",
                                 "--reqtype", "gz.msgs.Pose", "--reptype", "gz.msgs.Boolean",
                                 "--timeout", "1000", "--req", request],
                                capture_output=True, text=True, timeout=3, check=True)
        if "true" not in result.stdout.lower():
            raise RuntimeError(f"set_pose {name}: {result.stdout} {result.stderr}")

    @staticmethod
    def transform_offset(transform, offset):
        # Rotate a local offset by quaternion, then translate.
        q = transform.rotation
        u = (q.x, q.y, q.z)
        cross = lambda a, b: (a[1]*b[2]-a[2]*b[1], a[2]*b[0]-a[0]*b[2], a[0]*b[1]-a[1]*b[0])
        uv = cross(u, offset)
        uuv = cross(u, uv)
        t = transform.translation
        return tuple((t.x, t.y, t.z)[i] + offset[i] + 2*(q.w*uv[i]+uuv[i]) for i in range(3))

    def _display_loop(self):
        last = {}
        while not self.display_stop.wait(0.12):
            try:
                if not self.tf.can_transform("world", "tool0", Time()):
                    continue
                transform = self.tf.lookup_transform("world", "tool0", Time()).transform
                q = transform.rotation
                tool_q = (q.x, q.y, q.z, q.w)
                with self.lock:
                    plates = dict(self.plates)
                    carried = self.carried
                    if carried and carried[0] == "plate":
                        plates[carried[1]] = self.transform_offset(transform, (0.128, 0, 0.08))
                    models = {f"plate_{p}": (xyz, tool_q if carried == ("plate", p) else (0,0,0,1)) for p, xyz in plates.items()}
                    models["gripper_proxy"] = (self.transform_offset(transform, (0,0,0.035)), tool_q)
                    for index, xyz in enumerate(self.completed_parts):
                        models[f"sorted_{index}"] = (xyz, (0,0,0,1))
                    if self.io:
                        with self.io.lock:
                            for (plate, label), index in self.part_indices.items():
                                key = (plate, label)
                                xyz = self.parts.get(key, (0, 0, -5-index))
                                if label in self.io.cell.labels[plate] or label in self.io.cell.loose[plate]:
                                    offset = part_offset(index)
                                    xyz = tuple(plates[plate][i] + offset[i] for i in range(3))
                                if carried == ("part", plate, label):
                                    xyz = self.transform_offset(transform, (0,0,0.07))
                                models[f"part_{plate}_{index}"] = (xyz, (0,0,0,1))
                for name, (xyz, quat) in models.items():
                    rounded = tuple(round(v, 4) for v in (*xyz, *quat))
                    if last.get(name) != rounded:
                        self._set_pose(name, xyz, quat)
                        last[name] = rounded
            except Exception as error:
                self.display_error = str(error)
                self.node.get_logger().error(f"Display stopped: {error}")
                self.stop()
                return

    def close(self):
        self.stop()
        self.display_stop.set()
        if self.display.is_alive():
            self.display.join(timeout=5)
