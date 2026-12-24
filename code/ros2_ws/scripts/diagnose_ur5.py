"""Collect read-only UR5 launch evidence into the shared project folder.

Run inside the user's Ubuntu session. No launches, installs or motion commands.
"""
from datetime import datetime, timezone
from pathlib import Path
import os
import subprocess
import shlex
import sys


def probe_planning():
    """Ask IK and collision services about HOME without executing a trajectory."""
    import rclpy
    from moveit_msgs.msg import PlanningSceneComponents
    from moveit_msgs.srv import GetPlanningScene, GetPositionIK, GetStateValidity
    rclpy.init()
    node = rclpy.create_node("ur5_stationary_diagnostic")

    def call(kind, name, request):
        client = node.create_client(kind, name)
        try:
            if not client.wait_for_service(timeout_sec=3):
                raise RuntimeError(f"Service unavailable: {name}")
            future = client.call_async(request)
            rclpy.spin_until_future_complete(node, future, timeout_sec=8)
            if not future.done():
                raise TimeoutError(name)
            return future.result()
        finally:
            node.destroy_client(client)

    def validity(state, label):
        request = GetStateValidity.Request()
        request.robot_state = state
        request.group_name = "ur_manipulator"
        result = call(GetStateValidity, "/check_state_validity", request)
        print(f"{label}: valid={result.valid}")
        for contact in result.contacts:
            print(f"CONTACT: {contact.contact_body_1} / {contact.contact_body_2}")

    try:
        request = GetPlanningScene.Request()
        request.components.components = (PlanningSceneComponents.ROBOT_STATE |
                                         PlanningSceneComponents.ROBOT_STATE_ATTACHED_OBJECTS)
        state = call(GetPlanningScene, "/get_planning_scene", request).scene.robot_state
        print(f"CURRENT JOINTS: {state.joint_state}")
        validity(state, "CURRENT STATE")
        for avoid in (False, True):
            request = GetPositionIK.Request()
            ik = request.ik_request
            ik.group_name, ik.ik_link_name = "ur_manipulator", "tool0"
            ik.robot_state = state
            ik.avoid_collisions = avoid
            ik.timeout.sec = 2
            ik.pose_stamped.header.frame_id = "world"
            ik.pose_stamped.pose.position.x = 0.05
            ik.pose_stamped.pose.position.y = -0.30
            ik.pose_stamped.pose.position.z = 0.50
            ik.pose_stamped.pose.orientation.x = 1.0
            result = call(GetPositionIK, "/compute_ik", request)
            print(f"HOME IK avoid_collisions={avoid}: {result.error_code}")
            if result.error_code.val == 1:
                print(f"HOME JOINTS: {result.solution.joint_state}")
                validity(result.solution, "HOME CANDIDATE")
    finally:
        node.destroy_node()
        rclpy.shutdown()


def collect(home, repo, query_ros=True):
    lines = ["UR5 DIAGNOSTIC (no movement requested)", datetime.now(timezone.utc).isoformat()]
    lines += [f"HOME: {home}", f"SOURCE: {repo}"]
    runs = sorted((home / ".ros/ur5_printer_cell").glob("*/events.jsonl"),
                  key=lambda p: p.stat().st_mtime, reverse=True)
    for file in runs[:4]:
        lines += [f"\nCELL RUN: {file}", file.read_text(errors="replace")[-14000:] or "(empty: no result recorded)"]
    logs = sorted((home / ".ros/log").glob("*/launch.log"),
                  key=lambda p: p.stat().st_mtime, reverse=True)
    for file in logs[:2]:
        text = file.read_text(errors="replace").splitlines()
        important = [s for s in text if any(key in s.lower() for key in
                     ("error", "fault", "collision", "failed", "exception", "traceback", "plan tool", "ready for", "controller"))]
        lines += [f"\nLAUNCH: {file}", "\n".join(important[-65:]), "\nLAST LINES:", "\n".join(text[-15:])]
    # ROS writes node output separately from launch.log, often directly under
    # ~/.ros/log. Include those files: launch.log alone can omit planner errors.
    node_logs = sorted(
        (p for p in (home / ".ros/log").rglob("*.log")
         if p.name != "launch.log" and any(
             name in p.name.lower() for name in ("move_group", "cell", "python"))),
        key=lambda p: ("move_group" in p.name.lower() or "cell" in p.name.lower(),
                       p.stat().st_mtime), reverse=True)
    seen = set()
    for file in node_logs:
        resolved = file.resolve()
        if resolved in seen:
            continue
        seen.add(resolved)
        with file.open("rb") as stream:
            stream.seek(max(0, file.stat().st_size - 200000))
            text = stream.read().decode("utf-8", errors="replace").splitlines()
        important = [s for s in text if any(key in s.lower() for key in
                     ("error", "failed", "collision", "invalid", "exception",
                      "planner", "pipeline", "trajectory", "controller", "fault"))]
        lines += [f"\nNODE LOG: {file}", "\n".join(important[-80:]),
                  "\nNODE LAST LINES:", "\n".join(text[-25:])]
        if len(seen) >= 10:
            break
    for relative in ("config/moveit_controllers.yaml", "launch/ur_moveit.launch.py"):
        file = Path("/opt/ros/jazzy/share/ur_moveit_config") / relative
        lines += [f"\nINSTALLED CONFIG: {file}", file.read_text(errors="replace") if file.is_file() else "MISSING"]
    world = home / ".ros/ur5_printer_cell/presentation/cell.sdf"
    lines += [f"\nPRESENTATION WORLD EXISTS: {world.is_file()}"]
    if query_ros and Path("/opt/ros/jazzy/setup.bash").is_file():
        env = {**os.environ, "ROS_DOMAIN_ID": "79", "ROS_AUTOMATIC_DISCOVERY_RANGE": "LOCALHOST"}
        for command in ("ros2 node list", "ros2 action list", "ros2 control list_controllers"):
            lines += [f"\nREAD-ONLY QUERY: {command}"]
            try:
                result = subprocess.run(["bash", "-c", f"source /opt/ros/jazzy/setup.bash; {command}"],
                                        env=env, capture_output=True, text=True, timeout=7)
                lines += [result.stdout, result.stderr, f"exit={result.returncode}"]
            except subprocess.TimeoutExpired:
                lines += ["Query timed out after 7 seconds; no state was changed."]
        command = ("source /opt/ros/jazzy/setup.bash; python3 " +
                   shlex.quote(str(Path(__file__).resolve())) + " --probe-planning")
        lines += ["\nSTATIONARY IK AND COLLISION CHECK (no execution):"]
        try:
            result = subprocess.run(["bash", "-c", command], env=env,
                                    capture_output=True, text=True, timeout=45)
            lines += [result.stdout, result.stderr, f"exit={result.returncode}"]
        except subprocess.TimeoutExpired:
            lines += ["Stationary planning checks timed out; no motion was requested."]
    destination = repo / "_scratch/ur5_diagnostic.txt"
    destination.parent.mkdir(parents=True, exist_ok=True)
    destination.write_text("\n".join(lines), encoding="utf-8")
    return destination


if __name__ == "__main__":
    if "--probe-planning" in sys.argv:
        probe_planning()
        sys.exit(0)
    repo = Path(__file__).resolve().parents[3]
    destination = collect(Path.home(), repo)
    print(f"Diagnostic saved: {destination}")
    print("No simulation restart, installation or motion was requested.")
