"""Manual-start ROS node for the complete synthetic two-plate cycle."""
import csv
import json
from pathlib import Path
import threading
import time
from uuid import uuid4

import rclpy
from rclpy.node import Node
from rclpy.executors import MultiThreadedExecutor
from rclpy.qos import QoSProfile, DurabilityPolicy
from rosgraph_msgs.msg import Clock
from sensor_msgs.msg import JointState
from std_msgs.msg import String
from std_srvs.srv import Trigger
from controller_manager_msgs.srv import ListControllers
from ament_index_python.packages import get_package_share_directory
from cell_control.controller import Controller
from cell_control.models import Settings, load_jobs
from .cycle import GazeboCellIO
from .motion import Motion


class CellNode(Node):
    def __init__(self):
        super().__init__("ur5_printer_cell")
        default_jobs = Path(get_package_share_directory("printer_tending_demo")) / "config/jobs.json"
        self.jobs = load_jobs(Path(self.declare_parameter("jobs_file", str(default_jobs)).value))
        if any(len(job.parts) > 4 for job in self.jobs):
            raise ValueError("This display supports the four-part sample plate; extend scene.py for larger jobs")
        if sum(len(job.parts) for job in self.jobs) > 12:
            raise ValueError("This scene has twelve sorted-part display slots; extend scene.py for more jobs")
        self.scenario = self.declare_parameter("scenario", "normal").value
        if self.scenario not in ("normal", "missing", "stuck", "hot", "estop", "printer-fault", "unseated"):
            raise ValueError("Unknown scenario")
        self.clock_seen = self.joints_seen = 0.0
        self.previous_clock = None
        self.create_subscription(Clock, "/clock", self.clock_callback, 10)
        self.create_subscription(JointState, "/joint_states", self.joints_callback, 10)
        self.controller_client = self.create_client(ListControllers, "/controller_manager/list_controllers")
        self.motion = Motion(self)
        self.io = GazeboCellIO(self.motion, self.scenario)
        self.motion.io = self.io
        self.events = self.create_publisher(String, "/cell/events",
                         QoSProfile(depth=100, durability=DurabilityPolicy.TRANSIENT_LOCAL))
        self.output = Path.home() / ".ros" / "ur5_printer_cell" / str(uuid4())
        self.output.mkdir(parents=True)
        self.log = (self.output / "events.jsonl").open("w", encoding="utf-8")
        self.shutdown_event = threading.Event()
        self.worker = None
        self.started = False
        self.start_lock = threading.Lock()
        self.create_service(Trigger, "/cell/start", self.start_callback)
        self.create_service(Trigger, "/cell/stop", self.stop_callback)
        self.timer = self.create_timer(0.25, self.tick)
        self.get_logger().info("SIMULATION ONLY. Ready for /cell/start; no automatic movement.")
        self.get_logger().info(f"Run records: {self.output}")

    def clock_callback(self, msg):
        stamp = (msg.clock.sec, msg.clock.nanosec)
        if stamp != self.previous_clock:
            self.clock_seen = time.monotonic()
            self.previous_clock = stamp

    def joints_callback(self, msg):
        if len(msg.position) >= 6:
            self.joints_seen = time.monotonic()

    def tick(self):
        if self.started and time.monotonic() - self.clock_seen < 2:
            self.io.tick()

    def emit(self, event):
        line = json.dumps({"wall_s": time.time(), "simulation": True, **event})
        self.log.write(line + "\n")
        self.log.flush()
        self.events.publish(String(data=line))
        self.get_logger().info(line)

    def start_callback(self, request, response):
        with self.start_lock:
            if self.started:
                response.success, response.message = False, "Already started; relaunch to reset the scene"
                return response
            if self.motion.stopped.is_set():
                response.success, response.message = False, "Stop latched; relaunch to reset"
                return response
            now = time.monotonic()
            if now - self.clock_seen > 2 or now - self.joints_seen > 2:
                response.success, response.message = False, "Gazebo clock/joints not fresh. Check launch output and press Play."
                return response
            self.started = True
            self.worker = threading.Thread(target=self.run_cycle, daemon=True)
            self.worker.start()
            response.success, response.message = True, "Starting synthetic printer cycle with UR5 motions"
            return response

    def stop_callback(self, request, response):
        self.shutdown_event.set()
        self.io.stop()
        response.success, response.message = True, "Stop latched; motion cancellation requested. Relaunch to reset."
        return response

    def run_cycle(self):
        controller = None
        try:
            if not self.controller_client.wait_for_service(timeout_sec=30):
                raise RuntimeError("Controller manager missing")
            reply = self.motion.wait(self.controller_client.call_async(ListControllers.Request()))
            if not any(c.name == "joint_trajectory_controller" and c.state == "active" for c in reply.controller):
                raise RuntimeError("joint_trajectory_controller is not active")
            self.motion.prepare()
            controller = Controller(self.io, self.jobs, time.monotonic, self.emit,
                                    Settings(wait_timeout_s=1800))
            while not self.shutdown_event.is_set() and not controller.terminal:
                if time.monotonic() - self.clock_seen > 3:
                    raise RuntimeError("Gazebo paused or clock lost")
                self.motion.check_display()
                controller.step()
                self.shutdown_event.wait(0.10)
            if not controller.terminal:
                controller.trip("User stopped the simulation")
            self.emit({"event": "run_result", "state": controller.state,
                       "completed_jobs": len(controller.completed), "total_jobs": len(self.jobs),
                       "sorted_parts": len(self.io.cell.bins), "fault": controller.fault})
        except Exception as error:
            self.io.stop()
            self.emit({"event": "run_result", "state": "fault", "fault": str(error)})
        finally:
            if self.io.pid_rows:
                with (self.output / "flex_pid.csv").open("w", newline="", encoding="utf-8") as stream:
                    writer = csv.writer(stream)
                    writer.writerow(["time_s", "target_rad", "position_rad", "effort_demo_units"])
                    writer.writerows(self.io.pid_rows)
            self.get_logger().info("Cycle finished; Gazebo remains open. Relaunch for a fresh run.")

    def close(self):
        self.shutdown_event.set()
        self.motion.close()
        if self.worker:
            self.worker.join(timeout=5)
        if not self.worker or not self.worker.is_alive():
            self.log.close()


def main():
    rclpy.init()
    node = CellNode()
    executor = MultiThreadedExecutor(num_threads=4)
    executor.add_node(node)
    try:
        executor.spin()
    except KeyboardInterrupt:
        pass
    finally:
        node.close()
        executor.shutdown(timeout_sec=5)
        node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()
