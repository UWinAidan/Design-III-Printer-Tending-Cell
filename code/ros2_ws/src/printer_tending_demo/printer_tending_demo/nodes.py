"""ROS 2 transport. Every supplied device is simulated; no hardware driver here."""
import json
from pathlib import Path
import threading
import time
from uuid import uuid4

import rclpy
from rclpy.callback_groups import ReentrantCallbackGroup
from rclpy.executors import MultiThreadedExecutor
from rclpy.node import Node
from rclpy.qos import DurabilityPolicy, QoSProfile
from std_msgs.msg import String
from ament_index_python.packages import get_package_share_directory
from tending_interfaces.srv import DeviceCommand

from cell_control.controller import Controller
from cell_control.models import Fault, load_jobs
from cell_control.simulator import SimCell
from .protocol import COMMANDS, CellClient, SimulationWorld, status_to_dict


def call(client, command, payload, timeout=2.0):
    """Wait outside callbacks, or in a reentrant group with a multithreaded executor."""
    request = DeviceCommand.Request(command=command, payload_json=json.dumps(payload))
    future = client.call_async(request)
    done = threading.Event()
    future.add_done_callback(lambda _: done.set())
    if not done.wait(timeout):
        future.cancel()
        raise TimeoutError(f"No acknowledgement for {command} within {timeout} s")
    response = future.result()
    if response is None or not response.success:
        raise Fault(response.message if response else f"No response for {command}")
    return json.loads(response.payload_json)


class WorldNode(Node):
    def __init__(self):
        super().__init__("sim_world")
        scenario = self.declare_parameter("scenario", "normal").value
        if scenario not in ("normal", "stuck", "missing", "hot", "printer-fault", "estop", "unseated"):
            raise ValueError(f"Unknown simulation scenario: {scenario}")
        tick_s = self.declare_parameter("tick_s", 0.25).value
        if tick_s <= 0:
            raise ValueError("tick_s must be positive")
        self.world = SimulationWorld(SimCell(scenario))
        self.service = self.create_service(DeviceCommand, "sim/command", self.handle_command)
        self.publisher = self.create_publisher(String, "printer/status", 10)
        # Default mutually-exclusive group serializes scene mutations and ticks.
        self.timer = self.create_timer(tick_s, self.tick)
        self.get_logger().info(f"SIMULATION world ready; scenario={scenario}")

    def tick(self):
        self.world.cell.advance()
        self.publisher.publish(String(data=json.dumps(status_to_dict(self.world.cell.status()))))

    def handle_command(self, request, response):
        try:
            result = self.world.command(request.command, json.loads(request.payload_json))
            response.success, response.payload_json = True, json.dumps(result)
        except Exception as error:
            response.success, response.payload_json, response.message = False, "{}", str(error)
        return response


class DeviceNode(Node):
    def __init__(self, device):
        super().__init__(f"{device}_sim")
        self.device = device
        self.group = ReentrantCallbackGroup()
        self.client = self.create_client(DeviceCommand, "sim/command", callback_group=self.group)
        self.service = self.create_service(DeviceCommand, f"{device}/command", self.handle_command,
                                           callback_group=self.group)
        self.get_logger().info(f"Simulated {device} interface ready")

    def handle_command(self, request, response):
        try:
            if request.command not in COMMANDS[self.device]:
                raise ValueError(f"{self.device} cannot execute {request.command}")
            if not self.client.wait_for_service(timeout_sec=1.0):
                raise TimeoutError("Simulation world unavailable")
            if request.command != "status":
                self.get_logger().info(f"{request.command}: {request.payload_json}")
            result = call(self.client, request.command, json.loads(request.payload_json), timeout=1.0)
            response.success, response.payload_json = True, json.dumps(result)
        except Exception as error:
            response.success, response.payload_json, response.message = False, "{}", str(error)
        return response


class RosCellIO(CellClient):
    def __init__(self, node):
        self.clients = {name: node.create_client(DeviceCommand, f"{name}/command") for name in COMMANDS}
        super().__init__(lambda device, command, payload: call(self.clients[device], command, payload))

    def wait_ready(self):
        deadline = time.monotonic() + 15
        for name, client in self.clients.items():
            remaining = deadline - time.monotonic()
            if remaining <= 0 or not client.wait_for_service(timeout_sec=remaining):
                raise TimeoutError(f"{name} service did not appear")

class ControllerNode(Node):
    def __init__(self):
        super().__init__("cell_controller")
        default_jobs = str(Path(get_package_share_directory("printer_tending_demo")) / "config/jobs.json")
        jobs_file = self.declare_parameter("jobs_file", default_jobs).value
        log_path = self.declare_parameter("log_path", "").value
        self.logfile = None
        if log_path:
            path = Path(log_path).expanduser()
            path.parent.mkdir(parents=True, exist_ok=True)
            self.logfile = path.open("a", encoding="utf-8")
        self.run_id = str(uuid4())
        qos = QoSProfile(depth=100, durability=DurabilityPolicy.TRANSIENT_LOCAL)
        self.events = self.create_publisher(String, "cell/events", qos)
        self.io = RosCellIO(self)
        self.controller = Controller(self.io, load_jobs(Path(jobs_file)), time.monotonic, self.emit)
        self.shutdown_requested = threading.Event()
        self.finished = threading.Event()
        self.exit_code = 1
        self.worker = threading.Thread(target=self.run, name="cell-sequence", daemon=True)
        self.worker.start()

    def emit(self, event):
        data = json.dumps({"run_id": self.run_id, "recorded_wall_s": time.time(), **event})
        if self.logfile:
            self.logfile.write(data + "\n")
            self.logfile.flush()
        self.events.publish(String(data=data))
        self.get_logger().info(data)

    def run(self):
        try:
            self.io.wait_ready()
            while not self.shutdown_requested.is_set() and not self.controller.terminal:
                self.controller.step()
                self.shutdown_requested.wait(0.1)
            if self.shutdown_requested.is_set() and not self.controller.terminal:
                self.controller.trip("ROS demo interrupted")
            self.exit_code = 0 if self.controller.state == "done" else 1
            self.get_logger().info(f"SIMULATION {self.controller.state.upper()}: "
                                   f"{len(self.controller.completed)}/{len(self.controller.jobs)} jobs")
        except Exception as error:
            # Includes discovery/logging failures. Still request stop before exit.
            try:
                self.io.stop()
            except Exception as stop_error:
                self.get_logger().error(f"Stop not acknowledged: {stop_error}")
            self.get_logger().error(str(error))
        finally:
            self.finished.set()


def spin_device(factory):
    rclpy.init()
    node = factory()
    executor = MultiThreadedExecutor(num_threads=4)
    executor.add_node(node)
    try:
        executor.spin()
    except KeyboardInterrupt:
        pass
    finally:
        executor.shutdown()
        node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()


def world_main():
    spin_device(WorldNode)


def printer_main():
    spin_device(lambda: DeviceNode("printer"))


def robot_main():
    spin_device(lambda: DeviceNode("robot"))


def vision_main():
    spin_device(lambda: DeviceNode("vision"))


def controller_main():
    rclpy.init()
    node = ControllerNode()
    executor = MultiThreadedExecutor(num_threads=4)
    executor.add_node(node)
    try:
        while rclpy.ok() and not node.finished.is_set():
            executor.spin_once(timeout_sec=0.1)
        # Let subscribers receive the terminal event before exiting.
        deadline = time.monotonic() + 0.5
        while rclpy.ok() and time.monotonic() < deadline:
            executor.spin_once(timeout_sec=0.1)
    except KeyboardInterrupt:
        node.shutdown_requested.set()
        deadline = time.monotonic() + 3
        while rclpy.ok() and not node.finished.is_set() and time.monotonic() < deadline:
            executor.spin_once(timeout_sec=0.1)
    finally:
        node.shutdown_requested.set()
        node.worker.join(timeout=3)
        executor.shutdown()
        if node.logfile:
            node.logfile.close()
        node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()
    raise SystemExit(node.exit_code)
