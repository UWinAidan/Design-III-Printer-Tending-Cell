"""Offline regression for callbacks shadowing rclpy.Node.handle.

The small Node double exercises the property used during base construction.
It does not validate ROS transport; test_ros_launch.py covers actual ROS.
"""
from contextlib import nullcontext
import importlib.util
from pathlib import Path
import sys
from types import ModuleType, SimpleNamespace
import unittest
from unittest.mock import patch


class NodeConstructionTests(unittest.TestCase):
    def test_world_and_devices_preserve_base_handle_property(self):
        class NodeDouble:
            @property
            def handle(self):
                return nullcontext()

            def __init__(self, name):
                with self.handle:
                    self.name = name

            def declare_parameter(self, name, default):
                return SimpleNamespace(value=default)

            def create_service(self, kind, name, callback, **kwargs):
                return SimpleNamespace(callback=callback)

            def create_client(self, *args, **kwargs):
                return object()

            def create_publisher(self, *args, **kwargs):
                return SimpleNamespace(publish=lambda message: None)

            def create_timer(self, *args):
                return object()

            def get_logger(self):
                return SimpleNamespace(info=lambda message: None)

        def module(name, **values):
            result = ModuleType(name)
            result.__dict__.update(values)
            return result

        fake_modules = {
            "rclpy": module("rclpy"),
            "rclpy.node": module("rclpy.node", Node=NodeDouble),
            "rclpy.callback_groups": module("rclpy.callback_groups", ReentrantCallbackGroup=object),
            "rclpy.executors": module("rclpy.executors", MultiThreadedExecutor=object),
            "rclpy.qos": module("rclpy.qos", DurabilityPolicy=object, QoSProfile=object),
            "std_msgs": module("std_msgs"),
            "std_msgs.msg": module("std_msgs.msg", String=object),
            "ament_index_python": module("ament_index_python"),
            "ament_index_python.packages": module("ament_index_python.packages", get_package_share_directory=lambda _: "unused"),
            "tending_interfaces": module("tending_interfaces"),
            "tending_interfaces.srv": module("tending_interfaces.srv", DeviceCommand=object),
        }
        source = Path(__file__).resolve().parents[1] / "printer_tending_demo/nodes.py"
        spec = importlib.util.spec_from_file_location("printer_tending_demo._construction_check", source)
        nodes = importlib.util.module_from_spec(spec)
        with patch.dict(sys.modules, fake_modules):
            spec.loader.exec_module(nodes)
            for node in [nodes.WorldNode(), *(nodes.DeviceNode(d) for d in ("printer", "robot", "vision"))]:
                with node.handle:
                    self.assertTrue(callable(node.service.callback))
                self.assertEqual(node.service.callback.__name__, "handle_command")
