"""Real ROS process test. Run after colcon build with the install sourced."""
import importlib.util
import json
import os
from pathlib import Path
import shutil
import signal
import subprocess
import tempfile
import unittest


@unittest.skipUnless(importlib.util.find_spec("rclpy") and shutil.which("ros2"), "ROS 2 is not installed/sourced")
class RosLaunchTests(unittest.TestCase):
    def test_normal_and_missing_part_over_ros_services(self):
        for scenario, terminal in (("normal", "done"), ("missing", "fault")):
            with self.subTest(scenario=scenario), tempfile.TemporaryDirectory() as tmp:
                log = Path(tmp) / "events.jsonl"
                env = {**os.environ, "ROS_DOMAIN_ID": "79", "ROS_AUTOMATIC_DISCOVERY_RANGE": "LOCALHOST"}
                process = subprocess.Popen(
                    ["ros2", "launch", "printer_tending_demo", "demo.launch.py",
                     f"scenario:={scenario}", f"log_path:={log}"],
                    stdout=subprocess.PIPE, stderr=subprocess.STDOUT, text=True, env=env,
                    start_new_session=True,
                )
                try:
                    output, _ = process.communicate(timeout=60)
                except subprocess.TimeoutExpired:
                    os.killpg(process.pid, signal.SIGINT)
                    try:
                        output, _ = process.communicate(timeout=10)
                    except subprocess.TimeoutExpired:
                        os.killpg(process.pid, signal.SIGKILL)
                        output, _ = process.communicate()
                    self.fail(f"ROS demo timed out:\n{output}")
                self.assertTrue(log.exists(), output)
                events = [json.loads(line) for line in log.read_text().splitlines()]
                self.assertEqual(events[-1]["state"], terminal, output)
                if terminal == "done":
                    self.assertEqual(sum(e["event"] == "job_completed" for e in events), 3)
                    self.assertEqual(sum(e["event"] == "part_sorted" for e in events), 12)
                else:
                    self.assertIn("expected", events[-1]["reason"])


if __name__ == "__main__":
    unittest.main()
