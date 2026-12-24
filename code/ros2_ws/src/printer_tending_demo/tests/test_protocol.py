from dataclasses import replace
import json
from pathlib import Path
import sys
import time
import unittest
from unittest.mock import patch

# Run directly on Windows as well as against installed packages in Ubuntu.
REPO = Path(__file__).resolve().parents[5]
sys.path.insert(0, str(REPO / "code/cell_control"))
sys.path.insert(0, str(Path(__file__).resolve().parents[1]))
from cell_control.controller import Controller
from cell_control.models import Fault, load_jobs
from cell_control.simulator import SimCell
from printer_tending_demo.protocol import (COMMANDS, CellClient, SimulationWorld,
                                           job_from_dict, job_to_dict, status_from_dict)


class ProtocolTests(unittest.TestCase):
    def jobs(self):
        return load_jobs(REPO / "code/cell_control/examples/jobs.json")

    def test_job_roundtrip_keeps_part_identity_and_bins(self):
        job = self.jobs()[0]
        self.assertEqual(job_from_dict(json.loads(json.dumps(job_to_dict(job)))), job)

    def test_status_preserves_sample_age(self):
        data = {"observed_wall_s": 97.0, "mode": "idle", "bed_c": 25.0,
                "plate": None, "job": None, "seated": True, "arm_clear": True, "estop": False}
        with patch("printer_tending_demo.protocol.time.time", return_value=100.0), patch("printer_tending_demo.protocol.time.monotonic", return_value=50.0):
            self.assertEqual(status_from_dict(data).observed_at, 47.0)

    def test_unknown_commands_and_plates_rejected(self):
        world = SimulationWorld(SimCell())
        for command, payload in (("move_real_robot", {}), ("install", {"plate": "C"}), ("start", [])):
            with self.subTest(command=command), self.assertRaises((ValueError, KeyError)):
                world.command(command, payload)

    def test_stopped_world_rejects_delayed_mutations(self):
        world = SimulationWorld(SimCell())
        world.command("stop", {})
        for command in ("install", "unload", "eject", "sort", "clean", "store", "start"):
            with self.subTest(command=command), self.assertRaises(Fault):
                world.command(command, {"plate": "A"})

    def test_transport_roundtrip_three_jobs_and_faults(self):
        for scenario in ("normal", "stuck", "missing", "unseated", "printer-fault", "hot", "estop"):
            with self.subTest(scenario=scenario):
                cell = SimCell(scenario)
                world = SimulationWorld(cell)
                routed = []

                def request(device, command, payload):
                    self.assertIn(command, COMMANDS[device])
                    routed.append((device, command))
                    # Force actual JSON serialization both ways, just as ROS does.
                    return json.loads(json.dumps(world.command(command, json.loads(json.dumps(payload)))))

                client = CellClient(request)
                # Use simulated timestamps only for this accelerated offline test.
                original_status = client.status
                client.status = lambda: replace(original_status(), observed_at=cell.now)
                controller = Controller(client, self.jobs(), lambda: cell.now, lambda e: None)
                for _ in range(300):
                    cell.advance()
                    controller.step()
                    if controller.terminal:
                        break
                self.assertTrue(controller.terminal)
                if scenario == "normal":
                    self.assertEqual(controller.state, "done", controller.fault)
                    self.assertEqual(len(cell.bins), 12)
                    self.assertEqual(set(device for device, _ in routed), set(COMMANDS))
                else:
                    self.assertEqual(controller.state, "fault")
                    self.assertTrue(cell.stopped)


if __name__ == "__main__":
    unittest.main()
