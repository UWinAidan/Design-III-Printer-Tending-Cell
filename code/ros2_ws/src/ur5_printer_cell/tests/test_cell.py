"""Offline checks; these do not assert that Gazebo/MoveIt has been run."""
import math
from pathlib import Path
import sys
import tempfile
import unittest
import xml.etree.ElementTree as ET

REPO = Path(__file__).resolve().parents[5]
sys.path[:0] = [str(REPO / "code/cell_control"), str(Path(__file__).resolve().parents[1])]
from cell_control.controller import Controller
from cell_control.models import Settings, load_jobs
from ur5_printer_cell.cycle import GazeboCellIO
from ur5_printer_cell.scene import write_world, FlexPID, PRINTER_GRIP, FRONT, TOOL_TO_PLATE


class Clock:
    now = 0.0
    def __call__(self):
        return self.now


class MotionDouble:
    def __init__(self, clock, fail=False):
        self.clock, self.fail, self.moves, self.stopped = clock, fail, [], False
        self.attachments = []
    def move(self, point, linear=False):
        if self.fail:
            raise RuntimeError("Injected motion rejection")
        self.moves.append((tuple(point), linear))
        self.clock.now += 0.1
    def attach_plate(self, plate):
        self.attachments.append(("plate", plate))
    def detach_plate(self, plate, centre):
        self.attachments.remove(("plate", plate))
    def new_job(self, plate, job):
        pass
    def part_position(self, plate, label):
        return (0, 0.48, 0.075)
    def attach_part(self, plate, label):
        self.attachments.append((plate, label))
    def detach_part(self, plate, label, xyz):
        self.attachments.remove((plate, label))
    def flex(self, rows):
        if abs(rows[-1][2] - rows[-1][1]) > 0.03:
            raise RuntimeError("Toy flex plant failed to track")
    def stop(self):
        self.stopped = True


class CellTests(unittest.TestCase):
    def run_cycle(self, scenario="normal", fail=False):
        clock = Clock()
        motion = MotionDouble(clock, fail)
        io = GazeboCellIO(motion, scenario, clock)
        jobs = load_jobs(REPO / "code/cell_control/examples/jobs.json")
        events = []
        controller = Controller(io, jobs, clock, events.append, Settings(wait_timeout_s=20))
        for _ in range(2000):
            io.tick()
            clock.now += 0.25
            controller.step()
            if controller.terminal:
                break
        self.assertTrue(controller.terminal)
        return controller, io, motion, events

    def test_three_jobs_twelve_parts_and_plate_reuse(self):
        controller, io, motion, events = self.run_cycle()
        self.assertEqual(controller.state, "done", controller.fault)
        self.assertEqual(len(controller.completed), 3)
        self.assertEqual(len(io.cell.bins), 12)
        self.assertEqual(io.cell.locations, {"A": "rack", "B": "rack"})
        self.assertEqual(motion.attachments, [])
        self.assertGreater(len(motion.moves), 100)
        self.assertTrue(io.pid_rows)
        self.assertEqual([e["plate"] for e in events if e["event"] == "job_started"], ["A", "B", "A"])
        self.assertEqual(io.bin_counts, {p.bin: 3 for p in controller.jobs[0].parts})

    def test_rejected_motion_never_acknowledges_plate_install(self):
        controller, io, motion, _ = self.run_cycle(fail=True)
        self.assertEqual(controller.state, "fault")
        self.assertIsNone(io.cell.plate)
        self.assertNotIn("install", [a[0] for a in io.cell.actions])
        self.assertTrue(motion.stopped)

    def test_fault_scenarios_latch_stop(self):
        for scenario in ("missing", "stuck", "hot", "estop", "printer-fault", "unseated"):
            with self.subTest(scenario=scenario):
                controller, io, motion, _ = self.run_cycle(scenario)
                self.assertEqual(controller.state, "fault")
                self.assertTrue(io.cell.stopped)
                self.assertTrue(motion.stopped)

    def test_front_insertion_is_straight_and_plate_fits_opening(self):
        controller, io, motion, _ = self.run_cycle()
        insertion = [(i, move) for i, move in enumerate(motion.moves) if move[0] == PRINTER_GRIP]
        self.assertEqual(len(insertion), 6)
        for index, move in insertion:
            self.assertTrue(move[1])
            self.assertEqual(motion.moves[index-1][0], FRONT)
        self.assertLess(0.256/2, 0.1845)
        self.assertAlmostEqual(PRINTER_GRIP[0] + TOOL_TO_PLATE[0], 0.58)

    def test_sdf_contains_all_payload_models_and_systems(self):
        with tempfile.TemporaryDirectory() as temp:
            root = ET.parse(write_world(Path(temp)/"cell.sdf")).getroot()
        names = {m.attrib["name"] for m in root.findall("world/model")}
        self.assertTrue({"printer_back", "plate_A", "plate_B", "gripper_proxy", "sorted_11"} <= names)
        self.assertEqual(len([n for n in names if n.startswith("part_")]), 8)
        self.assertEqual(root.find("world").attrib["name"], "printer_cell")
        self.assertIn("gz-sim-user-commands-system", [p.attrib["filename"] for p in root.findall("world/plugin")])

    def test_pid_is_bounded_and_tracks_demo_step(self):
        rows = FlexPID().run()
        self.assertTrue(all(math.isfinite(x) and abs(u) <= 2 for _, _, x, u in rows))
        self.assertLess(abs(rows[-1][2] - 0.12), 0.03)
        self.assertLess(max(r[2] for r in rows), 0.18)
        with self.assertRaises(ValueError):
            FlexPID().run(dt=0)


class KinematicsTests(unittest.TestCase):
    def test_fk_zero_and_ik_round_trips(self):
        import numpy as np
        from ur5_printer_cell.kinematics import fk, ik
        transform = fk([0]*6)
        np.testing.assert_allclose(transform[:3,3], [-0.81725, -0.19145, -0.005491], atol=1e-8)
        rng = np.random.default_rng(5)
        for _ in range(15):
            q = rng.uniform(-1.8, 1.8, 6)
            target = fk(q)
            solved = ik(target, q + rng.uniform(-0.1, 0.1, 6))
            np.testing.assert_allclose(fk(solved), target, atol=1e-4)
        with self.assertRaises(ValueError):
            ik(np.zeros((4,4)), [0]*6)
        with self.assertRaises(ValueError):
            fk([float("nan")]*6)


class PresentationTests(unittest.TestCase):
    def test_motion_scene_keeps_visual_details_and_correct_initial_inventory(self):
        from ur5_printer_cell.presentation import write_presentation
        from ur5_printer_cell.scene import PLATE_CENTRES
        with tempfile.TemporaryDirectory() as temp:
            root = ET.parse(write_presentation(Path(temp)/"motion.sdf", for_motion=True)).getroot()
            models = {m.attrib["name"]: m for m in root.findall("world/model")}
            for plate in ("A", "B"):
                xyz = tuple(map(float, models[f"plate_{plate}"].find("pose").text.split()[:3]))
                self.assertEqual(xyz, PLATE_CENTRES[plate])
                for index in range(4):
                    self.assertLess(float(models[f"part_{plate}_{index}"].find("pose").text.split()[2]), -1)
            self.assertTrue({"sorted_11", "gripper_proxy", "printer_display", "inspection_camera", "ams_filament_3", "title_board"} <= models.keys())
            for resource in root.findall(".//albedo_map") + root.findall(".//mesh/uri"):
                self.assertTrue(Path(resource.text).is_file())

    def test_layout_starts_with_finished_plate_and_spare(self):
        from ur5_printer_cell.presentation import write_presentation
        with tempfile.TemporaryDirectory() as temp:
            root = ET.parse(write_presentation(Path(temp)/"show.sdf")).getroot()
        models = {m.attrib["name"]: m for m in root.findall("world/model")}
        self.assertEqual(models["plate_A"].find("pose").text, "0.58 0 0.042 0 0 0")
        self.assertNotEqual(models["plate_B"].find("pose").text, models["plate_A"].find("pose").text)
        for index in range(4):
            z = float(models[f"part_A_{index}"].find("pose").text.split()[2])
            self.assertGreater(z, 0.042)
        self.assertNotIn("gripper_proxy", models)
        self.assertFalse(any(n.startswith("sorted_") for n in models))
        self.assertTrue({"inspection_camera", "flex_roller_0.1", "printer_display", "ams_filament_3"} <= models.keys())

    def test_textures_resolve_and_bins_are_open(self):
        from ur5_printer_cell.presentation import write_presentation
        with tempfile.TemporaryDirectory() as temp:
            root = ET.parse(write_presentation(Path(temp)/"show.sdf")).getroot()
            textures = root.findall(".//albedo_map")
            self.assertEqual(len(textures), 7)
            resources = textures + root.findall(".//mesh/uri")
            for resource in resources:
                path = Path(resource.text)
                self.assertTrue(path.is_file(), path)
                self.assertEqual(path.resolve().parent, (Path(temp)/"assets").resolve())
                self.assertNotIn("%20", resource.text)
                self.assertNotIn("%2C", resource.text)
            self.assertEqual(len(list((Path(temp)/"assets").iterdir())), 8)
        models = {m.attrib["name"]: m for m in root.findall("world/model")}
        for bin_name in ("wrench_parts", "gearbox_parts", "light_cases", "paddle_parts"):
            self.assertIn(f"bin_{bin_name}_front", models)
            self.assertEqual(models[f"bin_{bin_name}"].find("link/visual/geometry/box/size").text, "0.17 0.14 0.018")


if __name__ == "__main__":
    unittest.main()
