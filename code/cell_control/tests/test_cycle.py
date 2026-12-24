from dataclasses import replace
from pathlib import Path
import unittest
from cell_control.controller import Controller
from cell_control.models import Inspection, Job, Part, Settings, load_jobs
from cell_control.simulator import SimCell


EXAMPLE = Path(__file__).resolve().parent.parent / "examples/jobs.json"


class CycleTests(unittest.TestCase):
    def make(self, scenario="normal", io=None, count=3):
        io = io or SimCell(scenario)
        jobs = load_jobs(EXAMPLE)
        if count != 3:
            jobs = tuple(replace(jobs[0], id=f"job-{i}") for i in range(count))
        events = []
        controller = Controller(io, jobs, lambda: io.now, events.append)
        return io, controller, events

    def drive(self, io, controller, limit=1000):
        for _ in range(limit):
            io.advance()
            controller.step()
            if controller.terminal:
                return
        self.fail("Controller failed to terminate")

    def test_three_jobs_alternate_plates_and_sort_every_part(self):
        io, controller, _ = self.make()
        self.drive(io, controller)
        self.assertEqual(controller.state, "done", controller.fault)
        self.assertEqual(controller.completed, ["demo-001", "demo-002", "demo-003"])
        self.assertEqual([a[1] for a in io.actions if a[0] == "install"], ["A", "B", "A"])
        self.assertEqual(len(io.bins), 12)
        self.assertEqual(io.locations, {"A": "rack", "B": "rack"})
        for _, label, destination in io.bins:
            self.assertEqual(destination, {"253": "wrench_parts", "302": "gearbox_parts", "346": "light_cases", "401": "paddle_parts"}[label])

    def test_next_print_starts_before_previous_plate_is_ejected(self):
        io, controller, _ = self.make()
        self.drive(io, controller)
        self.assertLess(io.actions.index(("start", "demo-002", "B")), io.actions.index(("eject", "A")))

    def test_single_job_drains_final_plate(self):
        io, controller, _ = self.make(count=1)
        self.drive(io, controller)
        self.assertEqual(controller.state, "done")
        self.assertEqual(len(io.bins), 4)

    def test_ten_job_run_has_no_lost_or_duplicated_parts(self):
        io, controller, _ = self.make(count=10)
        self.drive(io, controller)
        self.assertEqual(len(controller.completed), 10)
        self.assertEqual(len(io.bins), 40)

    def test_fault_scenarios_latch_and_stop(self):
        for scenario in ("stuck", "missing", "hot", "printer-fault", "estop", "unseated"):
            with self.subTest(scenario=scenario):
                io, controller, _ = self.make(scenario)
                self.drive(io, controller)
                self.assertEqual(controller.state, "fault")
                self.assertTrue(io.stopped)
                previous = list(io.actions)
                controller.step()
                self.assertEqual(io.actions, previous, "Fault must not auto-resume")
                if scenario in ("hot", "printer-fault", "estop", "unseated"):
                    self.assertFalse(any(a[0] == "unload" for a in io.actions))

    def test_unknown_residue_on_ready_plate_prevents_any_job(self):
        io = SimCell()
        io.labels["B"] = {"unknown"}
        io, controller, _ = self.make(io=io)
        self.drive(io, controller)
        self.assertEqual(controller.state, "fault")
        self.assertFalse(any(a[0] == "start" for a in io.actions))

    def test_plate_reinspected_before_install(self):
        io, controller, _ = self.make()
        io.advance(); controller.step()  # bootstrap inspections
        io.labels["A"] = {"new-residue"}
        self.drive(io, controller)
        self.assertEqual(controller.state, "fault")
        self.assertFalse(any(a[0] == "install" for a in io.actions))

    def test_uncertain_vision_prevents_start(self):
        class Uncertain(SimCell):
            def inspect(self, plate):
                return Inspection(plate, frozenset(), certain=False)
        io, controller, _ = self.make(io=Uncertain())
        self.drive(io, controller)
        self.assertEqual(controller.state, "fault")
        self.assertFalse(any(a[0] == "start" for a in io.actions))

    def test_stale_status_and_nan_temperature_stop(self):
        for field in ("timestamp", "temperature"):
            with self.subTest(field=field):
                class BadStatus(SimCell):
                    def status(self):
                        s = super().status()
                        return replace(s, observed_at=-100) if field == "timestamp" else replace(s, bed_c=float("nan"))
                io, controller, _ = self.make(io=BadStatus())
                self.drive(io, controller)
                self.assertEqual(controller.state, "fault")
                self.assertTrue(io.stopped)

    def test_wrong_active_job_identity_stops(self):
        io, controller, _ = self.make()
        while io.job is None:
            io.advance(); controller.step()
        io.job = replace(io.job, id="unexpected-job")
        self.drive(io, controller)
        self.assertEqual(controller.state, "fault")

    def test_dirty_after_cleaning_cannot_return_to_rack(self):
        class DirtyWipe(SimCell):
            def clean(self, plate):
                super().clean(plate)
                self.labels[plate].add("wipe-debris")
        io, controller, _ = self.make(io=DirtyWipe())
        self.drive(io, controller)
        self.assertEqual(controller.state, "fault")
        self.assertFalse(any(a[0] == "store" for a in io.actions))

    def test_adapter_exception_triggers_stop(self):
        class BrokenArm(SimCell):
            def install(self, plate):
                raise ConnectionError("Arm acknowledgement timed out")
        io, controller, _ = self.make(io=BrokenArm())
        self.drive(io, controller)
        self.assertIn("acknowledgement timed out", controller.fault)
        self.assertTrue(io.stopped)

    def test_untracked_printer_activity_during_final_cleanup_stops(self):
        io, controller, _ = self.make(count=1)
        while controller.state != "inspect_finished":
            io.advance(); controller.step()
            self.assertFalse(controller.terminal)
        from cell_control.models import Mode
        io.mode = Mode.PRINTING
        controller.step()
        self.assertEqual(controller.state, "fault")
        self.assertIn("Unexpected printer activity", controller.fault)

    def test_duplicate_job_or_part_ids_rejected(self):
        io = SimCell()
        job = Job("j", "PLA", Path("sample"), (Part("1", "part", "bin"),))
        for jobs in ((job, job), (replace(job, parts=job.parts * 2),), (replace(job, material="ABS"),)):
            with self.assertRaises(ValueError):
                Controller(io, jobs, lambda: io.now, lambda e: None)

    def test_failed_stop_acknowledgement_is_reported(self):
        class BrokenStop(SimCell):
            def stop(self):
                raise ConnectionError("stop unavailable")
        io, controller, events = self.make(io=BrokenStop())
        io.estop = True
        self.drive(io, controller)
        self.assertIn("stop acknowledgement failed", controller.fault)
        self.assertEqual(events[-1]["event"], "fault")


if __name__ == "__main__":
    unittest.main()
