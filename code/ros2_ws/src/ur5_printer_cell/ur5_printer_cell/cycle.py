"""Reuse the existing controller; replace arm calls with acknowledged motion.

This is a kinematic demonstration of the process. Print, vision, release and
grasp outcomes are synthetic SimCell data, never evidence of physical success.
"""
from dataclasses import replace
import threading
import time
from cell_control.simulator import SimCell
from .scene import (BIN_CENTRES, HOME, FRONT, PRINTER_GRIP, PLATE_CENTRES,
                    TOOL_TO_PLATE, FlexPID, raised)


class GazeboCellIO:
    def __init__(self, motion, scenario="normal", clock=time.monotonic, *,
                 printer_front=FRONT, printer_grip=PRINTER_GRIP,
                 plate_centres=PLATE_CENTRES, park_between_operations=True,
                 plate_offset=TOOL_TO_PLATE, part_offset=(0, 0, -0.07),
                 clean_offset=(0, 0, -0.09), bin_height_offset=0.0):
        self.cell = SimCell(scenario)
        self.lock = threading.RLock()
        self.motion = motion
        self.clock = clock
        self.printer_front = printer_front
        self.printer_grip = printer_grip
        self.plate_centres = plate_centres
        self.park_between_operations = park_between_operations
        self.plate_offset = plate_offset
        self.part_offset = part_offset
        self.clean_offset = clean_offset
        self.bin_height_offset = bin_height_offset
        self.carried = None
        self.sorted_positions = {}
        self.pid_rows = []
        self.bin_counts = {}

    def tick(self):
        with self.lock:
            self.cell.advance()

    def status(self):
        with self.lock:
            return replace(self.cell.status(), observed_at=self.clock())

    def inspect(self, plate):
        with self.lock:
            return self.cell.inspect(plate)

    def _move(self, point, linear=False):
        with self.lock:
            if self.cell.stopped:
                raise RuntimeError("Simulation stop is latched")
        self.motion.move(point, linear=linear)

    def _park(self):
        if self.park_between_operations:
            self._move(HOME)

    def _pick_plate(self, plate, centre):
        grip = self.flange_at(centre, self.plate_offset)
        self._move(raised(grip))
        self._move(grip, linear=True)
        self.motion.attach_plate(plate)
        self.carried = ("plate", plate)
        self._move(raised(grip), linear=True)

    def _place_plate(self, plate, centre):
        grip = self.flange_at(centre, self.plate_offset)
        self._move(raised(grip))
        self._move(grip, linear=True)
        self.motion.detach_plate(plate, centre)
        self.carried = None
        self._move(raised(grip), linear=True)

    def install(self, plate):
        with self.lock:
            self.cell._entry()
            if self.cell.plate or self.cell.locations[plate] != "rack" or self.cell.labels[plate]:
                raise RuntimeError("Plate unavailable")
        self._pick_plate(plate, self.plate_centres[plate])
        self._park()
        front = self.printer_front
        self._move(raised(front))
        self._move(front, linear=True)
        self._move(self.printer_grip, linear=True)
        self.motion.detach_plate(plate, self.plate_centres["printer"])
        self.carried = None
        self._move(front, linear=True)
        self._move(raised(front), linear=True)
        self._move(HOME)
        with self.lock:
            self.cell.install(plate)

    def start(self, job):
        with self.lock:
            plate = self.cell.plate
        self.motion.new_job(plate, job)
        with self.lock:
            self.cell.start(job)

    def unload(self, plate):
        with self.lock:
            self.cell._entry()
            if self.cell.plate != plate:
                raise RuntimeError("Wrong plate requested")
        front = self.printer_front
        self._move(raised(front))
        self._move(front, linear=True)
        self._move(self.printer_grip, linear=True)
        self.motion.attach_plate(plate)
        self.carried = ("plate", plate)
        self._move(front, linear=True)
        self._move(raised(front), linear=True)
        self._park()
        self._place_plate(plate, self.plate_centres["station"])
        self._park()
        with self.lock:
            self.cell.unload(plate)

    def eject(self, plate):
        self._move(HOME)
        self.pid_rows = FlexPID().run()
        self.motion.flex(self.pid_rows)
        with self.lock:
            self.cell.eject(plate)

    @staticmethod
    def flange_at(point, offset):
        return tuple(p - d for p, d in zip(point, offset))

    def sort(self, plate, part):
        with self.lock:
            if part.label not in self.cell.loose[plate]:
                raise RuntimeError(f"Part {part.label} was not released")
        point = self.motion.part_position(plate, part.label)
        pick = self.flange_at(point, self.part_offset)
        self._move(raised(pick))
        self._move(pick, linear=True)
        self.motion.attach_part(plate, part.label)
        self.carried = ("part", plate, part.label)
        self._move(raised(pick), linear=True)
        target = BIN_CENTRES[part.bin]
        count = self.bin_counts.get(part.bin, 0)
        # Stack separated display parts; do not overlap collision objects.
        centre = (target[0], target[1], self.bin_height_offset + 0.075 + count * 0.035)
        drop = self.flange_at(centre, self.part_offset)
        self._move(raised(drop))
        self._move(drop, linear=True)
        self.motion.detach_part(plate, part.label, centre)
        self.carried = None
        self._move(raised(drop), linear=True)
        self._park()
        with self.lock:
            self.cell.sort(plate, part)
            self.sorted_positions[(plate, part.label)] = centre
            self.bin_counts[part.bin] = count + 1

    def clean(self, plate):
        with self.lock:
            if self.cell.labels[plate] or self.cell.loose[plate]:
                raise RuntimeError("Plate not clear")
        # Demonstrates a wiping path with a proxy tool. No cleaning physics.
        centre = self.plate_centres["station"]
        x, y, z = self.flange_at(centre, self.clean_offset)
        a = (x - 0.08, y, z)
        b = (x + 0.08, y, z)
        self._move(raised(a))
        self._move(a, linear=True)
        self._move(b, linear=True)
        self._move(a, linear=True)
        self._move(raised(a), linear=True)
        self._park()
        with self.lock:
            self.cell.clean(plate)

    def store(self, plate):
        self._pick_plate(plate, self.plate_centres["station"])
        self._park()
        self._place_plate(plate, self.plate_centres[plate])
        self._park()
        with self.lock:
            self.cell.store(plate)

    def stop(self):
        with self.lock:
            self.cell.stop()
        self.motion.stop()
