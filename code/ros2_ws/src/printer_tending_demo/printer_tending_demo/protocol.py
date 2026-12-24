"""Transport conversion and simulation command routing; importable without ROS."""
from dataclasses import asdict
from pathlib import Path
import time
from cell_control.models import Fault, Inspection, Job, Mode, Part, Status, validate_jobs

COMMANDS = {
    "printer": frozenset(("status", "start", "stop")),
    "robot": frozenset(("install", "unload", "eject", "sort", "clean", "store")),
    "vision": frozenset(("inspect",)),
}


def job_to_dict(job):
    return {"id": job.id, "material": job.material, "print_file": str(job.print_file),
            "parts": [asdict(p) for p in job.parts]}


def job_from_dict(data):
    job = Job(data["id"], data["material"], Path(data["print_file"]),
              tuple(Part(**p) for p in data["parts"]))
    validate_jobs((job,))
    return job


def status_to_dict(status):
    return {**asdict(status), "mode": status.mode.value, "observed_wall_s": time.time()}


def status_from_dict(data):
    # All demo nodes share a computer clock. Preserve transport age rather than
    # assigning fresh time to an old sample. Production uses synchronized stamps.
    observed = time.monotonic() - (time.time() - data["observed_wall_s"])
    return Status(observed, Mode(data["mode"]), data["bed_c"], data["plate"],
                  data["job"], data["seated"], data["arm_clear"], data["estop"])


def inspection_from_dict(data):
    return Inspection(data["plate"], frozenset(data["labels"]), data["registered"], data["certain"])


class CellClient:
    """Controller adapter; request(device, command, payload) supplies the transport."""
    def __init__(self, request):
        self.request = request

    def invoke(self, device, command, **payload):
        return self.request(device, command, payload)

    def status(self):
        return status_from_dict(self.invoke("printer", "status"))

    def inspect(self, plate):
        return inspection_from_dict(self.invoke("vision", "inspect", plate=plate))

    def start(self, job):
        self.invoke("printer", "start", job=job_to_dict(job))

    def stop(self):
        self.invoke("printer", "stop")

    def install(self, plate):
        self.invoke("robot", "install", plate=plate)

    def unload(self, plate):
        self.invoke("robot", "unload", plate=plate)

    def eject(self, plate):
        self.invoke("robot", "eject", plate=plate)

    def sort(self, plate, part):
        self.invoke("robot", "sort", plate=plate, part=asdict(part))

    def clean(self, plate):
        self.invoke("robot", "clean", plate=plate)

    def store(self, plate):
        self.invoke("robot", "store", plate=plate)


class SimulationWorld:
    """One shared scene prevents independent fake devices from disagreeing."""
    def __init__(self, cell):
        self.cell = cell

    def command(self, command, payload):
        if not isinstance(payload, dict):
            raise ValueError("Command payload must be a JSON object")
        allowed = set().union(*COMMANDS.values())
        if command not in allowed:
            raise ValueError(f"Unknown command: {command}")
        if self.cell.stopped and command not in ("status", "stop", "inspect"):
            raise Fault("World is stopped; restart simulation to reset")
        if command == "status":
            return status_to_dict(self.cell.status())
        if command == "stop":
            self.cell.stop()
            return {}
        if command == "start":
            self.cell.start(job_from_dict(payload["job"]))
            return {}
        plate = payload["plate"]
        if plate not in ("A", "B"):
            raise ValueError("Plate must be A or B")
        if command == "inspect":
            result = self.cell.inspect(plate)
            return {"plate": result.plate, "labels": sorted(result.labels),
                    "registered": result.registered, "certain": result.certain}
        if command == "sort":
            self.cell.sort(plate, Part(**payload["part"]))
        else:
            getattr(self.cell, command)(plate)
        return {}
