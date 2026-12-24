"""Deterministic cycle logic, independent of printer/arm SDKs.

Actions return only after completion and acknowledgement. They must raise on
failure or timeout. This contract is currently implemented ONLY by the simulator.
"""
import math
from typing import Callable, Protocol
from .models import Fault, Inspection, Job, Mode, Part, Settings, Status, validate_jobs


class CellIO(Protocol):
    def status(self) -> Status: ...
    def inspect(self, plate: str) -> Inspection: ...
    def install(self, plate: str) -> None: ...
    def start(self, job: Job) -> None: ...
    def unload(self, plate: str) -> None: ...
    def eject(self, plate: str) -> None: ...
    def sort(self, plate: str, part: Part) -> None: ...
    def clean(self, plate: str) -> None: ...
    def store(self, plate: str) -> None: ...
    def stop(self) -> None: ...


class Controller:
    def __init__(self, io: CellIO, jobs: tuple[Job, ...], clock: Callable[[], float],
                 emit: Callable[[dict], None], settings: Settings = Settings()):
        validate_jobs(jobs)
        self.io, self.jobs, self.clock, self.emit, self.settings = io, jobs, clock, emit, settings
        self.state = "boot"
        self.ready: list[str] = []
        self.active: tuple[str, Job] | None = None
        self.finished: tuple[str, Job] | None = None
        self.completed: list[str] = []
        self.next_job = 0
        self.sort_index = 0
        self.fault: str | None = None
        self.entered_at = clock()

    @property
    def terminal(self):
        return self.state in ("done", "fault")

    def event(self, event: str, **details):
        self.emit({"time_s": round(self.clock(), 3), "event": event,
                   "state": self.state, **details})

    def transition(self, state: str):
        self.state, self.entered_at = state, self.clock()
        self.event("transition")

    def trip(self, reason: str):
        self.fault, self.state = reason, "fault"
        # Stop first, before logging. A failing event sink must not skip stop.
        try:
            self.io.stop()
        except Exception as error:
            self.fault += f"; stop acknowledgement failed: {error}"
        self.event("fault", reason=self.fault)

    def inspect(self, plate: str, expected: frozenset[str]):
        result = self.io.inspect(plate)
        if result.plate != plate or not result.registered or not result.certain:
            raise Fault(f"Uncertain or unregistered inspection of {plate}")
        if result.labels != expected:
            raise Fault(f"Plate {plate}: expected {sorted(expected)}, saw {sorted(result.labels)}")

    def can_enter_printer(self, status: Status):
        if status.mode not in (Mode.IDLE, Mode.COMPLETE):
            raise Fault("Printer must be idle before arm entry")
        if status.bed_c > self.settings.cool_below_c:
            raise Fault("Printer too hot for arm entry")
        if not status.arm_clear:
            raise Fault("Arm clearance not confirmed")

    def step(self):
        if self.terminal:
            return
        try:
            status = self.io.status()
            age = self.clock() - status.observed_at
            if not math.isfinite(age) or age < 0 or age > self.settings.max_status_age_s:
                raise Fault("Printer status is stale or has an invalid timestamp")
            if not math.isfinite(status.bed_c):
                raise Fault("Invalid bed temperature")
            if status.estop or status.mode == Mode.ERROR:
                raise Fault("E-stop active" if status.estop else "Printer reported a fault")
            if self.active:
                plate, job = self.active
                expected_job = None if self.state == "start" else job.id
                if (status.plate, status.job) != (plate, expected_job) or not status.seated or not status.arm_clear:
                    raise Fault("Active job/plate identity, seating or arm clearance changed")
                allowed = (Mode.IDLE,) if self.state == "start" else (Mode.PRINTING, Mode.COMPLETE)
                if status.mode not in allowed:
                    raise Fault("Active print unexpectedly stopped")
            elif status.mode != Mode.IDLE or status.plate is not None or status.job is not None:
                raise Fault("Unexpected printer activity without a tracked job")
            if self.clock() - self.entered_at > self.settings.wait_timeout_s:
                raise Fault(f"Timeout in {self.state}")
            self._step(status)
        except Exception as error:
            self.trip(f"{type(error).__name__}: {error}")

    def _step(self, status: Status):
        if self.state == "boot":
            if status.mode != Mode.IDLE or status.plate is not None or status.job is not None:
                raise Fault("Startup requires an idle, empty printer and two plates in the rack")
            self.can_enter_printer(status)
            for plate in ("A", "B"):
                self.inspect(plate, frozenset())
                self.ready.append(plate)
            self.transition("dispatch")
        elif self.state == "dispatch":
            if self.next_job < len(self.jobs):
                self.can_enter_printer(status)
                if status.plate is not None or status.job is not None:
                    raise Fault("Cannot install into an occupied printer")
                plate = self.ready[0]
                # Always re-inspect immediately before installation.
                self.inspect(plate, frozenset())
                self.io.install(plate)
                self.ready.pop(0)
                self.active = (plate, self.jobs[self.next_job])
                self.transition("start")
            else:
                self.transition("inspect_finished" if self.finished else "done")
        elif self.state == "start":
            # Installation has its own observed acknowledgement before start.
            # active identity is checked separately here: no job exists yet.
            self.io.start(self.active[1])
            self.next_job += 1
            self.event("job_started", plate=self.active[0], job=self.active[1].id)
            self.transition("inspect_finished" if self.finished else "wait_print")
        elif self.state == "wait_print":
            if status.mode == Mode.COMPLETE and status.bed_c <= self.settings.cool_below_c:
                self.can_enter_printer(status)
                self.io.unload(self.active[0])
                self.finished, self.active = self.active, None
                self.transition("dispatch")
        elif self.state == "inspect_finished":
            plate, job = self.finished
            self.inspect(plate, frozenset(p.label for p in job.parts))
            self.transition("eject")
        elif self.state == "eject":
            self.io.eject(self.finished[0])
            self.sort_index = 0
            self.transition("sort")
        elif self.state == "sort":
            plate, job = self.finished
            part = job.parts[self.sort_index]
            self.io.sort(plate, part)
            self.event("part_sorted", plate=plate, job=job.id, label=part.label, bin=part.bin)
            self.sort_index += 1
            if self.sort_index == len(job.parts):
                self.transition("verify_clear")
        elif self.state == "verify_clear":
            self.inspect(self.finished[0], frozenset())
            self.transition("clean")
        elif self.state == "clean":
            self.io.clean(self.finished[0])
            self.transition("store")
        elif self.state == "store":
            plate, job = self.finished
            # Cleaning itself could leave debris; inspect again before reuse.
            self.inspect(plate, frozenset())
            self.io.store(plate)
            self.ready.append(plate)
            self.completed.append(job.id)
            self.finished = None
            self.event("job_completed", plate=plate, job=job.id)
            self.transition("wait_print" if self.active else "done")
        else:
            raise Fault(f"Unknown state {self.state}")
