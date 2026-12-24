"""In-memory hardware model; no network, SDK, GPIO or robot connections."""
from .models import Fault, Inspection, Job, Mode, Part, Status


class SimCell:
    def __init__(self, scenario="normal"):
        self.now = 0.0
        self.scenario = scenario
        self.mode = Mode.IDLE
        self.plate = None
        self.job = None
        self.bed_c = 25.0
        self.seated = True
        self.arm_clear = True
        self.estop = False
        self.locations = {"A": "rack", "B": "rack"}
        self.labels = {"A": set(), "B": set()}
        self.loose = {"A": set(), "B": set()}
        self.bins: list[tuple[str, str, str]] = []
        self.actions: list[tuple] = []
        self.finish_at = None
        self.stopped = False

    def advance(self):
        self.now += 1.0
        if self.scenario == "estop" and self.job:
            self.estop = True
        if self.scenario == "printer-fault" and self.job:
            self.mode = Mode.ERROR
        if self.mode == Mode.PRINTING and self.now >= self.finish_at:
            self.mode = Mode.COMPLETE
            self.labels[self.plate] = {p.label for p in self.job.parts}
            if self.scenario == "missing":
                self.labels[self.plate].discard(self.job.parts[0].label)
        if self.mode == Mode.COMPLETE and self.scenario != "hot":
            self.bed_c = max(25.0, self.bed_c - 15.0)

    def status(self):
        return Status(self.now, self.mode, self.bed_c, self.plate,
                      self.job.id if self.job else None, self.seated, self.arm_clear, self.estop)

    def inspect(self, plate):
        self.actions.append(("inspect", plate))
        return Inspection(plate, frozenset(self.labels[plate]))

    def _entry(self):
        # Simulator-specific threshold, not a validated physical limit.
        if self.mode not in (Mode.IDLE, Mode.COMPLETE) or self.bed_c > 35 or self.estop or self.stopped:
            raise Fault("Simulator rejected printer entry")

    def install(self, plate):
        self._entry()
        if self.plate or self.locations[plate] != "rack" or self.labels[plate]:
            raise Fault("Plate not available for installation")
        self.actions.append(("install", plate))
        self.locations[plate], self.plate = "printer", plate
        self.seated = self.scenario != "unseated"

    def start(self, job: Job):
        if self.mode != Mode.IDLE or not self.plate or not self.seated or not self.arm_clear or self.estop or self.stopped:
            raise Fault("Simulator rejected start")
        self.job, self.mode, self.bed_c = job, Mode.PRINTING, 60.0
        self.finish_at = self.now + 12
        self.actions.append(("start", job.id, self.plate))

    def unload(self, plate):
        self._entry()
        if self.mode != Mode.COMPLETE or plate != self.plate or "station" in self.locations.values():
            raise Fault("Cannot unload plate")
        self.actions.append(("unload", plate))
        self.locations[plate] = "station"
        self.plate, self.job, self.mode = None, None, Mode.IDLE

    def eject(self, plate):
        if self.locations[plate] != "station":
            raise Fault("Ejection requires plate at station")
        self.actions.append(("eject", plate))
        released = set(self.labels[plate])
        if self.scenario == "stuck" and released:
            released.remove(sorted(released)[0])
        self.labels[plate] -= released
        self.loose[plate] |= released

    def sort(self, plate, part: Part):
        if part.label not in self.loose[plate]:
            raise Fault(f"Part {part.label} not located after ejection")
        self.loose[plate].remove(part.label)
        self.bins.append((plate, part.label, part.bin))
        self.actions.append(("sort", plate, part.label, part.bin))

    def clean(self, plate):
        if self.labels[plate] or self.loose[plate]:
            raise Fault("Cannot clean before all parts are removed and sorted")
        self.actions.append(("clean", plate))

    def store(self, plate):
        if self.locations[plate] != "station" or self.labels[plate] or self.loose[plate]:
            raise Fault("Plate cannot be stored")
        self.locations[plate] = "rack"
        self.actions.append(("store", plate))

    def stop(self):
        self.stopped = True
        self.mode = Mode.ERROR
        self.actions.append(("stop",))
