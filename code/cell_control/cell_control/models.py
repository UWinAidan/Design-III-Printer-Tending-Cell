from dataclasses import dataclass
from enum import Enum
import json
import math
from pathlib import Path


class Fault(RuntimeError):
    """An observation or operation cannot justify continuing the cycle."""


class Mode(str, Enum):
    IDLE = "idle"
    PRINTING = "printing"
    COMPLETE = "complete"
    ERROR = "error"


@dataclass(frozen=True)
class Part:
    label: str
    name: str
    bin: str


@dataclass(frozen=True)
class Job:
    id: str
    material: str
    print_file: Path
    parts: tuple[Part, ...]


@dataclass(frozen=True)
class Status:
    observed_at: float
    mode: Mode
    bed_c: float
    plate: str | None
    job: str | None
    seated: bool
    arm_clear: bool
    estop: bool = False


@dataclass(frozen=True)
class Inspection:
    # Labels must come from a fresh, registered observation of THIS plate.
    plate: str
    labels: frozenset[str]
    registered: bool = True
    certain: bool = True


@dataclass(frozen=True)
class Settings:
    cool_below_c: float = 35.0
    wait_timeout_s: float = 60.0
    max_status_age_s: float = 2.0

    def __post_init__(self):
        for value in (self.cool_below_c, self.wait_timeout_s, self.max_status_age_s):
            if not math.isfinite(value) or value <= 0:
                raise ValueError("Settings must be finite positive numbers")


def load_jobs(path: Path) -> tuple[Job, ...]:
    """Consume the existing parser's report; reject ambiguous IDs/bin assignments."""
    path = path.resolve()
    config = json.loads(path.read_text(encoding="utf-8"))
    jobs = []
    for entry in config["jobs"]:
        report_path = path.parent / entry["expected_map"]
        report = json.loads(report_path.read_text(encoding="utf-8"))
        parts = tuple(Part(str(p["label_id"]), p["name"], config["bins"][str(p["label_id"])])
                      for p in report["objects"])
        print_file = (path.parent / entry["print_file"]).resolve()
        if not print_file.is_file():
            raise ValueError(f"Print file missing: {print_file}")
        jobs.append(Job(entry["id"], entry["material"], print_file, parts))
    validate_jobs(tuple(jobs))
    return tuple(jobs)


def validate_jobs(jobs: tuple[Job, ...]):
    if not jobs or len({j.id for j in jobs}) != len(jobs):
        raise ValueError("Supply jobs with unique IDs")
    for job in jobs:
        if not job.id or job.material not in ("PLA", "PETG"):
            raise ValueError("Jobs need an ID and PLA/PETG material")
        if not job.parts or len({p.label for p in job.parts}) != len(job.parts):
            raise ValueError("Each job needs parts with unique label IDs")
        if any(not p.label or not p.name or not p.bin for p in job.parts):
            raise ValueError("Each part needs a label, name and destination bin")
