import argparse
from datetime import datetime, timezone
import json
from pathlib import Path
import sys
from uuid import uuid4
from .controller import Controller
from .models import Settings, load_jobs
from .simulator import SimCell


def main():
    parser = argparse.ArgumentParser(description="Simulate the Design III two-plate cell")
    parser.add_argument("--config", type=Path, default=Path(__file__).resolve().parent.parent / "examples/jobs.json")
    parser.add_argument("--scenario", choices=("normal", "stuck", "missing", "hot", "printer-fault", "estop", "unseated"), default="normal")
    parser.add_argument("--log", type=Path, default=Path("../../_scratch/cell_demo/events.jsonl"))
    args = parser.parse_args()
    try:
        jobs = load_jobs(args.config)
    except (OSError, ValueError, KeyError, TypeError) as error:
        parser.error(f"Invalid job configuration: {error}")
    args.log.parent.mkdir(parents=True, exist_ok=True)
    run_id = str(uuid4())
    with args.log.open("a", encoding="utf-8") as logfile:
        def emit(event):
            event = {"run_id": run_id, "recorded_at": datetime.now(timezone.utc).isoformat(), **event}
            logfile.write(json.dumps(event) + "\n")
            logfile.flush()
            print(json.dumps(event))
        io = SimCell(args.scenario)
        controller = Controller(io, jobs, lambda: io.now, emit, Settings())
        try:
            for _ in range(1000):
                io.advance()
                controller.step()
                if controller.terminal:
                    break
            if not controller.terminal:
                controller.trip("Simulation step limit reached")
        except KeyboardInterrupt:
            controller.trip("Operator interrupted simulation")
        print(f"SIMULATION {controller.state.upper()}: {len(controller.completed)}/{len(jobs)} jobs completed; {len(io.bins)} parts sorted")
        print(f"Event log: {args.log.resolve()}")
        return 1 if controller.fault else 0


if __name__ == "__main__":
    sys.exit(main())
