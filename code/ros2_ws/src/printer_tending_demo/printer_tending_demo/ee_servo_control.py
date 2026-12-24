"""Named end-effector mechanism control for calibrated ST3215 servos.

Motion is disabled in the starter configuration. Commission each mechanism's
servo IDs, observed safe position limits and named poses before enabling it.
Paired servos are started together with one synchronized bus write.
"""
from __future__ import annotations

import argparse
import json
import sys
import time
from pathlib import Path

from .servo_bench import _read, _print
from .servo_diagnostic import ServoDiagnosticError

_SOURCE_CONFIG = Path(__file__).resolve().parents[1] / "config" / "ee_servos.json"
_INSTALLED_CONFIG = Path(sys.prefix) / "share" / "printer_tending_demo" / "config" / "ee_servos.json"
DEFAULT_CONFIG = _SOURCE_CONFIG if _SOURCE_CONFIG.exists() else _INSTALLED_CONFIG


def load_config(path: Path) -> dict:
    try:
        data = json.loads(path.read_text(encoding="utf-8"))
    except (OSError, json.JSONDecodeError) as exc:
        raise ServoDiagnosticError(f"Cannot read config {path}: {exc}") from exc
    if not isinstance(data, dict) or not isinstance(data.get("mechanisms"), dict):
        raise ServoDiagnosticError("Config must contain a mechanisms object")
    return data


def validate_mechanism(name: str, mechanism: dict, pose: str | None = None):
    ids, limits, poses = mechanism.get("servo_ids"), mechanism.get("limits"), mechanism.get("poses")
    if not isinstance(ids, list) or not ids or any(type(i) is not int or not 0 <= i <= 253 for i in ids):
        raise ServoDiagnosticError(f"{name}: configure known integer servo_ids")
    if len(set(ids)) != len(ids):
        raise ServoDiagnosticError(f"{name}: duplicate servo ID")
    if not isinstance(limits, list) or len(limits) != len(ids):
        raise ServoDiagnosticError(f"{name}: configure one [min, max] limit pair per servo")
    for pair in limits:
        if (not isinstance(pair, list) or len(pair) != 2 or
                any(type(v) is not int for v in pair) or not 0 <= pair[0] < pair[1] <= 4095):
            raise ServoDiagnosticError(f"{name}: limits must be [min, max] within 0..4095")
    if not isinstance(poses, dict) or not poses:
        raise ServoDiagnosticError(f"{name}: configure named poses after supervised travel checks")
    if pose is None:
        return ids, limits, None
    targets = poses.get(pose)
    if not isinstance(targets, list) or len(targets) != len(ids):
        raise ServoDiagnosticError(f"{name}: pose {pose!r} must have one target per servo")
    for target, (low, high) in zip(targets, limits):
        if type(target) is not int or not low <= target <= high:
            raise ServoDiagnosticError(f"{name}: target {target!r} is outside calibrated limits")
    return ids, limits, targets


def main(argv=None) -> int:
    parser = argparse.ArgumentParser(description="Read or command a calibrated end-effector mechanism")
    parser.add_argument("--config", type=Path, default=DEFAULT_CONFIG)
    parser.add_argument("--port", help="Override configured serial port")
    parser.add_argument("--baud", type=int, help="Override configured baud rate")
    parser.add_argument("action", choices=("list", "read", "move"))
    parser.add_argument("mechanism", nargs="?", help="e.g. part_claw")
    parser.add_argument("pose", nargs="?", help="e.g. open or closed")
    parser.add_argument("--execute", action="store_true", help="Required for physical movement")
    args = parser.parse_args(argv)
    if args.action == "move" and not args.execute:
        parser.error("move requires --execute")
    if args.action != "list" and not args.mechanism:
        parser.error("read/move requires a mechanism name")
    if args.action == "move" and not args.pose:
        parser.error("move requires a pose name")

    try:
        config = load_config(args.config)
        mechanisms = config["mechanisms"]
        if args.action == "list":
            for name, mech in mechanisms.items():
                names = ", ".join(mech.get("poses", {}).keys()) if isinstance(mech, dict) else ""
                print(f"{name}: {names or 'not calibrated'}")
            print(f"Motion commissioned: {config.get('commissioned') is True}")
            return 0
        if args.mechanism not in mechanisms:
            raise ServoDiagnosticError(f"Unknown mechanism {args.mechanism!r}; use 'list'")
        ids, limits, targets = validate_mechanism(
            args.mechanism, mechanisms[args.mechanism], args.pose if args.action == "move" else None
        )
        if args.action == "move" and config.get("commissioned") is not True:
            raise ServoDiagnosticError("Motion disabled: commission config after supervised endpoint checks")
        port_name = args.port or config.get("port")
        baud = args.baud or config.get("baud", 1_000_000)
        if not isinstance(port_name, str) or type(baud) is not int or baud <= 0:
            raise ServoDiagnosticError("Set a valid port and positive baud rate")
        speed, acc = int(config.get("speed", 80)), int(config.get("acceleration", 10))
        tolerance, timeout = int(config.get("position_tolerance", 12)), float(config.get("timeout_seconds", 8))
        if args.action == "move" and (not 1 <= speed <= 1000 or not 0 <= acc <= 254 or tolerance < 0 or timeout <= 0):
            raise ServoDiagnosticError("Invalid speed, acceleration, tolerance, or timeout in config")
        try:
            from scservo_sdk import PortHandler, sms_sts, COMM_SUCCESS
        except ImportError as exc:
            raise ServoDiagnosticError("Missing Waveshare scservo_sdk Python library") from exc

        port = PortHandler(port_name)
        packet = sms_sts(port)
        if not port.openPort():
            raise ServoDiagnosticError(f"Could not open {port_name}")
        try:
            if not port.setBaudRate(baud):
                raise ServoDiagnosticError(f"Could not set baud rate {baud}")
            before = {}
            for servo_id in ids:
                model, result, error = packet.ping(servo_id)
                if result != COMM_SUCCESS or error:
                    raise ServoDiagnosticError(f"ID {servo_id} ping failed (result={result}, error={error})")
                sample = _read(packet, servo_id)
                _print(sample, f"ID {servo_id} model {model}")
                if sample["status"]:
                    raise ServoDiagnosticError(f"ID {servo_id} reports status 0x{sample['status']:02x}")
                if not 4.0 <= sample["voltage_tenths_v"] / 10 <= 7.4:
                    raise ServoDiagnosticError(f"ID {servo_id} voltage outside ST3215-7.4V range")
                before[servo_id] = sample
            if args.action == "read":
                return 0

            assert targets is not None
            for servo_id, sample, (low, high) in zip(ids, (before[i] for i in ids), limits):
                if not low <= sample["position"] <= high:
                    raise ServoDiagnosticError(f"ID {servo_id} is currently outside calibrated limits [{low}, {high}]")
            print(f"Ready: {args.mechanism} -> {args.pose}: " + ", ".join(f"ID {i}={p}" for i, p in zip(ids, targets)))
            print("Check the mechanism is clear and a supervisor is present. Press Enter to move (Ctrl+C cancels).")
            input()
            for servo_id, target in zip(ids, targets):
                if not packet.SyncWritePosEx(servo_id, target, speed, acc):
                    packet.groupSyncWrite.clearParam()
                    raise ServoDiagnosticError(f"Could not queue synchronized command for ID {servo_id}")
            result = packet.groupSyncWrite.txPacket()
            packet.groupSyncWrite.clearParam()
            if result != COMM_SUCCESS:
                raise ServoDiagnosticError(f"Synchronized write failed: {packet.getTxRxResult(result)}")

            deadline, reached = time.monotonic() + timeout, set()
            while time.monotonic() < deadline:
                time.sleep(0.2)
                for servo_id, target, (low, high) in zip(ids, targets, limits):
                    if servo_id in reached:
                        continue
                    sample = _read(packet, servo_id)
                    _print(sample, f"ID {servo_id}")
                    if sample["status"]:
                        raise ServoDiagnosticError(f"ID {servo_id} reports a fault during motion")
                    if not low <= sample["position"] <= high:
                        raise ServoDiagnosticError(f"ID {servo_id} moved outside calibrated limits")
                    if not sample["moving"] and abs(sample["position"] - target) <= tolerance:
                        reached.add(servo_id)
                if len(reached) == len(ids):
                    print(f"{args.mechanism} reached pose {args.pose}")
                    return 0
            raise ServoDiagnosticError(f"Timed out; reached IDs {sorted(reached)} of {ids}; inspect before retrying")
        finally:
            port.closePort()
    except (ServoDiagnosticError, OSError, KeyboardInterrupt) as exc:
        print(f"end-effector command stopped: {exc}", file=sys.stderr)
        return 1


if __name__ == "__main__":
    raise SystemExit(main())
