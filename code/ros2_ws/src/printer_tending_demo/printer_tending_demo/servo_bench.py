"""Supervised one-servo ST3215 telemetry and tiny-motion bench check.

Read-only unless --move-to and --confirm-unloaded are both supplied. Motion is
limited to 100 encoder counts from the measured starting position. Do not use
with a mechanism, load, pinch point, or unknown servo mode attached.
"""
from __future__ import annotations

import argparse
import sys
import time

from .servo_diagnostic import ServoDiagnosticError


# ST/STS series feedback memory addresses from Waveshare's memory table.
PRESENT_POSITION = 56
PRESENT_SPEED = 58
PRESENT_LOAD = 60
PRESENT_VOLTAGE = 62
PRESENT_TEMPERATURE = 63
SERVO_STATUS = 65
MOVING_FLAG = 66
PRESENT_CURRENT = 69
MAX_MOVE_COUNTS = 100  # 100/4096 revolution, about 8.8 degrees.


def _read(packet, servo_id: int) -> dict[str, int]:
    def read2(address: int) -> int:
        value, result, error = packet.read2ByteTxRx(servo_id, address)
        if result != 0 or error:
            raise ServoDiagnosticError(f"Read register {address} failed (result={result}, error={error})")
        return value

    def read1(address: int) -> int:
        value, result, error = packet.read1ByteTxRx(servo_id, address)
        if result != 0 or error:
            raise ServoDiagnosticError(f"Read register {address} failed (result={result}, error={error})")
        return value

    raw_load = read2(PRESENT_LOAD)
    return {
        "position": read2(PRESENT_POSITION) & 0x0FFF,
        "speed_raw": read2(PRESENT_SPEED),
        "load_percent": raw_load & 0x03FF,  # 0.1% units; direction in bit 10.
        "load_direction_bit": (raw_load >> 10) & 1,
        "voltage_tenths_v": read1(PRESENT_VOLTAGE),
        "temperature_c": read1(PRESENT_TEMPERATURE),
        "status": read1(SERVO_STATUS),
        "moving": read1(MOVING_FLAG),
        "current_raw": read2(PRESENT_CURRENT),  # Waveshare unit: 6.5 mA/count.
    }


def _print(sample: dict[str, int], label: str) -> None:
    print(
        f"{label}: pos={sample['position']} speed_raw={sample['speed_raw']} "
        f"load_est={sample['load_percent'] / 10:.1f}% "
        f"voltage={sample['voltage_tenths_v'] / 10:.1f}V "
        f"temp={sample['temperature_c']}C status=0x{sample['status']:02x} "
        f"moving={sample['moving']} current_est={sample['current_raw'] * 6.5:.1f}mA"
    )


def main(argv=None) -> int:
    parser = argparse.ArgumentParser(description="Read ST3215 feedback; optionally make a tiny unloaded move")
    parser.add_argument("--port", required=True, help="Verified serial port, e.g. /dev/ttyUSB0")
    parser.add_argument("--id", required=True, type=int, help="Known servo ID")
    parser.add_argument("--baud", type=int, default=1_000_000)
    parser.add_argument("--move-to", type=int, help="Explicit target position, 0-4095; limited to 100 counts from live position")
    parser.add_argument("--confirm-unloaded", action="store_true", help="Confirm servo horn is disconnected from the printed mechanism and clear to move")
    parser.add_argument("--speed", type=int, default=100, help="Conservative SDK speed setting for the short move")
    parser.add_argument("--timeout", type=float, default=5.0)
    args = parser.parse_args(argv)
    if not 0 <= args.id <= 253:
        parser.error("--id must be 0-253")
    if args.move_to is not None and not 0 <= args.move_to <= 4095:
        parser.error("--move-to must be 0-4095")
    if args.move_to is not None and not args.confirm_unloaded:
        parser.error("motion requires --confirm-unloaded")
    if args.confirm_unloaded and args.move_to is None:
        parser.error("--confirm-unloaded only applies with --move-to")
    if not 1 <= args.speed <= 1000 or args.timeout <= 0:
        parser.error("--speed must be 1-1000 and --timeout must be positive")

    try:
        from scservo_sdk import PortHandler, sms_sts
    except ImportError as exc:
        print("Missing scservo_sdk; install Waveshare's SCServo Python SDK first.", file=sys.stderr)
        return 1

    port = PortHandler(args.port)
    packet = sms_sts(port)
    if not port.openPort():
        print(f"Could not open {args.port}", file=sys.stderr)
        return 1
    try:
        if not port.setBaudRate(args.baud):
            raise ServoDiagnosticError(f"Could not set baud rate {args.baud}")
        model, result, error = packet.ping(args.id)
        if result != 0 or error:
            raise ServoDiagnosticError(f"Ping failed (result={result}, error={error})")
        print(f"servo_id={args.id} model={model}")
        start = _read(packet, args.id)
        _print(start, "before")
        if start["status"]:
            raise ServoDiagnosticError("Servo reports a fault status; do not move it")
        if args.move_to is None:
            print("Read-only run; no position command was sent.")
            return 0
        if abs(args.move_to - start["position"]) > MAX_MOVE_COUNTS:
            raise ServoDiagnosticError(
                f"Target is more than {MAX_MOVE_COUNTS} counts from live position; choose a closer target"
            )
        voltage = start["voltage_tenths_v"] / 10
        if not 4.0 <= voltage <= 7.4:
            raise ServoDiagnosticError(f"Reported voltage {voltage:.1f} V is outside the ST3215-7.4V range")
        print("Verify the servo horn is detached from the mechanism and area is clear, then press Enter to send the move (Ctrl+C cancels).")
        input()
        result = packet.WritePosEx(args.id, args.move_to, args.speed, 10)
        if result not in (None, 0):
            raise ServoDiagnosticError(f"Position command returned {result}")
        deadline = time.monotonic() + args.timeout
        while time.monotonic() < deadline:
            time.sleep(0.2)
            sample = _read(packet, args.id)
            _print(sample, "during")
            if sample["status"]:
                raise ServoDiagnosticError("Servo reported a fault during motion")
            if not sample["moving"] and abs(sample["position"] - args.move_to) <= 8:
                print("Target reached within 8 counts.")
                return 0
        raise ServoDiagnosticError("Timed out waiting for target; inspect before any further command")
    except (ServoDiagnosticError, OSError, KeyboardInterrupt) as exc:
        print(f"bench check stopped: {exc}", file=sys.stderr)
        return 1
    finally:
        port.closePort()


if __name__ == "__main__":
    raise SystemExit(main())
