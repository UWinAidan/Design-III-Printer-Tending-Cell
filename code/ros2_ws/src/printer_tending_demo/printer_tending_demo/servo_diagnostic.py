"""Read-only diagnostic for a single Waveshare ST3215 bus servo.

This module deliberately has no position-write operation. It is for the
supervised, unloaded first bench check after the adapter voltage and polarity
have been verified.
"""
from __future__ import annotations

import argparse
import sys
import time


class ServoDiagnosticError(RuntimeError):
    """A servo or adapter check failed."""


def read_servo(port: str, servo_id: int, baudrate: int = 1_000_000):
    """Ping one servo and return its model number and present position.

    The Waveshare SDK is imported only when the hardware command is run, so
    protocol utilities and simulation installs do not need the SDK installed.
    """
    try:
        from scservo_sdk import (  # type: ignore[import-not-found]
            PortHandler,
            sms_sts,
            COMM_SUCCESS,
            SMS_STS_PRESENT_POSITION_L,
        )
    except ImportError as exc:
        raise ServoDiagnosticError(
            "Missing scservo_sdk. Install the Waveshare SCServo SDK on the Pi."
        ) from exc

    port_handler = PortHandler(port)
    packet_handler = sms_sts(port_handler)
    if not port_handler.openPort():
        raise ServoDiagnosticError(f"Could not open serial adapter {port!r}")
    try:
        if not port_handler.setBaudRate(baudrate):
            raise ServoDiagnosticError(f"Could not set baud rate to {baudrate}")

        model, result, error = packet_handler.ping(servo_id)
        if result != COMM_SUCCESS:
            raise ServoDiagnosticError(f"Ping failed: {packet_handler.getTxRxResult(result)}")
        if error:
            raise ServoDiagnosticError(f"Servo reported: {packet_handler.getRxPacketError(error)}")

        position, result, error = packet_handler.read2ByteTxRx(
            servo_id, SMS_STS_PRESENT_POSITION_L
        )
        if result != COMM_SUCCESS:
            raise ServoDiagnosticError(
                f"Position read failed: {packet_handler.getTxRxResult(result)}"
            )
        if error:
            raise ServoDiagnosticError(f"Servo reported: {packet_handler.getRxPacketError(error)}")
        return model, position
    finally:
        port_handler.closePort()


def main(argv=None) -> int:
    parser = argparse.ArgumentParser(description="Read one ST3215 without moving it")
    parser.add_argument("--port", required=True, help="Verified USB adapter port, e.g. /dev/ttyUSB0")
    parser.add_argument("--id", required=True, type=int, help="Known servo ID (0-253)")
    parser.add_argument("--baud", type=int, default=1_000_000, help="Adapter baud rate")
    parser.add_argument("--samples", type=int, default=1, help="Number of position reads")
    parser.add_argument("--interval", type=float, default=0.5, help="Seconds between reads")
    args = parser.parse_args(argv)

    if not 0 <= args.id <= 253:
        parser.error("--id must be between 0 and 253")
    if args.samples < 1 or args.samples > 100:
        parser.error("--samples must be between 1 and 100")
    if args.baud <= 0 or args.interval < 0:
        parser.error("--baud must be positive and --interval cannot be negative")

    try:
        for index in range(args.samples):
            model, position = read_servo(args.port, args.id, args.baud)
            print(f"sample={index + 1} servo_id={args.id} model={model} position_raw={position}")
            if index + 1 < args.samples:
                time.sleep(args.interval)
    except (ServoDiagnosticError, OSError) as exc:
        print(f"servo diagnostic failed: {exc}", file=sys.stderr)
        return 1
    return 0


if __name__ == "__main__":
    raise SystemExit(main())
