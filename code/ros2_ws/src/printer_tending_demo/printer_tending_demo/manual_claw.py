"""USB gamepad teleoperation for a commissioned ST3215 claw.

Hold the configured deadman button and move the configured axis to command
position. Releasing the button leaves the servo at its current position.
"""
from __future__ import annotations

import argparse
import sys
import time
from pathlib import Path

from .ee_servo_control import DEFAULT_CONFIG, load_config, validate_mechanism
from .servo_bench import _read
from .servo_diagnostic import ServoDiagnosticError


def _target(axis: float, low: int, high: int, deadzone: float) -> int | None:
    if abs(axis) <= deadzone:
        return None
    scaled = (max(-1.0, min(1.0, axis)) + 1.0) / 2.0
    return round(low + scaled * (high - low))


def main(argv=None) -> int:
    parser = argparse.ArgumentParser(description="Move a commissioned claw with a USB gamepad")
    parser.add_argument("--config", type=Path, default=DEFAULT_CONFIG)
    parser.add_argument("--port", help="Override configured servo adapter port")
    parser.add_argument("--mechanism", default="part_claw")
    parser.add_argument("--controller", type=int, default=0, help="pygame controller index")
    parser.add_argument("--axis", type=int, default=0, help="Axis index; default is usually left stick horizontal")
    parser.add_argument("--deadman", type=int, default=4, help="Button index that must stay held; default is usually left bumper")
    parser.add_argument("--deadzone", type=float, default=0.12)
    args = parser.parse_args(argv)
    if not 0 <= args.deadzone < 1:
        parser.error("--deadzone must be in [0, 1)")
    try:
        config = load_config(args.config)
        if config.get("commissioned") is not True:
            raise ServoDiagnosticError("Motion disabled: commission ee_servos.json after supervised travel checks")
        mech = config["mechanisms"].get(args.mechanism)
        if not isinstance(mech, dict):
            raise ServoDiagnosticError(f"Unknown mechanism {args.mechanism!r}")
        ids, limits, _ = validate_mechanism(args.mechanism, mech)
        port_name = args.port or config.get("port")
        baud = config.get("baud", 1_000_000)
        speed, acc = int(config.get("speed", 80)), int(config.get("acceleration", 10))
        if not isinstance(port_name, str) or not 1 <= speed <= 1000 or not 0 <= acc <= 254:
            raise ServoDiagnosticError("Invalid adapter, speed, or acceleration configuration")
        try:
            import pygame
            from scservo_sdk import PortHandler, sms_sts, COMM_SUCCESS
        except ImportError as exc:
            raise ServoDiagnosticError("Install pygame and the Waveshare scservo_sdk on the Pi") from exc

        pygame.init()
        pygame.joystick.init()
        if pygame.joystick.get_count() <= args.controller:
            raise ServoDiagnosticError("No selected gamepad found; connect it and check /dev/input permissions")
        pad = pygame.joystick.Joystick(args.controller)
        pad.init()
        if args.axis < 0 or args.axis >= pad.get_numaxes() or args.deadman < 0 or args.deadman >= pad.get_numbuttons():
            raise ServoDiagnosticError(f"Controller has {pad.get_numaxes()} axes and {pad.get_numbuttons()} buttons; requested mapping is unavailable")

        port = PortHandler(port_name)
        packet = sms_sts(port)
        if not port.openPort():
            raise ServoDiagnosticError(f"Could not open {port_name}")
        try:
            if not port.setBaudRate(baud):
                raise ServoDiagnosticError(f"Could not set baud rate {baud}")
            for servo_id, (low, high) in zip(ids, limits):
                model, result, error = packet.ping(servo_id)
                if result != COMM_SUCCESS or error:
                    raise ServoDiagnosticError(f"ID {servo_id} ping failed (result={result}, error={error})")
                sample = _read(packet, servo_id)
                if sample["status"] or not 4.0 <= sample["voltage_tenths_v"] / 10 <= 7.4:
                    raise ServoDiagnosticError(f"ID {servo_id} fault or supply outside ST3215-7.4V range")
                if not low <= sample["position"] <= high:
                    raise ServoDiagnosticError(f"ID {servo_id} starts outside configured limits [{low}, {high}]")
                print(f"ID {servo_id} model {model}: position={sample['position']} limits=[{low}, {high}]")
            print(f"Gamepad: {pad.get_name()}; axis {args.axis}; hold button {args.deadman} to move. Ctrl+C exits.")
            last_targets = {servo_id: None for servo_id in ids}
            while True:
                pygame.event.pump()
                if not pad.get_init():
                    raise ServoDiagnosticError("Gamepad disconnected; commands stopped")
                if pad.get_button(args.deadman):
                    value = pad.get_axis(args.axis)
                    queued = False
                    for servo_id, (low, high) in zip(ids, limits):
                        target = _target(value, low, high, args.deadzone)
                        if target is None or target == last_targets[servo_id]:
                            continue
                        sample = _read(packet, servo_id)
                        if sample["status"] or not low <= sample["position"] <= high:
                            raise ServoDiagnosticError(f"ID {servo_id} fault or outside safe limits; commands stopped")
                        result = packet.SyncWritePosEx(servo_id, target, speed, acc)
                        if not result:
                            packet.groupSyncWrite.clearParam()
                            raise ServoDiagnosticError(f"Could not queue position for ID {servo_id}")
                        last_targets[servo_id] = target
                        queued = True
                    if queued:
                        result = packet.groupSyncWrite.txPacket()
                        packet.groupSyncWrite.clearParam()
                        if result != COMM_SUCCESS:
                            raise ServoDiagnosticError(f"Servo command failed: {packet.getTxRxResult(result)}")
                else:
                    last_targets = {servo_id: None for servo_id in ids}
                time.sleep(0.05)
        finally:
            port.closePort()
            pygame.quit()
    except (ServoDiagnosticError, OSError, KeyboardInterrupt) as exc:
        if not isinstance(exc, KeyboardInterrupt):
            print(f"manual claw stopped: {exc}", file=sys.stderr)
            return 1
        print("Gamepad control ended.")
        return 0


if __name__ == "__main__":
    raise SystemExit(main())
