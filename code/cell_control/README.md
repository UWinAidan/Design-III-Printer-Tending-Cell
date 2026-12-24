# Cell controller prototype

This runs the proposed two-plate workflow on a simulated printer, arm and vision system. It uses the existing four-part parser report as its expected part list. Python 3.10+; standard library only. No installation, network credentials or hardware required.

## Run it

Open a terminal in `code/cell_control/`:

```powershell
python -m cell_control
python -m cell_control --scenario stuck
python -m unittest discover -s tests -v
```

Use your installed Python executable in place of `python` if it is not on PATH. The simulation runs instantly using a simulated clock. Its print duration and cooling rate are invented demo values.

Each run prints state changes and a final result. Events append to `../../_scratch/cell_demo/events.jsonl` (relative to the working directory). Each event has a unique run ID, UTC recording time, simulated time and state. Override with `--log PATH`. Normal completion exits 0; a fault exits 1. Invalid configuration exits 2.

Fault demos: `stuck`, `missing`, `hot`, `printer-fault`, `estop`, `unseated`. A fault latches, requests a stop and ends the run. Starting another simulation creates fresh simulated hardware; this is not physical recovery or restart behavior.

## How the pieces work together

```mermaid
flowchart LR
    File[Sliced print file] --> Parser[Existing plate parser]
    Parser --> Map[Expected object IDs]
    Map --> Jobs[Job queue and destination bins]
    Jobs --> Controller[Two-plate controller]
    Controller <--> Printer[Printer status and job control]
    Controller <--> Arm[Plate and part handling]
    Controller <--> Vision[Registered plate inspections]
    Controller --> Log[Events and faults]
```

1. Verify both plates are empty in the rack and the printer is idle and empty.
2. Re-inspect plate A, install it, confirm seating/arm clearance, start job 1.
3. Wait for print completion and cooling, then unload A to the processing station.
4. Install verified-clear B and start job 2.
5. While B prints, inspect A against job 1's labels, eject and sort each part, verify clear, clean, inspect again and store A.
6. Repeat, alternating plates. The final job's plate is fully processed even when the queue is empty.

Only entering the printer requires it to be idle and cool. Processing at the separate station can occur while it prints. If a fault occurs at that station, the prototype also requests a printer stop; it does not continue the active job automatically.

## Files

| File | Purpose |
|---|---|
| `cell_control/models.py` | Jobs, expected parts, status, inspection results and configuration validation |
| `cell_control/controller.py` | Sequence, plate/job ownership, observation checks and latched faults |
| `cell_control/simulator.py` | Fake hardware, part inventory and injected faults |
| `cell_control/__main__.py` | Command-line demo and JSONL logging |
| `examples/jobs.json` | Three jobs using the committed four-part sample; bin names are illustrative |
| `tests/test_cycle.py` | Repeated runs, overlap, identity, verification and fault behavior |

Job IDs are unique across the queue. Object labels are unique within a job; the same labels can appear in later jobs. Configuration paths resolve relative to the JSON file. Regenerate the expected map using `parse_gcode.py` for a different sliced file, then update both paths and the explicit label-to-bin mapping. The demo does not verify that the chosen map actually belongs to the selected print file.

## Connecting real hardware later

### First lab visit with the Raspberry Pi 4B and UR5e

The hardware plan is in [the parts list, Power & Comms sheet](../../documentation/2026-11-24_D3_PARTS_LIST.xlsx). The Pi runs the sequence and has a CSI camera in that plan. The X1C joins the cell router over Wi-Fi. The workbook puts the Pi and UR5e on the router's Ethernet ports. If the Pi also uses Wi-Fi, verify that the access point allows devices to reach each other and that the Pi can still reach the wired UR controller.

| Check | Evidence to bring back |
|---|---|
| UR program on USB | With the lab operator, copy the active `.urp`, its matching `.installation`, any variables file, subprograms and scripts it uses. Record the PolyScope version, required URCaps and active tool and feature names. Open a copy in matching e-Series URSim and check for missing dependencies. Identify how the running program will signal ready, request a servo action, receive its acknowledgement and report done or fault. USB covers file transfer. The proposed runtime link is Ethernet. [UR program and installation manager](https://www.universal-robots.com/manuals/EN/HTML/SW5_24/Content/prod-usr-man/software/PolyScope/content/filemanager_g5/program_and_installation_manager_en.htm) |
| X1C status from the Pi | Record the firmware and lab-approved LAN settings. Read a fresh job state and bed temperature and compare both with the printer display. Interrupt Wi-Fi and verify stale data inhibits the next action. Separately verify that the firmware permits starting a known file and that the reported job matches, with the arm parked and the operator present. Keep the LAN access code off Git. [Bambu LAN and Developer Mode](https://blog.bambulab.com/updates-and-third-party-integration-with-bambu-connect/) |
| End-effector servos | Ben has the 7.4 V version. For an ST3215-7.4V, Waveshare specifies 4.0–7.4 V and 2.5 A stall current. The adapter passes its supply to the servo. Verify the regulated voltage and polarity before connecting one unloaded servo. Direct 12 V from the workbook would overvolt this unit. For the Waveshare Bus Servo Adapter (A), use jumper B and a USB data cable from the Pi. Ping each servo individually, assign distinct IDs, then read each position on the shared bus. [Servo specifications](https://docs.waveshare.com/ST3215_Servo) · [Adapter wiring](https://docs.waveshare.com/Bus_Servo_Adapter_A/Product-Wiring-Example) |
| Station retainers | These are PWM servos. The workbook routes their signals from Pi GPIO and their power from a 6 V buck with a common ground. Check the actual servo ratings and count, verify plate-present switch operation, and establish what retains the plate if signals or power disappear. |
| Power and stop behavior | The workbook's 14.86 A estimate assumes 12 V tool servos. Recalculate the source load for the actual servo supply, including conversion losses if powered from the 12 V rail. Verify supply margin, adapter and connector ratings before a combined-load trial. The pendant stops the arm in hardware. The proposed accessory stop depends on Pi software. Have the lab supervisor review how the full cell stops and how a carried plate is retained on loss of power or communications before loaded motion. |

### Before connecting the automatic sequence

- Give printing and cooling their own deadlines while keeping a short timeout on missing telemetry. The sample sliced job estimates **2 h 55 min 32 s**. The controller currently times out after **60 s** in `wait_print` even if reports keep arriving. Preserve the original observation time when relaying samples so cached data expires.
- Implement hardware adapters for the printer, robot, servos and camera. The demo ROS client's stop request addresses the printer service. Verify the response of every actuator to a fault, including loss of the Pi, and require the operator to reconcile job and plate identities after an interrupted command.
- Measure the actual tool centre points, payload and centre of gravity. Confirm the door, parked head, bed transfer height, plate seating and arm-clear signals with the lab setup. The walkthrough uses a classic UR5 and assumed fixture clearances. Verify the real UR5e program and tooling separately.
- Verify a registered camera image against a known plate, then demonstrate identification of a loose part after ejection. The simulator supplies both the part identity and its destination. Before unattended use, observe one complete supervised plate exchange and then the A/B/A sequence with its final plate cleaned and stored.

`CellIO` defines the adapter boundary. Real adapters must provide bounded operations that return only after acknowledgement, fresh status and inspections, seating feedback, arm-clear feedback and a confirmed stop. No real adapters are supplied or enabled.

For the supervised first servo check, the ROS workspace includes a read-only diagnostic at [`printer_tending_demo/servo_diagnostic.py`](../ros2_ws/src/printer_tending_demo/printer_tending_demo/servo_diagnostic.py). On the Pi, after verifying the adapter model, supply voltage and polarity and connecting one unloaded servo, install the Waveshare SCServo Python SDK and run `python3 -m printer_tending_demo.servo_diagnostic --port /dev/ttyUSB0 --id <known-id> --samples 5`. Substitute the adapter's verified port and known ID. The command pings that ID and reads its raw position repeatedly; it contains no position-write command. It does not identify unknown IDs, assign IDs, power servos, or validate loaded motion. Adapter baud rate defaults to 1,000,000 and must be changed with `--baud` if the verified setup specifies another rate.

For supervised ST3215 feedback and a tiny first movement, use [`printer_tending_demo/servo_bench.py`](../ros2_ws/src/printer_tending_demo/printer_tending_demo/servo_bench.py). First run it without `--move-to` to read position, speed, estimated load, voltage, temperature, status and current. Only consider a move after checking wiring and power, and with the servo horn detached from the end-effector linkage and the servo secured. Choose a target within 100 counts of the displayed position (about 8.8 degrees): `python3 -m printer_tending_demo.servo_bench --port /dev/ttyUSB0 --id <known-id> --move-to <nearby-target> --confirm-unloaded`. It prints the baseline and asks for Enter immediately before the command. This is a bench exercise, not a force sensor calibration or loaded mechanism controller. The servo's “load” register is an estimated motor drive/load percentage; it is not a calibrated force measurement. The ST3215 feedback/status register meanings are in [Waveshare's memory table](https://docs.waveshare.com/Memory_Map_Explanation/ST_Servo_Memory_Map_Explanation).

Named end-effector actions use [`printer_tending_demo/ee_servo_control.py`](../ros2_ws/src/printer_tending_demo/printer_tending_demo/ee_servo_control.py) and its starter config [`config/ee_servos.json`](../ros2_ws/src/printer_tending_demo/config/ee_servos.json). The config starts with motion disabled and empty servo IDs, limits and poses. After bench checks, identify each physical servo, fit the linkage unpowered, then determine each mechanism's safe encoder limits with the supervisor. Fill in one ID/limit/pose entry per servo. A mechanism can group paired servos; its targets are sent in one synchronized write. Only after review should `commissioned` be set to `true`. Commands are `ee_servo_control list`, `ee_servo_control read part_claw`, and `ee_servo_control move part_claw open --execute`; the move displays all target positions and waits for Enter. The controller checks feedback/status, supply voltage and configured travel limits before and during motion. These checks do not provide a physical emergency stop, force sensing, obstruction recovery or validated end-effector safety. Never commission endpoints by driving into mechanical stops.

The simulator preserves part identity after ejection. Actual loose parts will move: a real sorting adapter must locate and identify each released part and confirm its placement, rather than reusing the original G-code coordinates. Vision must detect unexpected debris anywhere on the plate and reject uncertain/unregistered images. An empty set of expected part detections alone does not establish that a physical plate is clear.

The 35 C threshold, 60-second state timeout and two-second status age are simulation defaults, not validated physical limits. Production work needs per-operation/print-duration deadlines, arm and printer interlocks, calibrated camera/robot frames, temperature limits and a defined physical fault-recovery procedure. A Python stop request is not the physical E-stop circuit. The current controller calls synchronous adapter methods; a real adapter must not block indefinitely and must keep independent hardware safety active.

Forward/inverse kinematics and PID are separate outstanding course deliverables. This prototype does not implement or claim to satisfy them.

## ROS 2 version

The same controller and simulator are now exposed through ROS 2 nodes in `../ros2_ws/`. See that workspace's README for Ubuntu/WSL setup, launch commands and runtime-validation status. This directory also has `ament_python` package metadata so colcon can install the shared code without duplicating it.
