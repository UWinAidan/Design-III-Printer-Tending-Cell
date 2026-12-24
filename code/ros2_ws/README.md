# ROS 2 printer cell simulation

Five processes run the two-plate workflow using ROS 2 services and topics. This is a proposed Jazzy/Ubuntu 24.04 development setup; the eventual lab deployment version remains subject to arm and Jetson compatibility.

## What you will see

The controller starts a job on A, waits for completion/cooling, swaps to B, and processes A while B prints. It repeats for three jobs. Each node prints its requests; the controller prints transitions and part destinations. Normal completion reports `SIMULATION DONE: 3/3 jobs`. This is a text-based simulation, with no 3D robot animation or physical connections.

| ROS node | Responsibility |
|---|---|
| `cell_controller` | Reuses the original Python sequence; talks to the three device services |
| `printer_sim` | Printer status, start and stop interface |
| `robot_sim` | Plate and part handling interface |
| `vision_sim` | Part presence and plate-clear inspection interface |
| `sim_world` | Shared fake printer/plate/part state; advances simulated printing/cooling |

The three device nodes forward requests to a shared simulation world so they observe the same scene. They are replacement boundaries for future real hardware drivers, not independent physics engines.

## First-time Windows setup

1. Install WSL and Ubuntu 24.04 from an administrator PowerShell:

   ```powershell
   wsl --install -d Ubuntu-24.04
   ```

2. Restart Windows if requested. If WSL 2 still reports virtualization unavailable, check Virtual Machine Platform and firmware virtualization following Microsoft's instructions. Never restart before saving your work.
3. Open Ubuntu 24.04 and create your own Linux username/password.
4. In Ubuntu, open the repository's `code/ros2_ws` directory. On this laptop its current path is:

   ```bash
   cd '/mnt/c/Users/Meghan/Documents/Deisgn 3/Design-III-project/code/ros2_ws'
   bash scripts/install_ros_jazzy.sh
   bash scripts/build_and_run.sh
   ```

The installer uses Ubuntu package repositories and the official ROS repository configuration package. It uses `sudo` for package installation, and stops on errors. It does not modify your shell startup files, reinstall Ubuntu, or reboot Windows. Existing Ubuntu users should review it before running.

Build products go in `~/design3_ros2_build` inside Linux; source remains in the shared repo. For a different checkout, change the `cd` path above. After setup, `scripts/Run_ROS_Demo.ps1` invokes the same build/run script from Windows if local PowerShell policy permits scripts; there is no need to relax that policy to use the Ubuntu commands.

## Observe the ROS graph

For live Foxglove, install `ros-jazzy-foxglove-bridge` in Ubuntu once, then double-click `code/gazebo/RUN_ROS_DEMO_IN_FOXGLOVE.cmd` in Windows or run `bash scripts/run_foxglove_demo.sh` in Ubuntu. Connect using **Foxglove WebSocket** at `ws://127.0.0.1:8766`. Once connected, press Enter in the launcher to start the simulated jobs. Add two Raw Messages panels for `/cell/events` and `/printer/status`. Those topics come from the ROS text demo.

While the demo is running, open another Ubuntu terminal:

```bash
source /opt/ros/jazzy/setup.bash
source ~/design3_ros2_build/install/setup.bash
export ROS_DOMAIN_ID=79
export ROS_AUTOMATIC_DISCOVERY_RANGE=LOCALHOST
ros2 node list
ros2 service list
ros2 topic echo /cell/events std_msgs/msg/String --qos-durability transient_local
```

Topics: `/printer/status` publishes simulated status; `/cell/events` publishes JSON sequence events, retained for late subscribers while the publisher lives. Logs append to `~/.ros/printer_tending/events.jsonl`; each run has a unique ID. The launch file shuts down all five processes when the controller exits, on either success or fault. Inspect the terminal event or run the integration test to determine success; the launch process's exit code alone is not the result.

Services: `/printer/command`, `/robot/command`, `/vision/command` and internal `/sim/command`, all `tending_interfaces/srv/DeviceCommand`. The prototype envelope carries a command plus JSON payload and returns success/payload/error. Typed per-device messages/actions can replace it once hardware operations are specified. Long real arm moves need cancellable actions and independent safety, not these short simulated service calls.

## Fault demos and checks

## Raspberry Pi USB gamepad claw control

The optional `manual_claw` command drives the configured ST3215 `part_claw` directly; it does not start the simulated ROS cell. On Ubuntu/Pi, install `pygame` (`sudo apt install python3-pygame`) and the Waveshare `scservo_sdk`, build/source this workspace, connect the verified servo adapter and gamepad, then run:

```bash
manual_claw --port /dev/ttyUSB0
```

By default, left-stick horizontal axis 0 controls the configured claw travel and left bumper button 4 is the deadman. Hold the button while moving the stick; releasing it stops new position commands. Controller button/axis numbering differs by model; use `--axis`, `--deadman` and `--controller` to match yours. Keep the mechanism clear and supervise it. The command refuses to move until `config/ee_servos.json` has the actual claw servo IDs, measured safe limits, and `commissioned: true`. Configure and review those values only after the unloaded bench check and supervised mechanism calibration. The axis spans the entire configured travel, so set narrow safe limits first. Control loss, software faults and releasing deadman do not provide a physical emergency stop or remove servo holding torque; keep an independent power disconnect accessible.

```bash
bash scripts/build_and_run.sh missing
bash scripts/build_and_run.sh stuck
```

Other scenarios: `hot`, `estop`, `printer-fault`, `unseated`. Faults latch and request a stop. Restarting the launch creates a new fake world; this does not implement physical recovery.

After building/sourcing the workspace, from the repository root:

```bash
python3 -m unittest discover -s code/cell_control/tests -v
python3 -m unittest discover -s code/ros2_ws/src/printer_tending_demo/tests -v
```

The second command tests serialization, routing and all simulated fault cases without ROS, and also launches real ROS processes for normal/missing-part integration tests if ROS is available. That integration test is explicitly skipped when ROS is absent. Run one demo/test at a time on domain 79; select a different `ROS_DOMAIN_ID` if someone else uses that domain.

## Current validation and limitations

Windows-only checks have passed for the original 15 tests and the five new protocol tests. Python syntax and the three package manifests were checked, and a local Python wheel build included the launch/config/sample assets successfully. These checks do not validate ROS message generation or DDS communication. The actual ROS launch integration test is skipped until ROS is installed.

On this laptop (2026-11-02), WSL was installed, and enabling Windows Virtual Machine Platform completed with `RestartNeeded: True`. Windows must be restarted before finishing Ubuntu/ROS installation and running the full colcon/ROS checks. If WSL still reports unavailable virtualization after restart, check firmware virtualization using Microsoft's instructions.

All devices remain simulated. No camera registration, real part localization, arm SDK, printer network client, kinematics/PID or physical interlock implementation is added here. Service acknowledgement timeouts are bounded, but cancelling a ROS service future cannot undo a command already executed remotely. Stop latches the simulated world against late mutations; physical drivers need their own recovery and cancellation design.

## References

- [Microsoft WSL installation](https://learn.microsoft.com/en-us/windows/wsl/install)
- [ROS 2 Jazzy Ubuntu packages](https://docs.ros.org/en/jazzy/Installation/Ubuntu-Install-Debs.html)
- [ROS 2 callback groups and deadlock avoidance](https://docs.ros.org/en/jazzy/How-To-Guides/Using-callback-groups.html)
