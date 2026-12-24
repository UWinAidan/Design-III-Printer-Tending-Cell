# 3D printer-cell demo

Browser simulation of the two-plate tending cycle. No ROS installation is required, and this demo sends no commands to hardware.

## Run

Open `src/printer-cell-3d.html` in your browser, then press **Play 3D demo**. Leave **Smooth motion** checked. An internet connection is needed to load the pinned Three.js library from jsDelivr. Drag to orbit the camera and scroll to zoom.

Choose **Normal run**, **Stuck part**, or **Closed door test**. The closed-door scenario rejects the first plate installation before the arm moves toward the printer.

## What is checked

The demo checks its illustrated arm links, gripper and payload envelopes against simplified printer-shell and hinged-door geometry before each operation. Entry and withdrawal use a straight front approach. The normal scene assumes the door is held open; it does not read a real door sensor.

**These checks do not establish real hardware clearance.** The arm is generic, not a UFactory robot model, and the scene is not calibrated to an X1 Carbon. Dense samples are not a proof of continuous collision avoidance. Read [MOTION_NOTES.md](MOTION_NOTES.md) for validation results, limitations and the measurements needed before hardware integration.

## Source and tests

- `src/printer-cell-3d.html`: the scene, including the embedded simulated controller traces.
- `tests/printer-clearance.mjs`: numerical checks using the safety and trajectory functions extracted from that source.

With Node.js and npm installed, run these commands from this folder:

```sh
npm install --ignore-scripts
npm test
```

Tests cover both controller traces, operation continuity, fixed arm-link lengths and deliberately invalid movements. Three.js is pinned to the same version used by the browser. A pnpm lockfile is also supplied for `pnpm install --frozen-lockfile --ignore-scripts` users.
