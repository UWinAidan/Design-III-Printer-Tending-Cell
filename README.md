# Design III Project: 3D-Printer Tending Robot Cell

**Team:** Aidan Brown, Ben Recker
**Course:** Design III, Mechatronics Systems Engineering, University of Windsor (Fall 2026)
**Instructor:** Dr. Shahpour

A robot-arm cell that runs a Bambu Lab X1 Carbon unattended. The arm removes the build plate, ejects and sorts the parts, cleans the plate, puts it back and starts the next print. Before each cycle, the cell reads the sliced print file to work out which parts should be on the plate.

This repository is an archive of our submitted work for viewing. It is not set up as a buildable or runnable project.

## Contents

| Folder | What's in it |
|---|---|
| [`reports/final/`](reports/final/) | Final report and final presentation |
| [`reports/proposals/`](reports/proposals/) | Project proposal report and figures |
| [`reports/progress/`](reports/progress/) | Progress reports and figures |
| [`reports/presentations/`](reports/presentations/) | Proposal and progress presentations |
| [`reports/purchasing/`](reports/purchasing/) | Parts list revisions submitted for purchasing |
| [`documentation/`](documentation/) | Final parts list |
| [`cad/`](cad/) | Autodesk Inventor CAD (parts, assemblies, iLogic rules) and STEP exports |
| [`code/`](code/) | Plate parsing, cell controller, ROS 2 / MoveIt / Gazebo simulation, browser demos |

## Third-party material

- `cad/ROBOT/`: The UR7e model is © Universal Robots A/S. Its use is subject to Universal Robots' Terms and Conditions for Use of Graphical Documentation, which are included in that folder.
- `code/ros2_ws/src/ur5_printer_cell/ur5_printer_cell/assets/bbl-3dp-X1.stl`: This file comes from Bambu Lab's BambuStudio under AGPL-3.0. The license is included alongside it.
- The printer, AMS and servo models in `cad/PRINTER/` are vendor reference geometry. They are used for layout only.
