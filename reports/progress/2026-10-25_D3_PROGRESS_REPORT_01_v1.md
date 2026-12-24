# Design III – Progress Report #1
**Team:** Aidan Brown, Ben Recker  **Instructor:** Dr. Shahpour  **Period:** Oct 12 – Oct 26, 2026

## Summary
We set up the project's GitHub repository, project board and issue tracking. We wrote and presented a first proposal: a swerve-drive mobile robot that tends CNC machines. It was turned down because the scope was too large. We cleared the repo, set new requirements and started brainstorming new ideas. The lead idea is a robot arm cell that runs a 3D printer unattended. We have already run a software test showing that its key piece (reading the print file to know what should be on the build plate) works.

## Completed
**Project setup (Oct 12–18)**
- Created the GitHub repo (Design-III-project) with folders for CAD, code, documentation, reports and IP records.
- Created a GitHub project board and issues to track the work: #1 general project development, #2 CAD, #3 code, #4 documentation, #6 mechanical design (class scope), #7 software design (class scope), #8 hardware decisions.
- Started an IP record log (first entry Oct 18).
- Added AI workflow tooling to the repo (PR #5) to keep session notes and project status up to date.

**First proposal: mobile CNC-tending robot (Oct 19–21)**
- Wrote the proposal report (v1, then v2 with a narrower bin-picking scope for the course).
- Made the presentation (up to v3) and a 2D animation/GIF to explain the concept.
- Started CAD of the swerve drive base.
- Made preliminary hardware decisions: Kraken motors, ROS 2, UR or UFactory 6-axis arm.
- Presented in class on Oct 21. Feedback from Dr. Shahpour on what the proposal needs:
  - problem statement
  - several approaches, with references
  - a selected solution
  - cost
  - a justification for the choice
  - a well-sized scope and a timeline
- **Outcome:** proposal turned down because the scope was too large.

**Restart (Oct 21–25)**
- Cleared the old project from the repo and reset the IP logs and templates (Oct 21).
- Closed the old project's issues (#2, #3, #6, #7, #8) on Oct 23.
- Opened issue #9 to collect pre-proposal ideas, with a template for each idea (idea, problem, mechanical and software solution).
- Set requirements for new ideas:
  - cheap
  - achievable in 3 months
  - novel to a point
  - has both mechanical and software parts
  - uses the lab's robot arms and a vision system
- Brainstormed new ideas. **Lead idea: a 3D-printer tending robot cell.**
  - A UR or UFactory arm tends a Bambu X1C. It removes the build plate, ejects and sorts the parts, cleans the plate, puts it back and starts the next print.
  - Vision on a Jetson compares the plate against the sliced G-code to confirm every part was printed and removed.
  - Mechanical work: door/plate end effector, plate flex/ejection station, cleaning station, sorting bins, mounts.
  - Narrowed the scope: dropped automatic spool/material changing. A plate rack and a second printer are stretch goals.
  - Looked at existing products (AutoClear One, SwapMod, PlateCycler, FarmLoop). None of them check what was actually on the plate, which is where our idea is different.
- **Feasibility test:** wrote two Python scripts (`code/plate_parsing/`) that read Bambu project and sliced files (.3mf / .gcode.3mf). On our own 4-part test plate they recovered:
  - every part's name and the printer's own object ID
  - each part's first-layer footprint, including supports
  - bounding box, height, print time and plate type

  The footprints match Bambu's own part mask. We also found a consistent ~2 mm Y offset that will need calibrating.

**Pre-proposal meeting (Oct 26)**
- Met with Dr. Shahpour to present the pre-proposal for the 3D-printer tending robot cell.
- **Outcome:** he approved the idea, and we are now working on the full proposal.
- Closed the pre-proposal issue (#9).

## Next week
- Write the full proposal using Dr. Shahpour's structure: problem, several approaches with references, selected solution, cost, justification, scope and timeline.
- Draft the proposal presentation (waiting on more details on what it needs).
- Next technical test: match a live camera image of the plate to the expected part map.
- Confirm we can use the lab's arm, Jetson and X1C, and whether Bambu's Developer Mode is allowed on the lab printer.
