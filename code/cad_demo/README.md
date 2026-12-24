# AWB-10052 motion preview

Open Mechanism_Demo.html in Chrome or Edge with WebGL enabled. Only that file is needed offline. Select CAD pose for the December assembly position, Show gears for the isolated linkage, or Play demonstration for a six-step cycle. Drag to orbit and scroll to zoom.

## December 6 source

The build uses locally cached commit a980d9a1ff566ee3fd1405c6596543d036a67d93. The new full assembly STEP was byte-identical to the previous export. december.cjs extracts cached Inventor display triangles from the four changed end-effector IPT files (Spur Gear11, Spur Gear21, AWB-10072 and AWB-10075). The unchanged parts and printer use the existing cell_description meshes. The right upper gear uses the replacement Gear2 occurrence from the December IAM. Small fasteners are approximate.

Run `node build.cjs` with Node 24 and the pinned Git objects available. Run `node test.cjs` for mesh counts, approximate saved pin positions, jaw gap progression and the demonstration sequence with mock rendering. Review component indices and poses before changing source revisions.

The saved pose uses approximate pin and clamp positions. Travel beyond that pose is illustrative. The scraper is fixed. The door uses printer.xacro limits. No dynamics, collision validation, hardware control or full robot arm simulation.

## Assembly walkthrough

Open Assembly_Demo.html offline in a WebGL-enabled browser. Play runs nine stages. Use Back, Next, the slider or the arrow keys to rehearse individual steps. Explode separates the tool modules. Drag to orbit and scroll to zoom. Save figure exports the current camera view as a white-background PNG without controls.

The seven arm links are from the UR7e Inventor parts in a980d9a. The presentation pose uses the UR7e STEP frames and project joint coordinates. The flange origin, four screw axes and tool orientation illustrate the CAD relationship. Orange dashed lines are alignment guides. The order and paths show groups of parts, not an installation procedure. Hardware, mating surfaces, clearance and fastener engagement still need physical verification.

Build with Node 24 using `node build.cjs --assembly`, then run `node test_assembly.cjs`. Tests use a mock graphics context. Three labelled PNGs provide separate report views.
