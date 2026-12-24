# Plate parsing feasibility test (2026-10-25)

Proves we can read a Bambu Studio file and know what should be on the plate, where.

- `parse_plate.py <project.3mf> <outdir>`: rebuilds each object's footprint from the 3D meshes and transforms; reads Bambu's per-object bbox (`plate_1.json`) and pick mask (`pick_1.png`).
- `parse_gcode.py <sliced.gcode.3mf> <outdir>`: rebuilds each object's actual first-layer footprint (including supports) from the G-code toolpaths, keyed by the printer's skip-object label IDs.

Result on `cad/TESTING,1,2.gcode.3mf`: all 4 objects found and matched by label ID; G-code footprints match Bambu's bounding boxes to within ~0.5 mm in X, with a consistent ~2 mm Y offset between the two coordinate frames (to calibrate).
