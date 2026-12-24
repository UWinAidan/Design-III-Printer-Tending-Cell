# cad/

Autodesk Inventor CAD for the printer-tending cell.

| Location | Contents |
|---|---|
| `ASSY_DESIGN_III_TOP_LEVEL,AWB-10046.iam` | Top-level cell assembly |
| `ASSY_EE_DESIGN_III,AWB-10052.iam` | End effector assembly (STEP export alongside) |
| `CLAW/` | Claw four-bar linkage: parts, parameter workbook and iLogic build rule |
| `ROBOT/` | UR7e arm assembly, joint/IK iLogic rules, TCP configurations and kinematics hand calculations |
| `PRINTER/` | Printer, AMS and servo reference models and mounts |
| `STEP_PARTS/` | STEP exports of the custom parts |

## Naming
- File names are **uppercase**, `_` for spaces, with a comma before the part number: `PART_NAME,AWB-#####.ipt`
- Assemblies start with `ASSY_`
