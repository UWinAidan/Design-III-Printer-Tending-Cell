"""One source of nominal scene geometry, metres in the UR `world` frame.

X1C outer dimensions are nominal catalogue dimensions. Opening, bed height,
mount, gripper and stations are assumptions, not measurements of Ben's cell.
"""
from dataclasses import dataclass
from pathlib import Path
import math
import shutil
import xml.etree.ElementTree as ET


@dataclass(frozen=True)
class Box:
    name: str
    xyz: tuple
    size: tuple
    color: tuple = (0.55, 0.58, 0.62, 1.0)


# UR robot is fixed at the origin by the official simulator's description.
# Printer front faces negative X. An open front is deliberately left unobstructed.
BOXES = (
    Box("table", (0, 0, -0.055), (1.9, 1.8, 0.08)),
    Box("printer_bottom", (0.58, 0, 0.005), (0.389, 0.389, 0.025)),
    Box("printer_back", (0.7695, 0, 0.226), (0.010, 0.389, 0.457)),
    Box("printer_left", (0.58, 0.1895, 0.226), (0.389, 0.010, 0.457)),
    Box("printer_right", (0.58, -0.1895, 0.226), (0.389, 0.010, 0.457)),
    Box("printer_top", (0.58, 0, 0.4495), (0.389, 0.389, 0.010)),
    Box("bed", (0.58, 0, 0.034), (0.256, 0.256, 0.012)),
    # Assume a fully open door held outside the printer's +Y edge. The old
    # 90-degree pose extended toward the UR5 and intersected its initial upper
    # arm (confirmed by MoveIt's CheckStartStateCollision). Keep the door as a
    # collision object; this nominal hinge/opening angle needs lab measurement.
    Box("door_open", (0.3855, 0.3795, 0.226), (0.008, 0.35, 0.43), (0.15, 0.3, 0.35, 0.4)),
    Box("rack_A", (-0.25, -0.24, 0.025), (0.29, 0.29, 0.06)),
    Box("rack_B", (-0.25, -0.56, 0.025), (0.29, 0.29, 0.06)),
    Box("flex_station", (0.0, 0.48, 0.025), (0.29, 0.29, 0.06), (0.3, 0.5, 0.7, 1)),
    Box("bin_wrench_parts", (-0.40, 0.12, 0.025), (0.17, 0.14, 0.06), (0.2, 0.7, 0.3, 1)),
    Box("bin_gearbox_parts", (-0.62, 0.12, 0.025), (0.17, 0.14, 0.06), (0.7, 0.4, 0.2, 1)),
    Box("bin_light_cases", (-0.40, 0.32, 0.025), (0.17, 0.14, 0.06), (0.7, 0.7, 0.2, 1)),
    Box("bin_paddle_parts", (-0.62, 0.32, 0.025), (0.17, 0.14, 0.06), (0.5, 0.2, 0.7, 1)),
)
# Conservative box includes the downloaded mesh's tab (258 x 276 mm).
PLATE_SIZE = (0.258, 0.276, 0.003)
PLATE_CENTRES = {"A": (-0.25, -0.24, 0.057), "B": (-0.25, -0.56, 0.057),
                 "printer": (0.58, 0, 0.042), "station": (0, 0.48, 0.057)}
# Front tab grip: the horizontal plate extends 128 mm in world +X from tool0.
TOOL_TO_PLATE = (0.128, 0, -0.08)
HOME = (0.05, -0.30, 0.50)
FRONT = (0.20, 0, 0.122)
PRINTER_GRIP = (0.452, 0, 0.122)
BIN_CENTRES = {b.name[4:]: b.xyz for b in BOXES if b.name.startswith("bin_")}


def grip_at(centre):
    return tuple(centre[i] - TOOL_TO_PLATE[i] for i in range(3))


def raised(point, z=0.40):
    return (point[0], point[1], max(z, point[2] + 0.10))


def part_offset(index):
    # Synthetic loose-part locations after ejection; not camera measurements.
    return (-0.06 + 0.12 * (index % 2), -0.06 + 0.12 * (index // 2), 0.018)


def _text(parent, tag, value):
    node = ET.SubElement(parent, tag)
    node.text = value
    return node


def add_box(world, name, xyz, size, color, collision=True):
    model = ET.SubElement(world, "model", name=name)
    _text(model, "static", "true")
    _text(model, "pose", " ".join(map(str, (*xyz, 0, 0, 0))))
    link = ET.SubElement(model, "link", name="body")
    for tag in ("visual", "collision") if collision else ("visual",):
        element = ET.SubElement(link, tag, name=tag)
        geometry = ET.SubElement(element, "geometry")
        _text(ET.SubElement(geometry, "box"), "size", " ".join(map(str, size)))
        if tag == "visual":
            material = ET.SubElement(element, "material")
            _text(material, "ambient", " ".join(map(str, color)))
            _text(material, "diffuse", " ".join(map(str, color)))
    return model


def stage_asset(world_path, source):
    """Keep runtime resources beside the world; use plain filesystem paths.

    Gazebo's URI resolver may not decode Path.as_uri() percent escapes. Source
    checkout paths often contain spaces/commas under OneDrive. The launcher
    generates its world under ~/.ros and copies these small assets with it.
    """
    source = Path(source).resolve()
    destination = Path(world_path).resolve().parent / "assets" / source.name
    destination.parent.mkdir(parents=True, exist_ok=True)
    if source != destination:
        shutil.copyfile(source, destination)
    return destination.as_posix()


def write_world(path):
    root = ET.Element("sdf", version="1.9")
    world = ET.SubElement(root, "world", name="printer_cell")
    _text(world, "gravity", "0 0 -9.81")
    physics = ET.SubElement(world, "physics", name="physics", type="ignored")
    _text(physics, "max_step_size", "0.001")
    _text(physics, "real_time_factor", "1")
    for filename, name in (("gz-sim-physics-system", "Physics"),
                           ("gz-sim-user-commands-system", "UserCommands"),
                           ("gz-sim-scene-broadcaster-system", "SceneBroadcaster")):
        ET.SubElement(world, "plugin", filename=filename, name=f"gz::sim::systems::{name}")
    light = ET.SubElement(world, "light", name="sun", type="directional")
    _text(light, "pose", "0 0 4 0 0 0")
    _text(light, "diffuse", "0.9 0.9 0.9 1")
    _text(light, "direction", "-0.3 -0.4 -1")
    # Camera starts with the whole cell in view.
    gui = ET.SubElement(world, "gui", fullscreen="false")
    viewport = ET.SubElement(gui, "plugin", filename="MinimalScene", name="3D View")
    _text(viewport, "engine", "ogre2")
    _text(viewport, "scene", "scene")
    _text(viewport, "ambient_light", "0.5 0.5 0.5")
    _text(viewport, "background_color", "0.12 0.15 0.18")
    _text(viewport, "camera_pose", "2 -2 1.8 0 0.50 2.35")
    for filename, name in (("GzSceneManager", "Scene Manager"),
                           ("InteractiveViewControl", "Camera control"),
                           ("WorldControl", "World control"),
                           ("EntityTree", "Entity tree")):
        ET.SubElement(gui, "plugin", filename=filename, name=name)
    for box in BOXES:
        add_box(world, box.name, box.xyz, box.size, box.color)
    for plate in ("A", "B"):
        # Kinematic display models: payload collision lives in MoveIt, not here.
        model = add_box(world, f"plate_{plate}", PLATE_CENTRES[plate], PLATE_SIZE,
                        (0.85, 0.65 if plate == "A" else 0.9, 0.2, 1), False)
        mesh_path = Path(__file__).parent / "assets/bbl-3dp-X1.stl"
        if mesh_path.is_file():
            visual = model.find("link/visual")
            geometry = visual.find("geometry")
            geometry.clear()
            mesh = ET.SubElement(geometry, "mesh")
            _text(mesh, "uri", stage_asset(path, mesh_path))
            _text(mesh, "scale", "0.001 0.001 0.001")
            _text(visual, "pose", "-0.129 -0.128 0.0002 0 0 0")
        for index in range(4):
            add_box(world, f"part_{plate}_{index}", (0, 0, -5-index), (0.035, 0.035, 0.03),
                    (0.2 + index * 0.15, 0.7, 0.35, 1), False)
    add_box(world, "gripper_proxy", (0, 0, -5), (0.06, 0.06, 0.07), (0.2, 0.2, 0.2, 1), False)
    for index in range(12):
        add_box(world, f"sorted_{index}", (0, 0, -15-index), (0.035, 0.035, 0.03),
                (0.25, 0.75, 0.4, 1), False)
    ET.indent(root)
    Path(path).write_text(ET.tostring(root, encoding="unicode"), encoding="utf-8")
    return str(Path(path).resolve())


class FlexPID:
    """Toy damped flex-station plant. Not hardware tuning or plate stress analysis."""
    def run(self, target=0.12, duration=3.0, dt=0.005):
        if not all(math.isfinite(v) and v > 0 for v in (target, duration, dt)):
            raise ValueError("Positive finite PID inputs required")
        position = velocity = integral = 0.0
        previous = target
        rows = []
        for k in range(round(duration / dt)):
            error = target - position
            candidate = max(-0.2, min(0.2, integral + error * dt))
            effort = 30 * error + 8 * candidate + 3 * (error - previous) / dt
            command = max(-2.0, min(2.0, effort))
            if abs(effort) <= 2.0 or effort * error < 0:
                integral = candidate
            velocity += (command - 3 * velocity - 6 * position) * dt
            position += velocity * dt
            rows.append((k * dt, target, position, command))
            previous = error
        return rows
