"""Gazebo presentation layout. Standard library only; no ROS build required.

The cell is a concept visualization, not a validated motion or grasping demo.
It deliberately does not start the autonomous controller.
"""
import argparse
import math
from pathlib import Path
import xml.etree.ElementTree as ET
from .scene import add_box, write_world, part_offset, stage_asset, _text

ASSETS = Path(__file__).parent / "assets"


def add_cylinder(world, name, xyz, radius, length, color, rpy=(0,0,0)):
    model = ET.SubElement(world, "model", name=name)
    _text(model, "static", "true")
    _text(model, "pose", " ".join(map(str, (*xyz, *rpy))))
    link = ET.SubElement(model, "link", name="body")
    visual = ET.SubElement(link, "visual", name="visual")
    cylinder = ET.SubElement(ET.SubElement(visual, "geometry"), "cylinder")
    _text(cylinder, "radius", str(radius))
    _text(cylinder, "length", str(length))
    material = ET.SubElement(visual, "material")
    for tag in ("ambient", "diffuse"):
        _text(material, tag, " ".join(map(str, color)))


def label(world, name, xyz, size, image, world_path, normal="0 0 1"):
    texture = ASSETS / image
    if not texture.is_file():
        raise FileNotFoundError(f"Presentation label missing: {texture}")
    model = ET.SubElement(world, "model", name=name)
    _text(model, "static", "true")
    _text(model, "pose", " ".join(map(str, (*xyz, 0,0,0))))
    visual = ET.SubElement(ET.SubElement(model, "link", name="body"), "visual", name="label")
    plane = ET.SubElement(ET.SubElement(visual, "geometry"), "plane")
    _text(plane, "normal", normal)
    _text(plane, "size", " ".join(map(str, size)))
    material = ET.SubElement(visual, "material")
    _text(material, "ambient", "1 1 1 1")
    _text(material, "diffuse", "1 1 1 1")
    metal = ET.SubElement(ET.SubElement(material, "pbr"), "metal")
    _text(metal, "albedo_map", stage_asset(world_path, texture))
    _text(metal, "metalness", "0")
    _text(metal, "roughness", "1")


def recolor(model, color):
    for material in model.findall("link/visual/material"):
        for tag in ("ambient", "diffuse"):
            material.find(tag).text = " ".join(map(str, color))


def apply_printer_cad(world, world_path, directory, shift, height=0.0):
    """Replace printer visuals with the staged X1C meshes in metre units."""
    materials = {
        'shell': (0.68, 0.70, 0.73, 1),
        'trim': (0.13, 0.15, 0.17, 1),
        'markings': (0.87, 0.88, 0.90, 1),
        'screen': (0.04, 0.16, 0.20, 1),
        'glass_top': (0.19, 0.23, 0.27, 0.35),
        'glass_door': (0.19, 0.29, 0.33, 0.38),
        'handle': (0.18, 0.19, 0.21, 1),
        'bed': (0.14, 0.14, 0.16, 1),
        'ams': (0.25, 0.28, 0.31, 1),
    }
    for part in materials:
        if not (directory / f'x1c_{part}.stl').is_file():
            raise FileNotFoundError(f'Missing X1 Carbon CAD mesh: x1c_{part}.stl in {directory}')
    for model in list(world.findall('model')):
        name = model.attrib['name']
        if name == 'label_printer':
            # Move the label clear of the taller CAD AMS.
            model.find('pose').text = f'{0.58 + shift} 0 {0.687 + height} 0 0 0'
        elif name != 'printer_toolhead' and (
                name.startswith(('printer_', 'ams_filament_')) or name in ('bed', 'door_open')):
            link = model.find('link')
            for visual in link.findall('visual'):
                link.remove(visual)
            if not link.findall('collision'):
                world.remove(model)
    model = ET.SubElement(world, 'model', name='printer_x1c_cad')
    _text(model, 'static', 'true')
    _text(model, 'pose', f'{0.58 + shift} 0 {height} 0 0 0')
    link = ET.SubElement(model, 'link', name='body')
    for part, rgba in materials.items():
        visual = ET.SubElement(link, 'visual', name=part)
        mesh = ET.SubElement(ET.SubElement(visual, 'geometry'), 'mesh')
        _text(mesh, 'uri', stage_asset(world_path, directory / f'x1c_{part}.stl'))
        color = ' '.join(map(str, (*rgba[:3], 1)))
        material = ET.SubElement(visual, 'material')
        _text(material, 'ambient', color)
        _text(material, 'diffuse', color)
        if rgba[3] < 1:
            _text(visual, 'transparency', str(1 - rgba[3]))


def write_presentation(path, for_motion=False):
    write_world(path)
    root = ET.parse(path).getroot()
    world = root.find("world")
    models = {model.attrib["name"]: model for model in world.findall("model")}
    dark = (0.08,0.10,0.13,1)
    silver = (0.68,0.70,0.73,1)
    teal = (0.06,0.65,0.65,1)
    # Hide unused payload slots and proxy gripper entirely in layout mode.
    for name, model in list(models.items()):
        if not for_motion and (name.startswith("sorted_") or name.startswith("part_B_") or name == "gripper_proxy"):
            world.remove(model)
    recolor(models["table"], (0.19,0.23,0.28,1))
    for name in ("printer_bottom", "printer_top", "printer_back"):
        recolor(models[name], dark)
    for name in ("printer_left", "printer_right"):
        recolor(models[name], silver)
    recolor(models["bed"], (0.14,0.14,0.16,1))
    # One plate in the printer and the spare in rack B, with visible sample parts.
    if not for_motion:
        plate_centre = (0.58,0,0.042)
        models["plate_A"].find("pose").text = "0.58 0 0.042 0 0 0"
        for index in range(4):
            offset = part_offset(index)
            centre = tuple(plate_centre[k]+offset[k] for k in range(3))
            models[f"part_A_{index}"].find("pose").text = " ".join(map(str, (*centre,0,0,0)))
    # X1C-inspired visual details, deliberately separate from the collision proxy.
    for name, xyz, size, color in (
        ("printer_front_left_frame", (0.382,-0.181,0.23), (0.018,0.023,0.45), dark),
        ("printer_front_right_frame", (0.382,0.181,0.23), (0.018,0.023,0.45), dark),
        ("printer_front_header", (0.382,0,0.429), (0.018,0.36,0.042), dark),
        ("printer_display", (0.382,-0.127,0.353), (0.012,0.082,0.062), (0.02,0.22,0.27,1)),
        ("printer_status_light", (0.382,0,0.401), (0.010,0.29,0.005), (0.45,1,0.8,1)),
        ("printer_toolhead", (0.63,0.08,0.355), (0.065,0.06,0.06), dark),
        ("printer_ams_base", (0.58,0,0.482), (0.35,0.28,0.045), dark),
        ("printer_ams_lid", (0.58,0,0.55), (0.35,0.28,0.09), (0.25,0.35,0.38,0.22)),
        ("camera_mast", (0.20,0.66,0.30), (0.025,0.025,0.62), dark),
        ("camera_boom", (0.10,0.57,0.60), (0.22,0.025,0.025), dark),
        ("inspection_camera", (0,0.49,0.58), (0.07,0.065,0.045), (0.10,0.12,0.14,1)),
        ("cleaning_pad", (0.25,0.49,0.015), (0.13,0.23,0.035), (0.15,0.65,0.7,1)),
        ("rack_backstop", (-0.39,-0.40,0.065), (0.018,0.64,0.10), dark),
        ("flex_left_rail", (-0.13,0.48,0.077), (0.015,0.28,0.025), silver),
        ("flex_right_rail", (0.13,0.48,0.077), (0.015,0.28,0.025), silver),
    ):
        add_box(world, name, xyz, size, color, collision=False)
    for index, color in enumerate(((0.85,0.85,0.85,1), (0.2,0.6,0.8,1), (0.85,0.5,0.15,1), dark)):
        add_cylinder(world, f"ams_filament_{index}", (0.455+index*0.083,0,0.54), 0.038,0.19,
                     color, (math.pi/2,0,0))
    add_cylinder(world, "camera_lens", (0,0.49,0.553),0.018,0.01,(0.02,0.04,0.08,1))
    for y in (-0.14,0.14):
        add_cylinder(world, f"printer_guide_{y}", (0.58,y,0.36),0.004,0.30,silver,(0,math.pi/2,0))
    for x in (-0.10,0.10):
        add_cylinder(world, f"flex_roller_{x}",(x,0.48,0.08),0.012,0.23,dark,(math.pi/2,0,0))
    # Replace colored solid bins with recognizable open trays.
    for name, model in list(models.items()):
        if not name.startswith("bin_"):
            continue
        x,y,z,_,_,_ = map(float, model.find("pose").text.split())
        color = tuple(map(float,model.find("link/visual/material/diffuse").text.split()))
        world.remove(model)
        add_box(world,name,(x,y,0.0),(0.17,0.14,0.018),color,False)
        for suffix,xyz,size in (
            ("front",(x,y-0.067,0.035),(0.17,0.006,0.07)),
            ("back",(x,y+0.067,0.035),(0.17,0.006,0.07)),
            ("left",(x-0.082,y,0.035),(0.006,0.14,0.07)),
            ("right",(x+0.082,y,0.035),(0.006,0.14,0.07)),
        ):
            add_box(world,f"{name}_{suffix}",xyz,size,color,False)
    # Station labels and title remain visible when recording a walkthrough.
    for name, xyz, size, image, normal in (
        ("title_board", (0,0.80,0.70),(1.55,0.26),"title.png","0 -1 0"),
        ("label_printer",(0.58,0,0.456),(0.28,0.075),"printer.png","0 0 1"),
        ("label_rack",(-0.25,-0.75,-0.013),(0.39,0.09),"rack.png","0 0 1"),
        ("label_flex",(0,0.72,-0.013),(0.36,0.09),"flex.png","0 0 1"),
        ("label_clean",(0.28,0.70,-0.013),(0.22,0.07),"clean.png","0 0 1"),
        ("label_bins",(-0.53,0.51,-0.013),(0.40,0.09),"bins.png","0 0 1"),
        ("label_ur5",(0.12,-0.18,-0.013),(0.22,0.08),"ur5.png","0 0 1"),
    ):
        # A/B occupancy changes during a moving run, so use a neutral rack label.
        if for_motion and name == "label_rack":
            image = "rack_motion.png"
        if for_motion and name == "label_printer":
            image = "printer_motion.png"
        label(world,name,xyz,size,image,path,normal)
    # Look from the open-front side: printer front is negative X.
    world.find("gui/plugin/camera_pose").text = "-1.9 -2.1 1.8 0 0.48 0.82"
    ET.indent(root)
    ET.ElementTree(root).write(path, encoding="utf-8", xml_declaration=True)
    return str(Path(path).resolve())


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("output", type=Path)
    args = parser.parse_args()
    args.output.parent.mkdir(parents=True, exist_ok=True)
    print(write_presentation(args.output))


if __name__ == "__main__":
    main()
