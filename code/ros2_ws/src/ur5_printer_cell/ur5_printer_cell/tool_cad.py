"""AWB-10052 in the UR flange frame, with its separate AWB-10050 payload."""
from pathlib import Path
import xml.etree.ElementTree as ET

from .scene import _text, stage_asset

# World offsets with the scripted flange pointing down. The plate centre is
# taken from the assembled STEP. Part and scraper contacts are visual estimates.
HELD_PLATE = (0.21595622, 0.00140798, -0.011625)
PART_CONTACT = (-0.089, 0.158, -0.052)
SCRAPER_CONTACT = (-0.064, -0.091, -0.0113)
PLATE_SIZE = (0.275913, 0.258, 0.00075)
# Raise the work surfaces on the demo table for the low-profile plate clamp.
STATION_RISER = 0.10
# Keep the wrist staging position outside the UR shoulder's inner workspace
# with the longer wedge carrying a plate through the printer opening.
PRINTER_SETBACK = 0.10


def add_to_world(world, path):
    directory = Path(__file__).resolve().parents[2] / 'cell_description' / 'meshes'
    if not directory.is_dir():
        from ament_index_python.packages import get_package_share_directory
        directory = Path(get_package_share_directory('cell_description')) / 'meshes'

    world.remove(world.find("model[@name='gripper_proxy']"))
    model = ET.SubElement(world, 'model', name='end_effector_awb_10052')
    _text(model, 'static', 'true')
    _text(model, 'pose', '0 0 0 0 0 0')
    link = ET.SubElement(model, 'link', name='flange')
    for part, color in [('body', '0.17 0.18 0.20 1'), ('hardware', '0.52 0.54 0.56 1')]:
        visual = ET.SubElement(link, 'visual', name=part)
        mesh = ET.SubElement(ET.SubElement(visual, 'geometry'), 'mesh')
        _text(mesh, 'uri', stage_asset(path, directory / f'awb_10052_{part}.stl'))
        material = ET.SubElement(visual, 'material')
        _text(material, 'ambient', color)
        _text(material, 'diffuse', color)

    plate_uri = stage_asset(path, directory / 'awb_10050_plate.stl')
    for plate in 'AB':
        visual = world.find(f"model[@name='plate_{plate}']/link/visual")
        geometry = visual.find('geometry')
        geometry.clear()
        _text(ET.SubElement(geometry, 'mesh'), 'uri', plate_uri)
        if visual.find('pose') is not None:
            visual.remove(visual.find('pose'))
