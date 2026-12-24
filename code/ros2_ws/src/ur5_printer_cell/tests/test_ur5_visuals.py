"""Offline check of UR5 visual link placement and plate-path compatibility."""
import math
from pathlib import Path
import struct
import sys
import tempfile
import unittest
from unittest.mock import patch
import xml.etree.ElementTree as ET

import numpy as np

REPO = Path(__file__).resolve().parents[5]
sys.path[:0] = [str(REPO/'code/cell_control'), str(Path(__file__).resolve().parents[1])]
from cell_control.models import load_jobs
from ur5_printer_cell.ur5_visuals import JOINT_NAMES, UR5Visuals
from ur5_printer_cell.walkthrough import compile_cycle, write_walkthrough_world, check_printer_plate_clearance
from ur5_printer_cell.clearance import mesh_faces_intersect, swept_boxes, validate_clearance


def nominal_ur5_fixture(share):
    # Joint origins from the UR5 default_kinematics.yaml and ur_macro.xacro in
    # the Universal Robots ROS 2 description. Use placeholder mesh files here.
    robot = ET.Element('robot', name='ur5')
    pi = math.pi
    base = 'base_link_inertia'
    links = (base, 'shoulder_link', 'upper_arm_link', 'forearm_link',
             'wrist_1_link', 'wrist_2_link', 'wrist_3_link')

    def joint(name, parent, child, xyz, rpy, kind='fixed'):
        element = ET.SubElement(robot, 'joint', name=name, type=kind)
        ET.SubElement(element, 'parent', link=parent)
        ET.SubElement(element, 'child', link=child)
        ET.SubElement(element, 'origin', xyz=' '.join(map(str, xyz)), rpy=' '.join(map(str, rpy)))
        if kind == 'revolute':
            ET.SubElement(element, 'axis', xyz='0 0 1')

    # Bounds from the upstream UR5 collision STLs. Store the extremes in
    # miniature fixtures so CI can exercise the same bounds without ROS.
    mesh_limits = (
        ([-0.0735794,-0.1100001,-0.0000024], [0.0736333,0.0735514,0.0240003]),
        ([-0.059404,-0.0597464,-0.0652002], [0.0595002,0.0705013,0.0684597]),
        ([-0.0598924,-0.0652,-0.0597461], [0.0594799,0.0685973,0.4848988]),
        ([-0.0579122,-0.0571761,-0.0579855], [0.058534,0.0545107,0.4312794]),
        ([-0.0386001,0.0474994,-0.0571761], [0.0388898,0.1325003,0.0474999]),
        ([-0.0388897,-0.0571881,0.0491498], [0.0386943,0.0475,0.1333826]),
        ([-0.0375157,0.0473247,-0.0375157], [0.0375157,0.0818251,0.043]),
    )
    mesh_origins = (
        ((0, 0, 0), (0, 0, pi)),
        ((0, 0, 0), (0, 0, pi)),
        ((0, 0, .13585), (pi/2, 0, -pi/2)),
        ((0, 0, .0165), (pi/2, 0, -pi/2)),
        ((0, 0, -.093), (pi/2, 0, 0)),
        ((0, 0, -.095), (0, 0, 0)),
        ((0, 0, -.0818), (pi/2, 0, 0)),
    )
    for name, (low, high), (xyz, rpy) in zip(links, mesh_limits, mesh_origins):
        mesh = share/f'{name}.dae'
        mesh.touch()
        link = ET.SubElement(robot, 'link', name=name)
        visual = ET.SubElement(link, 'visual')
        ET.SubElement(ET.SubElement(visual, 'geometry'), 'mesh',
                      filename=f'package://ur_description/{mesh.name}')
        stl = share/f'{name}.stl'
        stl.write_bytes(bytes(80) + struct.pack('<I12fH', 1, 0, 0, 1, *low, *high, *low, 0))
        collision = ET.SubElement(link, 'collision')
        ET.SubElement(collision, 'origin', xyz=' '.join(map(str, xyz)), rpy=' '.join(map(str, rpy)))
        ET.SubElement(ET.SubElement(collision, 'geometry'), 'mesh',
                      filename=f'package://ur_description/{stl.name}')
    joint('base_inertia', 'base_link', base, (0, 0, 0), (0, 0, pi))
    joint('ur_controller_base', 'base_link', 'base', (0, 0, 0), (0, 0, pi))
    origins = (
        ((0, 0, .089159), (0, 0, 0)),
        ((0, 0, 0), (pi/2, 0, 0)),
        ((-.425, 0, 0), (0, 0, 0)),
        ((-.39225, 0, .10915), (0, 0, 0)),
        ((0, -.09465, 0), (pi/2, 0, 0)),
        ((0, .0823, 0), (pi/2, pi, pi)),
    )
    for name, parent, child, (xyz, rpy) in zip(JOINT_NAMES, links, links[1:], origins):
        joint(name, parent, child, xyz, rpy, 'revolute')
    joint('flange_joint', links[-1], 'flange', (0, 0, 0), (0, -pi/2, -pi/2))
    joint('tool_joint', 'flange', 'tool0', (0, 0, 0), (pi/2, 0, pi/2))
    return robot


class UR5VisualsTest(unittest.TestCase):
    def test_clearance_detects_between_frame_crossing_and_mesh_contact(self):
        fixed = np.array([[0., 0., 0.], [0., 0., 0.]])
        crossing = np.array([[-1., 0., 0.], [1., 0., 0.]])
        beyond = crossing + (0., 0.3, 0.)
        self.assertTrue(swept_boxes(crossing, fixed, np.full(3, 0.2)).any())
        self.assertFalse(swept_boxes(beyond, fixed, np.full(3, 0.2)).any())
        surface = np.array([[[0., 0., 0.], [1., 0., 0.], [0., 1., 0.]]])
        through = np.array([[[0.2, 0.2, -0.5], [0.2, 0.2, 0.5], [0.3, 0.2, 0.]]])
        self.assertTrue(mesh_faces_intersect(surface, through))
        self.assertFalse(mesh_faces_intersect(surface, through + (1., 0., 0.)))

    def test_xacro_receives_the_name_required_by_the_installed_description(self):
        with tempfile.TemporaryDirectory() as temp:
            share = Path(temp)
            urdf = ET.tostring(nominal_ur5_fixture(share), encoding='unicode')
            with patch('ur5_printer_cell.ur5_visuals.subprocess.run') as run:
                run.return_value.returncode = 0
                run.return_value.stdout = urdf
                arm = UR5Visuals.from_installed_package(share)
            command = run.call_args.args[0]
            self.assertIn('name:=ur5', command)
            self.assertIn('ur_type:=ur5', command)
            self.assertEqual(len(arm.visuals), 7)

    def test_mesh_links_follow_the_complete_walkthrough(self):
        with tempfile.TemporaryDirectory() as temp:
            path = Path(temp)
            arm = UR5Visuals(nominal_ur5_fixture(path), path)
            jobs = load_jobs(REPO/'code/cell_control/examples/jobs.json')
            motion, result = compile_cycle(jobs, dt=.15, arm_visuals=arm, proxy_claw=True)
            self.assertEqual((result['state'], result['completed_jobs'], result['sorted_parts']),
                             ('done', 3, 12), result['fault'])
            first, last = motion.frames[0], motion.frames[250]
            world_file = write_walkthrough_world(path/'cell.sdf', first, arm)
            check_printer_plate_clearance(motion.frames, world_file)
            # The tiny STL fixtures model the true link envelopes, but not
            # their curved surfaces. Self-clearance is checked on real STLs.
            validate_clearance(motion.frames, world_file, arm, check_self=False)
            world = ET.parse(world_file).getroot().find('world')
            mesh_models = {model.attrib['name']: model for model in world.findall('model')
                           if model.attrib['name'].startswith('ur5_')}
            self.assertEqual(len(mesh_models), 7)
            self.assertFalse(world.findall("model[@name='demo_base']"))
            self.assertIsNone(world.find("model[@name='gripper_proxy']"))
            self.assertIsNotNone(world.find("model[@name='claw_left_pad']"))
            jaw_gaps = [
                frame['models']['claw_left_pad'][1] - frame['models']['claw_right_pad'][1]
                for frame in motion.frames
            ]
            self.assertGreater(max(jaw_gaps) - min(jaw_gaps), .02)
            for name, model in mesh_models.items():
                self.assertTrue(Path(model.findtext('link/visual/geometry/mesh/uri')).is_file())
                np.testing.assert_allclose(np.fromstring(model.findtext('pose'), sep=' '),
                                           first['models'][name])
            self.assertFalse(np.allclose(first['models']['ur5_wrist_3_link'],
                                         last['models']['ur5_wrist_3_link']))


if __name__ == '__main__':
    unittest.main()
