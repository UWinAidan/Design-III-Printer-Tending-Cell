"""Full timeline/geometry checks. These do not launch Gazebo or prove contacts."""
from pathlib import Path
import sys
import tempfile
import unittest
from unittest.mock import patch
from types import SimpleNamespace
import xml.etree.ElementTree as ET

import numpy as np

REPO = Path(__file__).resolve().parents[5]
sys.path[:0] = [str(REPO/'code/cell_control'), str(Path(__file__).resolve().parents[1])]
from cell_control.models import load_jobs
from ur5_printer_cell.kinematics import fk
from ur5_printer_cell.walkthrough import (check_printer_plate_clearance, compile_cycle,
                                        write_walkthrough_world, chain, send_frame)


class WalkthroughTests(unittest.TestCase):
    @classmethod
    def setUpClass(cls):
        cls.jobs = load_jobs(REPO/'code/cell_control/examples/jobs.json')
        cls.motion, cls.summary = compile_cycle(cls.jobs, dt=0.2)

    def test_full_cycle_finishes_and_reuses_plate_a(self):
        self.assertEqual(self.summary['state'], 'done')
        self.assertEqual(self.summary['completed_jobs'], 3)
        self.assertEqual(self.summary['sorted_parts'], 12)
        self.assertIsNone(self.summary['fault'])
        starts = [e for e in self.motion.events if e['event'] == 'job_started']
        self.assertEqual([e['plate'] for e in starts], ['A', 'B', 'A'])
        self.assertEqual(len([e for e in self.motion.events if e['event']=='part_sorted']), 12)

    def test_all_tool_poses_meet_full_pose_ik_tolerance(self):
        self.assertLess(self.summary['max_tool_position_error_m'], 1e-5)
        self.assertLess(self.summary['max_tool_orientation_error_rad'], 1e-4)
        for frame in self.motion.frames:
            self.assertTrue(np.isfinite(frame['joints']).all())
            self.assertTrue(all(np.isfinite(p).all() for p in frame['models'].values()))
        self.assertFalse(self.summary['collision_validation'])

    def test_world_has_every_animated_model_and_staged_assets(self):
        with tempfile.TemporaryDirectory() as d:
            path = Path(d)/'world.sdf'
            write_walkthrough_world(path, self.motion.frames[0])
            check_printer_plate_clearance(self.motion.frames, path)
            root = ET.parse(path).getroot()
            world = root.find('world')
            self.assertEqual(world.attrib['name'], 'printer_walkthrough')
            names = [m.attrib['name'] for m in world.findall('model')]
            self.assertEqual(len(names), len(set(names)))
            animated = set().union(*(f['models'] for f in self.motion.frames))
            self.assertTrue(animated.issubset(names), animated-set(names))
            for item in (*root.findall('.//uri'), *root.findall('.//albedo_map')):
                self.assertTrue(Path(item.text).is_file(), item.text)
            tool = world.find("model[@name='end_effector_awb_10052']")
            self.assertEqual({Path(uri.text).name for uri in tool.findall('.//mesh/uri')},
                             {'awb_10052_body.stl', 'awb_10052_hardware.stl'})
            self.assertIsNone(world.find("model[@name='claw_left_pad']"))
            for plate in 'AB':
                uri = world.findtext(f"model[@name='plate_{plate}']/link/visual/geometry/mesh/uri")
                self.assertEqual(Path(uri).name, 'awb_10050_plate.stl')
            for f in self.motion.frames[::37]:
                np.testing.assert_allclose(f['models']['end_effector_awb_10052'][:3],
                                           fk(f['joints'])[:3, 3], atol=1e-8)

    def test_clearance_checks_between_samples(self):
        # Both endpoints are clear. The interpolated plate crosses the right wall.
        with tempfile.TemporaryDirectory() as d:
            world = write_walkthrough_world(Path(d)/'world.sdf', self.motion.frames[0])
            wall = ET.parse(world).findtext("world/model[@name='printer_right']/pose")
            x, _, z = map(float, wall.split()[:3])
            frames = [
                {'time_s': i, 'models': {**self.motion.frames[0]['models'],
                                         'plate_A': (x, y, z, 0., 0., 0., 1.)}}
                for i, y in enumerate((-0.38, 0.0))
            ]
            with self.assertRaisesRegex(RuntimeError, 'Plate A overlaps printer_right'):
                check_printer_plate_clearance(frames, world)

    def test_dh_geometry_matches_tool_fk(self):
        for frame in self.motion.frames[::37]:
            np.testing.assert_allclose(chain(frame['joints'])[-1], fk(frame['joints']), atol=1e-12)

    def test_visual_joint_centres_do_not_jump_between_frames(self):
        for before, after in zip(self.motion.frames, self.motion.frames[1:]):
            for i in range(6):
                a = np.array(before['models'][f'demo_joint_{i}'][:3])
                b = np.array(after['models'][f'demo_joint_{i}'][:3])
                self.assertLess(np.linalg.norm(b-a), .08)

    def test_rejected_gazebo_batch_is_a_failure(self):
        with patch('ur5_printer_cell.walkthrough.subprocess.run',
                   return_value=SimpleNamespace(returncode=0, stdout='data: false', stderr='')):
            with self.assertRaisesRegex(RuntimeError, 'rejected'):
                send_frame(self.motion.frames[0])

    def test_missing_part_stops_before_completion(self):
        _, summary = compile_cycle(self.jobs, dt=.3, scenario='missing')
        self.assertEqual(summary['state'], 'fault')
        self.assertIn('expected', summary['fault'])
        self.assertLess(summary['completed_jobs'], 3)


if __name__ == '__main__':
    unittest.main()
