"""Animate the installed UR5 description with the walkthrough's joint samples."""
import math
from pathlib import Path
import subprocess
import xml.etree.ElementTree as ET

import numpy as np

from .scene import _text

JOINT_NAMES = ('shoulder_pan_joint', 'shoulder_lift_joint', 'elbow_joint',
               'wrist_1_joint', 'wrist_2_joint', 'wrist_3_joint')


def origin_transform(origin):
    xyz = origin.get('xyz', '0 0 0') if origin is not None else '0 0 0'
    rpy = origin.get('rpy', '0 0 0') if origin is not None else '0 0 0'
    roll, pitch, yaw = map(float, rpy.split())
    cr, cp, cy = map(math.cos, (roll, pitch, yaw))
    sr, sp, sy = map(math.sin, (roll, pitch, yaw))
    transform = np.eye(4)
    transform[:3, :3] = [[cy*cp, cy*sp*sr-sy*cr, cy*sp*cr+sy*sr],
                        [sy*cp, sy*sp*sr+cy*cr, sy*sp*cr-cy*sr],
                        [-sp, cp*sr, cp*cr]]
    transform[:3, 3] = list(map(float, xyz.split()))
    return transform


def pose_values(transform):
    """Return position and a unit quaternion in Gazebo's XYZW order."""
    r = transform[:3, :3]
    q = np.empty(4)
    trace = np.trace(r)
    if trace > 0:
        scale = 2*math.sqrt(1 + trace)
        q[:] = ((r[2, 1]-r[1, 2])/scale, (r[0, 2]-r[2, 0])/scale,
                (r[1, 0]-r[0, 1])/scale, scale/4)
    else:
        i = int(np.argmax(r.diagonal()))
        j, k = (i+1) % 3, (i+2) % 3
        scale = 2*math.sqrt(1 + r[i, i] - r[j, j] - r[k, k])
        q[i], q[j], q[k], q[3] = (scale/4, (r[i, j]+r[j, i])/scale,
                                 (r[i, k]+r[k, i])/scale, (r[k, j]-r[j, k])/scale)
    return (*transform[:3, 3], *(q/np.linalg.norm(q)))


class UR5Visuals:
    @classmethod
    def from_installed_package(cls, share):
        share = Path(share).resolve()
        # Older UR descriptions reference name on the root element before the
        # default argument is visible to xacro. Pass both identifiers explicitly.
        result = subprocess.run(['xacro', str(share/'urdf/ur.urdf.xacro'),
                                 'name:=ur5', 'ur_type:=ur5'],
                                capture_output=True, text=True, timeout=30)
        if result.returncode:
            raise RuntimeError(f'Could not expand the installed UR5 description: {result.stderr.strip()}')
        return cls(ET.fromstring(result.stdout), share)

    def __init__(self, robot, share):
        def mesh_path(mesh):
            filename = mesh.attrib['filename']
            if filename.startswith('package://ur_description/'):
                path = share/filename.removeprefix('package://ur_description/')
            else:
                path = Path(filename.removeprefix('file://'))
            if not path.is_absolute() or not path.is_file():
                raise FileNotFoundError(f'UR5 mesh not found: {path}')
            return path

        self.visuals = {}
        self.collision_bounds = {}
        self.collision_faces = {}
        for link in robot.findall('link'):
            name = link.attrib['name']
            for visual in link.findall('visual'):
                mesh = visual.find('geometry/mesh')
                if mesh is None:
                    continue
                self.visuals.setdefault(name, []).append(
                    (mesh_path(mesh), mesh.get('scale', '1 1 1'), origin_transform(visual.find('origin'))))
            for collision in link.findall('collision'):
                mesh = collision.find('geometry/mesh')
                if mesh is None:
                    continue
                stl = mesh_path(mesh).read_bytes()
                count = int.from_bytes(stl[80:84], 'little')
                if count == 0 or len(stl) != 84+50*count:
                    raise ValueError(f'UR5 collision mesh is not a binary STL: {mesh_path(mesh)}')
                triangles = np.ndarray((count, 3, 3), dtype='<f4', buffer=stl, offset=96,
                                       strides=(50, 12, 4))
                vertices = triangles.reshape(-1, 3) * np.fromstring(mesh.get('scale', '1 1 1'), sep=' ')
                low, high = vertices.min(axis=0), vertices.max(axis=0)
                origin = origin_transform(collision.find('origin'))
                faces = vertices.reshape(-1, 3, 3)@origin[:3, :3].T+origin[:3, 3]
                self.collision_faces.setdefault(name, []).append(faces)
                origin[:3, 3] += origin[:3, :3] @ ((low+high)/2)
                self.collision_bounds.setdefault(name, []).append((origin, (high-low)/2))

        self.joints = {}
        for joint in robot.findall('joint'):
            name = joint.attrib['name']
            index = None if joint.attrib['type'] == 'fixed' else JOINT_NAMES.index(name)
            if index is not None and joint.find('axis').get('xyz', '').split() != ['0', '0', '1']:
                raise ValueError(f'Unexpected UR5 joint axis: {name}')
            self.joints[joint.find('child').attrib['link']] = (
                joint.find('parent').attrib['link'], origin_transform(joint.find('origin')), index)
        if len(self.visuals) < 7:
            raise ValueError('The installed UR5 description must supply the base and all six link meshes')

        # The manufacturer's Base frame matches the nominal DH model. The
        # URDF root (world/base_link) uses the ROS forward-facing convention.
        self.root_pose = np.eye(4)
        self.root_pose = np.linalg.inv(self.transforms(np.zeros(6))['base'])

    def transforms(self, angles):
        poses = {}

        def resolve(link):
            if link not in poses:
                if link not in self.joints:
                    poses[link] = self.root_pose
                else:
                    parent, origin, index = self.joints[link]
                    pose = resolve(parent) @ origin
                    if index is not None:
                        c, s = math.cos(angles[index]), math.sin(angles[index])
                        pose[:, :2] = pose[:, :2] @ [[c, -s], [s, c]]
                    poses[link] = pose
            return poses[link]

        for link in (*self.visuals, 'base', 'tool0'):
            resolve(link)
        return poses

    def frame(self, angles, tool_position):
        transforms = self.transforms(angles)
        if np.linalg.norm(transforms['tool0'][:3, 3]-tool_position) > 0.001:
            raise RuntimeError('The UR5 wrist is misaligned with the walkthrough tool path')
        return {f'ur5_{link}': pose_values(transforms[link]) for link in self.visuals}

    def add_to_world(self, world):
        for name, visuals in self.visuals.items():
            model = ET.SubElement(world, 'model', name=f'ur5_{name}')
            _text(model, 'static', 'true')
            _text(model, 'pose', '0 0 0 0 0 0')
            link = ET.SubElement(model, 'link', name='body')
            for index, (path, scale, origin) in enumerate(visuals):
                visual = ET.SubElement(link, 'visual', name=f'mesh_{index}')
                pose = _text(visual, 'pose', ' '.join(map(str, pose_values(origin))))
                pose.set('rotation_format', 'quat_xyzw')
                mesh = ET.SubElement(ET.SubElement(visual, 'geometry'), 'mesh')
                _text(mesh, 'uri', path.as_posix())
                _text(mesh, 'scale', scale)
