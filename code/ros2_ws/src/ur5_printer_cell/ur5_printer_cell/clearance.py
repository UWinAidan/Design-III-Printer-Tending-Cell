"""Sampled UR5 envelope and swept payload checks for the scripted demo."""
import xml.etree.ElementTree as ET

import numpy as np

from .claw import TOOL_BOXES
from . import tool_cad
from .scene import PLATE_SIZE
from .ur5_visuals import origin_transform

CONTACT_TOLERANCE_M = 0.00002


def swept_boxes(left, right, half_size):
    """Overlap of translating, axis-aligned boxes anywhere between two frames."""
    relative = left-right
    start, delta = relative[:-1], np.diff(relative, axis=0)
    stationary = np.abs(delta) < 1e-10
    divisor = np.where(stationary, 1., delta)
    half_size = half_size-CONTACT_TOLERANCE_M
    entry, exit = (-half_size-start)/divisor, (half_size-start)/divisor
    outside = (stationary & (np.abs(start) >= half_size)).any(axis=1)
    low = np.where(stationary, -np.inf, np.minimum(entry, exit)).max(axis=1)
    high = np.where(stationary, np.inf, np.maximum(entry, exit)).min(axis=1)
    # Hidden payloads appear/disappear, rather than traversing their storage
    # positions below the floor. Their visible endpoints are checked separately.
    visible = (left[:, 2] > -1) & (right[:, 2] > -1)
    swept = visible[:-1] & visible[1:] & ~outside & (np.maximum(low, 0.) < np.minimum(high, 1.))
    endpoint = visible & (np.abs(relative) < half_size).all(axis=1)
    return endpoint | np.r_[swept, False]


def oriented_boxes(left, left_half, right, right_half):
    """Batched separating-axis test for two oriented boxes."""
    b = right[:, :3, :3]
    r = np.swapaxes(b, 1, 2) @ left[:, :3, :3]
    dr = np.einsum('nji,nj->ni', b, right[:, :3, 3]-left[:, :3, 3])
    abs_r = np.abs(r)
    live = (np.abs(dr) < right_half + abs_r@left_half).all(axis=1)
    live &= (np.abs(np.einsum('nj,nji->ni', dr, r))
             < left_half + np.einsum('j,nji->ni', right_half, abs_r)).all(axis=1)
    picked = np.flatnonzero(live)
    if not picked.size:
        return live
    delta, rotation = dr[picked], r[picked]
    for i in range(3):
        for j in range(3):
            axis = np.cross(np.eye(3)[i], rotation[:, :, j])
            lhs = np.abs(np.einsum('ni,ni->n', delta, axis))
            rhs = np.abs(axis)@right_half + np.abs(np.einsum('ni,nij->nj', axis, rotation))@left_half
            live[picked] &= (lhs < rhs) | (np.linalg.norm(axis, axis=1) < 1e-9)
    return live


def scene_boxes(world_path, frames):
    """Read fixture boxes from the same SDF that Gazebo will display."""
    fixed, moving = {}, {}
    for model in ET.parse(world_path).findall('world/model'):
        name = model.attrib['name']
        if name.startswith(('ur5_', 'demo_')):
            continue
        geometry = model.find('link/visual/geometry')
        if geometry is None:
            continue
        pose = np.fromstring(model.findtext('pose'), sep=' ')
        box_size = geometry.findtext('box/size')
        if name in ('plate_A', 'plate_B'):
            half = np.array(tool_cad.PLATE_SIZE if 'end_effector_awb_10052' in frames[0]['models']
                            else PLATE_SIZE)/2
        elif box_size:
            half = np.fromstring(box_size, sep=' ')/2
        elif geometry.find('cylinder') is not None:
            radius = float(geometry.findtext('cylinder/radius'))
            half = np.array([radius, radius, float(geometry.findtext('cylinder/length'))/2])
        else:
            continue
        if len(pose) == 6:
            origin = ET.Element('origin', rpy=' '.join(map(str, pose[3:])))
            half = np.abs(origin_transform(origin)[:3, :3])@half
        if name == 'printer_toolhead':
            # The print-head envelope contains the demo's complete X/Y stroke.
            fixed[name] = (np.array([pose[0]-.05, 0., pose[2]]), half+(.075, .075, 0.))
        elif name.startswith('flex_roller_'):
            fixed[name] = (pose[:3], np.array([0.012, 0.115, 0.012]))
        elif any(name in frame['models'] for frame in frames):
            previous = pose[:3]
            trace = []
            for frame in frames:
                if name in frame['models']:
                    previous = frame['models'][name][:3]
                trace.append(previous)
            moving[name] = (np.asarray(trace), half)
        else:
            fixed[name] = (pose[:3], half)
    return fixed, moving


def mesh_faces_intersect(left, right):
    """Narrow phase for non-adjacent link surfaces that overlap in broad phase."""
    lmin, lmax = left.min(axis=1), left.max(axis=1)
    rmin, rmax = right.min(axis=1), right.max(axis=1)
    lx = (lmax >= rmin.min(axis=0)).all(axis=1) & (lmin <= rmax.max(axis=0)).all(axis=1)
    rx = (rmax >= lmin.min(axis=0)).all(axis=1) & (rmin <= lmax.max(axis=0)).all(axis=1)
    if not lx.any() or not rx.any():
        return False
    row, col = np.where(((lmax[lx, None] >= rmin[rx]) & (rmax[rx] >= lmin[lx, None])).all(axis=2))
    if not row.size:
        return False
    a, b = left[lx][row], right[rx][col]
    ea, eb = np.roll(a, -1, axis=1)-a, np.roll(b, -1, axis=1)-b
    na, nb = np.cross(ea[:, 0], ea[:, 1]), np.cross(eb[:, 0], eb[:, 1])
    axes = np.concatenate((na[:, None], nb[:, None],
                           np.cross(ea[:, :, None], eb[:, None, :]).reshape(-1, 9, 3),
                           np.cross(na[:, None], ea), np.cross(nb[:, None], eb)), axis=1)
    px, py = a@axes.transpose(0, 2, 1), b@axes.transpose(0, 2, 1)
    separated = (px.max(axis=1) < py.min(axis=1)-1e-10) | (py.max(axis=1) < px.min(axis=1)-1e-10)
    return bool((~separated.any(axis=1)).any())


def validate_clearance(frames, world_path, arm_visuals, *, check_self=True):
    fixed, moving = scene_boxes(world_path, frames)
    def report(hit, first, second, stamps):
        indices = np.flatnonzero(hit)
        if indices.size:
            raise RuntimeError(f'Clearance check failed: {first} / {second} at {stamps[indices[0]]:.2f}s')

    stamps = np.array([frame['time_s'] for frame in frames])
    for index, (name, (trace, half)) in enumerate(moving.items()):
        for fixture, (centre, bounds) in fixed.items():
            report(swept_boxes(trace, np.broadcast_to(centre, trace.shape), half+bounds),
                   name, fixture, stamps)
        for other, (other_trace, other_half) in list(moving.items())[index+1:]:
            if (name in TOOL_BOXES and other in TOOL_BOXES
                    or {name, other} in ({'plate_A', 'claw_tab_A'}, {'plate_B', 'claw_tab_B'})):
                continue
            report(swept_boxes(trace, other_trace, half+other_half), name, other, stamps)

    if arm_visuals is not None:
        if set(arm_visuals.visuals) - set(arm_visuals.collision_bounds):
            raise RuntimeError('UR5 collision meshes are missing for one or more visible links')
        # Evaluate both ends and the joint-angle midpoint of each rendered step.
        joints = np.array([frame['joints'] for frame in frames])
        delta = (np.diff(joints, axis=0)+np.pi)%(2*np.pi)-np.pi
        samples = np.empty((2*len(joints)-1, 6))
        samples[::2], samples[1::2] = joints, joints[:-1]+delta/2
        poses = [arm_visuals.transforms(q) for q in samples]
        times = np.interp(np.arange(len(poses))/2, np.arange(len(frames)), stamps)
        arm = [(name, np.stack([pose[name]@origin for pose in poses]), half)
               for name in arm_visuals.visuals
               for origin, half in arm_visuals.collision_bounds[name]]
        obstacles = {}
        for name, (centre, half) in fixed.items():
            rigid = np.eye(4)
            rigid[:3, 3] = centre
            obstacles[name] = (np.broadcast_to(rigid, (len(poses), 4, 4)), half)
        for name, (trace, half) in moving.items():
            rigid = np.tile(np.eye(4), (len(poses), 1, 1))
            rigid[::2, :3, 3] = trace
            midpoints = (trace[1:]+trace[:-1])/2
            midpoints[(trace[1:, 2] < -1) | (trace[:-1, 2] < -1), 2] = -10
            rigid[1::2, :3, 3] = midpoints
            obstacles[name] = (rigid, half)
        for name, transform, half in arm:
            for obstacle, (other, other_half) in obstacles.items():
                if name == 'wrist_3_link' and obstacle == 'claw_collar':
                    continue
                report(oriented_boxes(transform, half, other, other_half), name, obstacle, times)
        if check_self:
            faces = {name: np.concatenate(parts) for name, parts in arm_visuals.collision_faces.items()}
            for i, (name, transform, half) in enumerate(arm):
                for other, other_transform, other_half in arm[i+1:]:
                    # Adjacent housings share a joint by design.
                    if (name == other or arm_visuals.joints[name][0] == other
                            or arm_visuals.joints[other][0] == name):
                        continue
                    for index in np.flatnonzero(oriented_boxes(transform, half, other_transform, other_half)):
                        left, right = poses[index][name], poses[index][other]
                        if mesh_faces_intersect(faces[name]@left[:3, :3].T+left[:3, 3],
                                                faces[other]@right[:3, :3].T+right[:3, 3]):
                            raise RuntimeError(f'Self-clearance failed: {name} / {other} at {times[index]:.2f}s')
