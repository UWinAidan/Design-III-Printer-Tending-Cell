"""Complete scripted Gazebo walkthrough; no robot drivers or hardware connections.

Compiles the existing controller's full three-job cycle before opening Gazebo.
The installed UR5 visual meshes follow nominal DH geometry and full-pose IK. This is
kinematic playback, not a dynamics/contact or collision-planning validation.
"""
import argparse
import csv
import json
import math
from pathlib import Path
import subprocess
from threading import Event
import time
import xml.etree.ElementTree as ET

import numpy as np

from cell_control.controller import Controller
from cell_control.models import Settings, load_jobs
from .cycle import GazeboCellIO
from . import claw, tool_cad
from .clearance import validate_clearance
from .kinematics import A, D, ALPHA, fk, ik
from .presentation import write_presentation, add_cylinder, apply_printer_cad, label
from .scene import BIN_CENTRES, FRONT, HOME, PLATE_CENTRES, PLATE_SIZE, TOOL_TO_PLATE, add_box, part_offset
from .ur5_visuals import UR5Visuals, pose_values

PHASES = ('READY', 'BOOT', 'DISPATCH', 'START', 'WAIT_PRINT', 'INSPECT_FINISHED',
          'EJECT', 'SORT', 'VERIFY_CLEAR', 'CLEAN', 'STORE', 'DONE')
PRINTER_SHIFT = 0.105
STAGING_X = 0.113 + PRINTER_SHIFT
PRINTER_FRONT = (STAGING_X, FRONT[1], FRONT[2])
DEMO_PLATE_CENTRES = {**PLATE_CENTRES,
                      'A': (-0.42, -0.23, PLATE_CENTRES['A'][2]),
                      'printer': (PLATE_CENTRES['printer'][0]+PRINTER_SHIFT,
                                  *PLATE_CENTRES['printer'][1:])}
SIM_TICK_INTERVAL = 0.15

def chain(q):
    result = [np.eye(4)]
    for theta, a, d, alpha in zip(q, A, D, ALPHA):
        c, s, ca, sa = math.cos(theta), math.sin(theta), math.cos(alpha), math.sin(alpha)
        result.append(result[-1] @ np.array([
            [c, -s*ca, s*sa, a*c], [s, c*ca, -c*sa, a*s],
            [0, sa, ca, d], [0, 0, 0, 1]]))
    return result


def segment(start, end):
    """Cylinder Z axis points between two DH origins; quaternion is xyzw."""
    start, end = np.asarray(start), np.asarray(end)
    delta = end - start
    length = float(np.linalg.norm(delta))
    direction = delta / max(length, 1e-12)
    if direction[2] < -0.999999:
        quaternion = (1., 0., 0., 0.)
    else:
        q = np.array([-direction[1], direction[0], 0., 1 + direction[2]])
        q /= max(np.linalg.norm(q), 1e-12)
        quaternion = tuple(q)
    return tuple((start + end) / 2), quaternion, length


class WalkthroughMotion:
    """Records acknowledged process actions into a complete visual timeline."""
    def __init__(self, dt=0.15, arm_visuals=None, proxy_claw=False):
        self.dt, self.now = dt, 0.0
        self.arm_visuals = arm_visuals
        self.proxy_claw = proxy_claw
        self.next_sim_tick = 0.0
        target = np.diag([1., -1., -1., 1.])
        target[:3, 3] = HOME
        self.q = ik(target, [0, -1.5, 1.5, -1.5, -1.5, 0])
        self.xyz = np.array(HOME, dtype=float)
        self.riser = 0.0 if proxy_claw else tool_cad.STATION_RISER
        self.plate_centres = {name: (x, y, z + self.riser)
                              for name, (x, y, z) in DEMO_PLATE_CENTRES.items()}
        if not proxy_claw:
            x, y, z = self.plate_centres['printer']
            self.plate_centres['printer'] = (x + tool_cad.PRINTER_SETBACK, y, z)
        self.plates = {p: self.plate_centres[p] for p in ('A', 'B')}
        self.carried = None
        self.jaw = claw.OPEN
        self.part_indices, self.sorted = {}, []
        self.released = set()
        self.io = None
        self.frames, self.events = [], []
        self.phase = 'READY'
        self.stopped = False
        self.max_position_error = self.max_rotation_error = 0.0

    def event(self, event):
        self.events.append({**event, 'presentation_s': round(self.now, 3)})

    def capture(self):
        if self.stopped:
            raise RuntimeError('Walkthrough stopped')
        transforms = chain(self.q)
        models = {}
        for phase in PHASES:
            models[f'demo_phase_{phase}'] = (0., .80, .98 if phase == self.phase else -10.,
                                             0., 0., 0., 1.)
        tool = transforms[-1][:3, 3]
        if self.arm_visuals is not None:
            models.update(self.arm_visuals.frame(self.q, tool))
        else:
            for i in range(6):
                start, end = transforms[i][:3, 3], transforms[i+1][:3, 3]
                centre, quat, _ = segment(start, end)
                models[f'demo_link_{i}'] = (*centre, *quat)
                models[f'demo_joint_{i}'] = (*end, 0., 0., 0., 1.)
        plates = dict(self.plates)
        if self.carried and self.carried[0] == 'plate':
            plates[self.carried[1]] = tuple(tool + self.io.plate_offset)
        for plate, centre in plates.items():
            models[f'plate_{plate}'] = (*centre, 0., 0., 0., 1.)
        if self.proxy_claw:
            models.update(claw.model_poses(tool, self.jaw, plates))
        else:
            models['end_effector_awb_10052'] = pose_values(transforms[-1])
        if self.io:
            if self.io.cell.mode.value == 'printing':
                models['printer_toolhead'] = (
                    self.plate_centres['printer'][0] + 0.075*math.sin(self.now*3),
                    0.075*math.sin(self.now*5), 0.355 + self.riser, 0., 0., 0., 1.)
            for (plate, part), index in self.part_indices.items():
                xyz = (0, 0, -5-index)
                if (plate, part) not in self.released and (
                        part in self.io.cell.labels[plate] or part in self.io.cell.loose[plate]):
                    xyz = tuple(np.array(plates[plate]) + self.printed_offset(index))
                if self.carried == ('part', plate, part):
                    xyz = tuple(tool + self.io.part_offset)
                models[f'part_{plate}_{index}'] = (*xyz, 0., 0., 0., 1.)
        for index, centre in enumerate(self.sorted):
            models[f'sorted_{index}'] = (*centre, 0., 0., 0., 1.)
        self.frames.append({'time_s': round(self.now, 4), 'phase': self.phase,
                            'joints': self.q.tolist(), 'models': models})
        self.now += self.dt
        while self.io and self.next_sim_tick < self.now - 1e-9:
            self.io.tick()
            self.next_sim_tick += SIM_TICK_INTERVAL

    def line(self, end):
        self.follow_path([self.xyz.copy(), np.asarray(end, dtype=float)])

    def follow_path(self, points):
        points = np.asarray(points)
        distances = np.r_[0., np.cumsum(np.linalg.norm(np.diff(points, axis=0), axis=1))]
        if distances[-1] < 1e-9:
            return
        duration = max(0.45, distances[-1] / 0.22)
        count = max(2, math.ceil(duration / self.dt))
        for index in range(1, count + 1):
            u = index / count
            u = u*u*(3-2*u)
            target = np.diag([1., -1., -1., 1.])
            target[:3, 3] = [np.interp(u*distances[-1], distances, points[:, axis])
                             for axis in range(3)]
            self.sample(target)

    def sample(self, target, depth=0):
        # Rebase equivalent angles before solving, avoiding numerical limit
        # accumulation over repeated rotations of the purely visual rig.
        seed = (self.q + math.pi) % (2*math.pi) - math.pi
        candidate = ik(target, seed)
        before, after = chain(self.q), chain(candidate)
        jump = max(np.linalg.norm(a[:3,3]-b[:3,3]) for a,b in zip(before, after))
        if jump > .025:
            if depth >= 12:
                raise RuntimeError('IK branch discontinuity; refusing a jumping animation')
            middle = target.copy()
            middle[:3,3] = (self.xyz + target[:3,3])/2
            self.sample(middle, depth+1)
            self.sample(target, depth+1)
            return
        self.q = candidate
        actual = fk(self.q)
        error = float(np.linalg.norm(actual[:3, 3] - target[:3, 3]))
        angle = math.acos(float(np.clip((np.trace(target[:3,:3] @ actual[:3,:3].T)-1)/2, -1, 1)))
        self.max_position_error = max(self.max_position_error, error)
        self.max_rotation_error = max(self.max_rotation_error, angle)
        self.xyz = target[:3, 3].copy()
        self.capture()

    def move(self, xyz, linear=False):
        if linear:
            self.line(xyz)
            return
        # Keep the entire carried plate outside the facade during free travel.
        # The explicit linear moves own all entry/exit at bed height.
        end = np.array(xyz, dtype=float)
        if np.linalg.norm(end-self.xyz) < 1e-9:
            return
        radius = 0.36
        a, b = math.atan2(self.xyz[1], self.xyz[0]), math.atan2(end[1], end[0])
        height = max(0.42, self.xyz[2], end[2])
        delta = (b-a+math.pi) % (2*math.pi) - math.pi
        points = [self.xyz.copy(), np.array([*self.xyz[:2], height])]
        for angle in np.linspace(a, a+delta, max(2, math.ceil(abs(delta)/0.15))+1):
            x = radius*math.cos(angle)
            points.append(np.array([min(x, self.io.printer_front[0]),
                                    radius*math.sin(angle), height]))
        points.extend((np.array([*end[:2], height]), end))
        points = [point for index, point in enumerate(points)
                  if index == 0 or np.linalg.norm(point-points[index-1]) > 1e-9]
        # Replace sharp corners with short quadratic blends inside the route's
        # convex hull. Use one speed ramp for the complete transit.
        rounded = [points[0]]
        for before, corner, after in zip(points, points[1:], points[2:]):
            entry = corner + 0.25*(before-corner)
            exit = corner + 0.25*(after-corner)
            rounded.extend((1-u)**2*entry + 2*u*(1-u)*corner + u*u*exit
                           for u in np.linspace(0., 1., 5))
        self.follow_path([*rounded, points[-1]])

    def attach_plate(self, plate):
        self.move_jaws(claw.CLOSED)
        self.carried = ('plate', plate)

    def detach_plate(self, plate, centre):
        self.plates[plate] = centre
        self.carried = None
        self.move_jaws(claw.OPEN)

    def new_job(self, plate, job):
        self.part_indices = {key: index for key, index in self.part_indices.items() if key[0] != plate}
        self.released = {key for key in self.released if key[0] != plate}
        for index, part in enumerate(job.parts):
            self.part_indices[(plate, part.label)] = index

    def part_position(self, plate, part):
        return tuple(np.array(self.plates[plate]) + self.printed_offset(self.part_indices[(plate, part)]))

    def printed_offset(self, index):
        x, y, z = part_offset(index)
        # Place the sample prints farther from the wrist on the CAD plate.
        return (x if self.proxy_claw else x + 0.032, y, z)

    def attach_part(self, plate, part):
        self.move_jaws(claw.CLOSED)
        self.carried = ('part', plate, part)

    def detach_part(self, plate, part, xyz):
        self.sorted.append(xyz)
        self.carried = None
        # Keep the sorted replica and hide the original until the cell commits
        # the sort, so one part never appears in two places on screen.
        self.released.add((plate, part))
        self.move_jaws(claw.OPEN)

    def move_jaws(self, target):
        samples = max(3, math.ceil(0.36/self.dt))
        for width in np.linspace(self.jaw, target, samples+1)[1:]:
            self.jaw = width
            self.capture()

    def flex(self, rows):
        # Small roller rotations illustrate a flex mechanism, without claiming
        # to simulate deformation, adhesion or PID-driven physical hardware.
        for angle in np.linspace(0, math.pi, max(2, math.ceil(2/self.dt))):
            self.capture()
            # Spin about each roller's own axis without tilting it into a plate.
            c, s = math.cos(angle/2), math.sin(angle/2)
            half = math.sqrt(0.5)
            for x in (-0.10, 0.10):
                self.frames[-1]['models'][f'flex_roller_{x}'] = (
                    x, 0.48, 0.043 + self.riser, half*c, half*s, -half*s, half*c)

    def stop(self):
        self.stopped = True


def compile_cycle(jobs, dt=0.15, scenario='normal', arm_visuals=None, proxy_claw=False):
    motion = WalkthroughMotion(dt, arm_visuals, proxy_claw)
    offsets = {} if proxy_claw else dict(plate_offset=tool_cad.HELD_PLATE,
                                         part_offset=tool_cad.PART_CONTACT,
                                         clean_offset=tool_cad.SCRAPER_CONTACT)
    grip = GazeboCellIO.flange_at(motion.plate_centres['printer'],
                                  offsets.get('plate_offset', TOOL_TO_PLATE))
    front = PRINTER_FRONT if proxy_claw else (STAGING_X, grip[1], grip[2])
    io = GazeboCellIO(motion, scenario, lambda: motion.now, printer_front=front,
                      printer_grip=grip, plate_centres=motion.plate_centres,
                      park_between_operations=False, bin_height_offset=motion.riser, **offsets)
    motion.io = io
    controller = Controller(io, jobs, lambda: motion.now, motion.event,
                            Settings(wait_timeout_s=1800))
    motion.capture()
    for _ in range(1000):
        if controller.terminal:
            break
        motion.phase = controller.state.upper()
        controller.step()
        if not controller.terminal:
            motion.capture()
    summary = {'mode': 'scripted_kinematic_gazebo_walkthrough', 'state': controller.state,
               'completed_jobs': len(controller.completed), 'total_jobs': len(jobs),
               'sorted_parts': len(io.cell.bins), 'fault': controller.fault,
               'duration_s': round(motion.now, 2), 'frames': len(motion.frames),
               'max_tool_position_error_m': motion.max_position_error,
               'max_tool_orientation_error_rad': motion.max_rotation_error,
               'robot_visuals': 'ur5_meshes' if arm_visuals is not None else 'dh_proxy',
               'tool_visuals': 'proxy_claw' if proxy_claw else 'AWB-10052',
               'collision_validation': False, 'hardware_connected': False}
    if not controller.terminal:
        raise RuntimeError('Controller did not terminate')
    if controller.state == 'done':
        motion.phase = 'DONE'
        motion.capture()
        summary['frames'] = len(motion.frames)
        summary['duration_s'] = round(motion.now, 2)
    return motion, summary


def write_walkthrough_world(path, first_frame, arm_visuals=None, *, camera_input=False):
    write_presentation(path, for_motion=True)
    root = ET.parse(path).getroot()
    world = root.find('world')
    # This process owns a separate Gazebo transport partition and world.
    world.attrib['name'] = 'printer_walkthrough'
    if camera_input:
        ET.SubElement(world.find('gui'), 'plugin', filename='CameraTracking', name='Camera tracking')
    cad_tool = 'end_effector_awb_10052' in first_frame['models']
    for model in world.findall('model'):
        name = model.attrib['name']
        pose = model.find('pose')
        values = [float(v) for v in pose.text.split()]
        if name.startswith(('printer_', 'ams_filament_')) or name in ('bed', 'door_open', 'label_printer'):
            values[0] += PRINTER_SHIFT + (tool_cad.PRINTER_SETBACK if cad_tool else 0)
        if name.startswith('flex_roller_'):
            values[2] = 0.043
        if name == 'flex_station':
            for size in model.findall('link/*/geometry/box/size'):
                size.text = '0.29 0.29 0.03'
            values[2] = 0.015
        if name in ('flex_left_rail', 'flex_right_rail'):
            values[:3] = [0., 0.48 + (0.153 if 'right' in name else -0.153), 0.055]
            values[5] = math.pi/2
        if name == 'inspection_camera' or name == 'camera_lens':
            values[1] += 0.12
            values[2] += 0.12
        if name == 'camera_boom':
            values[1] += 0.12
            values[2] += 0.12
            model.find('link/visual/geometry/box/size').text = '0.22 0.10 0.025'
        if name == 'camera_mast':
            values[2] += 0.06
            model.find('link/visual/geometry/box/size').text = '0.025 0.025 0.74'
        if name == 'rack_backstop':
            world.remove(model)
            continue
        if name == 'rack_A':
            values[:2] = DEMO_PLATE_CENTRES['A'][:2]
        if cad_tool and name != 'table':
            values[2] += tool_cad.STATION_RISER
            if (name in ('rack_A', 'rack_B', 'flex_station', 'printer_bottom', 'camera_mast')
                    or name.removeprefix('bin_') in BIN_CENTRES):
                width, depth, thickness = map(float, model.findtext('link/visual/geometry/box/size').split())
                table_top = -0.015
                top = values[2] - thickness / 2
                add_box(world, f'riser_{name}', (*values[:2], (table_top + top) / 2),
                        (width, depth, top - table_top), (0.26, 0.28, 0.30, 1))
        pose.text = ' '.join(map(str, values))
    if cad_tool:
        tool_cad.add_to_world(world, path)
    else:
        claw.add_to_world(world)
    if arm_visuals is not None:
        arm_visuals.add_to_world(world)
    else:
        transforms = chain(first_frame['joints'])
        for index in range(6):
            length = segment(transforms[index][:3,3], transforms[index+1][:3,3])[2]
            add_cylinder(world, f'demo_link_{index}', (0,0,-5), 0.035 if index < 3 else 0.025,
                         max(length, 0.025), (0.68,0.71,0.73,1))
            add_cylinder(world, f'demo_joint_{index}', (0,0,-5), 0.052 if index < 3 else 0.038,
                         0.065, (0.16,0.30,0.36,1))
        add_cylinder(world, 'demo_base', (0,0,0.025), 0.08, 0.05, (0.17,0.23,0.26,1))
    # Replace the concept title with an explicit scripted-motion disclosure.
    for old in world.findall("model[@name='title_board']"):
        world.remove(old)
    label(world, 'title_board', (0,.80,.70), (1.55,.26), 'walkthrough.png', path, '0 -1 0')
    for phase in PHASES:
        label(world, f'demo_phase_{phase}', (0,.80,-10), (1.3,.20),
              f'phase_{phase}.png', path, '0 -1 0')
    for model in world.findall('model'):
        values = first_frame['models'].get(model.attrib['name'])
        if values:
            pose = model.find('pose')
            pose.text = ' '.join(map(str, values))
            pose.set('rotation_format', 'quat_xyzw')
    ET.indent(root)
    ET.ElementTree(root).write(path, encoding='utf-8', xml_declaration=True)
    return str(Path(path).resolve())


def check_printer_plate_clearance(frames, world_path):
    """Test each plate's swept box against printer and trim boxes in the rendered SDF."""
    world = ET.parse(world_path).getroot().find('world')
    obstacles = []
    for model in world.findall('model'):
        name = model.attrib['name']
        if not (name.startswith('printer_') or name in ('door_open', 'bed')):
            continue
        size = model.findtext('link/visual/geometry/box/size')
        if size is None:
            continue
        centre = np.fromstring(model.findtext('pose'), sep=' ')[:3]
        plate_size = tool_cad.PLATE_SIZE if 'end_effector_awb_10052' in frames[0]['models'] else PLATE_SIZE
        half = (np.fromstring(size, sep=' ') + plate_size) / 2
        obstacles.append((name, centre-half, centre+half))
    for plate in 'AB':
        centres = np.asarray([frame['models'][f'plate_{plate}'][:3] for frame in frames])
        start, displacement = centres[:-1], np.diff(centres, axis=0)
        stationary = np.abs(displacement) < 1e-10
        divisor = np.where(stationary, 1, displacement)
        for name, low, high in obstacles:
            enter = (low-start)/divisor
            leave = (high-start)/divisor
            fixed_outside = (stationary & ((start < low) | (start > high))).any(axis=1)
            enter_t = np.where(stationary, -np.inf, np.minimum(enter, leave)).max(axis=1)
            leave_t = np.where(stationary, np.inf, np.maximum(enter, leave)).min(axis=1)
            hits = np.flatnonzero(~fixed_outside & (np.maximum(enter_t, 0) <= np.minimum(leave_t, 1)))
            if hits.size:
                stamp = frames[hits[0]]['time_s']
                raise RuntimeError(f'Plate {plate} overlaps {name} near {stamp:.2f}s')


def send_frame(frame):
    poses = []
    for name, values in frame['models'].items():
        x,y,z,qx,qy,qz,qw = values
        poses.append('pose {name: "%s" position {x:%s y:%s z:%s} '
                     'orientation {x:%s y:%s z:%s w:%s}}' %
                     (name, x, y, z, qx, qy, qz, qw))
    reply = subprocess.run(['gz','service','-s','/world/printer_walkthrough/set_pose_vector',
                            '--reqtype','gz.msgs.Pose_V','--reptype','gz.msgs.Boolean',
                            '--timeout','1500','--req',' '.join(poses)],
                           capture_output=True, text=True, timeout=4)
    if reply.returncode or 'true' not in reply.stdout.lower():
        raise RuntimeError(f'Gazebo pose batch rejected: {reply.stdout} {reply.stderr}')


def gazebo_sender():
    """Prefer a persistent Gazebo Harmonic node over a CLI process per frame."""
    try:
        from gz.msgs10.boolean_pb2 import Boolean
        from gz.msgs10.pose_v_pb2 import Pose_V
        from gz.transport13 import Node
    except ImportError:
        print('Using CLI playback. For smoother updates install python3-gz-transport13 in Ubuntu.',
              flush=True)
        return send_frame, False
    node = Node()

    def send(frame):
        request = Pose_V()
        for name, values in frame['models'].items():
            pose = request.pose.add()
            pose.name = name
            pose.position.x, pose.position.y, pose.position.z = map(float, values[:3])
            pose.orientation.x, pose.orientation.y, pose.orientation.z, pose.orientation.w = map(float, values[3:])
        ok, response = node.request('/world/printer_walkthrough/set_pose_vector',
                                    request, Pose_V, Boolean, 1500)
        if not ok or not response.data:
            raise RuntimeError('Gazebo pose service timed out or rejected a batch')

    return send, True


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('--jobs', type=Path, required=True)
    parser.add_argument('--output', type=Path, required=True)
    parser.add_argument('--compile-only', action='store_true')
    parser.add_argument('--proxy-claw', action='store_true', help='Replay the earlier animated box claw')
    parser.add_argument('--ur5-description', type=Path, help='Installed ur_description package share')
    parser.add_argument('--speed', type=float, default=2.0)
    parser.add_argument('--spacemouse-state', type=Path, help='Windows SpaceMouse camera input')
    parser.add_argument('--printer-cad', type=Path, help='Directory of aligned X1 Carbon visual meshes')
    args = parser.parse_args()
    if not math.isfinite(args.speed) or not 0.25 <= args.speed <= 4:
        parser.error('--speed must be between 0.25 and 4')
    args.output.mkdir(parents=True, exist_ok=True)
    arm_visuals = UR5Visuals.from_installed_package(args.ur5_description) if args.ur5_description else None
    send, persistent = gazebo_sender() if not args.compile_only else (None, False)
    dt = min(0.15, max(0.05, args.speed/30)) if persistent else 0.15
    print('Compiling the complete three-job cycle and checking every tool pose...', flush=True)
    motion, summary = compile_cycle(load_jobs(args.jobs), dt=dt, arm_visuals=arm_visuals,
                                    proxy_claw=args.proxy_claw)
    if summary['state'] == 'done':
        world = write_walkthrough_world(args.output/'cell.sdf', motion.frames[0], arm_visuals,
                                        camera_input=args.spacemouse_state is not None)
        try:
            check_printer_plate_clearance(motion.frames, world)
            validate_clearance(motion.frames, world, arm_visuals)
        except RuntimeError as error:
            summary.update(state='fault', fault=str(error))
        else:
            summary['printer_plate_clearance_checked'] = True
            summary['modeled_link_clearance_checked'] = arm_visuals is not None
            if args.printer_cad is not None:
                tree = ET.parse(world)
                apply_printer_cad(tree.getroot().find('world'), world, args.printer_cad,
                                  motion.plate_centres['printer'][0] - 0.58, motion.riser)
                ET.indent(tree)
                tree.write(world, encoding='utf-8', xml_declaration=True)
                summary['printer_visuals'] = 'x1_carbon_step_meshes'
    (args.output/'plan_summary.json').write_text(json.dumps(summary, indent=2), encoding='utf-8')
    with (args.output/'process_events.jsonl').open('w', encoding='utf-8') as stream:
        for event in motion.events:
            stream.write(json.dumps(event)+'\n')
    with (args.output/'joint_targets.csv').open('w', newline='', encoding='utf-8') as stream:
        writer = csv.writer(stream)
        writer.writerow(['presentation_s', 'phase', *[f'q{i+1}_rad' for i in range(6)]])
        for frame in motion.frames:
            writer.writerow([frame['time_s'], frame['phase'], *frame['joints']])
    if summary['state'] != 'done':
        raise RuntimeError(f"Cycle compilation failed: {summary['fault']}")
    print(json.dumps(summary, indent=2), flush=True)
    if args.compile_only:
        return
    process = subprocess.Popen(['gz','sim','-r',world])
    camera_stop = Event()
    camera_thread = None
    result = {**summary, 'playback_state': 'starting', 'applied_frames': 0,
              'transport': 'persistent' if persistent else 'cli'}
    try:
        if args.spacemouse_state is not None:
            from .spacemouse import start_camera
            camera_thread = start_camera(args.spacemouse_state, camera_stop)
        deadline = time.monotonic()+60
        while True:
            if process.poll() is not None:
                raise RuntimeError('Gazebo exited before playback was ready')
            try:
                send(motion.frames[0])
                break
            except (RuntimeError, subprocess.TimeoutExpired):
                if time.monotonic() > deadline:
                    raise RuntimeError('Gazebo pose service did not become ready within 60 seconds')
                time.sleep(0.25)
        # Give the GUI time to open before the first pick.
        time.sleep(3)
        phase = None
        last_models = motion.frames[0]['models'].copy()
        period = motion.dt / args.speed
        next_frame = time.monotonic()
        for index, frame in enumerate(motion.frames):
            if process.poll() is not None:
                raise RuntimeError('Gazebo closed during playback')
            if frame['phase'] != phase:
                phase = frame['phase']
                print(f"[{frame['time_s']:6.1f}s] {phase}", flush=True)
            changes = {name: pose for name, pose in frame['models'].items()
                       if last_models.get(name) != pose}
            if changes:
                send({'models': changes})
                last_models.update(changes)
            result['applied_frames'] = index+1
            next_frame += period
            now = time.monotonic()
            if next_frame < now-period:
                next_frame = now
            time.sleep(max(0, next_frame-now))
        result['playback_state'] = 'done'
        (args.output/'playback_result.json').write_text(json.dumps(result, indent=2), encoding='utf-8')
        print(f"DEMO COMPLETE: {summary['completed_jobs']} jobs, {summary['sorted_parts']} parts sorted. "
              'Gazebo stays open; Ctrl+C closes it.', flush=True)
        process.wait()
    except KeyboardInterrupt:
        if result['playback_state'] != 'done':
            result['playback_state'] = 'interrupted'
    except Exception as error:
        result['playback_state'], result['playback_error'] = 'fault', str(error)
        raise
    finally:
        camera_stop.set()
        if camera_thread is not None:
            camera_thread.join(timeout=1)
        (args.output/'playback_result.json').write_text(json.dumps(result, indent=2), encoding='utf-8')
        if process.poll() is None:
            process.terminate()
            try:
                process.wait(timeout=5)
            except subprocess.TimeoutExpired:
                process.kill()


if __name__ == '__main__':
    main()
