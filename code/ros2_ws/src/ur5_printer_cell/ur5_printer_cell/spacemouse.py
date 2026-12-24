"""Steer only the Gazebo GUI camera from Windows SpaceMouse samples."""
import math
import struct
from threading import Thread
import time

import numpy as np


SAMPLE = struct.Struct('<q6h')
PERIOD = 0.04
MAX_SAMPLE_AGE = 0.25


def read_axes(path, now):
    try:
        stamp, *axes = SAMPLE.unpack(path.read_bytes())
    except (OSError, struct.error):
        return np.zeros(6)
    if not -0.05 <= now - stamp / 1000 <= MAX_SAMPLE_AGE:
        return np.zeros(6)
    values = np.clip(np.array(axes) / 350., -1., 1.)
    return np.sign(values) * np.maximum(np.abs(values) - 0.06, 0.) / 0.94


def move_camera(position, quaternion, axes):
    # HID right/forward/down axes mapped into Gazebo camera forward/left/up.
    x, y, z, roll, pitch, yaw = axes
    local_step = np.array([-y, -x, -z]) * (0.85 * PERIOD)
    vector, real = quaternion[:3], quaternion[3]
    cross = 2 * np.cross(vector, local_step)
    position = position + local_step + real * cross + np.cross(vector, cross)
    rotation = np.array([-pitch, -roll, -yaw]) * (1.5 * PERIOD)
    angle = float(np.linalg.norm(rotation))
    if angle:
        delta = rotation * (math.sin(angle / 2) / angle)
        scalar = math.cos(angle / 2)
        quaternion = np.r_[real * delta + scalar * vector + np.cross(vector, delta),
                           real * scalar - np.dot(vector, delta)]
        quaternion /= np.linalg.norm(quaternion)
    return position, quaternion


def start_camera(path, stop):
    try:
        from gz.msgs10.boolean_pb2 import Boolean
        from gz.msgs10.gui_camera_pb2 import GUICamera
        from gz.msgs10.pose_pb2 import Pose
        from gz.transport13 import Node
    except ImportError:
        print('SpaceMouse unavailable: install python3-gz-transport13 in Ubuntu.', flush=True)
        return None

    def run():
        node = Node()
        observed = None

        def update(pose):
            nonlocal observed
            p, q = pose.position, pose.orientation
            orientation = np.array([q.x, q.y, q.z, q.w])
            norm = np.linalg.norm(orientation)
            if norm > 0:
                observed = np.array([p.x, p.y, p.z]), orientation / norm

        if not node.subscribe(Pose, '/gui/camera/pose', update):
            print('SpaceMouse unavailable: could not subscribe to the Gazebo camera.', flush=True)
            return
        target = None
        last_move = -math.inf
        warned = False
        print('SpaceMouse camera enabled. Focus Gazebo and move the cap.', flush=True)
        while not stop.wait(PERIOD):
            axes = read_axes(path, time.time())
            if observed is None or not axes.any():
                continue
            now = time.monotonic()
            if target is None or now - last_move > 0.15:
                target = observed
            position, orientation = move_camera(*target, axes)
            request = GUICamera(duration=PERIOD / 2)
            request.pose.position.x, request.pose.position.y, request.pose.position.z = map(float, position)
            q = request.pose.orientation
            q.x, q.y, q.z, q.w = map(float, orientation)
            ok, reply = node.request('/gui/move_to/pose', request, GUICamera, Boolean, 150)
            if ok and reply.data:
                target = (position, orientation)
                last_move = now
                warned = False
            elif not warned:
                print('SpaceMouse camera request was not accepted by Gazebo.', flush=True)
                warned = True

    thread = Thread(target=run, daemon=True, name='spacemouse-camera')
    thread.start()
    return thread
