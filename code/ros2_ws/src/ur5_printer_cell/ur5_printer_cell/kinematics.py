"""Educational nominal UR5 classic DH FK/IK, separate from MoveIt execution.

Frame: standard DH base to DH flange. Compare to ROS only after registering
base/flange/tool frames. No individual robot calibration is represented.
"""
import math
import numpy as np

A = (0, -0.425, -0.39225, 0, 0, 0)
D = (0.089159, 0, 0, 0.10915, 0.09465, 0.0823)
ALPHA = (math.pi/2, 0, 0, math.pi/2, -math.pi/2, 0)


def fk(joints):
    q = np.asarray(joints, dtype=float)
    if q.shape != (6,) or not np.isfinite(q).all():
        raise ValueError("Supply six finite joint angles in radians")
    transform = np.eye(4)
    for theta, a, d, alpha in zip(q, A, D, ALPHA):
        c, s, ca, sa = math.cos(theta), math.sin(theta), math.cos(alpha), math.sin(alpha)
        transform = transform @ np.array([[c, -s*ca, s*sa, a*c], [s, c*ca, -c*sa, a*s],
                                          [0, sa, ca, d], [0, 0, 0, 1]])
    return transform


def rotation_error(target, current):
    rotation = target @ current.T
    angle = math.acos(float(np.clip((np.trace(rotation)-1)/2, -1, 1)))
    skew = np.array([rotation[2,1]-rotation[1,2], rotation[0,2]-rotation[2,0], rotation[1,0]-rotation[0,1]])
    if angle < 1e-7:
        return 0.5 * skew
    if math.pi-angle < 1e-5:
        values, vectors = np.linalg.eig(rotation)
        axis = np.real(vectors[:, np.argmin(np.abs(values-1))])
        axis /= np.linalg.norm(axis)
        return axis * angle
    return skew * angle/(2*math.sin(angle))


def ik(target, seed, iterations=300):
    target = np.asarray(target, dtype=float)
    if target.shape != (4,4) or not np.isfinite(target).all() or \
       not np.allclose(target[3], [0,0,0,1]) or \
       not np.allclose(target[:3,:3].T @ target[:3,:3], np.eye(3), atol=1e-6) or \
       not np.isclose(np.linalg.det(target[:3,:3]), 1, atol=1e-6):
        raise ValueError("Target must be a rigid homogeneous transform")
    q = np.asarray(seed, dtype=float).copy()
    fk(q)  # validate before solving
    for _ in range(iterations):
        current = fk(q)
        error = np.r_[target[:3,3]-current[:3,3], rotation_error(target[:3,:3], current[:3,:3])]
        if np.linalg.norm(error[:3]) < 1e-5 and np.linalg.norm(error[3:]) < 1e-4:
            return q
        jacobian = np.empty((6,6))
        for j in range(6):
            step = q.copy()
            step[j] += 1e-6
            shifted = fk(step)
            jacobian[:,j] = np.r_[(shifted[:3,3]-current[:3,3])/1e-6,
                                  rotation_error(shifted[:3,:3], current[:3,:3])/1e-6]
        delta = jacobian.T @ np.linalg.solve(jacobian @ jacobian.T + 1e-4*np.eye(6), error)
        q += delta * min(1.0, 0.15/max(np.linalg.norm(delta), 1e-12))
        q = np.clip(q, -2*math.pi, 2*math.pi)
    raise ValueError("IK did not converge from this seed; no motion commanded")
