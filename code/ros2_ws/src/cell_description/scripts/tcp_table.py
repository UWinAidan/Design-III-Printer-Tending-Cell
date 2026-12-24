#!/usr/bin/env python3
"""Print the end effector TCPs in the forms the UR controller wants.

Reads config/end_effector_tcps.yaml (the single source of truth) and prints, for each TCP:
  - offset in mm and RPY in degrees (for the CAD/frame table)
  - the UR pose p[x, y, z, rx, ry, rz] (metres + rotation vector), which is what the
    teach pendant's TCP setup and URScript set_tcp() use
  - payload mass and centre of gravity for set_payload()

Usage:  python3 tcp_table.py [path/to/end_effector_tcps.yaml]
"""
import math
import sys
from pathlib import Path

import yaml


def rpy_to_matrix(r, p, y):
    cr, sr, cp, sp, cy, sy = math.cos(r), math.sin(r), math.cos(p), math.sin(p), math.cos(y), math.sin(y)
    # R = Rz(y) * Ry(p) * Rx(r)  (URDF convention)
    return [[cy * cp, cy * sp * sr - sy * cr, cy * sp * cr + sy * sr],
            [sy * cp, sy * sp * sr + cy * cr, sy * sp * cr - cy * sr],
            [-sp, cp * sr, cp * cr]]


def matrix_to_rotvec(m):
    tr = m[0][0] + m[1][1] + m[2][2]
    angle = math.acos(max(-1.0, min(1.0, (tr - 1) / 2)))
    if angle < 1e-9:
        return [0.0, 0.0, 0.0]
    if abs(angle - math.pi) < 1e-6:  # 180 deg: axis from the diagonal
        x = math.sqrt(max(0.0, (m[0][0] + 1) / 2))
        y = math.copysign(math.sqrt(max(0.0, (m[1][1] + 1) / 2)), m[0][1] if x else 1)
        z = math.copysign(math.sqrt(max(0.0, (m[2][2] + 1) / 2)), m[0][2] if x else m[1][2])
        return [angle * x, angle * y, angle * z]
    k = angle / (2 * math.sin(angle))
    return [k * (m[2][1] - m[1][2]), k * (m[0][2] - m[2][0]), k * (m[1][0] - m[0][1])]


def main():
    default = Path(__file__).resolve().parent.parent / "config" / "end_effector_tcps.yaml"
    path = Path(sys.argv[1]) if len(sys.argv) > 1 else default
    if not path.exists():  # installed location: share/cell_description/config
        from ament_index_python.packages import get_package_share_directory
        path = Path(get_package_share_directory("cell_description")) / "config" / "end_effector_tcps.yaml"
    data = yaml.safe_load(path.read_text())

    print(f"{'TCP':<11} {'x mm':>7} {'y mm':>7} {'z mm':>7} {'roll':>7} {'pitch':>7} {'yaw':>7}   UR pose p[x, y, z, rx, ry, rz]")
    for name, t in data["tcps"].items():
        x, y, z = t["xyz"]
        r, p, yw = t["rpy"]
        rv = matrix_to_rotvec(rpy_to_matrix(r, p, yw))
        print(f"{name:<11} {x*1000:7.1f} {y*1000:7.1f} {z*1000:7.1f} {math.degrees(r):7.1f} {math.degrees(p):7.1f} {math.degrees(yw):7.1f}"
              f"   p[{x:.4f}, {y:.4f}, {z:.4f}, {rv[0]:.4f}, {rv[1]:.4f}, {rv[2]:.4f}]")
    tool = data["tool"]
    cog = tool["cog_xyz"]
    print(f"\nURScript:\n  set_payload({tool['mass_kg']}, [{cog[0]}, {cog[1]}, {cog[2]}])")
    for name, t in data["tcps"].items():
        x, y, z = t["xyz"]
        rv = matrix_to_rotvec(rpy_to_matrix(*t["rpy"]))
        print(f"  # {name}\n  set_tcp(p[{x:.4f}, {y:.4f}, {z:.4f}, {rv[0]:.4f}, {rv[1]:.4f}, {rv[2]:.4f}])")


if __name__ == "__main__":
    main()
