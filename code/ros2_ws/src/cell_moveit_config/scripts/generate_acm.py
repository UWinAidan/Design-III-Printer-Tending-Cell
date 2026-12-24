#!/usr/bin/env python3
"""Generate srdf/cell_collisions.srdf.xacro: the link pairs MoveIt may skip when checking collisions.

This replaces the MoveIt Setup Assistant's collision matrix step, with safety rules for this cell:
  Adjacent - links joined by a joint (they always touch)
  Static   - two cell objects that never move relative to each other (table, printer, bins, base, ...)
  Always   - pairs in collision in every sampled pose (e.g. the rotating shoulder on its mount)
  Never    - two links on the moving arm/tool that never collided in the random samples
A moving link (arm or end effector) is NEVER excluded from a static cell object unless it is Adjacent
or Always colliding, so the tool and arm are always checked against the printer, AMS, door, stations,
bins and table.

Collision geometry comes from the URDF (boxes and meshes) and is checked with FCL through trimesh;
link poses for random arm configurations come from MoveIt's robot model.

Needs: pip install trimesh python-fcl

Usage (workspace sourced; re-run after changing the cell layout or end effector):
  xacro $(ros2 pkg prefix cell_bringup)/share/cell_bringup/urdf/cell_controlled.urdf.xacro name:=ur5e ur_type:=ur5e > /tmp/cell.urdf
  xacro $(ros2 pkg prefix cell_moveit_config)/share/cell_moveit_config/srdf/cell.srdf.xacro with_cell_collisions:=false > /tmp/cell.srdf
  ros2 run cell_moveit_config generate_acm.py /tmp/cell.urdf /tmp/cell.srdf src/cell_moveit_config/srdf/cell_collisions.srdf.xacro 20000
"""
import itertools
import sys
import xml.etree.ElementTree as ET

import numpy as np
import trimesh  # pip install trimesh python-fcl
from ament_index_python.packages import get_package_share_directory
from moveit.core.robot_model import RobotModel
from moveit.core.robot_state import RobotState

FIRST_MOVING_JOINT = "shoulder_pan_joint"


def main():
    urdf, srdf, out = sys.argv[1:4]
    samples = int(sys.argv[4]) if len(sys.argv) > 4 else 20000

    root = ET.parse(urdf).getroot()
    geom = {l.get("name") for l in root.findall("link") if l.find("collision") is not None}
    parent_of = {j.find("child").get("link"): (j.find("parent").get("link"), j.get("name")) for j in root.findall("joint")}

    def chain_to_root(link):
        out = [link]
        while link in parent_of:
            link = parent_of[link][0]
            out.append(link)
        return out

    def joints_to_root(link):
        js = []
        while link in parent_of:
            link, j = parent_of[link]
            js.append(j)
        return js

    moving = {l for l in geom if FIRST_MOVING_JOINT in joints_to_root(l)}
    static = geom - moving

    reason = {}
    # Adjacent: each geometry link with its nearest ancestor that has geometry
    for l in geom:
        for anc in chain_to_root(l)[1:]:
            if anc in geom:
                reason[tuple(sorted((l, anc)))] = "Adjacent"
                break
    for a, b in itertools.combinations(sorted(static), 2):
        reason.setdefault((a, b), "Static")

    model = RobotModel(urdf_xml_path=urdf, srdf_xml_path=srdf)
    state = RobotState(model)
    state.set_to_default_values()
    arm = model.get_joint_model_group("ur_manipulator")

    def origin(el):
        T = np.eye(4)
        o = el.find("origin")
        if o is not None:
            xyz = [float(v) for v in o.get("xyz", "0 0 0").split()]
            rpy = [float(v) for v in o.get("rpy", "0 0 0").split()]
            T = trimesh.transformations.euler_matrix(*rpy, axes="sxyz")
            T[:3, 3] = xyz
        return T

    def resolve(uri):
        if uri.startswith("package://"):
            pkg, rel = uri[len("package://"):].split("/", 1)
            return f"{get_package_share_directory(pkg)}/{rel}"
        return uri.replace("file://", "")

    shapes = {}  # link -> list of (mesh, local transform)
    for l in root.findall("link"):
        for c in l.findall("collision"):
            g = c.find("geometry")[0]
            if g.tag == "box":
                m = trimesh.creation.box(extents=[float(v) for v in g.get("size").split()])
            elif g.tag == "mesh":
                m = trimesh.load(resolve(g.get("filename")), force="mesh")
                if g.get("scale"):
                    m.apply_scale([float(v) for v in g.get("scale").split()])
            elif g.tag == "cylinder":
                m = trimesh.creation.cylinder(radius=float(g.get("radius")), height=float(g.get("length")))
            elif g.tag == "sphere":
                m = trimesh.creation.icosphere(radius=float(g.get("radius")))
            else:
                continue
            shapes.setdefault(l.get("name"), []).append((m, origin(c)))

    cm = trimesh.collision.CollisionManager()
    owner = {}
    for link, items in shapes.items():
        for i, (m, T) in enumerate(items):
            name = f"{link}#{i}"
            cm.add_object(name, m, transform=T)
            owner[name] = (link, T)

    def contacts():
        for name, (link, T) in owner.items():
            cm.set_transform(name, np.asarray(state.get_global_link_transform(link)) @ T)
        hit, names = cm.in_collision_internal(return_names=True)
        return {tuple(sorted((owner[a][0], owner[b][0]))) for a, b in names if owner[a][0] != owner[b][0]}

    counts = {}
    for i in range(samples):
        state.set_to_random_positions(arm)
        state.update()
        for p in contacts():
            counts[p] = counts.get(p, 0) + 1

    for p, c in counts.items():
        if c == samples and p not in reason:
            reason[p] = "Always"
    robot_side = moving | {l for l in geom if l.startswith("base_link")}
    for a, b in itertools.combinations(sorted(robot_side), 2):
        p = (a, b)
        if p not in reason and counts.get(p, 0) == 0 and (a in moving or b in moving):
            reason[p] = "Never"

    lines = ['<?xml version="1.0" encoding="UTF-8"?>',
             f"<!-- GENERATED by scripts/generate_acm.py ({samples} samples). Re-run after changing the cell or tool. -->",
             '<robot xmlns:xacro="http://wiki.ros.org/xacro">',
             '  <xacro:macro name="cell_disable_collisions">']
    for (a, b), r in sorted(reason.items()):
        lines.append(f'    <disable_collisions link1="{a}" link2="{b}" reason="{r}"/>')
    lines += ["  </xacro:macro>", "</robot>", ""]
    open(out, "w").write("\n".join(lines))
    summary = {}
    for r in reason.values():
        summary[r] = summary.get(r, 0) + 1
    print(f"{len(geom)} links with collision geometry ({len(moving)} moving); disabled pairs: {summary}")
    tool_hits = sorted(p for p in counts if (p[0] in moving) != (p[1] in moving) and p not in reason)
    print(f"{len(tool_hits)} moving-vs-cell pairs collided in some samples and stay checked")


if __name__ == "__main__":
    main()
