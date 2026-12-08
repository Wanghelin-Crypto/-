#!/usr/bin/env python3
"""Convert the supplied open-chain URDF into a contact-ready MuJoCo MJCF."""
from __future__ import annotations

import argparse
import math
import tempfile
import zipfile
import xml.etree.ElementTree as ET
from pathlib import Path


def vec(text: str | None, default: tuple[float, float, float]) -> tuple[float, float, float]:
    if not text:
        return default
    values = tuple(float(value) for value in text.split())
    if len(values) != 3:
        raise ValueError(f"Expected a 3-vector, got {text!r}")
    return values


def fmt(values: tuple[float, ...]) -> str:
    return " ".join(f"{value:.12g}" for value in values)


def rpy_matrix(rpy: tuple[float, float, float]):
    import numpy as np

    roll, pitch, yaw = rpy
    cr, sr = math.cos(roll), math.sin(roll)
    cp, sp = math.cos(pitch), math.sin(pitch)
    cy, sy = math.cos(yaw), math.sin(yaw)
    rx = np.array([[1, 0, 0], [0, cr, -sr], [0, sr, cr]])
    ry = np.array([[cp, 0, sp], [0, 1, 0], [-sp, 0, cp]])
    rz = np.array([[cy, -sy, 0], [sy, cy, 0], [0, 0, 1]])
    return rz @ ry @ rx


def source_urdf(path: Path) -> tuple[Path, tempfile.TemporaryDirectory[str] | None]:
    if path.suffix.lower() != ".zip":
        return path, None
    temp = tempfile.TemporaryDirectory(prefix="open_chain_mjcf_")
    with zipfile.ZipFile(path) as archive:
        urdfs = [name for name in archive.namelist() if name.lower().endswith(".urdf")]
        if len(urdfs) != 1:
            raise ValueError(f"Expected exactly one URDF, found {urdfs}")
        archive.extract(urdfs[0], temp.name)
        return Path(temp.name) / urdfs[0], temp


def add_collision_geometries(body: ET.Element, link: ET.Element, link_name: str) -> None:
    for index, collision in enumerate(link.findall("collision")):
        origin = collision.find("origin")
        xyz = vec(origin.attrib.get("xyz") if origin is not None else None, (0, 0, 0))
        rpy = vec(origin.attrib.get("rpy") if origin is not None else None, (0, 0, 0))
        shape = collision.find("geometry")
        if shape is None:
            continue
        box = shape.find("box")
        cylinder = shape.find("cylinder")
        if box is not None:
            ET.SubElement(
                body,
                "geom",
                name=f"{link_name}_collision_{index}",
                type="box",
                size=fmt(tuple(float(v) / 2 for v in box.attrib["size"].split())),
                pos=fmt(xyz),
                euler=fmt(rpy),
                rgba="0.45 0.48 0.52 1",
                friction="0.8 0.01 0.001",
                condim="4",
            )
        elif cylinder is not None:
            radius = (
                0.0675
                if "wheel" in link_name.lower()
                else float(cylinder.attrib["radius"])
            )
            ET.SubElement(
                body,
                "geom",
                name=f"{link_name}_collision_{index}",
                type="cylinder",
                size=fmt(
                    (
                        radius,
                        float(cylinder.attrib["length"]) / 2,
                    )
                ),
                pos=fmt(xyz),
                euler=fmt(rpy),
                rgba="0.15 0.16 0.18 1",
                friction="1.0 0.01 0.001",
                condim="4",
            )
        else:
            raise ValueError(f"Unsupported collision geometry on {link_name}")


def link_inertial(link: ET.Element) -> dict[str, str] | None:
    inertial = link.find("inertial")
    if inertial is None:
        return None
    mass_node, tensor = inertial.find("mass"), inertial.find("inertia")
    if mass_node is None or tensor is None:
        raise ValueError(f"Incomplete inertial on {link.attrib['name']}")
    origin = inertial.find("origin")
    xyz = vec(origin.attrib.get("xyz") if origin is not None else None, (0, 0, 0))
    rpy = vec(origin.attrib.get("rpy") if origin is not None else None, (0, 0, 0))
    attrs = tensor.attrib
    import numpy as np

    inertia = np.array(
        [
            [float(attrs["ixx"]), float(attrs["ixy"]), float(attrs["ixz"])],
            [float(attrs["ixy"]), float(attrs["iyy"]), float(attrs["iyz"])],
            [float(attrs["ixz"]), float(attrs["iyz"]), float(attrs["izz"])],
        ]
    )
    rotation = rpy_matrix(rpy)
    rotated = rotation @ inertia @ rotation.T
    full = (
        rotated[0, 0],
        rotated[1, 1],
        rotated[2, 2],
        rotated[0, 1],
        rotated[0, 2],
        rotated[1, 2],
    )
    return {
        "pos": fmt(xyz),
        "mass": mass_node.attrib["value"],
        "fullinertia": fmt(full),
    }


def build(urdf_path: Path, output: Path) -> None:
    source, temp = source_urdf(urdf_path)
    try:
        robot = ET.parse(source).getroot()
        links = {node.attrib["name"]: node for node in robot.findall("link")}
        joints = robot.findall("joint")
        children: dict[str, list[ET.Element]] = {}
        child_names: set[str] = set()
        for joint in joints:
            parent = joint.find("parent").attrib["link"]
            child = joint.find("child").attrib["link"]
            children.setdefault(parent, []).append(joint)
            child_names.add(child)
        roots = set(links) - child_names
        if len(roots) != 1:
            raise ValueError(f"Expected one root link, found {sorted(roots)}")
        root_link = roots.pop()

        mujoco = ET.Element("mujoco", model="open_chain_wheel_leg_from_urdf")
        compiler = ET.SubElement(
            mujoco,
            "compiler",
            angle="radian",
            autolimits="true",
            inertiafromgeom="false",
        )
        ET.SubElement(mujoco, "option", timestep="0.001", gravity="0 0 -9.81", integrator="implicitfast")
        default = ET.SubElement(mujoco, "default")
        ET.SubElement(default, "joint", damping="0.08", armature="0.001")
        ET.SubElement(default, "geom", solref="0.004 1", solimp="0.95 0.99 0.001")
        world = ET.SubElement(mujoco, "worldbody")
        ET.SubElement(
            world,
            "geom",
            name="ground",
            type="plane",
            size="5 5 0.1",
            pos="0 0 0",
            rgba="0.28 0.31 0.33 1",
            friction="1.0 0.01 0.001",
            condim="4",
        )
        root_body = ET.SubElement(world, "body", name=root_link, pos="0 0 0.2175")
        ET.SubElement(root_body, "freejoint", name="base_free")
        inertial = link_inertial(links[root_link])
        if inertial:
            ET.SubElement(root_body, "inertial", **inertial)
        add_collision_geometries(root_body, links[root_link], root_link)

        effort: dict[str, float] = {}

        def append_children(parent_body: ET.Element, parent_name: str) -> None:
            for joint in children.get(parent_name, []):
                joint_name = joint.attrib["name"]
                child_name = joint.find("child").attrib["link"]
                origin = joint.find("origin")
                xyz = vec(origin.attrib.get("xyz") if origin is not None else None, (0, 0, 0))
                rpy = vec(origin.attrib.get("rpy") if origin is not None else None, (0, 0, 0))
                body = ET.SubElement(
                    parent_body,
                    "body",
                    name=child_name,
                    pos=fmt(xyz),
                    euler=fmt(rpy),
                )
                axis = joint.find("axis")
                axis_vec = vec(axis.attrib.get("xyz") if axis is not None else None, (0, 0, 1))
                limit = joint.find("limit")
                attrs = {
                    "name": joint_name,
                    "type": "hinge",
                    "axis": fmt(axis_vec),
                }
                if joint.attrib["type"] == "continuous":
                    attrs.update(limited="true", range=f"{-math.pi:.12g} {math.pi:.12g}")
                elif limit is not None and "lower" in limit.attrib and "upper" in limit.attrib:
                    attrs.update(
                        limited="true",
                        range=f"{limit.attrib['lower']} {limit.attrib['upper']}",
                    )
                ET.SubElement(body, "joint", **attrs)
                if limit is not None and "effort" in limit.attrib:
                    effort[joint_name] = float(limit.attrib["effort"])
                inertial = link_inertial(links[child_name])
                if inertial:
                    ET.SubElement(body, "inertial", **inertial)
                add_collision_geometries(body, links[child_name], child_name)
                append_children(body, child_name)

        append_children(root_body, root_link)
        actuator = ET.SubElement(mujoco, "actuator")
        for joint in joints:
            name = joint.attrib["name"]
            ET.SubElement(
                actuator,
                "motor",
                name=f"{name}_motor",
                joint=name,
                gear="1",
                ctrllimited="true",
                ctrlrange=f"{-effort[name]:.12g} {effort[name]:.12g}",
            )
        output.parent.mkdir(parents=True, exist_ok=True)
        ET.indent(mujoco, space="  ")
        ET.ElementTree(mujoco).write(output, encoding="utf-8", xml_declaration=True)
    finally:
        if temp is not None:
            temp.cleanup()


def main() -> None:
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--urdf", type=Path, required=True)
    parser.add_argument("--output", type=Path, required=True)
    args = parser.parse_args()
    build(args.urdf, args.output)
    print(f"Generated {args.output}")


if __name__ == "__main__":
    main()
