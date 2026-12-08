#!/usr/bin/env python3
"""Verify open-chain wheel-leg kinematics and dynamics from a URDF.

The script intentionally does not reuse the closed-chain VMC equations in
VMC_calc.m.  It uses the URDF joint axes and inertial entries directly.
"""
from __future__ import annotations

import argparse
import json
import math
import tempfile
import zipfile
from dataclasses import dataclass
from pathlib import Path
from typing import Iterable
import xml.etree.ElementTree as ET

import numpy as np


WHEEL_RADIUS_M = 0.0675
GRAVITY_M_S2 = 9.81


def vec(text: str | None, default: Iterable[float]) -> np.ndarray:
    if not text:
        return np.asarray(tuple(default), dtype=float)
    return np.fromstring(text, sep=" ", dtype=float)


def rpy_matrix(rpy: np.ndarray) -> np.ndarray:
    roll, pitch, yaw = rpy
    cr, sr = math.cos(roll), math.sin(roll)
    cp, sp = math.cos(pitch), math.sin(pitch)
    cy, sy = math.cos(yaw), math.sin(yaw)
    rx = np.array([[1, 0, 0], [0, cr, -sr], [0, sr, cr]])
    ry = np.array([[cp, 0, sp], [0, 1, 0], [-sp, 0, cp]])
    rz = np.array([[cy, -sy, 0], [sy, cy, 0], [0, 0, 1]])
    return rz @ ry @ rx


def transform(xyz: np.ndarray, rpy: np.ndarray) -> np.ndarray:
    out = np.eye(4)
    out[:3, :3] = rpy_matrix(rpy)
    out[:3, 3] = xyz
    return out


def axis_angle(axis: np.ndarray, angle: float) -> np.ndarray:
    axis = axis / np.linalg.norm(axis)
    x, y, z = axis
    c, s = math.cos(angle), math.sin(angle)
    return np.array(
        [
            [c + x * x * (1 - c), x * y * (1 - c) - z * s, x * z * (1 - c) + y * s],
            [y * x * (1 - c) + z * s, c + y * y * (1 - c), y * z * (1 - c) - x * s],
            [z * x * (1 - c) - y * s, z * y * (1 - c) + x * s, c + z * z * (1 - c)],
        ],
        dtype=float,
    )


@dataclass
class Link:
    name: str
    mass: float
    inertial_xyz: np.ndarray
    inertial_rpy: np.ndarray
    inertia: np.ndarray
    collision_radius_m: float | None


@dataclass
class Joint:
    name: str
    parent: str
    child: str
    joint_type: str
    xyz: np.ndarray
    rpy: np.ndarray
    axis: np.ndarray
    effort: float


@dataclass
class Robot:
    links: dict[str, Link]
    joints: list[Joint]
    children: dict[str, list[Joint]]
    root: str

    @classmethod
    def from_urdf(cls, path: Path) -> "Robot":
        root = ET.parse(path).getroot()
        links: dict[str, Link] = {}
        for node in root.findall("link"):
            inertial = node.find("inertial")
            if inertial is None:
                links[node.attrib["name"]] = Link(
                    node.attrib["name"], 0.0, np.zeros(3), np.zeros(3), np.zeros((3, 3)), None
                )
                continue
            origin = inertial.find("origin")
            inertial_xyz = vec(origin.attrib.get("xyz") if origin is not None else None, (0, 0, 0))
            inertial_rpy = vec(origin.attrib.get("rpy") if origin is not None else None, (0, 0, 0))
            mass_node = inertial.find("mass")
            mass = float(mass_node.attrib["value"]) if mass_node is not None else 0.0
            inertia_node = inertial.find("inertia")
            if inertia_node is None:
                inertia = np.zeros((3, 3))
            else:
                a = inertia_node.attrib
                inertia = np.array(
                    [
                        [float(a["ixx"]), float(a["ixy"]), float(a["ixz"])],
                        [float(a["ixy"]), float(a["iyy"]), float(a["iyz"])],
                        [float(a["ixz"]), float(a["iyz"]), float(a["izz"])],
                    ],
                    dtype=float,
                )
            collision_radius = None
            for collision in node.findall("collision"):
                cylinder = collision.find("geometry/cylinder")
                if cylinder is not None and "radius" in cylinder.attrib:
                    collision_radius = float(cylinder.attrib["radius"])
                    break
            links[node.attrib["name"]] = Link(
                node.attrib["name"], mass, inertial_xyz, inertial_rpy, inertia, collision_radius
            )

        joints: list[Joint] = []
        child_names: set[str] = set()
        for node in root.findall("joint"):
            origin = node.find("origin")
            axis = node.find("axis")
            limit = node.find("limit")
            joint = Joint(
                name=node.attrib["name"],
                parent=node.find("parent").attrib["link"],
                child=node.find("child").attrib["link"],
                joint_type=node.attrib["type"],
                xyz=vec(origin.attrib.get("xyz") if origin is not None else None, (0, 0, 0)),
                rpy=vec(origin.attrib.get("rpy") if origin is not None else None, (0, 0, 0)),
                axis=vec(axis.attrib.get("xyz") if axis is not None else None, (0, 0, 1)),
                effort=float(limit.attrib.get("effort", "0")) if limit is not None else 0.0,
            )
            joint.axis /= np.linalg.norm(joint.axis)
            joints.append(joint)
            child_names.add(joint.child)
        roots = set(links) - child_names
        if len(roots) != 1:
            raise ValueError(f"Expected one URDF root link, found {sorted(roots)}")
        children: dict[str, list[Joint]] = {}
        for joint in joints:
            children.setdefault(joint.parent, []).append(joint)
        return cls(links, joints, children, roots.pop())

    def forward(self, q: dict[str, float]) -> tuple[dict[str, np.ndarray], dict[str, dict[str, np.ndarray]]]:
        """Return link frames and world joint origin/axis data."""
        link_frames = {self.root: np.eye(4)}
        joint_world: dict[str, dict[str, np.ndarray]] = {}
        stack = [self.root]
        while stack:
            parent = stack.pop()
            parent_frame = link_frames[parent]
            for joint in self.children.get(parent, []):
                joint_frame = parent_frame @ transform(joint.xyz, joint.rpy)
                axis_world = joint_frame[:3, :3] @ joint.axis
                angle = float(q.get(joint.name, 0.0)) if joint.joint_type in ("revolute", "continuous") else 0.0
                child_frame = joint_frame.copy()
                child_frame[:3, :3] = joint_frame[:3, :3] @ axis_angle(joint.axis, angle)
                link_frames[joint.child] = child_frame
                joint_world[joint.name] = {
                    "position": joint_frame[:3, 3].copy(),
                    "axis": axis_world.copy(),
                }
                stack.append(joint.child)
        return link_frames, joint_world

    def path_to(self, link_name: str) -> list[Joint]:
        path: list[Joint] = []
        current = link_name
        while current != self.root:
            matches = [j for j in self.joints if j.child == current]
            if len(matches) != 1:
                raise ValueError(f"Could not reconstruct path to {link_name}")
            path.append(matches[0])
            current = matches[0].parent
        return list(reversed(path))


def find_side(robot: Robot, side: str) -> tuple[Joint, Joint, Joint, str]:
    prefix = "l_" if side == "left" else "r_"
    wheel = next(j for j in robot.joints if j.name.startswith(prefix) and "wheel" in j.name.lower())
    chain = robot.path_to(wheel.child)
    hip = [j for j in chain if "wheel" not in j.name.lower()]
    if len(hip) != 2:
        raise ValueError(f"{side}: expected two hip joints, got {[j.name for j in hip]}")
    return hip[0], hip[1], wheel, wheel.child


def endpoint_position(robot: Robot, wheel_link: str, q: dict[str, float]) -> np.ndarray:
    frames, _ = robot.forward(q)
    return frames[wheel_link][:3, 3].copy()


def wheel_jacobian(robot: Robot, side: str, q: dict[str, float]) -> tuple[np.ndarray, np.ndarray, list[str]]:
    hip0, hip1, wheel, wheel_link = find_side(robot, side)
    frames, joint_world = robot.forward(q)
    p = frames[wheel_link][:3, 3]
    columns = []
    for joint in (hip0, hip1):
        item = joint_world[joint.name]
        columns.append(np.cross(item["axis"], p - item["position"]))
    jv = np.column_stack(columns)
    # URDF z is vertical and x is the fore-aft direction.
    return jv[[0, 2], :], p, [hip0.name, hip1.name]


def finite_difference_jacobian(robot: Robot, side: str, q: dict[str, float], eps: float = 1e-7) -> np.ndarray:
    _, _, names = wheel_jacobian(robot, side, q)
    out = np.zeros((2, 2))
    for col, name in enumerate(names):
        plus = dict(q)
        minus = dict(q)
        plus[name] = plus.get(name, 0.0) + eps
        minus[name] = minus.get(name, 0.0) - eps
        dp = endpoint_position(robot, find_side(robot, side)[3], plus)
        dm = endpoint_position(robot, find_side(robot, side)[3], minus)
        out[:, col] = (dp[[0, 2]] - dm[[0, 2]]) / (2 * eps)
    return out


def link_jacobians(
    robot: Robot,
    side: str,
    q: dict[str, float],
    link_name: str,
) -> tuple[np.ndarray, np.ndarray, np.ndarray, np.ndarray]:
    frames, joint_world = robot.forward(q)
    link = robot.links[link_name]
    link_frame = frames[link_name]
    inertial_frame = link_frame @ transform(link.inertial_xyz, link.inertial_rpy)
    p = inertial_frame[:3, 3]
    jv = np.zeros((3, 2))
    jw = np.zeros((3, 2))
    hip0, hip1, _, _ = find_side(robot, side)
    path = robot.path_to(link_name)
    for idx, hip in enumerate((hip0, hip1)):
        if any(item.name == hip.name for item in path):
            item = joint_world[hip.name]
            jv[:, idx] = np.cross(item["axis"], p - item["position"])
            jw[:, idx] = item["axis"]
    inertia_world = (
        link_frame[:3, :3]
        @ rpy_matrix(link.inertial_rpy)
        @ link.inertia
        @ rpy_matrix(link.inertial_rpy).T
        @ link_frame[:3, :3].T
    )
    return p, jv, jw, inertia_world


def dynamics(robot: Robot, side: str, q: dict[str, float]) -> tuple[np.ndarray, np.ndarray, float]:
    _, _, _, wheel_link = find_side(robot, side)
    hip0, hip1, wheel, _ = find_side(robot, side)
    links = [hip0.child, hip1.child, wheel_link]
    mass_matrix = np.zeros((2, 2))
    gravity = np.zeros(2)
    for link_name in links:
        link = robot.links[link_name]
        p, jv, jw, inertia_world = link_jacobians(robot, side, q, link_name)
        mass_matrix += link.mass * (jv.T @ jv) + jw.T @ inertia_world @ jw
        gravity += link.mass * GRAVITY_M_S2 * jv[2, :]
    return mass_matrix, gravity, sum(robot.links[name].mass for name in links)


def load_urdf(source: Path) -> tuple[Path, tempfile.TemporaryDirectory[str] | None]:
    if source.suffix.lower() != ".zip":
        return source, None
    temp = tempfile.TemporaryDirectory(prefix="open_chain_urdf_")
    with zipfile.ZipFile(source) as archive:
        members = [name for name in archive.namelist() if name.lower().endswith(".urdf")]
        if len(members) != 1:
            raise ValueError(f"Expected one URDF in {source}, found {members}")
        archive.extract(members[0], temp.name)
        return Path(temp.name) / members[0], temp


def finite_or_list(value: object) -> object:
    if isinstance(value, np.ndarray):
        return value.tolist()
    if isinstance(value, dict):
        return {str(k): finite_or_list(v) for k, v in value.items()}
    if isinstance(value, (list, tuple)):
        return [finite_or_list(v) for v in value]
    if isinstance(value, (float, np.floating)):
        return float(value)
    if isinstance(value, (int, np.integer)):
        return int(value)
    return value


def run(source: Path, report_path: Path, q_values: list[float]) -> dict:
    urdf, temp = load_urdf(source)
    try:
        robot = Robot.from_urdf(urdf)
        q = {}
        for side in ("left", "right"):
            hip0, hip1, _, _ = find_side(robot, side)
            q[hip0.name], q[hip1.name] = q_values

        total_mass = sum(link.mass for link in robot.links.values())
        report: dict[str, object] = {
            "urdf": str(urdf),
            "total_mass_kg": total_mass,
            "expected_total_mass_kg": 22.46967083030863,
            "total_mass_error_kg": total_mass - 22.46967083030863,
            "wheel_radius_used_m": WHEEL_RADIUS_M,
            "joints": [
                {
                    "name": j.name,
                    "parent": j.parent,
                    "child": j.child,
                    "type": j.joint_type,
                    "axis": j.axis,
                    "effort_limit_nm": j.effort,
                }
                for j in robot.joints
            ],
            "sides": {},
        }
        force = np.array([35.0, 140.0])
        qdd_test = np.array([1.2, -0.8])
        for side in ("left", "right"):
            jac, position, names = wheel_jacobian(robot, side, q)
            jac_fd = finite_difference_jacobian(robot, side, q)
            tau_force = jac.T @ force
            mass_matrix, gravity, chain_mass = dynamics(robot, side, q)
            mass_eigenvalues = np.linalg.eigvalsh(mass_matrix)
            if np.min(mass_eigenvalues) <= 0.0:
                raise ValueError(f"{side}: hip mass matrix is not positive definite")
            tau_dyn = mass_matrix @ qdd_test + gravity
            qdd_recovered = np.linalg.solve(mass_matrix, tau_dyn - gravity)
            tau_static_force = jac.T @ force + gravity
            side_data = {
                "hip_joint_names": names,
                "wheel_link": find_side(robot, side)[3],
                "urdf_collision_radius_m": robot.links[find_side(robot, side)[3]].collision_radius_m,
                "q_rad": [q[name] for name in names],
                "wheel_center_xyz_m": position,
                "jacobian_xz_m_per_rad": jac,
                "jacobian_fd_xz_m_per_rad": jac_fd,
                "jacobian_max_abs_error": np.max(np.abs(jac - jac_fd)),
                "task_force_xz_n": force,
                "mapped_hip_torque_nm": tau_force,
                "mass_matrix_kg_m2": mass_matrix,
                "mass_matrix_eigenvalues": mass_eigenvalues,
                "mass_matrix_symmetric_error": np.max(np.abs(mass_matrix - mass_matrix.T)),
                "gravity_generalized_torque_nm": gravity,
                "hip_chain_mass_kg": chain_mass,
                "dynamics_test_qdd_rad_s2": qdd_test,
                "dynamics_test_tau_nm": tau_dyn,
                "dynamics_recovered_qdd_rad_s2": qdd_recovered,
                "dynamics_residual_nm": mass_matrix @ qdd_recovered + gravity - tau_dyn,
                "static_force_plus_gravity_tau_nm": tau_static_force,
                "power_identity_error": float(
                    np.dot(tau_force, np.array([0.7, -0.4]))
                    - np.dot(force, jac @ np.array([0.7, -0.4]))
                ),
            }
            report["sides"][side] = side_data
        wheel_joints = [j for j in robot.joints if "wheel" in j.name.lower()]
        report["wheel_actuators"] = [
            {
                "joint": j.name,
                "effort_limit_nm": j.effort,
                "longitudinal_force_at_radius_n": j.effort / WHEEL_RADIUS_M,
            }
            for j in wheel_joints
        ]
        report_path.parent.mkdir(parents=True, exist_ok=True)
        report_path.write_text(json.dumps(finite_or_list(report), indent=2), encoding="utf-8")
        return report
    finally:
        if temp is not None:
            temp.cleanup()


def main() -> None:
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--urdf", type=Path, required=True, help="URDF file or ZIP containing one URDF")
    parser.add_argument(
        "--report",
        type=Path,
        default=Path(__file__).resolve().parent / "open_chain_dynamics_report.json",
    )
    parser.add_argument(
        "--q",
        type=float,
        nargs=2,
        default=[0.0, 0.0],
        metavar=("Q0", "Q1"),
        help="hip joint angles in radians, applied to both sides",
    )
    args = parser.parse_args()
    report = run(args.urdf, args.report, args.q)
    print(f"URDF total mass: {report['total_mass_kg']:.9f} kg")
    print(f"Mass error vs 22.4696708303 kg: {report['total_mass_error_kg']:+.3e} kg")
    print(f"Wheel radius used: {WHEEL_RADIUS_M:.6f} m")
    for side, data in report["sides"].items():
        print(
            f"{side}: wheel={np.asarray(data['wheel_center_xyz_m'])}, "
            f"max|J-Jfd|={data['jacobian_max_abs_error']:.3e}, "
            f"tau= {np.asarray(data['mapped_hip_torque_nm'])}, "
            f"dyn_residual={np.max(np.abs(data['dynamics_residual_nm'])):.3e} Nm"
        )
    print(f"Report: {args.report}")


if __name__ == "__main__":
    main()
