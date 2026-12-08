#!/usr/bin/env python3
"""Run a short floating-base contact test of the generated MJCF."""
from __future__ import annotations

import argparse
import json
from pathlib import Path

import mujoco
import numpy as np


def main() -> None:
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--model", type=Path, required=True)
    parser.add_argument("--duration", type=float, default=1.5)
    parser.add_argument("--report", type=Path, required=True)
    args = parser.parse_args()

    model = mujoco.MjModel.from_xml_path(str(args.model))
    data = mujoco.MjData(model)
    if model.nq != 13 or model.nv != 12 or model.nu != 6:
        raise ValueError(f"Unexpected model dimensions nq={model.nq}, nv={model.nv}, nu={model.nu}")
    mujoco.mj_resetData(model, data)
    mujoco.mj_forward(model, data)

    joint_ids = {
        name: mujoco.mj_name2id(model, mujoco.mjtObj.mjOBJ_JOINT, name)
        for name in ("lf0_joint", "lf1_Joint", "rf0_Joint", "rf1_Joint")
    }
    qpos_addresses = {name: model.jnt_qposadr[jid] for name, jid in joint_ids.items()}
    dof_addresses = {name: model.jnt_dofadr[jid] for name, jid in joint_ids.items()}
    actuator_ids = {
        name: mujoco.mj_name2id(model, mujoco.mjtObj.mjOBJ_ACTUATOR, f"{name}_motor")
        for name in joint_ids
    }
    wheel_actuators = [
        mujoco.mj_name2id(model, mujoco.mjtObj.mjOBJ_ACTUATOR, "l_wheel_Joint_motor"),
        mujoco.mj_name2id(model, mujoco.mjtObj.mjOBJ_ACTUATOR, "r_wheel_Joint_motor"),
    ]

    # Lightly hold the hip configuration while the floating base settles onto
    # the wheels. Wheel motors remain off, so this only validates contact and
    # the unconstrained six-DOF base response, not a balance controller.
    kp, kd = 35.0, 2.5
    contact_steps = 0
    max_base_speed = 0.0
    max_abs_torque = np.zeros(4)
    min_height = float("inf")
    for _ in range(int(args.duration / model.opt.timestep)):
        for index, (name, actuator_id) in enumerate(actuator_ids.items()):
            qadr, dadr = qpos_addresses[name], dof_addresses[name]
            torque = -kp * data.qpos[qadr] - kd * data.qvel[dadr]
            limit = model.actuator_ctrlrange[actuator_id]
            torque = float(np.clip(torque, limit[0], limit[1]))
            data.ctrl[actuator_id] = torque
            max_abs_torque[index] = max(max_abs_torque[index], abs(torque))
        for actuator_id in wheel_actuators:
            data.ctrl[actuator_id] = 0.0

        mujoco.mj_step(model, data)
        min_height = min(min_height, float(data.qpos[2]))
        max_base_speed = max(max_base_speed, float(np.linalg.norm(data.qvel[:6])))
        for i in range(data.ncon):
            contact = data.contact[i]
            g1, g2 = int(contact.geom1), int(contact.geom2)
            names = (model.geom(g1).name, model.geom(g2).name)
            if "ground" in names and ("l_wheel_Link_collision" in " ".join(names) or "r_wheel_Link_collision" in " ".join(names)):
                contact_steps += 1

    mujoco.mj_forward(model, data)
    wheel_contact_names = []
    for i in range(data.ncon):
        contact = data.contact[i]
        names = (model.geom(int(contact.geom1)).name, model.geom(int(contact.geom2)).name)
        if "ground" in names and any("wheel_Link_collision" in item for item in names):
            wheel_contact_names.append(names)

    report = {
        "model": str(args.model),
        "duration_s": args.duration,
        "timestep_s": model.opt.timestep,
        "nq": model.nq,
        "nv": model.nv,
        "nu": model.nu,
        "total_mass_kg": float(np.sum(model.body_mass)),
        "final_time_s": float(data.time),
        "final_base_position_m": data.qpos[:3].tolist(),
        "final_base_velocity_6d": data.qvel[:6].tolist(),
        "minimum_base_height_m": min_height,
        "max_base_speed_6d": max_base_speed,
        "wheel_contact_pair_count_final": len(wheel_contact_names),
        "wheel_contact_pairs_final": wheel_contact_names,
        "wheel_contact_steps_accumulated": contact_steps,
        "max_abs_hip_torque_nm": max_abs_torque.tolist(),
        "finite_state": bool(np.all(np.isfinite(data.qpos)) and np.all(np.isfinite(data.qvel))),
    }
    args.report.parent.mkdir(parents=True, exist_ok=True)
    args.report.write_text(json.dumps(report, indent=2), encoding="utf-8")
    print(json.dumps(report, indent=2))
    if not report["finite_state"] or contact_steps == 0:
        raise RuntimeError("Contact simulation did not produce finite wheel-ground contact")


if __name__ == "__main__":
    main()
