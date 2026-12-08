# Open-chain URDF dynamics verification

This note documents the dynamics check added on 2026-11-18 for
`my_robot_urdf.zip`.

## Model scope

The supplied URDF is an open-chain model:

- `base_link`
- two hip joints and one wheel joint on each side
- no closed-chain equality constraint

The existing `VMC_calc.m` is a closed-chain four-bar mapping and is not used
by the new check.

## Torque mapping

For a task-space force `F` applied at the wheel center, virtual work gives

```text
qdot^T * tau = (J*qdot)^T * F
tau = J^T * F
```

For this URDF, `J` is the geometric Jacobian of the wheel center with respect
to the two hip joint coordinates.  The script computes it from the actual
joint origins and axes in the URDF.  Left and right signs therefore come from
the model instead of being copied from a closed-chain formula.

The wheel spin joint is not included in the hip-leg Jacobian.  A wheel torque
is an independent actuator input.  The wheel radius used for the contact
conversion is the user-specified `0.0675 m`; the smaller collision radii in
the URDF are reported but not silently substituted.

## Dynamics check

At zero joint velocity, the script computes the hip generalized mass matrix
and gravity vector from every link inertial entry in the URDF:

```text
M(q) qdd + g(q) = tau
```

It also checks:

- analytic geometric Jacobian versus finite differences
- virtual-work/power identity
- `J.T @ F` against the generalized force obtained from the same inertial
  model
- wheel torque and actuator effort limits reported by the URDF

This is the fixed-base leg dynamics and mapping verification. The generated
floating-base contact model described below is an additional approximate
simulation model, not a replacement LQR design.

## Floating-base contact model

`build_open_chain_mjcf.py` converts the URDF link/joint tree, inertial tensors,
and collision primitives to MuJoCo. It adds a free base, a flat ground plane,
frictional contacts, and direct-torque motors with the URDF effort limits.
The wheel collision cylinders use the user-confirmed radius `0.0675 m`.

The generated MJCF is in `open_chain_model/my_robot_open_chain.xml`. It keeps
the supplied primitive collision geometry, not SolidWorks visual meshes. This
keeps the contact calculation tractable; the resulting display is not a full
CAD visualization. The floor and friction are simulation assumptions and
must be calibrated against the real tires and surface.

`simulate_open_chain_contact.py` runs a short drop/settling test with a mild
hip-angle hold and wheel torque disabled. This checks model loading, finite
floating-base motion, and wheel-ground contact only. It does not validate
balance, speed convergence, or the actual robot's controller.

The 1.5 s test completed with finite state values and both wheels contacting
the ground. The converted MJCF mass is `22.4696708303 kg`. The report also
records the base transient and final velocities; because this is a free-base
drop test rather than a controller trial, the transient is not a balance
performance metric.

## Run

From the `simulation` directory:

```text
python verify_open_chain_dynamics.py --urdf "E:\ROBOMASTER\轮腿步兵 总装\my_robot_urdf.zip"
python build_open_chain_mjcf.py --urdf "E:\ROBOMASTER\轮腿步兵 总装\my_robot_urdf.zip" --output open_chain_model/my_robot_open_chain.xml
python simulate_open_chain_contact.py --model open_chain_model/my_robot_open_chain.xml --duration 1.5 --report open_chain_contact_report.json
```

The URDF ZIP is extracted to a temporary directory by the tools. The
verification report is written beside the script unless `--report` is
supplied.
