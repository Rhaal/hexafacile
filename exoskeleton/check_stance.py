"""Check fixed-foot endpoints and local pelvis mobility."""

import argparse

import mujoco
import numpy as np
from scipy.linalg import null_space
from scipy.optimize import least_squares

from .simulate import load_model

TOLERANCE_M = 1e-6


def foot_errors(model, forward_m):
    """Return endpoint errors and exact RP out-of-plane lower bounds in metres."""
    if not np.isfinite(forward_m) or forward_m < 0:
        raise ValueError("forward displacement must be finite and nonnegative")

    data = mujoco.MjData(model)
    errors = []
    plane_bounds = []
    shift = np.array([forward_m, 0, 0])
    for leg in range(1, 7):
        data.qpos[:] = model.qpos0
        mujoco.mj_kinematics(model, data)
        foot = model.geom(f"foot{leg}").id
        target = data.geom_xpos[foot].copy()
        normal = data.body(f"leg{leg}").xmat.reshape(3, 3)[:, 1]
        plane_bounds.append(0.0 if leg <= 2 else abs(float(normal @ shift)))
        names = (f"yaw{leg}", f"pitch{leg}", f"knee{leg}") if leg <= 2 else (
            f"pitch{leg}", f"slide{leg}")
        joints = [model.joint(name).id for name in names]
        coordinates = model.jnt_qposadr[joints]
        lower, upper = model.jnt_range[joints].T
        data.qpos[:3] += shift

        def residual(angles):
            data.qpos[coordinates] = angles
            mujoco.mj_kinematics(model, data)
            return data.geom_xpos[foot] - target

        # shortcut: local endpoint IK, use continuation before certifying a path.
        fit = least_squares(residual, data.qpos[coordinates], bounds=(lower, upper),
                            gtol=1e-12, ftol=1e-12, xtol=1e-12)
        if not fit.success:
            raise RuntimeError(f"IK did not converge for leg {leg}: {fit.message}")
        errors.append(np.linalg.norm(fit.fun))

    return np.array(errors), np.array(plane_bounds)


def foot_jacobians(model):
    """Return one world-frame foot-center Jacobian per leg at the nominal pose."""
    data = mujoco.MjData(model)
    mujoco.mj_forward(model, data)
    jacobians = np.zeros((6, 3, model.nv))
    for leg, jacobian in enumerate(jacobians, start=1):
        mujoco.mj_jacGeom(model, data, jacobian, None, model.geom(f"foot{leg}").id)
    return jacobians


def forward_twist(stance_jacobians, level=False):
    """Return a pelvis velocity with vx=1 m/s, or None if locally blocked."""
    # The free joint occupies the first six velocity coordinates.
    # Annihilating the joint columns leaves only motion the limbs cannot cancel.
    constraints = np.vstack([
        null_space(jac[:, 6:].T).T @ jac[:, :6] for jac in stance_jacobians
    ])
    if level:
        constraints = np.vstack((constraints, np.eye(6)[[2, 3, 4]]))

    # Use a 1 m characteristic length to compare angular and linear rates.
    basis = null_space(constraints)
    direction = basis @ basis[0]
    if np.linalg.norm(direction) <= 1e-10:
        return None
    return direction / direction[0]


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--forward-m", type=float, default=0.01)
    args = parser.parse_args()
    if not np.isfinite(args.forward_m) or args.forward_m < 0:
        parser.error("--forward-m must be finite and nonnegative")
    model = load_model()
    errors, bounds = foot_errors(model, args.forward_m)
    jacobians = foot_jacobians(model)
    print(f"Nominal pose, forward translation {args.forward_m:g} m, "
          f"endpoint tolerance {TOLERANCE_M:g} m")
    print("leg   IK error (mm)   RP plane lower bound (mm)")
    for leg, (error, bound) in enumerate(zip(errors, bounds), start=1):
        print(f"{leg:3} {1000 * error:15.6f} {1000 * bound:26.6f}")

    # Independent limb joints make each stance check a subset of the same six fits.
    for swing in range(1, 7):
        stance = np.arange(1, 7) != swing
        blocked = np.flatnonzero(stance & (bounds > TOLERANCE_M)) + 1
        unmatched = np.flatnonzero(stance & (errors > TOLERANCE_M)) + 1
        if blocked.size:
            result = f"blocked by RP planes on legs {blocked.tolist()}"
        elif unmatched.size:
            result = f"no endpoint solution found for legs {unmatched.tolist()}"
        else:
            result = "endpoint matches"
        print(f"Swing leg {swing}: {result}")

    print("\nLocal coupled motion at nominal pose, normalized to vx=0.01 m/s")
    print("Swing    vy (m/s)   vz (m/s)   roll (rad/s)  pitch (rad/s)   yaw (rad/s)  level")
    for swing in range(1, 7):
        jac = jacobians[np.arange(1, 7) != swing]
        twist = forward_twist(jac)
        level = "blocked" if forward_twist(jac, level=True) is None else "possible"
        rates = "locally blocked" if twist is None else "".join(
            f"{0.01 * rate:13.6f}" for rate in twist[1:])
        print(f"{swing:5} {rates}  {level}")


if __name__ == "__main__":
    main()
