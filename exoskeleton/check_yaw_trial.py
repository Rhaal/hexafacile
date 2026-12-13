"""Refine the yaw-assisted replant and screen sampled static equilibrium."""

import mujoco
import numpy as np
from scipy.optimize import linprog

from .check_stance import TOLERANCE_M
from .search_replants import search_sequence, yaw_trial_model

ORDER = (5, 6, 3, 4)
SAMPLES = 16
SWING_SECONDS = 2.0


def minimum_yaw_torque(model, data, stance):
    """Minimum common yaw torque cap for static balance, or infinity if infeasible."""
    floor = model.geom("floor").id
    angles = np.arange(8) * (np.pi / 4)
    friction = model.geom_friction[floor, 0]
    rays = np.array([friction * np.cos(angles), friction * np.sin(angles), np.ones(8)])
    contact_columns = []
    for leg in stance:
        foot = model.geom(f"foot{leg}").id
        point = data.geom_xpos[foot].copy()
        point[2] = 0
        jac = np.zeros((3, model.nv))
        mujoco.mj_jac(model, data, jac, None, point, model.geom_bodyid[foot])
        contact_columns.append(jac.T @ rays)
    contacts = np.column_stack(contact_columns)

    actuator = np.zeros((model.nv, model.nu))
    joints = model.actuator_trnid[:, 0]
    dofs = model.jnt_dofadr[joints]
    actuator[dofs, np.arange(model.nu)] = 1
    # Unit joint gears and position servos at zero velocity in the trial MJCF.
    position = data.qpos[model.jnt_qposadr[joints]]
    servo = model.actuator_gainprm[:, :1] * (model.actuator_ctrlrange - position[:, None])
    lower = np.maximum(servo[:, 0], model.actuator_forcerange[:, 0])
    upper = np.minimum(servo[:, 1], model.actuator_forcerange[:, 1])
    if np.any(lower > upper):
        return np.inf

    yaw_dofs = [model.joint(f"trial_yaw{i}").dofadr[0] for i in range(3, 7)]
    yaw = np.eye(model.nv)[:, yaw_dofs]
    equilibrium = np.column_stack((contacts, actuator, yaw, np.zeros(model.nv)))
    cap = np.column_stack((np.zeros((4, contacts.shape[1] + model.nu)), np.eye(4), -np.ones(4)))
    negative_cap = cap.copy()
    negative_cap[:, -5:-1] *= -1
    fit = linprog(
        np.r_[np.zeros(equilibrium.shape[1] - 1), 1.0],
        A_eq=equilibrium, b_eq=data.qfrc_bias - data.qfrc_passive,
        A_ub=np.vstack((cap, negative_cap)), b_ub=np.zeros(8),
        bounds=[(0, None)] * contacts.shape[1] + list(zip(lower, upper))
        + [(None, None)] * 4 + [(0, None)],
        method="highs",
    )
    if fit.status == 2:
        return np.inf
    if not fit.success:
        raise RuntimeError(f"Static balance solver failed: {fit.message}")
    return fit.fun


def screen_poses(model, poses):
    """Check both five-foot support sets at shared phase boundaries."""
    data = mujoco.MjData(model)
    floor = model.geom("floor").id
    caps = []
    collisions = set()
    for phase, swing in enumerate(ORDER):
        stance = [leg for leg in range(1, 7) if leg != swing]
        for offset, pose in enumerate(poses[phase * SAMPLES:(phase + 1) * SAMPLES + 1]):
            data.qpos[:] = pose
            mujoco.mj_forward(model, data)
            for contact in data.contact:
                first, second = contact.geom
                other = second if first == floor else first
                if floor in (first, second) and model.geom(other).name.startswith("foot"):
                    if contact.dist >= -TOLERANCE_M:
                        continue
                collisions.add((phase + 1, offset, model.geom(first).name, model.geom(second).name))
            caps.append(minimum_yaw_torque(model, data, stance))
    return np.array(caps), collisions


def midpoint_drift(model, poses):
    """Measure foot drift from interpolating between consecutive solved poses."""
    data = mujoco.MjData(model)
    displacement = np.zeros(model.nv)
    worst = 0.0
    for index, (first, second) in enumerate(zip(poses[:-1], poses[1:])):
        phase = index // SAMPLES
        feet = [model.geom(f"foot{i}").id for i in range(1, 7) if i != ORDER[phase]]
        data.qpos[:] = poses[phase * SAMPLES]
        mujoco.mj_kinematics(model, data)
        anchors = data.geom_xpos[feet].copy()
        mujoco.mj_differentiatePos(model, displacement, 1, first, second)
        data.qpos[:] = first
        mujoco.mj_integratePos(model, data.qpos, displacement, 0.5)
        mujoco.mj_kinematics(model, data)
        worst = max(worst, np.max(np.linalg.norm(data.geom_xpos[feet] - anchors, axis=1)))
    return worst


def main():
    model = yaw_trial_model()
    coarse, _, _ = search_sequence(model, ORDER, 0)
    refined, error, margin = search_sequence(
        model, ORDER, 0, samples_per_swing=SAMPLES, initial_poses=coarse)
    print(f"{len(refined)} poses; max foot mismatch {error * 1e6:.4f} µm; min margin {margin:.3f} m")
    if error > TOLERANCE_M or margin < 0.10:
        raise RuntimeError("refined kinematics missed the stance or margin criterion")
    caps, collisions = screen_poses(model, refined)
    print(f"Worst plain-interpolation stance drift at midpoints: "
          f"{midpoint_drift(model, refined) * 1e6:.2f} µm")
    joint_rates = np.abs(np.diff(refined[:, 7:], axis=0)) / (SWING_SECONDS / SAMPLES)
    sliders = model.jnt_type[1:] == mujoco.mjtJoint.mjJNT_SLIDE
    print(f"Peak sample-to-sample joint rates at {SWING_SECONDS:g} s/swing: "
          f"{joint_rates[:, ~sliders].max():.4f} rad/s, {joint_rates[:, sliders].max():.4f} m/s")
    print(f"Unexpected modeled collisions: {len(collisions)}")
    for collision in sorted(collisions):
        print(collision)
    print(f"Static support cases: {len(caps)}; feasible with free yaw: "
          f"{np.count_nonzero(caps <= 1e-6)}; feasible with yaw torque: {np.isfinite(caps).sum()}")
    print(f"Required common yaw torque cap: {caps.max():.4f} Nm")


if __name__ == "__main__":
    main()
