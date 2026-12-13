"""Search sampled single-foot replants with a moving pelvis and a level finish."""

from itertools import permutations
from pathlib import Path
import xml.etree.ElementTree as ET

import mujoco
import numpy as np
from scipy.optimize import least_squares
from scipy.sparse import lil_matrix
from scipy.spatial.transform import Rotation

from .check_stance import TOLERANCE_M
from .geometry import static_margin
from .simulate import load_model

ADVANCE_M = 0.025
LIFT_M = 0.030
SAMPLES_PER_SWING = 4


def search_sequence(model, order, yaw_deg, advance_m=ADVANCE_M, *,
                    samples_per_swing=SAMPLES_PER_SWING, initial_poses=None):
    """Return pose samples, worst foot error, and minimum sampled margin.

    The residual and margin are measured on the returned iterate, including
    when the solver reaches its evaluation limit.
    """
    data = mujoco.MjData(model)
    feet = [model.geom(f"foot{i}").id for i in range(1, 7)]
    mujoco.mj_kinematics(model, data)
    floor_z = model.geom_size[feet[0], 0]
    base = model.qpos0[:3].copy()
    base[2] -= data.geom_xpos[feet[0], 2] - floor_z

    swings = np.repeat(np.array(order) - 1, samples_per_swing)
    fractions = np.tile(np.arange(1, samples_per_swing + 1) / samples_per_swing, len(order))
    count = len(swings)
    width = model.nv
    seed = np.zeros((count, width))
    seed[:, 0] = advance_m * np.arange(1, count + 1) / count
    seed[:, 4] = seed[:, 0] / 0.79
    seed[:, 5] = np.deg2rad(yaw_deg) * np.arange(1, count + 1) / count
    if initial_poses is not None:
        times = np.linspace(0, 1, len(initial_poses))
        initial = np.column_stack((
            initial_poses[:, :3] - base,
            Rotation.from_quat(initial_poses[:, 3:7], scalar_first=True).as_rotvec(),
            initial_poses[:, 7:],
        ))
        for column in range(width):
            seed[:, column] = np.interp(np.arange(1, count + 1) / count, times, initial[:, column])
    seed[-1, :6] = [advance_m, 0, 0, 0, 0, np.deg2rad(yaw_deg)]
    lower = np.tile(np.r_[[-0.05, -0.10, -0.08], [-0.20] * 3, model.jnt_range[1:, 0]], (count, 1))
    upper = np.tile(np.r_[[0.12, 0.10, 0.08], [0.20] * 3, model.jnt_range[1:, 1]], (count, 1))
    free = np.ones(seed.shape, dtype=bool)
    free[-1, :6] = False

    # shortcut: discrete poses and geometric support, refine paths and check forces before gait trials.
    def evaluate(variables, measure=False):
        states = seed.copy()
        states[free] = variables
        positions = []
        poses = []
        centers = []
        for state in np.vstack((np.zeros(width), states)):
            data.qpos[:3] = base + state[:3]
            data.qpos[3:7] = Rotation.from_rotvec(state[3:6]).as_quat(scalar_first=True)
            data.qpos[7:] = state[6:]
            mujoco.mj_kinematics(model, data)
            positions.append(data.geom_xpos[feet].copy())
            if measure:
                mujoco.mj_comPos(model, data)
                centers.append(data.subtree_com[model.body("pelvis").id, :2].copy())
                poses.append(data.qpos.copy())
        positions = np.array(positions)
        errors = []
        margins = []
        for step, (swing, fraction) in enumerate(zip(swings, fractions), start=1):
            start = (step - 1) // samples_per_swing * samples_per_swing
            stance = np.arange(6) != swing
            fixed = positions[step, stance] - positions[start, stance]
            height = positions[step, swing, 2] - floor_z - LIFT_M * np.sin(np.pi * fraction)
            errors.append(np.r_[fixed.ravel(), height])
            if measure:
                margins.append(static_margin(positions[start, stance, :2], centers[step - 1]))
                margins.append(static_margin(positions[start, stance, :2], centers[step]))
        if measure:
            minimum = min(-np.inf if margin is None else margin for margin in margins)
            return np.array(poses), np.array(errors), minimum
        return np.ravel(errors)

    pattern = lil_matrix((count * 16, count * width), dtype=bool)
    for index in range(count):
        rows = slice(index * 16, (index + 1) * 16)
        pattern[rows, index * width:(index + 1) * width] = True
        start = index // samples_per_swing * samples_per_swing
        if start:
            pattern[rows, (start - 1) * width:start * width] = True

    fit = least_squares(evaluate, seed[free], bounds=(lower[free], upper[free]),
                        jac_sparsity=pattern.tocsr()[:, free.ravel()], max_nfev=100,
                        gtol=1e-12, ftol=1e-12, xtol=1e-12)
    poses, errors, margin = evaluate(fit.x, measure=True)
    foot_error = max(np.max(np.linalg.norm(errors[:, :15].reshape(-1, 3), axis=1)),
                     np.max(np.abs(errors[:, 15])))
    return poses, foot_error, margin


def yaw_trial_model():
    """Add unactuated mount yaw coordinates to a temporary kinematic model."""
    root = ET.parse(Path(__file__).with_name("hexapod.xml")).getroot()
    for leg in range(3, 7):
        mount = root.find(f".//body[@name='leg{leg}']")
        mount.insert(0, ET.Element("joint", name=f"trial_yaw{leg}", axis="0 0 1",
                                  range="-0.35 0.35"))
    return mujoco.MjModel.from_xml_string(ET.tostring(root, encoding="unicode"))


def main():
    model = load_model()
    print("25 mm level reset after four RP swings; four samples per swing")
    print("Order       Final yaw   Foot error (µm)  Min margin (m)  Pass")
    passes = 0
    for yaw in (0, 5, -5):
        for order in permutations(range(3, 7)):
            if order[0] < 5:
                continue
            _, error, margin = search_sequence(model, order, yaw)
            passed = error <= TOLERANCE_M and margin >= 0.10
            passes += passed
            print(f"{'-'.join(map(str, order)):12} {yaw:8} {1e6 * error:17.4f} "
                  f"{margin:15.3f}  {passed}", flush=True)
    print(f"Passing baseline candidates: {passes}")
    trial = yaw_trial_model()
    poses, error, margin = search_sequence(trial, (5, 6, 3, 4), 0)
    coordinates = [trial.joint(f"trial_yaw{leg}").qposadr[0] for leg in range(3, 7)]
    peak_yaw = np.rad2deg(np.max(np.abs(poses[:, coordinates])))
    print(f"Trial mount yaw, order 5-6-3-4: error {error * 1e6:.4f} µm, "
          f"margin {margin:.3f} m, peak mount yaw {peak_yaw:.2f}°")


if __name__ == "__main__":
    main()
