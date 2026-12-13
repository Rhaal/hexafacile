"""Trace sampled fixed-foot motion from the nominal hexapod pose."""

from itertools import combinations

import mujoco
import numpy as np
from scipy.optimize import least_squares
from scipy.spatial.transform import Rotation

from .check_stance import TOLERANCE_M
from .geometry import static_margin
from .simulate import load_model


def trace_stance(model, swing, travel_m):
    """Yield sampled poses, max foot error, solver result and geometric margin."""
    data = mujoco.MjData(model)
    mujoco.mj_kinematics(model, data)
    feet = [model.geom(f"foot{i}").id for i in range(1, 7) if i != swing]
    targets = data.geom_xpos[feet].copy()
    # Pose variables are lateral/vertical displacement, rotation vector, and joints.
    pose = np.zeros(5 + model.njnt - 1)
    lower = np.r_[np.full(5, -np.inf), model.jnt_range[1:, 0] - model.qpos0[7:]]
    upper = np.r_[np.full(5, np.inf), model.jnt_range[1:, 1] - model.qpos0[7:]]
    previous_x = 0.0
    # shortcut: sampled stance IK with a free swing limb, add swing and collision constraints before gait planning.
    for forward in travel_m:
        def residual(candidate):
            data.qpos[:3] = model.qpos0[:3] + [forward, *candidate[:2]]
            data.qpos[3:7] = Rotation.from_rotvec(candidate[2:5]).as_quat(scalar_first=True)
            data.qpos[7:] = model.qpos0[7:] + candidate[5:]
            mujoco.mj_kinematics(model, data)
            return (data.geom_xpos[feet] - targets).ravel()

        pose[3] += (forward - previous_x) / (model.qpos0[2] - targets[0, 2])
        fit = least_squares(residual, pose, bounds=(lower, upper), max_nfev=150,
                            ftol=1e-11, gtol=1e-13, xtol=1e-11)
        errors = residual(fit.x).reshape(-1, 3)
        max_error = np.max(np.linalg.norm(errors, axis=1))
        mujoco.mj_comPos(model, data)
        margin = static_margin(targets[:, :2], data.subtree_com[model.body("pelvis").id, :2])
        yield data.qpos.copy(), max_error, fit.success, margin
        if not fit.success or max_error > TOLERANCE_M:
            return
        pose = fit.x
        previous_x = forward


def level_reset_min_rank(model):
    """Minimum horizontal constraint rank after any two original RP feet move."""
    data = mujoco.MjData(model)
    mujoco.mj_kinematics(model, data)
    normals = [data.body(f"leg{i}").xmat.reshape(3, 3)[:2, 1] for i in range(3, 7)]
    return min(np.linalg.matrix_rank(pair) for pair in combinations(normals, 2))


def main():
    model = load_model()
    print("Nominal pose; 5 mm increments to 100 mm; 1 µm endpoint tolerance")
    print("Swing  Last match (mm)  Pitch (deg)  Min margin (m)  First failed sample")
    for swing in range(1, 7):
        last = model.qpos0
        min_margin = np.inf
        failure = "none within scan"
        for pose, error, converged, margin in trace_stance(model, swing, np.linspace(0, 0.1, 21)):
            advance = 1000 * (pose[0] - model.qpos0[0])
            if not converged or error > TOLERANCE_M:
                reason = "solver limit" if not converged else "foot mismatch"
                failure = f"{advance:.0f} mm ({reason}, {error * 1e6:.2f} µm)"
                break
            last = pose
            min_margin = min(min_margin, margin)
        pitch = Rotation.from_quat(last[3:7], scalar_first=True).as_euler("xyz", degrees=True)[1]
        print(f"{swing:5} {1000 * (last[0] - model.qpos0[0]):16.0f} "
              f"{pitch:12.3f} {min_margin:15.3f}  {failure}")
    print(f"Level reset at original heading: minimum retained RP normal rank "
          f"{level_reset_min_rank(model)} of 2 horizontal axes")


if __name__ == "__main__":
    main()
