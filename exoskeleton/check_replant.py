"""Screen RP replants at a fixed tilted pelvis for a level reset."""

import mujoco
import numpy as np
from scipy.optimize import least_squares

from .check_stance import TOLERANCE_M
from .geometry import static_margin
from .simulate import load_model
from .trace_stance import trace_stance


def swing_targets(start, end, normal):
    """Sample a 30 mm lift arc in the tilted leg plane."""
    fraction = np.linspace(0, 1, 21)
    points = start + fraction[:, None] * (end - start)
    lift = 0.03 * np.sin(np.pi * fraction)
    points[:, 2] += lift
    points[:, :2] -= (lift * normal[2])[:, None] * normal[:2] / (normal[:2] @ normal[:2])
    return points


def foot_poses(model, data, leg, targets, support):
    """Yield the sampled CoM margin, stopping on an unmatched target."""
    foot = model.geom(f"foot{leg}").id
    names = (f"yaw{leg}", f"pitch{leg}", f"knee{leg}") if leg <= 2 else (
        f"pitch{leg}", f"slide{leg}")
    joints = [model.joint(name).id for name in names]
    coordinates = model.jnt_qposadr[joints]
    lower, upper = model.jnt_range[joints].T

    def residual(joint_positions):
        data.qpos[coordinates] = joint_positions
        mujoco.mj_kinematics(model, data)
        return data.geom_xpos[foot] - target

    for target in targets:
        fit = least_squares(residual, data.qpos[coordinates], bounds=(lower, upper),
                            gtol=1e-12, ftol=1e-12, xtol=1e-12)
        if not fit.success or np.linalg.norm(residual(fit.x)) > TOLERANCE_M:
            return
        mujoco.mj_comPos(model, data)
        yield static_margin(support, data.subtree_com[model.body("pelvis").id, :2])


def plane_data(model, data):
    mujoco.mj_kinematics(model, data)
    return [(data.body(f"leg{i}").xpos.copy(),
             data.body(f"leg{i}").xmat.reshape(3, 3)[:, 1].copy()) for i in range(3, 7)]


def reset_landings(tilted_planes, level_planes, floor_z):
    """Intersect the two leg planes with the horizontal foot-center plane."""
    landings = []
    for (tilted_origin, tilted_normal), (level_origin, level_normal) in zip(
        tilted_planes, level_planes
    ):
        normals = np.array([tilted_normal, level_normal])
        if np.linalg.matrix_rank(normals[:, :2]) < 2:
            return None
        origins = np.array([tilted_origin, level_origin])
        rhs = np.sum(normals * origins, axis=1) - floor_z * normals[:, 2]
        landings.append([*np.linalg.solve(normals[:, :2], rhs), floor_z])
    return np.array(landings)


def main():
    model = load_model()
    data = mujoco.MjData(model)
    mujoco.mj_kinematics(model, data)
    feet = [model.geom(f"foot{i}").id for i in range(1, 7)]
    original = data.geom_xpos[feet].copy()
    floor_z = model.geom_size[feet[0], 0]
    drop = original[0, 2] - floor_z
    original[:, 2] -= drop

    poses = []
    for pose, error, converged, _ in trace_stance(model, 0, np.linspace(0, 0.1, 21)):
        if not converged or error > TOLERANCE_M:
            break
        if pose[0] > model.qpos0[0]:
            pose[2] -= drop
            poses.append(pose)
    if not poses:
        raise RuntimeError("no positive-travel tilted pose matched all six anchors")
    print(f"Matched {len(poses)} tilted all-foot poses; last at {poses[-1][0]:.3f} m")
    data.qpos[:] = poses[-1]
    planes = plane_data(model, data)
    print("RP leg  30 mm lift sample       Touchdown reached  Minimum margin")
    for leg, (_, normal) in enumerate(planes, start=3):
        data.qpos[:] = poses[-1]
        start = original[leg - 1]
        support = np.delete(original[:, :2], leg - 1, axis=0)
        along = np.array([-normal[1], normal[0]])
        along /= np.linalg.norm(along)
        along *= np.sign(along[0])
        end = start + 0.02 * np.r_[along, 0]
        targets = swing_targets(start, end, normal)
        margins = list(foot_poses(model, data, leg, targets, support))
        print(f"{leg:6}  {len(margins) >= 11!s:23}  {len(margins) == len(targets)!s:23}  "
              f"{min(margins, default=float('nan')):.3f} m (forward {1000 * (end[0] - start[0]):.2f} mm)")

    attempts = 0
    endpoint_matches = 0
    closest_worst_shift = np.inf
    for tilted in poses:
        data.qpos[:] = tilted
        tilted_planes = plane_data(model, data)
        for advance in (0.01, 0.025, 0.05, 0.1):
            attempts += 1
            level = model.qpos0.copy()
            level[:3] += [advance, 0, -drop]
            data.qpos[:] = level
            landings = reset_landings(tilted_planes, plane_data(model, data), floor_z)
            if landings is None:
                continue
            closest_worst_shift = min(closest_worst_shift, np.max(
                np.linalg.norm(landings[:, :2] - original[2:, :2], axis=1)))
            targets = np.vstack((original[:2], landings))
            if all(list(foot_poses(model, data, leg, [target], targets[:, :2]))
                   for leg, target in enumerate(targets, start=1)):
                data.qpos[:] = tilted
                if all(list(foot_poses(model, data, leg, [targets[leg - 1]], targets[:, :2]))
                       for leg in range(3, 7)):
                    endpoint_matches += 1
    print(f"Level reset candidates: {attempts}; endpoint matches at both poses: "
          f"{endpoint_matches}")
    print(f"Smallest worst-case replant distance: {closest_worst_shift:.3f} m")


if __name__ == "__main__":
    main()
