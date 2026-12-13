import mujoco
import numpy as np

from exoskeleton.check_stance import TOLERANCE_M
from exoskeleton.search_replants import (
    ADVANCE_M, LIFT_M, SAMPLES_PER_SWING, search_sequence, yaw_trial_model,
)
from exoskeleton.simulate import load_model


def test_in_place_sequence_control():
    model = load_model()
    order = (5, 6, 3, 4)
    poses, error, margin = search_sequence(model, order, 0, advance_m=0)
    assert error <= TOLERANCE_M
    assert margin >= 0.10
    np.testing.assert_allclose(poses[-1, :7], poses[0, :7])
    assert np.all(poses[:, 7:] >= model.jnt_range[1:, 0])
    assert np.all(poses[:, 7:] <= model.jnt_range[1:, 1])

    data = mujoco.MjData(model)
    feet = [model.geom(f"foot{i}").id for i in range(1, 7)]
    centers = []
    for pose in poses:
        data.qpos[:] = pose
        mujoco.mj_kinematics(model, data)
        centers.append(data.geom_xpos[feet].copy())
    centers = np.array(centers)
    for phase, swing in enumerate(order):
        start = phase * SAMPLES_PER_SWING
        stance = np.arange(1, 7) != swing
        np.testing.assert_allclose(
            centers[start + 1:start + 1 + SAMPLES_PER_SWING, stance]
            - centers[start, stance], 0, atol=TOLERANCE_M)
        above_floor = centers[start + SAMPLES_PER_SWING // 2, swing - 1, 2]
        assert abs(above_floor - model.geom_size[feet[0], 0] - LIFT_M) <= TOLERANCE_M


def test_trial_mount_yaw_can_match_forward_reset():
    model = yaw_trial_model()
    poses, error, margin = search_sequence(model, (5, 6, 3, 4), 0)
    assert error <= TOLERANCE_M
    assert margin >= 0.10
    np.testing.assert_allclose(poses[-1, :3] - poses[0, :3], [ADVANCE_M, 0, 0])
    np.testing.assert_allclose(poses[-1, 3:7], poses[0, 3:7])
