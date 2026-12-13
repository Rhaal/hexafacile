import mujoco
import numpy as np
import pytest
from scipy.spatial.transform import Rotation

from exoskeleton.check_stance import TOLERANCE_M
from exoskeleton.simulate import load_model
from exoskeleton.trace_stance import level_reset_min_rank, trace_stance


@pytest.mark.parametrize("swing", range(1, 7))
def test_sampled_stance_path(swing):
    model = load_model()
    data = mujoco.MjData(model)
    mujoco.mj_kinematics(model, data)
    feet = [model.geom(f"foot{i}").id for i in range(1, 7) if i != swing]
    targets = data.geom_xpos[feet].copy()
    travel = np.linspace(0, 0.1, 21)
    samples = list(trace_stance(model, swing, travel))
    assert len(samples) == len(travel)
    for expected, (pose, error, converged, margin) in zip(travel, samples):
        assert converged and error <= TOLERANCE_M
        assert pose[0] == pytest.approx(model.qpos0[0] + expected)
        assert np.all(pose[7:] >= model.jnt_range[1:, 0])
        assert np.all(pose[7:] <= model.jnt_range[1:, 1])
        data.qpos[:] = pose
        mujoco.mj_kinematics(model, data)
        assert max(np.linalg.norm(data.geom_xpos[feet] - targets, axis=1)) <= TOLERANCE_M
        assert margin >= 0.10
    assert Rotation.from_quat(pose[3:7], scalar_first=True).as_euler("xyz")[1] > 0


def test_level_reset_requires_moving_at_least_three_original_rp_feet():
    assert level_reset_min_rank(load_model()) == 2
