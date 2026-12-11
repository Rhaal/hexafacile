import mujoco
import numpy as np
import pytest

from exoskeleton.simulate import load_model, run_baseline, support_diagnostics


@pytest.mark.parametrize("payload", [0, 30, 75])
def test_fixed_pose_smoke(payload):
    model = load_model(payload)
    assert (model.nq, model.nv, model.nu, model.nsensor) == (21, 20, 14, 7)
    assert model.body_mass.sum() == pytest.approx(12 + 6 * 2.3 + payload)

    data = mujoco.MjData(model)
    mujoco.mj_forward(model, data)
    forces, margin = support_diagnostics(model, data)
    assert not forces.any()
    assert margin is None

    data = run_baseline(model)
    assert data.time == pytest.approx(3.0)
    forces, margin = support_diagnostics(model, data)
    assert np.all(forces > 0)
    np.testing.assert_allclose(
        forces, [data.sensor(f"touch{i}").data[0] for i in range(1, 7)])
    assert margin >= 0.10
    assert forces.sum() == pytest.approx(model.body_mass.sum() * 9.81, rel=0.01)
    assert np.linalg.norm(data.qvel[:3]) < 0.01
