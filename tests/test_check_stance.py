import numpy as np
import pytest

from exoskeleton.check_stance import TOLERANCE_M, foot_errors, foot_jacobians, forward_twist
from exoskeleton.simulate import load_model


def test_nominal_forward_translation():
    model = load_model()
    errors, bounds = foot_errors(model, 0)
    np.testing.assert_allclose(errors, 0, atol=TOLERANCE_M)
    np.testing.assert_array_equal(bounds, np.zeros(6))

    errors, bounds = foot_errors(model, 0.01)
    expected = 0.01 * np.abs(np.sin([0, 0, 1.57, -1.57, 2.2, -2.2]))
    np.testing.assert_allclose(bounds, expected, atol=1e-12)
    np.testing.assert_allclose(errors, bounds, atol=TOLERANCE_M)
    for swing in range(6):
        assert np.any(np.delete(bounds, swing) > TOLERANCE_M)


@pytest.mark.parametrize("distance", [-1, np.nan, np.inf])
def test_invalid_displacement(distance):
    with pytest.raises(ValueError):
        foot_errors(load_model(), distance)


@pytest.mark.parametrize("swing", range(6))
def test_coupled_forward_twist(swing):
    jacobians = np.delete(foot_jacobians(load_model()), swing, axis=0)
    twist = forward_twist(jacobians)
    # At nominal pose the centers are all 0.79 m below the pelvis origin.
    np.testing.assert_allclose(twist, [1, 0, 0, 0, 1 / 0.79, 0], atol=1e-10)
    for jacobian in jacobians:
        base_velocity = jacobian[:, :6] @ twist
        limb = jacobian[:, 6:]
        rates = np.linalg.lstsq(limb, -base_velocity, rcond=None)[0]
        np.testing.assert_allclose(base_velocity + limb @ rates, 0, atol=1e-10)
    assert forward_twist(jacobians, level=True) is None
