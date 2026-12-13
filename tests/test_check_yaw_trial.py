import numpy as np

from exoskeleton.check_stance import TOLERANCE_M
from exoskeleton.check_yaw_trial import ORDER, SAMPLES, midpoint_drift, screen_poses
from exoskeleton.search_replants import search_sequence, yaw_trial_model


def test_refined_yaw_trial_needs_static_yaw_torque():
    model = yaw_trial_model()
    coarse, _, _ = search_sequence(model, ORDER, 0)
    refined, error, margin = search_sequence(
        model, ORDER, 0, samples_per_swing=SAMPLES, initial_poses=coarse)
    assert len(refined) == 1 + 4 * SAMPLES
    assert error <= TOLERANCE_M
    assert margin >= 0.10
    caps, collisions = screen_poses(model, refined)
    assert len(caps) == 4 * (SAMPLES + 1)
    assert not collisions
    assert np.isfinite(caps).all()
    assert caps.min() <= 1e-6
    assert caps.max() > 0.01
    assert midpoint_drift(model, refined) > TOLERANCE_M
