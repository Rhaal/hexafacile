import numpy as np

from exoskeleton.m1_controlled import DT, STAND_XYZ, Experiment, assess_lift


def test_standing_command_has_realisable_gravity_balance():
    experiment = Experiment(DT)
    control = experiment.controller
    command, force, stance, clipping, residual = control.command(
        experiment.observe(), STAND_XYZ, experiment.targets, np.ones(6))
    np.testing.assert_array_equal(stance, np.arange(6))
    np.testing.assert_allclose(np.sum(force, axis=0), [0, 0, 547.398], atol=1e-8)
    np.testing.assert_allclose(clipping, 0, atol=1e-10)
    np.testing.assert_allclose(residual, 0, atol=1e-7)
    assert np.all(command >= experiment.model.actuator_ctrlrange[:, 0])
    assert np.all(command <= experiment.model.actuator_ctrlrange[:, 1])


def test_stationary_anterior_lift_and_touchdown():
    experiment = Experiment(DT)
    assert experiment.standing(), experiment.failure
    assert experiment.swing(0, 1), experiment.failure
    result = assess_lift(experiment, 1)
    assert result["pass"], result
    assert experiment.trace[-1]["eligible"].all()
    assert not np.any([row["external_body"] for row in experiment.trace])
    assert not np.any([row["external_generalized"] for row in experiment.trace])


def test_narrow_pose_changes_stance_without_changing_actuation():
    standard = Experiment(DT)
    narrow = Experiment(DT, narrow=True)
    assert narrow.data.time == 0
    assert narrow.model.nu == standard.model.nu == 18
    np.testing.assert_allclose(narrow.targets[:, 2], standard.targets[:, 2], atol=1e-6)
    assert np.ptp(narrow.targets[:, 1]) < np.ptp(standard.targets[:, 1]) - 0.20
