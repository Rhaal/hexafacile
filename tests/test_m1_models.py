import mujoco
import numpy as np
import pytest

from exoskeleton.m1_collision import prohibited_clearance
from exoskeleton.m1_models import YAW_NAMES, YawLock, load_variant
from exoskeleton.simulate import load_model


@pytest.mark.parametrize("variant, dofs, actuators", [
    ("A", 20, 14), ("B", 24, 14), ("C", 24, 14), ("D", 24, 18), ("free", 24, 14),
])
def test_m1_topologies(variant, dofs, actuators):
    reference = load_model()
    model = load_variant(variant)
    assert (model.nv, model.nu) == (dofs, actuators)
    np.testing.assert_array_equal(model.body_mass, reference.body_mass)
    np.testing.assert_array_equal(model.body_inertia, reference.body_inertia)
    assert model.npair == 0


def test_spring_and_powered_yaw_torque():
    passive = load_variant("B", spring=4, damping=0.5)
    data = mujoco.MjData(passive)
    joint = passive.joint(YAW_NAMES[0])
    data.qpos[joint.qposadr] = 0.1
    data.qvel[joint.dofadr] = 0.2
    mujoco.mj_forward(passive, data)
    assert data.qfrc_passive[joint.dofadr][0] == pytest.approx(-0.5)

    powered = load_variant("D")
    data = mujoco.MjData(powered)
    control = powered.actuator(YAW_NAMES[0]).id
    data.ctrl[control] = 0.35
    mujoco.mj_forward(powered, data)
    assert data.actuator_force[control] == pytest.approx(20)


def test_lock_ramps_caps_and_releases_without_reset():
    model = load_variant("C")
    data = mujoco.MjData(model)
    lock = YawLock(model)
    request = [True, False, False, False]
    assert lock.update(data, request, 0.025)[0] == 0
    data.qpos[lock.coordinates[0]] = 0.2
    assert lock.update(data, request, 0.025)[0] == -20
    assert lock.update(data, [False] * 4, 0.025)[0] == -10
    assert lock.update(data, [False] * 4, 0.025)[0] == 0
    assert data.qpos[lock.coordinates[0]] == 0.2


def test_opt_in_collision_envelopes():
    model = load_variant("D", envelopes=True)
    data = mujoco.MjData(model)
    mujoco.mj_forward(model, data)
    assert prohibited_clearance(model, data) > 0.005
    data.qpos[2] -= 0.8
    mujoco.mj_forward(model, data)
    assert prohibited_clearance(model, data) < 0
