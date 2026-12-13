"""M1 model variants built from the same reference geometry and masses."""

import xml.etree.ElementTree as ET

import mujoco
import numpy as np

from .m1_collision import add_envelopes
from .simulate import reference_xml

YAW_NAMES = tuple(f"trial_yaw{i}" for i in range(3, 7))


def variant_xml(variant, *, payload_kg=30.0, friction=0.8, timestep=0.002,
                spring=5.0, damping=0.5, envelopes=False):
    """Return compiled-input XML for A, B, C, D or the free-yaw control."""
    if variant not in ("A", "B", "C", "D", "free"):
        raise ValueError(f"unknown M1 variant {variant!r}")
    if (not np.isfinite([friction, timestep, spring, damping]).all()
            or friction < 0 or timestep <= 0 or spring < 0 or damping < 0):
        raise ValueError("invalid M1 model parameters")
    root = reference_xml(payload_kg)
    root.find("option").set("timestep", str(timestep))
    floor = root.find(".//geom[@name='floor']")
    floor.set("friction", f"{friction} 0.005 0.0001")
    root.find(".//default[@class='foot']/geom").set("friction", f"{friction} 0.005 0.0001")
    if variant != "A":
        actuators = root.find("actuator")
        for leg, name in enumerate(YAW_NAMES, start=3):
            mount = root.find(f".//body[@name='leg{leg}']")
            mount.insert(0, ET.Element(
                "joint", name=name, axis="0 0 1", range="-0.35 0.35",
                stiffness=str(spring if variant == "B" else 0),
                damping=str(damping if variant == "B" else 0),
            ))
            if variant == "D":
                ET.SubElement(actuators, "position", name=name, joint=name, kp="80", kv="8",
                              ctrlrange="-0.35 0.35", forcerange="-20 20")
    if envelopes:
        add_envelopes(root)
    return ET.tostring(root, encoding="unicode")


def load_variant(variant, **settings):
    return mujoco.MjModel.from_xml_string(variant_xml(variant, **settings))


class YawLock:
    """Finite-effort C lock; capture angle at engagement and ramp torque."""

    def __init__(self, model):
        joints = [model.joint(name).id for name in YAW_NAMES]
        self.coordinates = model.jnt_qposadr[joints]
        self.dofs = model.jnt_dofadr[joints]
        self.target = np.zeros(4)
        self.engagement = np.zeros(4)

    def update(self, data, requested, dt):
        requested = np.asarray(requested, dtype=bool)
        if requested.shape != (4,) or not np.isfinite(dt) or dt <= 0:
            raise ValueError("lock update needs four commands and a positive timestep")
        position = data.qpos[self.coordinates]
        engage = requested & (self.engagement == 0)
        self.target[engage] = position[engage]
        self.engagement = np.clip(self.engagement + np.where(requested, dt, -dt) / 0.05, 0, 1)
        torque = -200 * (position - self.target) - 5 * data.qvel[self.dofs]
        torque = self.engagement * np.clip(torque, -20, 20)
        data.qfrc_applied[self.dofs] = torque
        return torque
