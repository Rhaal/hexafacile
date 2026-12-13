"""Fixed-pose headless baseline and simulator-only support diagnostics."""

import argparse
from pathlib import Path
import xml.etree.ElementTree as ET

import mujoco
import numpy as np

from .geometry import static_margin


def reference_xml(payload_kg=30.0):
    if not np.isfinite(payload_kg) or payload_kg < 0:
        raise ValueError("payload mass must be finite and nonnegative")
    root = ET.parse(Path(__file__).with_name("hexapod.xml")).getroot()
    pelvis = root.find(".//body[@name='pelvis']")
    payload = pelvis.find("geom[@name='payload']")
    if payload_kg == 0:
        pelvis.remove(payload)
    else:
        payload.set("mass", str(payload_kg))
    return root


def load_model(payload_kg=30.0):
    return mujoco.MjModel.from_xml_string(ET.tostring(reference_xml(payload_kg), encoding="unicode"))


def support_diagnostics(model, data):
    """Use loaded foot-floor contacts from a freshly forwarded state."""
    forces = np.zeros(6)
    points = []
    floor = model.geom("floor").id
    foot_index = {model.geom(f"foot{i}").id: i - 1 for i in range(1, 7)}
    wrench = np.zeros(6)
    for index, contact in enumerate(data.contact):
        first, second = contact.geom
        foot = second if first == floor else first if second == floor else None
        if foot in foot_index:
            mujoco.mj_contactForce(model, data, index, wrench)
            forces[foot_index[foot]] += wrench[0]
            if wrench[0] > 1e-3:
                points.append(contact.pos[:2].copy())
    com = data.subtree_com[model.body("pelvis").id]
    return forces, static_margin(points, com[:2])


def run_baseline(model, steps=1500):
    data = mujoco.MjData(model)
    for step in range(steps):
        mujoco.mj_step(model, data)
        if any(warning.number for warning in data.warning) or not all(
            np.isfinite(state).all() for state in (data.qpos, data.qvel, data.qacc)
        ):
            raise RuntimeError(f"MuJoCo warning or nonfinite state at step {step + 1}")
    mujoco.mj_forward(model, data)
    if any(warning.number for warning in data.warning) or not all(
        np.isfinite(state).all() for state in (data.qacc, data.sensordata)
    ):
        raise RuntimeError("MuJoCo warning or nonfinite final state")
    return data


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--payload-kg", type=float, default=30)
    args = parser.parse_args()
    model = load_model(args.payload_kg)
    data = run_baseline(model)
    forces, margin = support_diagnostics(model, data)
    print(f"t={data.time:.3f} s, pelvis z={data.qpos[2]:.4f} m")
    print(f"pelvis linear speed={np.linalg.norm(data.qvel[:3]):.4g} m/s")
    print(f"foot normal loads (N) {forces.round(2)}")
    print(f"peak final actuator utilization "
          f"{np.max(np.abs(data.actuator_force) / model.actuator_forcerange[:, 1]):.1%}")
    print("static margin", "invalid support" if margin is None else f"{margin:.4f} m")


if __name__ == "__main__":
    main()
