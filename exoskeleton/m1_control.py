"""Load-aware control for the powered-yaw research benchmark."""

from dataclasses import dataclass

import mujoco
import numpy as np
from scipy.optimize import linprog
from scipy.spatial.transform import Rotation


@dataclass
class Observation:
    """Ideal encoder and base-estimator outputs for this simulation benchmark."""

    qpos: np.ndarray
    qvel: np.ndarray


class LoadController:
    """Constrained force allocation followed by inverse-dynamics servo targets."""

    def __init__(self, model):
        self.model = model
        self.state = mujoco.MjData(model)
        self.feet = [model.geom(f"foot{i}").id for i in range(1, 7)]
        joints = model.actuator_trnid[:, 0]
        self.qids = model.jnt_qposadr[joints]
        self.dofs = model.jnt_dofadr[joints]
        self.kp = model.actuator_gainprm[:, 0]
        self.kv = -model.actuator_biasprm[:, 2]
        self.friction = model.geom("floor").friction[0] / np.sqrt(2)
        self.mass = np.empty((model.nv, model.nv))
        self.base_rotation = Rotation.identity()

    def estimate(self, observation):
        self.state.qpos[:] = observation.qpos
        self.state.qvel[:] = observation.qvel
        mujoco.mj_forward(self.model, self.state)

    def command(self, observation, base_target, foot_targets, load, foot_velocity=None):
        self.estimate(observation)
        model, state = self.model, self.state
        feet = self.feet
        desired = np.zeros(model.nv)
        rotation_error = Rotation.from_quat(state.qpos[3:7], scalar_first=True).inv() * self.base_rotation
        desired[:6] = np.r_[75 * (base_target - state.qpos[:3]),
                            100 * rotation_error.as_rotvec()] - 17 * state.qvel[:6]
        if foot_velocity is None:
            foot_velocity = np.zeros((6, 3))
        center_jac = np.zeros((3, model.nv))
        floor_jac = np.zeros((3, model.nv))
        stance = np.flatnonzero(load > 0)
        contact = np.zeros((model.nv, 3 * len(stance)))
        for i, foot in enumerate(feet):
            mujoco.mj_jacGeom(model, state, center_jac, None, foot)
            columns = np.flatnonzero(np.any(np.abs(center_jac[:, 6:]) > 1e-10, axis=0)) + 6
            local = center_jac[:, columns]
            target = 160 * (foot_targets[i] - state.geom_xpos[foot])
            target += 24 * (foot_velocity[i] - center_jac @ state.qvel)
            target -= center_jac[:, :6] @ desired[:6]
            # shortcut: omit jacobian-rate terms for the slow benchmark; add for faster motion.
            desired[columns] = local.T @ np.linalg.solve(local @ local.T + 1e-5 * np.eye(3), target)
            if i in stance:
                point = state.geom_xpos[foot].copy()
                point[2] = 0
                mujoco.mj_jac(model, state, floor_jac, None, point, model.geom_bodyid[foot])
                k = np.searchsorted(stance, i)
                contact[:, 3*k:3*k+3] = floor_jac.T
        mujoco.mj_fullM(model, state, self.mass)
        required = self.mass @ desired + state.qfrc_bias - state.qfrc_passive
        offset = state.qpos[self.qids] + self.kv / self.kp * state.qvel[self.dofs]
        servo = self.kp[:, None] * (model.actuator_ctrlrange - offset[:, None])
        caps = model.actuator_forcerange
        lo = np.clip(servo[:, 0], caps[:, 0], caps[:, 1])
        hi = np.clip(servo[:, 1], caps[:, 0], caps[:, 1])
        forces = self.allocate(contact, required, lo, hi, load[stance])
        effort = (required - contact @ forces.ravel())[self.dofs]
        raw = offset + effort / self.kp
        ctrl = np.clip(raw, *model.actuator_ctrlrange.T)
        realized = np.clip(self.kp * (ctrl - offset), caps[:, 0], caps[:, 1])
        residual = required - contact @ forces.ravel()
        residual[self.dofs] -= realized
        return ctrl, forces, stance, raw - ctrl, residual

    def allocate(self, contact, required, lo, hi, load):
        """Use a weighted stance distribution, with hard friction and effort fallback."""
        width = contact.shape[1]
        base = contact[:6]
        driven = contact[self.dofs]
        demand = required[self.dofs]
        upper_load = load * 1.5 * self.model.body_mass.sum() * abs(self.model.opt.gravity[2])
        weights = np.repeat(load, 3)
        preferred = np.zeros(width)
        preferred[2::3] = np.maximum(0, required[2]) * load / load.sum()
        metric = base * weights
        correction = metric.T @ np.linalg.lstsq(metric @ metric.T, required[:6] - base @ preferred, rcond=None)[0]
        candidate = preferred + weights * correction
        force = candidate.reshape(-1, 3)
        effort = demand - driven @ candidate
        if (np.max(np.abs(base @ candidate - required[:6])) < 1e-6
                and np.all(force[:, 2] >= 0) and np.all(force[:, 2] <= upper_load)
                and np.all(np.abs(force[:, :2]) <= self.friction * force[:, 2:])
                and np.all(effort >= lo) and np.all(effort <= hi)):
            return force

        cone = np.array([[1, 0, -self.friction], [-1, 0, -self.friction],
                         [0, 1, -self.friction], [0, -1, -self.friction]])
        inequalities = np.vstack((np.kron(np.eye(len(load)), cone), driven, -driven))
        bounds = [(None, None), (None, None), (0, 0)] * len(load)
        for index, normal in enumerate(upper_load):
            bounds[3*index+2] = (0, normal)
        # Minimize L1 departure from the preferred load, including horizontal force.
        eye = np.eye(width)
        result = linprog(
            np.r_[np.zeros(width), np.ones(width)],
            A_eq=np.column_stack((base, np.zeros_like(base))), b_eq=required[:6],
            A_ub=np.vstack((np.column_stack((inequalities, np.zeros_like(inequalities))),
                            np.column_stack((eye, -eye)), np.column_stack((-eye, -eye)))),
            b_ub=np.r_[np.zeros(4 * len(load)), demand - lo, hi - demand, preferred, -preferred],
            bounds=bounds + [(0, None)] * width, method="highs",
        )
        if not result.success:
            raise RuntimeError(f"contact and actuator allocation infeasible: {result.message}")
        return result.x[:width].reshape(-1, 3)
