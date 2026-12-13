"""Controlled M1 standing, independent lifts and gated partial advance."""

import argparse
import hashlib
from importlib.metadata import version
import json
from pathlib import Path
import platform
import subprocess

import mujoco
import numpy as np
from scipy.spatial.transform import Rotation

from .check_replant import foot_poses, plane_data
from .check_yaw_trial import ORDER, SAMPLES
from .geometry import static_margin
from .m1_collision import prohibited_clearance
from .m1_control import LoadController, Observation
from .m1_models import variant_xml
from .m1_replay import benchmark_targets, compare, contact_sample, summarize

LIFT_M = 0.030
SETTLE_S = 3.0
STAND_XYZ = np.array([0.0, 0.0, 0.83])
TRANSFER_S = 0.50
UNLOAD_S = 0.35
LIFT_S = 0.65
STATIONARY_HOLD_S = 2.0
FORWARD_HOLD_S = 0.70
DT = 0.002
NARROW_OFFSET_M = 0.12
PASSAGE_M = 1.60
ASSUMED_PERSON_WIDTH_M = 0.60


def narrow_initial_pose(model, data, feet):
    """Set a narrower ground-tangent pose before any integration."""
    mujoco.mj_kinematics(model, data)
    anchors = data.geom_xpos[feet].copy()
    targets = anchors.copy()
    targets[:, 1] -= NARROW_OFFSET_M * np.sign(anchors[:, 1])
    for i, (_, normal) in enumerate(plane_data(model, data), start=2):
        targets[i, 0] -= normal[1] * (targets[i, 1] - anchors[i, 1]) / normal[0]
    for leg, target in enumerate(targets, start=1):
        if not list(foot_poses(model, data, leg, [target], anchors[:, :2])):
            raise RuntimeError(f"narrow initialization IK failed for leg {leg}")


def ramp(index, count, duration):
    fraction = (index + 1) / count
    return fraction**2 * (3 - 2 * fraction), 6 * fraction * (1 - fraction) / duration


class Experiment:
    def __init__(self, dt, *, payload_kg=30, friction=0.8, narrow=False):
        xml = variant_xml("D", timestep=dt, envelopes=True, payload_kg=payload_kg, friction=friction)
        self.model = model = mujoco.MjModel.from_xml_string(xml)
        self.data = mujoco.MjData(model)
        self.data.qpos[:3] = STAND_XYZ
        self.controller = LoadController(model)
        if narrow:
            narrow_initial_pose(model, self.data, self.controller.feet)
        mujoco.mj_forward(model, self.data)
        self.dt = dt
        self.floor = model.geom("floor").id
        self.threshold = max(1.0, 0.005 * model.body_mass.sum() * abs(model.opt.gravity[2]))
        self.touch_time = np.zeros(6)
        self.forces_time = np.zeros(6)
        self.trace = []
        self.failure = None
        self.targets = self.estimated_feet()
        self.config = dict(
            variant="D", timestep=dt, envelopes=True, payload_kg=payload_kg, friction=friction,
            stance="narrow" if narrow else "standard", seed=None, initial_qpos=self.data.qpos.tolist(),
            model_sha256=hashlib.sha256(xml.encode()).hexdigest(),
            controller_sha256=hashlib.sha256(
                Path(__file__).read_bytes() + Path(__file__).with_name("m1_control.py").read_bytes()
            ).hexdigest(),
            integrator=int(model.opt.integrator), solver=int(model.opt.solver),
            iterations=int(model.opt.iterations), tolerance=float(model.opt.tolerance),
            contact_threshold_N=self.threshold, persistence_s=0.020,
            versions=dict(python=platform.python_version(), **{
                name: version(name) for name in ("numpy", "scipy", "mujoco")
            }),
        )

    def observe(self):
        # Ideal base-state estimator and encoders. No contact wrench or simulator CoM is fed back.
        return Observation(self.data.qpos.copy(), self.data.qvel.copy())

    def estimated_feet(self):
        self.controller.estimate(self.observe())
        return self.controller.state.geom_xpos[self.controller.feet].copy()

    def step(self, phase, stage, fraction, swing, base, targets, load, velocity):
        model, data, controller = self.model, self.data, self.controller
        try:
            command, allocated, stance, clipping, residual = controller.command(
                self.observe(), base, targets, load, velocity)
        except RuntimeError as err:
            self.failure = str(err)
            return False
        data.ctrl[:] = command
        mujoco.mj_step(model, data)
        mujoco.mj_forward(model, data)
        if any(warning.number for warning in data.warning) or not all(
            np.isfinite(array).all() for array in (data.qpos, data.qvel, data.qacc, data.actuator_force)
        ):
            self.failure = "solver warning or nonfinite state"
            return False

        touch = np.array([data.sensor(f"touch{i}").data[0] for i in range(1, 7)])
        normal, forces, speed, xy, touching, prohibited = contact_sample(
            model, data, controller.feet, self.floor)
        self.touch_time[:] = np.where(touch >= self.threshold, self.touch_time + self.dt, 0)
        self.forces_time[:] = np.where(normal >= self.threshold, self.forces_time + self.dt, 0)
        eligible = self.forces_time >= 0.020 - 1e-12
        com = data.subtree_com[model.body("pelvis").id, :2].copy()
        distribution = np.zeros((6, 3))
        distribution[stance] = allocated
        foot_centers = data.geom_xpos[controller.feet].copy()
        # Swept corridor bounds for the primitive model and a fixed-width person proxy.
        boxes = [model.geom("chassis").id]
        payload = mujoco.mj_name2id(model, mujoco.mjtObj.mjOBJ_GEOM, "payload")
        if payload >= 0:
            boxes.append(payload)
        box_half_width = np.sum(np.abs(data.geom_xmat[boxes].reshape(-1, 3, 3)[:, 1])
                                * model.geom_size[boxes], axis=1)
        capsules = [model.geom(f"{section}_link{leg}").id
                    for leg in range(1, 7) for section in ("upper", "lower")]
        capsule_half_width = (
            np.abs(data.geom_xmat[capsules].reshape(-1, 3, 3)[:, 1, 2]) * model.geom_size[capsules, 1]
            + model.geom_size[capsules, 0])
        y = np.r_[foot_centers[:, 1], data.geom_xpos[boxes, 1], data.qpos[1], data.geom_xpos[capsules, 1]]
        half = np.r_[model.geom_size[controller.feet, 0], box_half_width,
                     ASSUMED_PERSON_WIDTH_M / 2, capsule_half_width]
        self.trace.append(dict(
            time=data.time, phase=phase, stage=stage, fraction=fraction, swing=swing,
            qpos=data.qpos.copy(), qvel=data.qvel.copy(), ctrl=data.ctrl.copy(),
            effort=data.actuator_force.copy(), power=data.actuator_force * data.qvel[controller.dofs],
            external_generalized=data.qfrc_applied.copy(), external_body=data.xfrc_applied.copy(),
            forces=forces, normal=normal, touch=touch, touching=touching, contact_xy=xy,
            eligible=eligible, com=com, margin=static_margin(xy[eligible], com),
            foot_center=foot_centers, slip_speed=speed,
            sole=foot_centers[:, 2] - model.geom_size[controller.feet, 0],
            prohibited=prohibited, clearance=prohibited_clearance(model, data),
            swept_y=np.array([(y - half).min(), (y + half).max()]),
            allocated_force=distribution, command_clipping=np.max(np.abs(clipping)),
            inverse_dynamics_residual=residual,
            commanded_foot=targets.copy(), commanded_base=base.copy(),
            commanded_rotation=controller.base_rotation.as_quat(scalar_first=True),
        ))
        return True

    def standing(self, final=False):
        phase = len(ORDER) if final else -1
        base = self.final_base if final else STAND_XYZ
        for _ in range(round(SETTLE_S / self.dt)):
            if not self.step(phase, "settle", 1.0, 0, base, self.targets, np.ones(6), None):
                return False
        if np.any(self.touch_time < 0.020 - 1e-12):
            self.failure = "standing contact eligibility"
            return False
        if not final:
            self.equilibrium = self.observe().qpos.copy()
            self.targets = self.estimated_feet()
            # Project the encoder-derived settled targets onto the known floor.
            self.targets[:, 2] = self.model.geom_size[self.controller.feet, 0]
        return True

    def swing(self, phase, leg, planned=None):
        i = leg - 1
        stance = np.arange(6) != i
        if np.any(self.touch_time[stance] < 0.020 - 1e-12):
            self.failure = f"stance eligibility before unload of leg {leg}"
            return False
        initial_targets = self.targets.copy()
        goal = initial_targets[i].copy()
        initial_base = STAND_XYZ.copy()
        hold_s = STATIONARY_HOLD_S
        if planned is not None:
            poses, feet, start, finish = planned
            hold_s = FORWARD_HOLD_S
            initial_base = self.equilibrium[:3] + poses[start, :3] - poses[0, :3]
            goal[:2] += feet[finish, i, :2] - feet[start, i, :2]
        stages = (
            ("unload", UNLOAD_S, 0, 0, 1, 0, 0, 0),
            ("lift", LIFT_S, 0, LIFT_M, 0, 0, 0, 0.325),
            ("hold", hold_s, LIFT_M, LIFT_M, 0, 0, 0.325, 0.675),
            ("lower", LIFT_S, LIFT_M, 0, 0, 0, 0.675, 1),
            ("verify", TRANSFER_S, 0, 0, 0, 1, 1, 1),
        )
        for stage, duration, z0, z1, load0, load1, progress0, progress1 in stages:
            count = round(duration / self.dt)
            for index in range(count):
                blend, rate = ramp(index, count, duration)
                fraction = progress0 + (progress1 - progress0) * (index + 1) / count
                base = initial_base
                target = initial_targets.copy()
                target[i, 2] += z0 + (z1 - z0) * blend
                velocity = np.zeros((6, 3))
                velocity[i, 2] = (z1 - z0) * rate
                if planned is not None:
                    progress = fraction**2 * (3 - 2 * fraction)
                    sample = start + progress * (finish - start)
                    base = self.equilibrium[:3] + np.array([
                        np.interp(sample, np.arange(len(poses)), axis) for axis in poses[:, :3].T
                    ]) - poses[0, :3]
                    target[i, :2] += progress * (goal[:2] - initial_targets[i, :2])
                    self.controller.base_rotation = Rotation.from_quat(np.array([
                        np.interp(sample, np.arange(len(poses)), axis) for axis in poses[:, 3:7].T
                    ]), scalar_first=True)
                load = np.ones(6)
                load[i] = load0 + (load1 - load0) * blend
                if not self.step(phase, stage, fraction, 0 if stage == "verify" else leg,
                                 base, target, load, velocity):
                    return False
                if np.any(self.touch_time[stance] < 0.020 - 1e-12):
                    self.failure = f"stance touch lost during {stage} of leg {leg}"
                    return False
            if stage == "unload" and self.trace[-1]["touch"][i] >= self.threshold:
                self.failure = f"leg {leg} did not unload"
                return False
            if stage == "verify" and self.touch_time[i] < 0.020 - 1e-12:
                self.failure = f"leg {leg} touchdown not verified"
                return False
        self.targets[i, :2] = self.estimated_feet()[i, :2]
        self.final_base = base.copy()
        return True


def assess_lift(experiment, leg):
    trace = experiment.trace
    if not trace:
        return {"leg": leg, "failure": experiment.failure, "pass": False,
                "mid_swing_clearance_m": None, "stance_slip_m": None}
    operation = [row for row in trace if row["phase"] >= 0]
    held = [row for row in operation if row["stage"] == "hold"]
    i = leg - 1
    stance = np.arange(6) != i
    base = trace[-len(operation) - 1] if operation else trace[-1]
    attitude = Rotation.from_quat(base["qpos"][3:7], scalar_first=True).as_euler("xyz", degrees=True)
    total_slip = max(np.sum([row["slip_speed"][stance] for row in operation], axis=0)
                     * experiment.dt) if operation else None
    drift = max((np.linalg.norm(row["foot_center"][stance, :2] - base["foot_center"][stance, :2],
                                axis=1).max() for row in operation), default=None)
    margin = min((row["margin"] for row in operation if row["margin"] is not None), default=None)
    clearance = min((row["clearance"] for row in operation), default=None)
    hold_clearance = min((row["sole"][i] for row in held), default=None)
    midpoint = held[len(held) // 2]["sole"][i] if held else None
    max_height_error = max((abs(row["qpos"][2] - STAND_XYZ[2]) for row in trace), default=None)
    max_attitude = max((np.max(np.abs(Rotation.from_quat(row["qpos"][3:7], scalar_first=True)
                                     .as_euler("xyz", degrees=True)[:2])) for row in trace), default=None)
    control = [row["ctrl"] for row in trace]
    caps = experiment.model.actuator_forcerange[:, 1]
    efforts = np.array([row["effort"] for row in trace])
    joints = np.array([row["qpos"][7:] for row in trace])
    ranges = experiment.model.jnt_range[1:]
    nominal_limits = (np.all(np.abs(efforts) <= caps + 1e-6)
                      and np.all(joints >= ranges[:, 0] - 1e-6)
                      and np.all(joints <= ranges[:, 1] + 1e-6))
    result = dict(
        leg=leg, failure=experiment.failure, standing_xyz_m=base["qpos"][:3].tolist(),
        standing_rpy_deg=attitude.tolist(), max_height_error_m=max_height_error,
        max_roll_pitch_deg=max_attitude,
        hold_s=len(held) * experiment.dt, mid_swing_clearance_m=midpoint,
        min_hold_clearance_m=hold_clearance, stance_slip_m=total_slip, stance_drift_m=drift,
        min_margin_m=margin, min_prohibited_clearance_m=clearance,
        peak_effort=np.max(np.abs(efforts), axis=0).tolist(),
        rms_effort=np.sqrt(np.mean(efforts**2, axis=0)).tolist(),
        max_effort_utilization=np.max(np.abs(efforts) / caps),
        clipped_commands=sum(row["command_clipping"] > 1e-9 for row in trace),
        force_limit_samples=int(np.count_nonzero(np.any(np.abs(efforts) >= caps - 1e-6, axis=1))),
        peak_allocated_force_N=np.max([row["allocated_force"][:, 2] for row in trace], axis=0).tolist(),
        peak_inverse_dynamics_residual=np.max(np.abs([row["inverse_dynamics_residual"] for row in trace]), axis=0).tolist(),
        peak_actual_force_N=np.max([row["normal"] for row in trace], axis=0).tolist(),
    )
    result["checks"] = dict(
        standing=abs(base["qpos"][2] - STAND_XYZ[2]) <= 0.010 and np.max(np.abs(attitude[:2])) <= 2,
        complete=experiment.failure is None and len(held) == round(STATIONARY_HOLD_S / experiment.dt),
        eligible=bool(operation) and all(np.all(row["eligible"][stance]) for row in operation),
        clearance=hold_clearance is not None and hold_clearance >= 0.020
        and not any(row["touching"][i] for row in held),
        slip=total_slip is not None and total_slip <= 0.005 and drift <= 0.005,
        margin=margin is not None and margin >= 0.100 and all(row["margin"] is not None for row in operation),
        collision=clearance is not None and clearance >= 0.005
        and not any(row["prohibited"] for row in trace),
        limits=bool(nominal_limits) and bool(control),
    )
    result["pass"] = all(result["checks"].values())
    return result


def controlled_advance(targets, dt, **settings):
    experiment = Experiment(dt, **settings)
    planner_data = mujoco.MjData(experiment.model)
    planned_feet = []
    for pose in targets:
        planner_data.qpos[:] = pose
        mujoco.mj_kinematics(experiment.model, planner_data)
        planned_feet.append(planner_data.geom_xpos[experiment.controller.feet].copy())
    planned_feet = np.array(planned_feet)
    experiment.config["target_sha256"] = hashlib.sha256(targets.astype("<f8").tobytes()).hexdigest()
    if experiment.standing():
        for phase, leg in enumerate(ORDER):
            if not experiment.swing(phase, leg, (targets, planned_feet, phase * SAMPLES,
                                                 (phase + 1) * SAMPLES)):
                break
        else:
            experiment.standing(final=True)
    return experiment


def assess_advance(experiment):
    result = summarize(experiment.model, experiment.trace, experiment.config, experiment.failure)
    if experiment.failure:
        result["failure_time_s"] = experiment.data.time
        if experiment.failure.startswith(("solver warning", "contact and actuator allocation")):
            result["gates"]["G01"] = "FAIL"
    trace = experiment.trace
    if not trace:
        return result
    metrics = result["metrics"]
    metrics["clipped_commands"] = sum(row["command_clipping"] > 1e-9 for row in trace)
    metrics["max_inverse_dynamics_residual"] = np.max(
        np.abs([row["inverse_dynamics_residual"] for row in trace]), axis=0).tolist()
    metrics["peak_allocated_normal_N"] = np.max(
        [row["allocated_force"][:, 2] for row in trace], axis=0).tolist()
    if experiment.config["stance"] == "narrow":
        extent = np.array([row["swept_y"] for row in trace])
        clearance = [PASSAGE_M / 2 - extent[:, 1].max(), PASSAGE_M / 2 + extent[:, 0].min()]
        metrics["passage_m"] = PASSAGE_M
        metrics["assumed_person_width_m"] = ASSUMED_PERSON_WIDTH_M
        metrics["passage_clearance_left_right_m"] = clearance
        result["gates"]["G11"] = "PASS" if min(clearance) > 0 and result["gates"]["G03"] == "PASS" else "FAIL"
    return result


def save_trace(path, trace):
    raw = {key: np.array([np.nan if row[key] is None else row[key] for row in trace])
           for key in trace[0]} if trace else {}
    np.savez_compressed(path, **raw)


def encode(value):
    if isinstance(value, np.generic):
        return value.item()
    raise TypeError(f"cannot encode {type(value)}")


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--out", type=Path, required=True, help="new directory for traces and gate summary")
    args = parser.parse_args()
    args.out.mkdir(parents=True, exist_ok=False)
    commit = subprocess.run(["git", "rev-parse", "HEAD"], capture_output=True, text=True).stdout.strip()
    dirty = bool(subprocess.run(["git", "status", "--porcelain"], capture_output=True, text=True).stdout)
    report = dict(commit=commit or None, dirty_worktree=dirty, lifts=[], forward={})
    for leg in range(1, 7):
        experiment = Experiment(DT)
        if experiment.standing():
            experiment.swing(0, leg)
        result = assess_lift(experiment, leg)
        result["config"] = experiment.config
        save_trace(args.out / f"lift-{leg}.npz", experiment.trace)
        report["lifts"].append(result)
        print(f"Leg {leg}: {'PASS' if result['pass'] else 'FAIL'}, "
              f"clearance={result['mid_swing_clearance_m']}, slip={result['stance_slip_m']}, "
              f"failure={result['failure']}", flush=True)

    def save_report():
        (args.out / "summary.json").write_text(json.dumps(report, indent=2, allow_nan=False, default=encode) + "\n")

    save_report()
    if all(result["pass"] for result in report["lifts"]):
        targets = benchmark_targets()
        np.save(args.out / "planner_targets.npy", targets)
        for name, dt in (("2ms", 0.002), ("2ms-repeat", 0.002), ("1ms", 0.001), ("0.5ms", 0.0005)):
            experiment = controlled_advance(targets, dt)
            result = assess_advance(experiment)
            report["forward"][name] = result
            save_trace(args.out / f"forward-{name}.npz", experiment.trace)
            print(name, result["gates"], experiment.failure, flush=True)
            save_report()
        cases = report["forward"]
        report["G10"] = compare(cases["1ms"], cases["0.5ms"])
        report["G10"]["pass_within_tolerance"] &= cases["2ms"]["gates"] == cases["1ms"]["gates"]
        report["G12"] = compare(cases["2ms"], cases["2ms-repeat"])
        if all(cases["2ms"]["gates"][f"G{i:02}"] == "PASS" for i in range(1, 9)):
            report["sensitivity"] = {}
            for narrow in (False, True):
                for payload in (0, 30, 75):
                    for friction in (0.4, 0.8):
                        if not narrow and payload == 30 and friction == 0.8:
                            continue  # This is the nominal run already recorded above.
                        name = f"{'narrow' if narrow else 'standard'}-{payload}kg-mu{friction:g}"
                        try:
                            experiment = controlled_advance(targets, DT, payload_kg=payload,
                                                            friction=friction, narrow=narrow)
                        except RuntimeError as err:
                            report["sensitivity"][name] = dict(initialization_failure=str(err))
                            print(name, str(err), flush=True)
                        else:
                            result = assess_advance(experiment)
                            report["sensitivity"][name] = result
                            save_trace(args.out / f"{name}.npz", experiment.trace)
                            print(name, result["gates"], experiment.failure, flush=True)
                        save_report()
    else:
        report["forward_status"] = "NOT RUN: stationary lift prerequisite failed"
    save_report()


if __name__ == "__main__":
    main()
