"""Forward dynamics replay of the M1 powered-yaw partial sequence."""

import argparse
import hashlib
import json
from pathlib import Path
import platform
import subprocess

import mujoco
import numpy as np
import scipy
from scipy.spatial.transform import Rotation

from .check_yaw_trial import ORDER, SAMPLES
from .geometry import static_margin
from .m1_collision import prohibited_clearance
from .m1_models import variant_xml
from .search_replants import search_sequence, yaw_trial_model

SWING_S = 2.0
TRANSFER_S = 0.25
SETTLE_S = 3.0
AIRBORNE_FRACTION = (0.25, 0.75)


def benchmark_targets():
    trial = yaw_trial_model()
    coarse, _, _ = search_sequence(trial, ORDER, 0)
    refined, error, margin = search_sequence(
        trial, ORDER, 0, samples_per_swing=SAMPLES, initial_poses=coarse)
    if error > 1e-6 or margin < 0.10:
        raise RuntimeError("benchmark seed failed sampled kinematics")
    return refined


def contact_sample(model, data, feet, floor):
    """Measure actual foot-floor forces and contact-point slip for verification."""
    normal = np.zeros(6)
    tangential_speed = np.zeros(6)
    contact_xy = np.full((6, 2), np.nan)
    forces = np.zeros((6, 3))
    touching = np.zeros(6, dtype=bool)
    prohibited = 0
    for index, contact in enumerate(data.contact):
        first, second = map(int, contact.geom)
        other = second if first == floor else first if second == floor else None
        if other not in feet:
            prohibited += 1
            continue
        leg = feet.index(other)
        touching[leg] = True
        wrench = np.zeros(6)
        mujoco.mj_contactForce(model, data, index, wrench)
        normal[leg] += wrench[0]
        forces[leg] += contact.frame.reshape(3, 3).T @ wrench[:3] * (1 if first == floor else -1)
        if wrench[0] > 0:
            contact_xy[leg] = contact.pos[:2]
            jac = np.zeros((3, model.nv))
            mujoco.mj_jac(model, data, jac, None, contact.pos, model.geom_bodyid[other])
            tangential_speed[leg] = max(tangential_speed[leg], np.linalg.norm((jac @ data.qvel)[:2]))
    return normal, forces, tangential_speed, contact_xy, touching, prohibited


def replay(targets, dt, envelopes=False):
    """Initialize once and return the complete per-step trace of a D replay."""
    xml = variant_xml("D", timestep=dt, envelopes=envelopes)
    model = mujoco.MjModel.from_xml_string(xml)
    data = mujoco.MjData(model)
    feet = [model.geom(f"foot{i}").id for i in range(1, 7)]
    floor = model.geom("floor").id
    pelvis = model.body("pelvis").id
    joint_qpos = model.jnt_qposadr[model.actuator_trnid[:, 0]]
    joint_dofs = model.jnt_dofadr[model.actuator_trnid[:, 0]]
    threshold = max(1.0, 0.005 * model.body_mass.sum() * abs(model.opt.gravity[2]))
    persistence = np.zeros(6)
    trace = []
    abort = None

    def step(command, phase, fraction, swing):
        nonlocal abort
        if not np.isfinite(command).all() or np.any(command < model.actuator_ctrlrange[:, 0] - 1e-10) or np.any(
            command > model.actuator_ctrlrange[:, 1] + 1e-10
        ):
            abort = "command limit"
            return False
        data.ctrl[:] = command
        mujoco.mj_step(model, data)
        mujoco.mj_forward(model, data)
        if any(warning.number for warning in data.warning) or not all(
            np.isfinite(a).all() for a in (data.qpos, data.qvel, data.qacc, data.actuator_force)
        ):
            warnings = [i for i, warning in enumerate(data.warning) if warning.number]
            abort = f"solver warning or nonfinite state at t={data.time:.9g}s, warnings={warnings}"
            return False
        normal, forces, tangential_speed, contact_xy, touching, prohibited = contact_sample(
            model, data, feet, floor)
        persistence[:] = np.where(normal >= threshold, persistence + dt, 0)
        eligible = persistence >= 0.020 - 1e-12
        margin = static_margin(contact_xy[eligible], data.subtree_com[pelvis, :2])
        clearance = prohibited_clearance(model, data) if envelopes else None
        trace.append(dict(time=data.time, phase=phase, fraction=fraction, swing=swing,
                          qpos=data.qpos.copy(), qvel=data.qvel.copy(), ctrl=data.ctrl.copy(),
                          effort=data.actuator_force.copy(), power=data.actuator_force * data.qvel[joint_dofs],
                          external_generalized=data.qfrc_applied.copy(),
                          external_body=data.xfrc_applied.copy(), forces=forces, normal=normal,
                          contact_xy=contact_xy, touching=touching, eligible=eligible, margin=margin,
                          foot_center=data.geom_xpos[feet].copy(), slip_speed=tangential_speed,
                          sole=data.geom_xpos[feet, 2] - model.geom_size[feet, 0],
                          prohibited=prohibited, clearance=clearance))
        return True

    def hold(seconds, command, phase):
        return all(step(command, phase, 1.0, 0) for _ in range(round(seconds / dt)))

    commands = targets[:, joint_qpos]
    if hold(SETTLE_S, commands[0], -1):
        for phase, swing in enumerate(ORDER):
            # The guard is a benchmark interlock using privileged eligibility.
            if not all(trace[-1]["eligible"][i] for i in range(6) if i != swing - 1) or (
                phase and not trace[-1]["eligible"][ORDER[phase - 1] - 1]
            ):
                abort = f"contact eligibility guard before swing {swing}"
                break
            start = phase * SAMPLES
            for index in range(1, round(SWING_S / dt) + 1):
                fraction = index * dt / SWING_S
                path = (3 - 2 * fraction) * fraction**2 * SAMPLES
                command = np.array([np.interp(path, np.arange(SAMPLES + 1), values)
                                    for values in commands[start:start + SAMPLES + 1].T])
                if not step(command, phase, fraction, swing):
                    break
            if abort or not hold(TRANSFER_S, commands[start + SAMPLES], phase):
                break
        if not abort:
            hold(SETTLE_S, commands[-1], len(ORDER))

    config = dict(variant="D", timestep=dt, payload_kg=30, friction=0.8, envelopes=envelopes,
                  seed=None, model_sha256=hashlib.sha256(xml.encode()).hexdigest(),
                  target_sha256=hashlib.sha256(targets.astype("<f8").tobytes()).hexdigest(),
                  solver=int(model.opt.solver), iterations=int(model.opt.iterations),
                  tolerance=float(model.opt.tolerance), integrator=int(model.opt.integrator),
                  contact_threshold_N=threshold, persistence_s=0.020, swing_s=SWING_S,
                  transfer_s=TRANSFER_S, settle_s=SETTLE_S,
                  versions=dict(python=platform.python_version(), mujoco=mujoco.__version__,
                                numpy=np.__version__, scipy=scipy.__version__))
    return model, trace, config, abort


def summarize(model, trace, config, abort):
    """Report G01–G09 and G11 from the raw trace without discarding failed runs."""
    operation = [row for row in trace if row["phase"] >= 0]
    completed = abort is None and bool(operation) and trace[-1]["phase"] == len(ORDER)
    first = {}
    gates = {f"G{i:02}": "PASS" for i in range(1, 9)}
    gates.update(G09="NOT RUN", G11="NOT RUN")

    def fail(gate, row):
        gates[gate] = "FAIL"
        time = row["time"] if row is not None else 0.0
        first[gate] = min(first.get(gate, time), time)

    if abort and abort.startswith("solver warning or nonfinite state"):
        fail("G01", trace[-1] if trace else None)
    if abort == "command limit":
        fail("G07", trace[-1] if trace else None)
    if not completed:
        for gate in ("G02", "G03", "G04", "G05", "G06", "G07"):
            gates[gate] = "FAIL"
        if abort and abort.startswith("contact eligibility"):
            fail("G02", trace[-1] if trace else None)
    interstep_clearance = None
    if config["envelopes"]:
        interpolation = mujoco.MjData(model)
        displacement = np.zeros(model.nv)
        for previous, row in zip(trace[:-1], trace[1:]):
            if row["phase"] < 0:
                continue
            mujoco.mj_differentiatePos(model, displacement, 1, previous["qpos"], row["qpos"])
            interpolation.qpos[:] = previous["qpos"]
            mujoco.mj_integratePos(model, interpolation.qpos, displacement, 0.5)
            mujoco.mj_kinematics(model, interpolation)
            clearance = prohibited_clearance(model, interpolation)
            interstep_clearance = clearance if interstep_clearance is None else min(interstep_clearance, clearance)
            if clearance < 0.005:
                fail("G08", {"time": (row["time"] + previous["time"]) / 2})
    else:
        gates["G08"] = "NOT RUN"

    anchors = trace[len(trace) - len(operation) - 1]["foot_center"][:, :2].copy() if operation else np.zeros((6, 2))
    slip = np.zeros(6)
    swinging = np.zeros(6, dtype=bool)
    worst_slip = worst_drift = 0.0
    worst_margin = min(operation, key=lambda row: -np.inf if row["margin"] is None else row["margin"],
                       default=None)
    mid = {}
    awaiting_anchor = np.zeros(6, dtype=bool)
    for row in operation:
        swing = row["swing"]
        stance = np.arange(6) != swing - 1
        if swing and np.count_nonzero(row["eligible"] & stance) < 5:
            fail("G02", row)
        if row["margin"] is None or row["margin"] < 0.10:
            fail("G03", row)
        awaiting_anchor |= swinging & stance
        just_landed = awaiting_anchor & stance & (row["normal"] >= config["contact_threshold_N"])
        anchors[just_landed] = row["foot_center"][just_landed, :2]
        slip[just_landed] = 0
        awaiting_anchor[just_landed] = False
        swinging = ~stance
        tracked = stance & ~awaiting_anchor
        slip[tracked] += row["slip_speed"][tracked] * config["timestep"]
        drift = np.linalg.norm(row["foot_center"][:, :2] - anchors, axis=1)
        worst_slip = max(worst_slip, float(slip[tracked].max(initial=0)))
        worst_drift = max(worst_drift, float(drift[tracked].max(initial=0)))
        if worst_slip > 0.005 or worst_drift > 0.005:
            fail("G04", row)
        if swing:
            fraction = row["fraction"]
            if AIRBORNE_FRACTION[0] <= fraction <= AIRBORNE_FRACTION[1] and row["touching"][swing - 1]:
                fail("G05", row)
            if abs(fraction - 0.5) <= config["timestep"] / (2 * SWING_S):
                mid[swing] = float(row["sole"][swing - 1])
                if mid[swing] < 0.020:
                    fail("G05", row)
        if row["prohibited"] or config["envelopes"] and row["clearance"] < 0.005:
            if config["envelopes"]:
                fail("G08", row)

    for phase, swing in enumerate(ORDER):
        transfers = [row for row in operation if row["phase"] == phase and row["swing"] == 0]
        if transfers and not transfers[-1]["eligible"][swing - 1]:
            fail("G05", transfers[-1])
    if abort and abort.startswith("contact eligibility"):
        fail("G05", trace[-1])
    ranges = model.jnt_range[1:]
    joint_tolerance = 1e-6
    for row in trace:
        q = row["qpos"][7:]
        if (np.any(q < ranges[:, 0] - joint_tolerance)
                or np.any(q > ranges[:, 1] + joint_tolerance)
                or np.any(np.abs(row["effort"]) > model.actuator_forcerange[:, 1] + joint_tolerance)):
            fail("G07", row)

    terminal = {}
    if operation:
        initial = trace[len(trace) - len(operation) - 1]
        end = trace[-1]
        delta = end["qpos"][:3] - initial["qpos"][:3]
        angle = Rotation.from_quat(end["qpos"][3:7], scalar_first=True).as_euler("xyz", degrees=True)
        linear = float(np.linalg.norm(end["qvel"][:3]))
        angular = float(np.linalg.norm(end["qvel"][3:6]))
        height_error = float(end["qpos"][2] - 0.83)
        terminal = dict(displacement_m=delta.tolist(), attitude_deg=angle.tolist(),
                        height_error_m=height_error, linear_speed_m_s=linear, angular_speed_rad_s=angular)
        if not (0.020 <= delta[0] <= 0.030 and abs(delta[1]) <= 0.005
                and np.max(np.abs(angle)) <= 2 and abs(height_error) <= 0.010
                and linear <= 0.01 and angular <= 0.02):
            fail("G06", end)

    efforts = np.array([row["effort"] for row in trace])
    powers = np.array([row["power"] for row in trace])
    yaw = [model.actuator(f"trial_yaw{i}").id for i in range(3, 7)]
    metrics = dict(
        worst_margin_m=None if worst_margin is None else worst_margin["margin"],
        worst_margin_time_s=None if worst_margin is None else worst_margin["time"],
        worst_margin_support=[] if worst_margin is None else (np.flatnonzero(worst_margin["eligible"]) + 1).tolist(),
        max_stance_slip_m=worst_slip, max_stance_drift_m=worst_drift, mid_swing_clearance_m=mid,
        terminal=terminal, peak_normal_force_N=float(max((row["normal"].max() for row in trace), default=0)),
        peak_effort=np.max(np.abs(efforts), axis=0).tolist() if trace else [],
        rms_effort=np.sqrt(np.mean(efforts**2, axis=0)).tolist() if trace else [],
        peak_numerical_utilization=np.max(np.abs(efforts) / model.actuator_forcerange[:, 1], axis=0).tolist() if trace else [],
        peak_yaw_angle_rad=np.max(np.abs([row["qpos"][model.jnt_qposadr[model.actuator_trnid[yaw, 0]]]
                                         for row in trace]), axis=0).tolist() if trace else [],
        peak_yaw_speed_rad_s=np.max(np.abs([row["qvel"][model.jnt_dofadr[model.actuator_trnid[yaw, 0]]]
                                            for row in trace]), axis=0).tolist() if trace else [],
        yaw_absolute_work_J=(np.sum(np.abs(powers[:, yaw]), axis=0) * config["timestep"]).tolist() if trace else [],
        minimum_prohibited_clearance_m=min((row["clearance"] for row in operation), default=None) if config["envelopes"] else None,
        minimum_interstep_clearance_m=interstep_clearance,
        peak_friction_utilization=max((float(np.max(np.divide(
            np.linalg.norm(row["forces"][:, :2], axis=1), row["normal"] * config["friction"],
            out=np.zeros(6), where=row["normal"] > 0))) for row in trace), default=0.0),
        first_failure_s=first,
    )
    return dict(config=config, gates=gates, metrics=metrics, completed=completed, abort=abort,
                step_count=len(trace))


def compare(first, second):
    a, b = first["metrics"], second["metrics"]
    if not a["terminal"] or not b["terminal"] or None in (a["worst_margin_m"], b["worst_margin_m"]):
        return dict(pass_within_tolerance=False, x_delta_m=None, margin_delta_m=None)
    x = abs(a["terminal"]["displacement_m"][0] - b["terminal"]["displacement_m"][0])
    margin = abs(a["worst_margin_m"] - b["worst_margin_m"])
    return dict(pass_within_tolerance=bool(x <= 0.002 and margin <= 0.005
                                         and first["gates"] == second["gates"]),
                x_delta_m=x, margin_delta_m=margin,
                peak_normal_delta_N=abs(a["peak_normal_force_N"] - b["peak_normal_force_N"]))


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--out", type=Path, required=True, help="new directory for traces and summary")
    args = parser.parse_args()
    args.out.mkdir(parents=True, exist_ok=False)
    targets = benchmark_targets()
    np.save(args.out / "planner_targets.npy", targets)
    commit = subprocess.run(["git", "rev-parse", "HEAD"], capture_output=True, text=True).stdout.strip()
    dirty = bool(subprocess.run(["git", "status", "--porcelain"], capture_output=True, text=True).stdout)
    cases = {}
    for name, dt, envelopes in (("2ms", 0.002, False), ("2ms-repeat", 0.002, False),
                                ("1ms", 0.001, False), ("0.5ms", 0.0005, False),
                                ("2ms-envelopes", 0.002, True), ("1ms-envelopes", 0.001, True),
                                ("0.5ms-envelopes", 0.0005, True)):
        model, trace, config, abort = replay(targets, dt, envelopes)
        config.update(commit=commit or None, dirty_worktree=dirty)
        case = summarize(model, trace, config, abort)
        cases[name] = case
        raw = {key: np.array([np.nan if row[key] is None else row[key] for row in trace])
               for key in trace[0]} if trace else {}
        np.savez_compressed(args.out / f"{name}.npz", **raw)
        print(name, case["gates"], f"abort={abort}", flush=True)
    convergence = compare(cases["1ms"], cases["0.5ms"])
    convergence["pass_within_tolerance"] &= cases["2ms"]["gates"] == cases["1ms"]["gates"]
    repeat = compare(cases["2ms"], cases["2ms-repeat"])
    report = dict(cases=cases, G10=convergence, G12=repeat,
                  envelope_refinement=compare(cases["1ms-envelopes"], cases["0.5ms-envelopes"]))
    (args.out / "summary.json").write_text(json.dumps(report, indent=2, allow_nan=False) + "\n")


if __name__ == "__main__":
    main()
