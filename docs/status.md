# Implementation status

The v0.1 MJCF uses world axes +x forward, +y left and +z up. The pelvis
starts 0.84 m above the floor, with nominal foot clearance of 0.01 m.
Pairs 1/2, 3/4 and 5/6 are anterior, central and posterior. Anterior
limbs use yaw, pitch and knee hinges. The four RP limbs rotate within
fixed vertical planes oriented at ±1.57 rad for the central pair
and ±2.2 rad for the posterior pair, measured from forward. Their sliders
run along the lower links.

The chassis is a 12 kg box. The default 30 kg payload is rigidly attached
0.24 m above the pelvic frame. Changing payload mass recompiles the
combined body mass, inertia and CoM. A zero payload removes the box.
Each limb has 1.2 kg and 0.9 kg capsule links and a 0.2 kg spherical foot.
MuJoCo computes inertias from the specified masses and solid primitive
shapes. The links are visual and inertial proxies with collisions disabled.
The foot-ground sliding friction coefficient is 0.8. Spherical feet
permit rolling and supply no modeled torsional contact resistance.

Position servos use zero nominal targets, with ±0.6 rad/±180 Nm hinge
limits and ±0.22 m/±600 N slide limits. These values and the damping,
armature, geometry and masses are placeholders. The fixed-pose servo
has no sensor-driven feedback outside MuJoCo's joint position actuators.
The MJCF exposes six touch sensors and a pelvic gyro. Simulator-only
diagnostics use combined subtree CoM and foot-floor contacts above
0.001 N. The sample is instantaneous. Future controllers should receive
explicit sensor observations and send actuator commands through a
separate interface.

## Verification

The deterministic smoke scenario starts at the nominal pose with zero
velocity, uses no random seed or applied disturbance, and runs for
1,500 steps at 2 ms each. It checks solver warnings, finite states,
loaded feet, normal force balance, final pelvis speed and geometric
margin. It tests three rigid payloads. Normal force agreement is only
a vertical balance check for this scenario. The centered stance
comparison isolates the geometric effect of stance width.

Verified on x86-64 Ubuntu/WSL with Python 3.14.4 and MuJoCo 3.14.0.
`python -m pip check` passed and `python -m pytest -q` passed all 13 tests.
The viewer flag was checked through CLI help. The graphical viewer was
outside this headless verification.

`python -m exoskeleton.simulate --payload-kg MASS` produced these final
samples. Peak utilization here means the largest actuator fraction at the
final sample.

| Payload (kg) | Pelvis height (m) | Pelvis speed (m/s) | Static margin (m) | Actuator utilization |
| ---: | ---: | ---: | ---: | ---: |
| 0 | 0.8158 | 0.00090 | 0.5249 | 10.5% |
| 30 | 0.7932 | 0.00357 | 0.5455 | 27.9% |
| 75 | 0.7562 | 0.00863 | 0.5819 | 56.9% |

In the initial 1 s trial, the 30 and 75 kg cases exceeded the
0.01 m/s speed criterion at 0.01138 and 0.01964 m/s, respectively.
The fixed-pose test now samples at 3 s with the same criterion and model.
All six feet were loaded at the final sample for each payload. The
pelvis height loss under load warrants further analysis.

`python -m exoskeleton.compare_stances` reported worst centered swing
margins of 0.125 m and 0.201 m at stance widths of 0.30 m and 0.90 m,
respectively. These layouts model geometry independently of the MJCF.
Gait, disturbance recovery, mechanical retention and human loading
remain unverified.

## Planted-foot feasibility

Run `python -m exoskeleton.check_stance --forward-m 0.01`.
The starting configuration is the MJCF nominal pose, with idealized fixed
foot centers and no dynamics. The pelvis moves 10 mm along world +x
at fixed height, lateral position and orientation. Each limb gets a
bounded endpoint inverse-kinematics solve using its MJCF joint limits.
The position matching tolerance is 1 µm.

Each RP limb's plane translates with the pelvis. The absolute projection
of the chassis displacement onto that plane's unit normal is an exact
lower bound on the foot-center error at any allowable joint configuration.
At 10 mm it is 10.000 mm for legs 3/4 and 8.085 mm for legs 5/6.
The IK residuals match those bounds within tolerance. Both anterior
limbs match their targets. All six swing choices leave at least three
blocking RP limbs planted. With zero translation all six endpoints match.
The test suite includes these cases and invalid displacement inputs.
`python -m pytest -q` passed all 17 tests.

## Local coupled pelvis motion

The same command evaluates MuJoCo foot-center Jacobians at the nominal
pose. For each stance foot, it projects pelvis-induced velocity onto
the directions its limb joints cannot cancel. The null space of the
stacked constraints gives admissible instantaneous pelvis velocities.
The reported forward witness minimizes the velocity norm using a 1 m
characteristic length for angular rates, then scales forward speed to
0.01 m/s. The level check fixes height, roll and pitch and allows lateral
translation and yaw.

All six swing choices admit a local forward witness with +0.012658 rad/s
pitch about +y and zero lateral, vertical, roll and yaw rates to numerical
precision. The pitch cancels the 0.01 m/s forward center velocity at the
nominal foot-center height, 0.79 m below the pelvis origin. All six
choices block forward velocity in the level check. Tests reconstruct
limb rates and verify zero stance-foot velocity for each witness.
`python -m pytest -q` passed all 23 tests.

## Sampled finite stance motion

Run `python -m exoskeleton.trace_stance`. For each omitted leg, the
trace fixes the other five foot centers at their nominal world positions
and solves for pelvis pose and bounded joint positions at 5 mm intervals
from 0 to 100 mm. Each solve starts at the preceding solution with a
forward pitch increment based on nominal foot-center height. Results use
the 30 kg rigid payload for the combined CoM and a 1 µm position tolerance.

| Omitted leg | Advance (mm) | Final pitch (deg) | Minimum sampled static margin (m) |
| ---: | ---: | ---: | ---: |
| 1 | 100 | 7.688 | 0.138 |
| 2 | 100 | 7.695 | 0.128 |
| 3 | 100 | 6.563 | 0.408 |
| 4 | 100 | 6.556 | 0.408 |
| 5 | 100 | 6.782 | 0.292 |
| 6 | 100 | 6.777 | 0.292 |

All sampled poses matched within tolerance and joint limits. The scan
ended at 100 mm by design. The omitted leg has no clearance or placement
target. The static margins assume the five fixed centers are usable
contacts. Pose interpolation, collisions and force feasibility remain
unverified. `python -m pytest -q` passed all 30 tests.

At original heading and level attitude, each original planted RP foot
requires zero horizontal chassis translation along its plane normal.
Every pair of RP normals spans the horizontal plane. Thus preserving
any two original RP anchors prevents retaining forward displacement at
this reset attitude, even with a change in pelvis height. One replant
and a subsequent swing can release at most two of the four original RP
anchors, so this reset is blocked while making forward progress. This
result leaves open multi-step replants at tilted poses and level resets
at a different heading.

## Swing and replant screen

Run `python -m exoskeleton.check_replant`. The all-six-anchor variant of
the stance trace matched through 50 mm. The tested solver first missed
the foot tolerance at 55 mm. The swing analysis lowers the entire
configuration by the nominal 10 mm ground gap so the spherical feet
start tangent to the floor.

At the 50 mm pose, each RP leg matched a separate 21-sample swing arc
with 30 mm peak sole clearance and 20 mm of touchdown motion along
the intersection of its tilted leg plane and the ground-parallel
foot-center plane. The other five centers stayed fixed.

| RP leg | Forward touchdown displacement (mm) | Minimum sampled static margin (m) |
| ---: | ---: | ---: |
| 3 | 0.02 | 0.458 |
| 4 | 0.02 | 0.458 |
| 5 | 11.79 | 0.320 |
| 6 | 11.74 | 0.363 |

For a four-RP replant sequence at a single frozen tilted pelvis pose,
every new RP anchor must lie in both its tilted and reset leg planes
at ground contact. We intersected these planes for 10 sampled tilted
poses and four level forward advances (10, 25, 50 and 100 mm) at
nominal heading, lateral position and ground-adjusted height. None of
the 40 candidates had joint-limited endpoints at both poses. Even the
best candidate required at least one foot to move 4.55 km from its
original anchor. This distance comes from intersecting nearly parallel
plane traces and is far beyond the model's dimensions. Reordering steps
at the same frozen pelvis pose cannot change those candidate anchors.

These are kinematic samples with a 30 kg rigid payload. Floor clearance
applies to the spherical swing foot. Continuous motion, link clearance,
force feasibility and contact dynamics remain unverified.
`python -m pytest -q` passed all 33 tests.

## Moving-pelvis replant search

Run `python -m exoskeleton.search_replants`. The search starts with the
nominal configuration lowered until the spherical feet are tangent to
the floor. It tests the 12 posterior-first orders that replant each RP
foot once and a level finish 25 mm forward at 0°, +5° and −5° yaw.
The final lateral position and height equal the start. In each phase,
the optimizer holds the five stance centers at their phase-start
positions and prescribes the swing height at 25%, 50%, 75% and 100% of
the phase, including 30 mm of clearance at mid-swing and touchdown at
the end. Horizontal touchdown locations are free. The same 30 kg
rigid payload is used for geometric margins.

Joint ranges come from the MJCF. Pelvis displacement bounds in x, y
and z are [−0.05, 0.12], [−0.10, 0.10] and [−0.08, 0.08] m,
respectively. Rotation-vector components are bounded to ±0.20 rad.
The deterministic local solver uses one seed and up to 100 function
evaluations per candidate. A sampled pass requires no more than 1 µm
worst stance-center or swing-height error and at least 0.10 m sampled
geometric margin. The zero-travel control (5–6–3–4) passed.

| Final yaw | Baseline passes | Lowest worst foot error (mm) | Order |
| ---: | ---: | ---: | --- |
| 0° | 0/12 | 3.627 | 5–3–6–4 |
| +5° | 0/12 | 8.643 | 5–3–6–4 |
| −5° | 0/12 | 8.643 | 6–4–5–3 |

A temporary comparison model added one unactuated ±0.35 rad yaw
coordinate to each RP mount, leaving the baseline MJCF and its
actuators unchanged. With order 5–6–3–4 and final yaw 0°, the trial
matched the sampled 25 mm advance with a 0.292 m minimum geometric
margin and 1.14° peak mount yaw. Its worst foot error was below 1 µm.
The optimizer prescribes those yaw coordinates kinematically.
Whether passive joints can realize or restrain that motion under
load is open. All 35 tests passed.

## Refined yaw trial and static force screen

Run `python -m exoskeleton.check_yaw_trial`. The previous 5–6–3–4
candidate seeds a new solve with 16 samples per swing, for 65 poses
including the initial pose. All solved poses match within 1 µm and
the minimum geometric margin is 0.292 m. Plain joint and quaternion
interpolation between solved poses gives up to 20.60 µm stance drift
at the checked midpoints, exceeding the matching tolerance. At an
illustrative 2 s per swing, the largest sample-to-sample joint rates
are 0.2121 rad/s and 0.0237 m/s. These are secant rates. Hardware speed
limits and continuous peak rates have yet to be established.

At each pose, the static check balances gravity with five unilateral
point contacts at floor level and joint effort. Shared phase boundaries
are checked under both support sets, giving 68 cases. Contact force
uses an inscribed eight-ray Coulomb cone (µ = 0.8), with no contact
moments. Existing joint effort remains within the position servos'
static command and force limits. The linear program minimizes the
common absolute torque cap across the four trial yaw joints. Free
yaw works in 2 of 68 cases at the 1 µNm numerical threshold. All 68
cases are feasible with yaw effort, and the largest required cap is
0.1217 Nm. This is a lower bound for that sampled static model, without
inertia, speed-dependent limits, or a hardware sizing allowance.

MuJoCo reported zero unexpected collisions at the solved samples for
the enabled geoms. Limb link collisions are disabled in the source
model. Continuous collision clearance and verified contact remain open.
The baseline topology remains unchanged. All 36 tests passed.

## Roadmap

| Stage | Status |
| --- | --- |
| Simulation baseline | Complete. Fixed-pose dummy loads, geometry, viewer command and headless tests are in place. |
| Planted-foot feasibility | Initial investigation complete. Pure forward translation is blocked with baseline RP stance; pitched finite samples are possible. |
| First wave gait | In progress. No sampled level-reset candidate passed in the bounded baseline search. The experimental yaw model produced a sampled sequence and passed the static screen with yaw effort. |
| Collapse and power loss | Pending mechanical feasibility. Passive dummy, harness and independent retention remain future work. |

Next, construct a contact-constrained trajectory and test a yaw-capable
control or retention policy in MuJoCo dynamics. Check stance slip,
realized swing clearance, contact transitions, forces and joint effort.
Add limb collision envelopes before claiming clearance. Compare these
results against reorientation alternatives before changing the baseline
topology. Defer RL, musculoskeletal integration and CAD pending
mechanical verification.

## M1 forward dynamics checkpoint

The M1 branch implements variants A/B/C/D and free yaw, preserving the
original reference XML. The first powered D replay completed at all
three protocol timesteps and failed slip, swing clearance and terminal
height. Primitive collision checks passed on that attempted motion.
See the [versioned M1 report](m1-powered-yaw.md) for reproduction,
negative results and the next control experiment. M1 remains open.

## Issue #5 load-aware benchmark

Load-aware standing held the powered D benchmark within 0.060 mm
of the intended height. All six independent lifts and the
collision-enabled 25 mm partial advance passed applicable gates,
including the payload/friction/narrow-stance matrix. Full-cycle
repeatability G09 remains open. See the [control report](m1-load-aware-control.md)
for raw-trace commands, model limits and results.
