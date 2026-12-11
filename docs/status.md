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

## Next steps

Analyze the fixed-contact stance Jacobian and check reachability across
planned single-foot swing and chassis displacement. Evaluate friction,
actuator feasibility and slip throughout candidate motions. Model
collision envelopes before evaluating doors or the forward sector.
Build a passive articulated dummy and explicitly model hardware load
retention before assessing collapse or power loss. Defer RL,
musculoskeletal integration and CAD pending mechanical verification.
