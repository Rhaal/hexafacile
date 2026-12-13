# M1 load-aware standing and swing control

Issue [#5](https://github.com/Rhaal/hexafacile/issues/5), from
`3a60c7b`. This experiment uses powered variant D and the existing
collision envelopes. The 14-actuator reference and D mechanics use
the same MJCF geometry, mass, inertia, actuator gains and limits as
the preceding study. The [failed open-loop replay](m1-powered-yaw.md)
remains runnable and is tested as a negative control.

## Method

The physical simulation is initialized at a ground-tangent pose and
then integrated under actuator controls, including the 3 s standing
settle. The chassis target is 0.830 m with level attitude. The
controller observes idealized joint encoders, base pose and velocity
from an ideal state estimator. The scheduler uses separate MuJoCo
touch sensor signals. These ideal observations are supplied from
simulation and do not establish estimator feasibility on hardware.
Actual contact positions, contact forces, slip, combined CoM,
collision distances and eligible support are evaluated separately.

The controller computes damped foot task accelerations and desired
base accelerations for height, roll and pitch, with horizontal and
yaw tracking. It evaluates model inertia, bias and passive torque.
For each planned support set it solves the unactuated six-axis base
balance for point forces at the floor. The regular allocation starts
from a weighted vertical load split and projects to the required base
wrench. If this violates unilateral, friction or realizable servo
bounds it solves a deterministic constrained linear program with
an inscribed friction pyramid and minimizes departure from the
preferred distribution. Unload ramps down the allowed normal load.
The inverse-dynamics residual gives the actuated joint effort. The
existing position-servo law converts this effort to position commands
using observed joint position and speed and retains its command and
force limits. No computed force is applied directly to the base or
feet. The controller's point-force prediction is a model calculation.
Actual MuJoCo contact forces and joint effort are logged separately.
The approximation omits Jacobian-rate terms and contact compliance
in the force calculation. Physical speed and continuous torque limits
remain undefined.

Each separate stationary run unloads one foot over 0.35 s, lifts
over 0.65 s, holds for 2 s, lowers over 0.65 s and verifies touchdown
during a 0.50 s load-transfer window. Each remaining foot must have
qualified touch before unloading and throughout the swing. The
unloaded leg must drop below the threshold before lift, and touchdown
requires 20 ms of qualified touch. Evaluation independently checks the
actual contact forces and eligibility. Target lift is 30 mm. The lift
screen requires 20 mm or more throughout the hold, at least 0.10 m
margin, 5 mm or less of stance slip and center drift, no modeled
prohibited contacts, and verified touchdown.

The forward test starts only after all stationary lifts pass. It
preserves the prior 5–6–3–4 touchdown displacements and chassis motion
as relative targets, shifted to the observed controlled equilibrium.
During each swing, the stance feet target fixed anchors. Newly planted
targets are recovered with encoder and pose kinematics after verified
touchdown. The 2 s forward swing contains lift, hold and lower, plus
separate unload and transfer windows. Each trial ends with a 3 s
settle. It remains a four-leg partial advance.

The narrow cases move each foot center 120 mm inward before the
simulation starts and solve the corresponding initial joint pose.
For RP legs the target also moves along the leg plane in x. The
nominal foot-center span changes from 1.660 m to 1.420 m. G11 uses
a declared 1.60 m straight corridor and a provisional 0.60 m
person-width proxy centered on the pelvis. Corridor walls are
evaluated as lateral geometric clearances. The trace bounds the
feet, limb capsules, chassis, payload and proxy. This geometry is
illustrative and does not establish a clinical passage width.

## Reproduce

```sh
python -m pip check
python -m pytest -q
python -m exoskeleton.m1_replay --out m1-failed-replay
python -m exoskeleton.m1_controlled --out m1-controlled-results
```

The controlled command saves each trace as NPZ, the planner targets
as NPY and summaries as JSON. It records source, model and target
hashes, package versions, settings, per-step actuator controls and
efforts, planned and observed forces, solver residuals, support,
slip, clearances and measured motion. No random seed is used.

## Results

Implementation `018fe5c`, MuJoCo 3.14.0, Python 3.14.4, NumPy 2.4.1
and SciPy 1.17.0. All 48 tests passed, including the previous
open-loop swing-failure regression.

The 30 kg chassis settled at 0.829940 m, 0.060 mm below the
target, with roughly 0.014° pitch. Maximum roll or pitch in the
stationary experiments was 0.154°. There was no command clipping or
numerical actuator saturation. Peak effort utilization across the
stationary experiments was 54.5%. All six experiments passed with
verified touchdown and zero prohibited contacts.

| Stationary leg | Min. clearance over 2 s hold (mm) | Max. stance slip (mm) | Min. actual margin (m) |
| ---: | ---: | ---: | ---: |
| 1 | 29.84 | 1.264 | 0.277 |
| 2 | 29.84 | 1.264 | 0.277 |
| 3 | 29.98 | 0.738 | 0.509 |
| 4 | 29.98 | 0.738 | 0.509 |
| 5 | 29.96 | 0.702 | 0.292 |
| 6 | 29.96 | 0.702 | 0.292 |

### Forward gate evaluation

| Gate | Decision | Evidence |
| --- | --- | --- |
| G01 | PASS | Finite forward dynamics, no solver warnings, no external generalized or body loads. |
| G02 | PASS | At least five eligible stance contacts throughout the four swings. |
| G03 | PASS | Minimum nominal margin 0.29253 m at 3.422 s at 2 ms, with feet 1/2/3/4/6 eligible. |
| G04 | PASS | Nominal worst stance slip 4.050 mm and drift 1.626 mm. |
| G05 | PASS | Mid-swing clearance 30.08–30.13 mm. Touchdown and load transfer verified for all four swings. |
| G06 | PASS | +24.933 mm forward, +0.0067 mm lateral, −0.419 mm error from the 0.830 m reference, +0.062° pitch, linear speed 0.000025 m/s and angular speed 0.000083 rad/s. |
| G07 | PASS | No joint-range, command or modeled effort exceedance. Numerical peak effort 54.6% of caps. Physical continuous effort and rate limits are undefined. |
| G08 | PASS | Zero prohibited contacts. Nominal minimum clearance at integration endpoints and tested midpoints 13.66 mm. Repeated at 1 and 0.5 ms. The midpoint interpolation is a refinement and does not bound continuous clearance. |
| G09 | NOT RUN | This is a four-leg partial advance. A repeatable six-leg cycle and 10 consecutive cycles remain separate work. |
| G10 | PASS | Gate outcomes agreed at 2, 1 and 0.5 ms. Between refined runs, final x differed by 0.00032 mm, minimum margin by 0.035 mm and peak normal force by 0.0042 N. |
| G11 | PASS in narrow scenarios; NOT RUN for nominal | The 1.60 m illustrative corridor retained at least 49.7 mm per side throughout the six narrow runs. The minimum nominally eligible five-foot margin across these runs was 0.2556 m. |
| G12 | PASS | The duplicated 2 ms nominal replay reproduced terminal x, margin and peak normal load exactly. Model, controller, trajectory and source identifiers accompany raw traces. |

At nominal 2 ms the allocation's peak predicted per-foot normal load
was 163.40 N and the measured peak was 163.16 N. Peaks may occur at
different feet or times. The worst inverse-dynamics residual component
was below 2 × 10⁻¹² in generalized force units. It is the
residual of the allocator's model equation, independent of actual
tracking error. The raw traces contain peak/RMS actuator effort
inputs, yaw motion, power, and per-foot forces. Recomputing nominal
eligibility from logged force and contact coordinates at 0.5×, 1× and
2× the nominal weight-based threshold (with the 1 N floor), and 10, 20
and 40 ms persistence, left five required feet eligible and the same
minimum margin for all nine combinations.

### Payload, friction and stance sensitivity

All 12 cases at 2 ms passed G01–G08. The six cases with narrow
geometry also passed G11 under the declared assumptions. The table
lists maximum stance slip. Values are in millimetres.

| Payload (kg) | Standard μ=0.4 | Standard μ=0.8 | Narrow μ=0.4 | Narrow μ=0.8 |
| ---: | ---: | ---: | ---: | ---: |
| 0 | 3.660 | 3.970 | 1.902 | 2.009 |
| 30 | 3.619 | 4.050 | 1.586 | 1.647 |
| 75 | 4.071 | 4.692 | 1.970 | 1.977 |

The 75 kg standard case at μ=0.8 leaves only 0.308 mm of measured
slip allowance. The test matrix uses deterministic contact, rigid
loads, a known flat floor and ideal observations. The previous
open-loop experiment remains a recorded failure at all timesteps.
No new nominal or sensitivity failure occurred in this experiment.

M1 remains open for G09 and architecture review. Next, construct a
full six-leg cycle that restores relative foot layout, then run ten
consecutive cycles without state resets. Keep the yaw variant
experimental. Passive yaw optimization, musculoskeletal integration
and reinforcement learning remain deferred.
