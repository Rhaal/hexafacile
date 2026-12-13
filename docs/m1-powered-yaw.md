# M1 powered-yaw benchmark

Requirements SYS-02, SYS-05–07 and SYS-11–13. Evidence for
[#4](https://github.com/Rhaal/hexafacile/issues/4),
[#5](https://github.com/Rhaal/hexafacile/issues/5) and
[#6](https://github.com/Rhaal/hexafacile/issues/6).
[#3](https://github.com/Rhaal/hexafacile/issues/3) tracks headless CI separately.
The gate thresholds are those of the [M1 protocol](verification-m1.md).

## Models

The A reference uses the original 14-actuator XML. The variant builder
shares the same body geometry, mass and inertia. B adds four bounded
yaw coordinates with configurable springs and dampers (5 Nm/rad and
0.5 Nm·s/rad by default). C uses four yaw coordinates with a commanded
finite-effort lock. The lock captures the current angle, ramps in and
out over 50 ms and applies up to 20 Nm through explicit generalized
forces. It models compliant holding and release. It has no hardware
retention, power-loss or energy model. D adds four position actuators
(18 total), with ±0.35 rad command and joint range, 80 Nm/rad gain,
8 Nm·s/rad velocity gain and ±20 Nm numerical effort. The free control
has four unpowered and undamped yaw coordinates. The yaw axes inherit
the 0.02 armature from the model. The replay exercises D only.

The optional collision model uses the existing 25 mm capsule radii,
40 mm spherical feet, chassis box and rigid payload box. Explicit
MuJoCo contact pairs enable cross-limb contacts between any two limb
primitives, link–floor, chassis–distal link/foot and payload–limb.
Foot–floor is intended. Same-limb pairs and chassis–proximal mount
pairs are excluded as connected geometry. The fixed chassis–payload
pair shares a rigid body. These primitives describe the simulator
only and do not represent a person, harness or packaging envelope.

## Reproduce

From the repository root in the project virtual environment, run:

```sh
python -m pip check
python -m pytest -q
python -m exoskeleton.m1_replay --out m1-results
```

The output path must be new. It receives the sampled planner poses,
a compressed trace for each timestep and envelope case, and a JSON
summary with the source commit, model and target hashes, solver
settings, versions and gates. Traces include actual qpos/qvel, efforts,
commands, external loads, per-foot contact force and slip speed,
eligibility, margin and collision diagnostics. Missing contacts are
represented by NaN coordinates in the raw arrays; a missing valid
hull fails G03. The seed is deterministic and uses no RNG.

Replay starts from the MJCF default pose and settles dynamically for
3 s. Four 2 s swings are commanded in order 5–6–3–4, with 0.25 s
transfer holds and a 3 s final hold. Targets use phase-eased linear
joint interpolation from the existing 25 mm planner. The eligibility
guard is a simulator-side diagnostic interlock. No state resets,
base forcing or pose constraints are used during the integration.
The contact exclusion window for G05 is the middle half of each
commanded swing; the midpoint clearance and end-of-transfer load are
checked separately. For G08 the code also checks each interpolated
integration midpoint. Finer timesteps and those midpoint checks
sample between the coarse endpoints; they provide no continuous
clearance bound.

## Results

The clean run used implementation commit `804c2d9`, Python 3.14.4,
MuJoCo 3.14.0, NumPy 2.4.1 and SciPy 1.17.0. All seven replays
completed. All failed G04, G05 and G06. Enabling the documented
primitive collision pairs did not change those outcomes.
`pip check` passed and all 45 tests passed.

| Gate | Decision for this D replay | Evidence |
| --- | --- | --- |
| G01 | PASS | Controls-only integration, zero solver warnings, no external loads or hidden base forces. |
| G02 | PASS | Five required stance feet stayed eligible at 2.737 N and 20 ms persistence. |
| G03 | PASS | Worst actual loaded-contact margin 0.52345 m at 2 ms. The commanded swing feet remained loaded, which contributes to this measured margin and fails G05. |
| G04 | FAIL | First failure at 3.710 s. Maximum stance slip 33.99 mm and drift 15.07 mm, each above 5 mm. |
| G05 | FAIL | First failure at 3.500 s. Mid-swing sole heights for 5–6–3–4 were −0.654, −0.646, −0.494 and −0.487 mm. Negative heights are contact penetration in the model. |
| G06 | FAIL | At 15.000 s, settled travel was +22.77 mm forward and +0.92 mm laterally. The pelvis was 41.52 mm below the declared 0.830 m terminal height. |
| G07 | PASS | No joint-range, command or numerical effort exceedance. Peak effort utilization about 36.3% of the numerical caps. Physical continuous effort and speed limits are undefined. |
| G08 | PASS with envelopes; NOT RUN without | Zero prohibited contacts in the failed motion. Minimum designated clearance 14.04 mm at integration endpoints and tested midpoints at all three timesteps. |
| G09 | NOT RUN | No full six-leg cycle or repeated gait. |
| G10 | PASS | Refined runs agreed on gate outcomes. Between 1 and 0.5 ms, terminal x differed by 0.129 mm and minimum margin by 0.0004 mm. Peak normal force differed by 11.46 N (496.17 to 507.63 N, including settling). |
| G11 | NOT RUN | Narrow stance and person envelope are outside this run. |
| G12 | PASS | Both 2 ms trace arrays were exactly equal, including the missing-contact mask. The replay writes per-case results, hashes and settings. |

Offline eligibility sensitivity on `2ms.npz` multiplies the weight-based
force cutoff by 0.5, 1 or 2 (keeping the 1 N floor), and recomputes
consecutive eligible time at 10, 20 and 40 ms. Recomputing CoM from
logged poses and the support hull from logged `contact_xy`, all nine
combinations retained the five required stance feet and the 0.52345 m
minimum margin. This measures the recorded replay only.

At 2 ms, measured peak yaw across mounts was 0.02353 rad, peak yaw
speed 0.4086 rad/s and peak yaw torque 3.615 Nm. Summed absolute
yaw mechanical work across the four mounts was 0.293 J, including
settling. Electrical energy and hardware motor sizing remain open.

The initial diagnostic run before midpoint clearance and touchdown
anchor accounting also failed G04–G06 at all timesteps. The clean
run above supersedes its reported metrics and retains the same gate
decisions. The open-loop replay settled near 0.792 m before the first
swing and ended near 0.788 m; the planned ground-tangent pose was
0.830 m. The tracking mismatch is larger than the prescribed 30 mm
swing lift. The measured forward advance is therefore evidence of
a sliding replay, not a verified step sequence. An effort-aware
trajectory and swing-clearance controller around the realized settled
state are the next experiments for #5. Re-run #6 on a replay that
actually lifts the feet, plus the narrow-stance sweep. Run B/C and
free comparative dynamics only after establishing a usable D
benchmark or declaring its failure envelope. No topology was chosen.
