# System requirements — concept v0.3

Status: proposed formalization for maintainer review; established project intent is distinguished from new hypotheses. Source: [AGENTS.md](../AGENTS.md), [architecture review](architecture.md), [implementation evidence](status.md). These are research requirements, not clinical or regulatory approval criteria.

## Classification

A = previously agreed project constraint or design goal; H = hypothesis/provisional engineering decision; D = deferred scope. Agreed does not mean implemented or verified. The numeric M1 screening thresholds in [verification-m1.md](verification-m1.md) are proposed, except the previously agreed 0.10 m nominal geometric margin. Changes to agreed requirements require a reviewed ADR. Evidence is tracked by milestone; unresolved items remain open.

| ID | Class | Requirement / hypothesis | Verification |
|---|---|---|---|
| SYS-01 | A | Six robotic ground contacts; two biological legs may contribute, but guaranteed support must not depend on them. | M1 geometry/contact; M3 dummy |
| SYS-02 | A | Robot supports its own mass at all operating times; no unassisted patient walking while wearing it. | M1 load balance; M3 |
| SYS-03 | A | Variable patient weight unloading, up to full weight support as a design goal; no upper-body strength required. | M3/M4 dummy |
| SYS-04 | A | Pelvic chassis and distributed compliant suspension; upper-body retention must address unconscious collapse. No assumed transfer of industrial harness certification. | M3/M4/M7 |
| SYS-05 | A | Level indoor floors initially, including doors/corridors; approximate 60° frontal interaction sector unobstructed. Define its origin, height and swept volumes before claiming clearance. | M1 geometry; M3 anthropometry |
| SYS-06 | A | Variable wide/standard/narrow stance. | M1 |
| SYS-07 | A | Quasi-static wave gait, one robotic limb in swing at a time, nominal signed static margin >= 0.10 m about combined CoM using verified robotic contacts only. | M1 G02/G03 |
| SYS-08 | A | Posterior extension for anticipatory recovery; all directions of collapse must be addressed. Never credit unplanted feet or extension of planted feet as enlarged hull. | M4 |
| SYS-09 | A | Independent mechanical load retention on power loss; retained support or controlled descent and caregiver alert are design goals, not implemented mechanisms. | M4/M7 |
| SYS-10 | A | Simulation-first; no human testing or clinical claims from simulation. Physical work starts with instrumented dummies, independent fall protection and professional review. No identifiable patient data. | All stages |
| SYS-11 | A | Open research and reproducible artifacts; disclose negative results; separate simulator ground truth from controller observations. | M1/M2 onward |
| SYS-12 | H | Reference topology: 1/2 anterior yaw-pitch-knee; 3/4 central RP; 5/6 posterior oblique RP; 14 powered locomotion DOF. Preserve as reference, not an immutable actuator ceiling. | M1 comparison |
| SYS-13 | H | Passive, lockable or powered yaw reorientation may resolve planted-foot incompatibility; none selected yet. | M1 ADR-0004 |
| SYS-14 | H | Predictive capture-point margin of 0.10 m is a diagnostic hypothesis, not a sufficient safety rule or clinical threshold. | M2/M4 |
| SYS-15 | H | 2 kg per limb aspiration; no hard mass limit. Establish real actuator, structural, thermal, power and cost budgets later. | M7 |
| SYS-16 | D | Stairs, outdoor terrain, autonomous transport while fully suspended, final CAD and human trials outside initial scope. | Future review |
| SYS-17 | H | Clinical interface force, pressure, joint loading and motion limits TBD from qualified evidence; no numeric medical thresholds assumed. | M3/M4/M7 |

## Operating modes

Assisted standing, assisted ambulation, fully supported stationary posture, emergency retained support and controlled sitting are intended modes, not demonstrated capabilities. Unassisted ambulation wearing the machine is excluded. Autonomous transportation of a fully suspended person is deferred. Transition guards and permitted contact states require later verification.

## Conventions and traceability

SI units; +x forward, +y left, +z up; leg pairs 1/2 anterior, 3/4 central, 5/6 posterior (left/right). Central row aligns with the frontal/shoulder plane in plan view, not at shoulder height. The combined patient-machine CoM, contact persistence, friction, attainable force distribution, joint limits and swept volumes matter. A geometric margin alone cannot establish recoverability.

Use requirement IDs in issues, experiments and ADRs. Keep status/evidence in [status.md](status.md); never silently change acceptance thresholds after observing results. See [roadmap](roadmap.md) and [ADR index](adr/README.md).
