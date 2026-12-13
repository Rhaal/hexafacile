# Engineering roadmap

Proposed sequence for review, not a schedule or clinical development commitment. See [requirements](requirements.md), [M1 verification](verification-m1.md), [status](status.md) and [ADRs](adr/README.md).

| Milestone | Scope | Exit evidence |
|---|---|---|
| M0 — Abstract simulation | Complete per repository status: rigid payload, 14-actuator reference, static diagnostics, IK and smoke tests. | Reproducible baseline; 36 tests reported at review snapshot, not independently rerun. |
| M1 — Mechanical locomotion | In progress. The [load-aware powered benchmark](m1-load-aware-control.md) passed the partial-advance screens and sensitivity matrix. The [first powered replay](m1-powered-yaw.md) remains the failed control. Fixed, compliant, lockable, powered yaw; active benchmark first; continuous trajectory, actual forward dynamics, collision geometry, repeated cycles, payload/friction/narrow-stance cases. | All mandatory M1 gates pass for a candidate in its declared envelope; comparative evidence and reviewed topology ADR. Failure is a valid research outcome but not a gate pass. |
| M2 — Control architecture | Observation/command interface, estimator, contact-force allocation, supervisor, bounded commands, latency and faults. | Controller does not read privileged state; repeat M1 gates through interface; documented safety limits and fallback assumptions. |
| M3 — Passive human dummy | Articulated torso, pelvis, head and limbs, compliant distributed suspension and retention; no human data. | Calibratable inertial and passive-joint assumptions; loads and motion reported, unknown biomedical limits explicit. |
| M4 — Collapse and disturbances | Support loss, lateral/anterior/posterior collapse, blocked recovery, actuator/sensor/power faults, controlled retention/descent. | Predeclared scenario and failure-envelope report; simulated mechanical retention modeled; unresolved clinical limits block human claims. |
| M5 — Musculoskeletal model | Evaluate MyoSuite/MyoAssist/OpenSim and impairment proxies; review asset licenses. | Validate conversion and human-device interactions against reference models; document model limits. |
| M6 — Optimization and independent verification | MPC and optional learning constrained by independent supervisor; holdout cases, cross-engine checks. | No regression of earlier gates; reproducible comparisons, failures and model uncertainties. |
| M7 — Physical engineering and calibration | Component sizing, CAD, structural analysis, hardware-in-loop, instrumented dummy rigs with independent fall protection. | Professional review, calibrated model, physical measurements and risk assessment. No human trials authorized by this roadmap. |

## Workflow

Use separate branches and PRs. Each engineering issue states hypothesis, dependencies, requirement IDs, method, acceptance criteria and evidence location. Record negative results in status or versioned reports; preserve configurations, seeds, traces and model commits. Review decisions with ADRs; change thresholds prospectively with rationale. Establish headless CI before relying on regression results. Project software uses Apache License 2.0. Hardware licensing remains open for maintainer review. Do not merge this governance proposal automatically.
