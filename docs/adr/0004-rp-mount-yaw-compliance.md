# ADR-0004 — RP mount yaw alternatives

Status: Proposed; no architecture selected. Recorded 2026-12-13. SYS-12–13.

## Evidence

The fixed-plane reference blocks level forward translation with multiple original RP contacts. A sampled yaw-capable 25 mm partial advance (30 kg payload, order 5–6–3–4) attained 0.292 m minimum geometric margin and 1.14° peak yaw. Static screen: free yaw feasible in 2/68 cases; all 68 feasible with yaw effort, maximum minimized cap 0.1217 Nm. Interpolation drift up to 20.60 µm; disabled link collisions; no forward-dynamics validation. See [status](../status.md). Peak angle and torque need not coincide. The torque cap is a sampled static lower bound, not a component rating.

## Alternatives

- A: fixed-plane reference, 14 powered axes.
- B: four passive spring-damper yaw coordinates, 14 powered axes; evaluate torque law, range, damping, preload and load-dependent behavior.
- C: switchable/lockable yaw, 14 powered locomotion axes plus lock mechanisms; model timing, release, holding and failure.
- D: four powered yaw coordinates, 18 powered axes; benchmark full authority first.
- Free yaw: negative control, not assumed viable.

## Proposed experiment

Build D and execute contact-constrained partial advance through forward dynamics; then full repeated cycle. Add collision envelopes and evaluate identical cases for A/B/C, including stiffness/damping sweeps and lock transitions. Document actual loads, slip, workspace, energy, control complexity and fault implications. Use [M1 gates](../verification-m1.md). No motor sizing or permanent topology change until comparative evidence and maintainer review. A failed variant is a valid result.

## Decision criteria

Candidate must pass declared M1 envelope. Compare effort, mass/complexity proxies and failure modes; mechanical retention remains separately unresolved. A future accepted ADR will select topology or document inability to meet requirements.
