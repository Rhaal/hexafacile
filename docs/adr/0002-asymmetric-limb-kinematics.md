# ADR-0002 — Asymmetric limb architecture

Status: Accepted reference concept; final topology open. Recorded 2026-12-13. SYS-05–08, SYS-12–13.

Anterior legs 1/2 use three powered spatial coordinates each; central 3/4 use rotary-prismatic joints primarily for width; posterior 5/6 use RP joints for posterior/oblique support and anticipatory reach. Four RP legs plus two 3-DOF legs yield 14 powered coordinates. A 60° frontal interaction sector is a design target. Rear deployment cannot enlarge the hull until contact is established.

Alternatives: six identical 3-DOF legs, passive rolling, shared translations, reorientable mounts. Specialization reduces powered axes but fixed planes constrain planted-foot translation. Keep original model as control, not a hard actuator-count requirement.

Evidence: [status](../status.md) shows fixed-plane incompatibility at level forward translation; pitched local motion exists but sampled level-reset searches failed. See proposed [ADR-0004](0004-rp-mount-yaw-compliance.md) and M1. Compare actual dynamics, contact transitions, collision and power-loss behavior before selecting topology.
