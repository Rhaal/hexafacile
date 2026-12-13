# Architecture decision records

An ADR records a consequential decision, its context, alternatives, evidence, consequences and remaining verification. Status: Proposed, Accepted, Rejected, Superseded. Accepted project intent is not proof of implementation or safety. Maintainer approval is required for new architecture choices; do not rewrite historical rationale when superseding a decision.

| ADR | Topic | Status |
|---|---|---|
| [0001](0001-hexapodal-architecture.md) | Self-supporting hexapod and pelvic interface | Accepted concept, unverified |
| [0002](0002-asymmetric-limb-kinematics.md) | Asymmetric limb architecture | Accepted reference, subject to M1 |
| [0003](0003-quasistatic-locomotion.md) | Quasi-static locomotion and simulation-first | Accepted concept, unverified |
| [0004](0004-rp-mount-yaw-compliance.md) | RP mount yaw alternatives | Proposed |

## Template

- ID, title, date, status, related requirement IDs and issue links.
- Context and problem.
- Decision or hypothesis.
- Alternatives and tradeoffs.
- Evidence (model version, experiment, results and limitations).
- Consequences and risks.
- Verification, unresolved questions and superseding ADR if applicable.

Use [requirements](../requirements.md), [M1 gates](../verification-m1.md) and [status](../status.md) as traceability anchors.
