# ADR-0001 — Self-supporting hexapod and pelvic interface

Status: Accepted concept (historical project agreement; unverified). Recorded 2026-12-13. Requirements SYS-01–06, SYS-09–10.

## Context and decision

Separate biological locomotion from robotic support. Four contacts leave zero centered point-contact margin when one corner of a rectangle lifts. Five radial contacts can obstruct the frontal interaction sector. Six robotic limbs, with biological legs optional, give greater quasi-static redundancy. The machine supports its own mass continuously; unassisted patient walking wearing it is excluded. Distribute support through a compliant pelvic/thigh interface with upper-body retention; industrial suspension equipment is inspiration only.

## Alternatives and consequences

Quadruped with deliberate weight shifting; pentapod with frontal contact; conventional crutch-assisted biped; wheeled support. Six legs increase mass, footprint, actuator count and collision complexity but remove the need to credit patient strength. For a regular hexagon of radius R the centered point-contact margin after one vertex is lifted is R/2; this is geometric only.

## Evidence and open work

See [architecture](../architecture.md) and [status](../status.md). Rigid-load tests do not validate suspension or human safety. Check swept volumes, actual contact force, posture, independent retention, pressure and anthropometry. No human trials.
