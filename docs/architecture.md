# Architecture review

Concept v0.3 remains the requirements baseline. The powered joint count is
3 × 2 + 2 × 4 = 14. Pelvic height defines the mounts' vertical location.
The shoulder plane describes the central row's fore-aft location in plan view.

## Geometry and modeling

- For a centered regular polygon, each edge is a chord subtending 2π/n.
  Removing one vertex replaces two edges with a chord subtending 4π/n.
  The stated formulas hold for n ≥ 4 when a vertex is removed. A triangle
  loses its polygon entirely.
- For the rectangular six-foot layout, removing (b, a) gives a new edge
  from (0, a) to (b, −a). Its distance from the origin is
  ab/√(b² + 4a²), which is smaller than both a and b. The given minimum is
  correct for positive half-width and half-length. The distance is less
  than b/2 regardless of width. A corner swing at a centered CoM thus needs
  b > 0.20 m to reach 0.10 m. Outside a hull, measure to finite edge segments,
  including vertices.
- In the capture-point diagnostic h is CoM height above the support plane.
  Harness motion, changes in height and centroidal angular momentum can
  invalidate the reduced-order prediction.
- A positive margin still requires a feasible contact-force solution with
  friction cones and joint limits. Rolling, slipping or unloading changes
  which constraints can be credited. Simulated normal force can identify
  loaded contacts, while persistence and slip checks remain open.

## Engineering constraints

- Each fixed-plane RP foot imposes an out-of-plane constraint on chassis
  motion while planted. Several planted RP feet can block forward translation.
  Verify the stance Jacobian with contact constraints, then check whether
  feasible motions connect successive steps. Evaluate passive reorientation
  and rolling with their effects on lateral restraint and braking.
- Define the origin, height range and swept-volume interpretation of the
  forward sector. Door clearance must include the person and moving limbs
  during stance changes. Check singularities, available actuator travel and
  force throughout those changes.
- Supporting full body weight after support loss requires torso retention
  and a load path that survives power loss. A rigid payload can exercise
  drivetrain loading but cannot represent collapse, pressure or restraint
  geometry. Size retention and energy absorption against dummy-load cases.
- A loaded foot cannot extend the hull in place. Recovery requires time,
  clearance and sufficient support while relocating or adding a contact.
  Assess lateral and forward collapse as well as posterior collapse. Full
  suspension and autonomous transport are separate capabilities.
