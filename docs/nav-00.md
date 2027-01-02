# NAV-00 — Navigation and differential drive

Baseline: GUI-00 merged at `64d729ee3bc94a659482a05922329e1eb602f9dd`. GUI-08-R1 is independently qualified for desktop exploratory use with reservations. Its longitudinal navigation is experimental and simulation-only.

## Objective

Develop a shared embedded-compatible Rust `no_std` navigation controller for longitudinal velocity and yaw-rate commands, including simultaneous translation and rotation. Simulation and embedded integration must use the same control algorithm. Balance has priority over steering under actuator constraints. Use only observations available on the physical robot; STEP counts are conditional odometry, not measured wheel rotation.

## Proposed milestones

- NAV-01: audit attitude-estimator, balance-control, pid-core, motor interfaces and simulation assumptions; identify existing capabilities and gaps.
- NAV-02: design interfaces, frames, units, timing, constraints and acceptance criteria.
- NAV-03: extend the physical model for independent wheels and yaw dynamics while preserving historical scenarios.
- NAV-04: implement shared navigation controller.
- NAV-05: integrate with simulation.
- NAV-06: tune tracking, braking and disturbance rejection.
- NAV-07: integrate two-axis joystick and keyboard.
- NAV-08: independent qualification and closure.

Milestones are subject to maintainer approval. NAV-01 must precede implementation decisions. Preserve qualified components wherever possible; no hardware flashing or operation is authorized by this document. Independent qualification is separate from CI; no training or mutation campaigns in CI.

## Deferred GUI reservations

Physical mobile/Safari/HTTPS tests and network tolerance remain open. GUI-08-R1 speed overshoot and braking are to be addressed by shared navigation development rather than tuning a simulator-only controller. Existing protections remain in force.
