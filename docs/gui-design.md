# GUI-00 — Adèle simulation viewer

Status: initial scope for design and implementation; not yet qualified.

## Baseline

- Qualified SIM-00 candidate: `2bf016f3e945b1e36f9140e8e0c421645c54256c`.
- SIM-00 merged into main: `cf6adb46377c04e2d267cdd5a75fe368aff34951` (PR #8).
- Simulator contract: [simulation-design.md](simulation-design.md).
- SIM-10 handoff and limitations: [simulation-sim10.md](simulation-sim10.md).

## Objective

Provide an interactive local graphical interface for the actual Rust simulation.
The graphical application must not reimplement the plant, PID, estimator, actuator
or sensor models, and must not feed graphical state or physical truth into the
production controller. Keep the simulation headless and deterministic.

## Proposed work

1. **GUI-01 — Design and integration boundary.** Review existing simulator
   APIs and trace formats; specify live execution, replay, configuration,
   event transport and lifecycle. Select a rendering stack after evaluating
   host portability and build requirements.
2. **GUI-02 — Visual model.** Import the maintainer-supplied simplified STEP
   assembly via a controlled tessellation pipeline. Define explicit units,
   axes, wheel/body transforms and mesh provenance. Rendering geometry is
   not a physical parameter identification or contact-model qualification.
3. **GUI-03 — Interactive simulation.** Render body attitude, translation
   and wheel motion from the actual simulator. Provide start, pause, reset,
   single-step and playback speed; expose initial conditions and supported
   perturbations. Editable configurations are exploratory; keep the qualified
   gains and contract defaults intact.
4. **GUI-04 — Telemetry and replay.** Display physical and estimated attitude,
   IMU, motor demand and execution, saturation, torque and fault states.
   Support reproducible recording and replay with units, time stamps and
   provenance. Clearly distinguish simulated truth from observations, angular
   stability from station keeping, and nominal from exploratory runs.
5. **GUI-05 — Regression and independent qualification.** Check numerical
   non-interference, time synchronization, replay fidelity, fault rendering,
   lifecycle and usability. The rendering refresh rate must not alter the
   416 Hz simulation/control calendar. Preserve the existing headless tests
   and all qualified simulation behavior.

## Constraints and responsibilities

- Host-side UI only; preserve embedded crates and the frozen SIM-00 contract.
- No physical motor operation, physical transfer claim, or neural supervisor
  implementation. Keep future supervisor integration possible.
- Keep O-17, O-18, m-2, m-3, m-4 and m-11 explicitly tracked as limitations.
- CI runs ordinary tests, lint, documentation checks and builds only.
  Mutation, search, validation and independent qualification campaigns are
  executed locally by Claude, not automatically in CI.
- ChatGPT implements; Claude qualifies independently; Lionel approves.
- The initial draft PR does not constitute design approval or GUI qualification.
