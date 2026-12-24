# GUI-00 — Adèle simulation viewer

Status: initial scope for design and implementation; not yet qualified.

## Baseline

- Qualified SIM-00 candidate: `2bf016f3e945b1e36f9140e8e0c421645c54256c`.
- SIM-00 merged into main: `cf6adb46377c04e2d267cdd5a75fe368aff34951` (PR #8).
- Simulator contract: [simulation-design.md](simulation-design.md).
- SIM-10 handoff and limitations: [simulation-sim10.md](simulation-sim10.md).

## Objective

Provide a source-independent graphical viewer of Adèle's IMU-derived attitude
state, whether the robot is simulated, real, or replayed. The simulator is one
producer of that state, not the graphical application's architecture. The
graphical application must not reimplement the plant, PID, estimator, actuator
or sensor models, and must not feed graphical state or physical truth into the
production controller. Keep the simulation headless and deterministic.

## Single common IMU feedback channel

```text
Simulated IMU -> production attitude-estimator -> IMU state publisher --+
                                                                     |
Real IMU ------> production attitude-estimator -> IMU state publisher --+--> common IMU state interface --> GUI
                                                                     |
Recorded common IMU state -------------------------------------------+
```

- Exactly one active state source feeds the same interface and message schema.
  The viewer consumes IMU-derived state, not simulator internals or ground truth.
  Simulated and real messages with identical state and timestamps must render
  identically through the same viewer path.
- Reuse the qualified production attitude-estimator and expose its public
  attitude representation (not its private Q40 state), sample timestamp,
  validity/confidence and available angular-rate information. GUI-01 must
  specify the exact versioned schema, units, coordinate conventions and
  transport; no second estimator is implemented in the GUI.
- The viewer translates valid attitude into the STEP-derived body pose and
  plots available IMU-derived quantities. Invalid, stale or absent data must
  be visibly identified; never silently present it as a valid attitude.
- Adèle's gravity-based attitude estimator does not observe absolute yaw or
  position. Do not invent translation, wheel rotation, motor torque, or
  heading from attitude. Those would require separately measured signals or
  an explicitly labeled future extension approved by the maintainer.
- Simulation scenario commands (start, pause, reset, perturbation) are separate
  from the common state feedback channel. They must not be sent to a real robot.
  GUI-00 real-source viewing is read-only. Simulator-only engineering diagnostics
  remain in the existing headless tools and traces, not a second GUI pose feed.
- Replay supplies the same common state messages in recorded time order. Source
  changes must reset display timing and validity rather than mix states.


## Proposed work

1. **GUI-01 — Design and integration boundary.** Review existing simulator
   APIs and public attitude-estimator snapshot; specify the common IMU state
   contract and producer adapters for simulated, real and replay sources. Define
   transport, timing, validity, source selection and a separate simulator-only
   command interface. Select a rendering stack after evaluating portability.
2. **GUI-02 — Visual model.** Import the maintainer-supplied simplified STEP
   assembly via a controlled tessellation pipeline. Define explicit units,
   axes, wheel/body transforms and mesh provenance. Rendering geometry is
   not a physical parameter identification or contact-model qualification.
3. **GUI-03 — Common-state viewer.** Render body attitude exclusively from
   the common IMU state channel. Support simulated and real-source adapters;
   real-source viewing remains read-only. Provide simulator-only start, pause,
   reset, single-step and playback controls; editable scenarios are exploratory.
   Keep the qualified gains and contract defaults intact.
4. **GUI-04 — IMU telemetry and replay.** Display attitude, angular rate and
   validity/confidence available from the common state channel. Record and replay
   that channel with timestamps, units and provenance. Do not display unobserved
   position, wheel motion or motor quantities as measurements.
5. **GUI-05 — Regression and independent qualification.** Check numerical
   non-interference, time synchronization, replay fidelity, fault rendering,
   lifecycle and usability. Test source parity, stale/invalid data and identical
   rendering for identical IMU state; prevent simulator truth leakage. The rendering refresh rate must not alter the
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
