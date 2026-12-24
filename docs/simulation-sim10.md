# SIM-10 — final simulation qualification handoff

The maintainer accepted SIM-09-R1 at
`4b0d4346b0462edd541740162d87094e36a73785` on 2026-12-24.
SIM-10 is a consolidation candidate, not an independent qualification result.
The sole acceptance contract remains [simulation-design.md](simulation-design.md).
No retuning, physical tests, STEP import, neural supervisor or merge is authorized.

## Regression consolidation

- O-14: exercise initial/final timestamps, nonfinite observations, inconsistent
  noise, initial pose limits, weak nonzero excitation and the exact excitation
  boundary; assert the actual conditional conversion from beta to inertia,
  including the parallel-axis offset and unphysical inertia rejection.
- O-15: the campaign imports the tested +20% wrong-nominal reference.
- Additional closed-loop checks: production adapter angle/age configuration,
  first armed zero and watchdog priority over a coincident dynamic STEP.
- `scripts/sim10-mutations.py`: 14 preregistered assertion probes; compilation
  errors, anchor mismatches and zero executed tests do not count as kills.
  Preserve all 205 preceding repository mutations. The independent qualifier
  must account for every mandated non-equivalent mutant (D1); a score alone
  does not satisfy D1. No blanket equivalence exemption.
- Automatic CI runs only the ordinary Rust/Python regression tests, formatting,
  strict lint/documentation checks and host/embedded builds. All 235 mutation
  probes and full gain-search, physical-model validation, identification and
  reproducibility campaigns are reserved for the independent qualifier in the
  maintainer's local environment. This supersedes historical CI descriptions
  in the preceding stage notes; no mutation scripts or acceptance criteria
  are removed.

## Independent qualification matrix

The following mapping is a review checklist, not a change to the frozen criteria.
All requirements within each named criterion still apply.

| Control | Contract | Independent evidence required |
| --- | --- | --- |
| Q01 | Integrity/C1 | Exact candidate/tree, diff against qualified baselines, unchanged embedded crates, contract and gains; host and embedded CI |
| Q02 | M1/M2 | Independently derived matrix, forces, sign, seeded admissible states, invalid inputs |
| Q03 | M3/M4/M5 | Analytic divergence, mirror trajectories, energy/momentum, adhesion/contact and boundary/event oracles |
| Q04 | A1/A2 | Rational STEP oracle, torque reaction, damping/detent, envelope and synchronization classifications |
| Q05 | N1/N2 | Independent converged integration and event timings, order and long-horizon oracles |
| Q06 | S1/S2 | Ideal IMU, 24 mounts, quantization, flag and seeded noise oracles |
| Q07 | T1 | Exact scheduling, latency, expiry, coincident STEP, inhibition, rejections and clock monotonicity |
| Q08 | C1 | Production path replay, information isolation, historical tests and strict tooling |
| Q09 | C2/C3 | Frozen gains, primary 8/8, 96 diagnostics, independent modal and PD checks, motion metrics |
| Q10 | R1/R2 | Full 353-case campaign, independent robustness/modal and actual impulse measurement; protection outcomes |
| Q11 | I1 | Scale and lumped ambiguity, independent profiles and practical rank |
| Q12 | I2/I3 | Separate angles/seeds, independent inverse/forward oracles, +20% wrong model, passive/calibration limits, O-14/O-15 |
| Q13 | D1 | Same executable/config/seed, two complete local replays, byte-identical CSV and summaries, independent seeds/oracles |
| Q14 | D1 | All mandated non-equivalent mutants detected; documented independent equivalence rationale; historical non-regression |

## Local replay procedure

Run from a clean checkout of the exact candidate. Keep evidence outside the
repository. Use a fixed Rust toolchain, Python/NumPy/SciPy environment and
unchanged lockfile. Build the three examples once in release, record binary
SHA-256, tool versions, platform, candidate and lock hash. Create the SIM-07
external freeze manifest as described in [SIM-07](simulation-sim07.md),
using the unchanged committed gain values and historical training/modal hashes;
do not select gains from held-out outputs. Independently rederive modal proof.

For each of two new output roots (A and B), run the following locally; all
commands must exit zero. The same binaries, manifests and seeds must be used.

```sh
python3 scripts/sim07-validate.py --freeze "$FREEZE" \
  --training docs/sim07-training.csv --modal docs/sim07-modal-exploratory.json \
  --output "$RUN/sim07"
python3 scripts/sim08-campaign.py --seed 8 --output "$RUN/sim08"
python3 scripts/sim09-campaign.py --output "$RUN/sim09"
```

Record an identical `provenance.json` in both output roots after independently
checking binary hashes before/after each run: `commit` is the candidate SHA;
`executables` maps `sim07_trial`, `sim08_trial`, `sim09_identify` to their actual
SHA-256 digests. Include lockfile hash, compiler and Python environment metadata
in that file. Then compare both complete trees:

```sh
python3 scripts/sim10-replay.py "$A" "$B"
```

The comparator checks campaign row counts, trace/observation checksums, frozen
gains, provenance and identical file inventories/content hashes. It is not a
physics oracle, does not certify the campaign gates, and does not replace
recording successful command exit codes or independent reproducibility checks.
Compare prior qualified results (104 SIM-07 and 353 SIM-08 trajectories);
SIM-09 relocation of constants and conversion must not alter numerical results.
Replay all 219 SIM-03 through SIM-10 mutations plus the 16 SIM-10-R1 probes and
independently challenge the D1 categories (sign, reaction, inertia, acceleration,
time, saturation, torque limit, truth, ambiguity). Include prior surviving
non-equivalent probes, notably the horizon (full campaign required) and the
watchdog/angle/age/first-zero checks. Do not waive a surviving non-equivalent
mandated mutant. Independent seeds must not be used to adjust the candidate.

## Limits retained

Synthetic angular stability is not station keeping or hardware qualification.
F6 has a narrow angular margin, depends on synthetic motor damping and fails the
contractual detent stress characterization (not an obligatory nominal gate).
Real sensor pose/bias, passive effects, trim, mechanical parameters and motor
envelope remain unqualified. The identified beta is a ratio, not a unique mass
or inertia estimate. m-2, m-3, m-4 and m-11 stay open, with no physical transfer
authorized. The future neural supervisor remains separate and unimplemented.
Only Claude's independent report followed by Lionel's approval can close SIM-10.

## SIM-10-R1 differential qualification

The independent qualification of `95f476d3584d4ef04da9344d9f964888fb842d43`
reported M-10 (I3 relative threshold coverage), O-16 (adapter and watchdog
call-site coverage) and optional O-17 (clocked noise and six integrator guards).
The I3 gate itself is unchanged. The new tests use the exact 50% boundary and
the next representable float above it independently on all three channels,
including the separate zero-reference tolerance. The real adapter is exercised
at both signs of the tilt limit and at the exact age deadline. A test-only
fixture in the actual loop places a real dynamic STEP at the watchdog expiry
and inspects the drive before terminal cleanup. The clocked-noise test checks
hold, renewal, deterministic replay and the variance of all six channels.
The six O-17 integrator guards remain open; no equivalence claim is made.

`scripts/sim10-r1-mutations.py` adds 16 local qualification probes (12 I3
variants, three adapter/loop call-site variants and one sensor-clock variant).
The 219 earlier probes remain unchanged. No campaign is added to CI.
The production simulation and campaign algorithms are unchanged; the new
loop witness is excluded from non-test builds. Reuse earlier full campaign
proofs only if the independent reviewer verifies the identity of the release
executables, configurations and campaign algorithms. Otherwise re-run the
affected campaigns. Q12/Q14 and O-16 require independent differential review.
