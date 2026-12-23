# SIM-07 — implementation work in progress

Base: SIM-06-R2 `84057de9e0adc221b13db70b3db98e7f7ec42872`.
The frozen design in `simulation-design.md` remains authoritative.

## Implementation scope

Host-side nominal manifest, scenario partition, production adapter lifecycle,
ideal constrained and dynamic STEP paths, virtual IMU, acquisition calendar
and per-event diagnostic traces. No changes to the three embedded crates.
The ideal fixture uses a causal slew clock and checks constraint feasibility;
the dynamic fixture retains the qualified motor/drive and synchronism monitor.
The initialization fixture stays held until the actual first armed zero applies.

Run an exploratory scenario (not a qualified gain set):

```sh
cargo run --release -p balance-sim --example sim07_trial -- F1 2000 500000 8000000 25000 1 trace.txt
python3 scripts/sim07-search.py --output training.csv
```

Gains are exact rationals with denominator 1,000,000. The script runs only
training angles and includes a PD comparison. It does not choose, freeze or
validate a gain set. The trace is an event log with physical truth confined
to the simulation/diagnostics and observations delivered through SIM-06.

## Qualification status

Unqualified implementation increment. Local Rust toolchain unavailable;
no final C2/C3 verdict or qualified modal/physical-motion claim. The exploratory smooth surrogate `scripts/sim07-modal.py` uses a constant
1/416 s interval, a fully confident linearized estimator, causal filter
states and the 109 us delayed command. F1 uses the small-amplitude limit
of the relative-speed constraint, including the acceleration impulse
at the rate transition; F6 integrates the linearized phase spring and
relative damping. The reference Jacobian uses a matrix exponential and
is compared to central differences through an RK4 integration. Nominal
exploration is not a qualified sampled-data modal proof: in particular
the rational timestamp microsecond alternation, quantization, switching
and impulse-limit assumptions require further review.

Full modal validation, complete
limitation fractions, failure classification, mutation campaign and final
qualification are still required. Historical observations m-2, m-3, m-4 and
m-11 remain tracked in SIM-06; no closure is claimed here. The STEP file,
physical operations, neural supervisor and SIM-08 are outside this increment.

A held-out campaign is available via `scripts/sim07-validate.py`. It requires
an externally frozen JSON manifest containing the exact source `commit`,
`training_sha256`, `modal_sha256`, and `gains` mapping `F1` and `F6` to
`[kp_num, ki_num, kd_num]` (denominator 1,000,000). It refuses a mismatched
commit/evidence, modified tracked source, or non-positive Ki. The exploratory freeze is recorded below. The runner retains CSV results
and deterministic gzip-compressed event traces with SHA-256 per trace.
The script does not use held-out results to select gains.

## Exploratory gain selection and freeze

Training evidence: `sim07-training.csv`, GitHub Actions run 231
(51446618287), head `9b2e1650e6809eec1cfc35be738f3becb3938401`.
The subsequent runner changes add limit diagnostics and explicit terminal
inhibition; gains remain frozen without looking at reserved scenarios. Only the two
training release angles were used. All 24 ideal PID trials met the angular
trajectory screen, as did 18 of 24 dynamic PID trials. All 48 PD runs failed
(including repeated PD configurations), via supervision, infeasibility or slip.

Of the finite grid points meeting both training trajectory and exploratory
modal screens, choose the minimum command-effort integral separately for each
fixture. The frozen production gain numerators are in `sim07-gains.json`;
this selection rule was applied after observing training data, never held-out
data. The candidate modal matrices/poles and the matched PD comparisons are
recorded in `sim07-modal-exploratory.json`. This freeze enables exploratory
held-out characterization; it does not yet establish the required qualified
modal proof, nor does low measured translation confer position control.

The training and held-out campaigns are executed by the independent qualifier
in the maintainer's local environment, not by automatic CI. The qualifier
reproduces the training evidence and modal analysis independently, records
the exact source commit and SHA-256 evidence hashes in an external freeze
manifest, and runs the held-out campaign without retuning. Committed gains
and earlier CI campaign results remain exploratory evidence, not qualification.
CI retains its regular builds, regression tests and mutation checks.

Limit metrics are duration counters in nanoseconds: requested speed-bound
occupancy, causal slew-bound occupancy between calendar knots, and
endpoint-sampled torque envelope occupancy. They are reported separately
from actual production PID saturation counts. Torque occupancy is a
knot-sampled diagnostic, not independently established continuous-time
clipping duration. The terminal slip/control-fault path explicitly inhibits
the actuator. Tests use training angles only; the mutation script exercises
polarity, slew diagnostics, field damping and angle partition.

## SIM-07-R1 — differential corrections

The independently qualified SIM-07 base is
`2bda42abef3113d7f49fc8976b97cb04474be645`. Keep the gains fixed.
The exact historical 96-run training grid is:

```sh
python3 scripts/sim07-search.py --output /tmp/sim07-training.csv \
  --kp 250000 500000 1000000 --ki 4000000 8000000 --kd 10000 50000
```

The default grid is broader and must not be used to replace the frozen gains
(O-6). Explicit physical/control stops are trajectory failures even when
steady-state RMS is unavailable. The local validation runner exits nonzero
for primary failures or missing/invalid evidence; completed diagnostic
failures remain descriptive (O-7). This is not a modal or qualification verdict.

R1 adds a fresh production-adapter replay of recorded observations, a causal
rate replay and training-only negative controls with metric checks (m-19).
Torque-bound occupancy includes either endpoint of each integration interval,
including the right limit immediately after a STEP (m-20); it remains an
approximation, not a continuous-time event measurement.
An infeasible ideal constraint terminates with the supported prefix and
explicit inhibition instead of discarding all accumulated evidence (m-21).
Independent differential qualification is required; no mutation-score or
C2/C3 requalification claim is made here.

## SIM-07-R2 — diagnostic and inhibition consolidation

Qualified base: `f3064efcb5726fc5d9b9c8ae560445106927efb3` (R1).
No changes to gains, the embedded crates, or the frozen contract.

* m-22: training-only regressions cover settling, saturated production PID
  samples, command speed-bound duration and nonzero torque occupancy.
  The deliberately excessive gain in the short saturation test is not a
  candidate gain and does not participate in search or validation.
* Torque occupancy supersedes R1's endpoint union with the trapezoidal
  average of the two Boolean endpoint indicators. Half-nanoseconds are
  accumulated exactly and rounded once at the end. This is a sampled
  estimate, neither an upper bound nor an exact continuous-time measurement.
  The independent R1 reference for the F6 PD training case (1/0/0.01,
  +2 degrees) was 49.70 ms; the new regression checks a narrow interval
  around that value. Independent quantitative requalification is required.
* Terminal traces report actual adapter demand and actuator rate. An explicit
  check verifies no demand, no pending STEP/ramp and, for F6, a disabled
  field. A stopped dynamic contact is already inhibited by Drive.
* O-8: the existing host CI job runs the small Python screening unit tests.
  Training, held-out and modal campaigns remain local to the qualifier.

The historical R1 evidence remains unchanged. R2's differential qualification
must establish the actual metric error, retained C2/C3 and mutation coverage.
