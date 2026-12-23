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
no C2/C3 verdict, selected gain sets, modal poles, held-out trials or motion
characterization are claimed. The exploratory smooth surrogate `scripts/sim07-modal.py` uses a constant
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
commit/evidence, modified tracked source, or non-positive Ki. No freeze file
is supplied: no gain set has been selected. The runner retains CSV results
and deterministic gzip-compressed event traces with SHA-256 per trace.
The script does not use held-out results to select gains.
