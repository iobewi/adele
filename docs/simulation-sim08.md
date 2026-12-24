# SIM-08 — robustness implementation candidate

Base: qualified SIM-07-R2 `1b5b94a6ab2028c40934b71a8d4365b3d8e494c2`.
The frozen design is unchanged and authoritative. C2/C3 and the frozen
gain numerators are unchanged. No STEP import, adaptation or hardware work.

## Manifest and execution

The registered one-factor cases are enumerated by the Rust runner. R1
required cases are body mass, COM inertia and height individually +/-10%.
The wider +/-20% sweep, torque, offset, residual X bias, filters, latency,
slew, F7 and passive losses are stress cases. Passive sensitivity uses
contractual synthetic 0.03 Nm detent and 0.005 Nm friction per wheel,
separately and combined,
phase zero and smoothing
0.01 rad/s; these are not measured values. Single drops and an eight-sample
missing train start on the first acquisition at/after 4 s from release;
a 9 ms delivery delay is an additional stress. No retuning.

R2 uses a common 100 us physical grid for the matched baseline and forced
runs. The pulse is applied over [4,4.1) s at the axle, with independent
left/right force values at each discontinuity. Report physical momentum-balance
impulse and matched pitch deviation, including over [6.1,8.1] s.
The absolute C2 steady-state metrics exclude the recovery interval
(4,6.1] s, but retain peak, faults and motion metrics over the whole run.
The grid comparison is sampled evidence and the qualifier must independently
check between knots, the unforced/forced mechanics oracle, and all gates.

Local execution by the independent qualifier (requires numpy/scipy for
the exploratory modal screen):

```sh
python3 scripts/sim08-campaign.py --output /tmp/sim08-results
python3 scripts/sim08-mutations.py
```

The campaign records explicit failures, matched grids, raw summaries,
event traces and compressed hashes, without selecting gains. The modal
screen reuses the SIM-07 exploratory surrogate with the varied physical
coefficients; independent sampled-data modal qualification is required.
No robustness PASS is asserted by implementation alone. The extra contact
guard is a diagnostic stress, not a C2 requirement. The regression tests
are short training-only probes and do not replace the 60 s campaign.
A PD negative control forces the engineering contact guard; the delayed
acquisition and missing train test actual terminal inhibition.

## Remaining independent controls

Replay all historical tests/mutations, the six SIM-07 surviving mutations
(including validation horizon), O-9 and the new force/drop mutants.
Explicitly exercise watchdog, stale/late samples, contact, first zero and
separate inhibition predicates on independent diagnostic fixtures. Report
any uncovered paths or failed required R1/R2 gates; no threshold adjustment.
Historical m-2/m-3/m-4/m-11 remain open; physical transfer is not qualified.

## SIM-08-R1 — differential correction

Base: independently reviewed `269d58b2a82e3880f0eab5733112ea3ef7edf91f`.
M-5 restores contractual detent amplitude, not a survival threshold.
M-6 replaces the commanded-force integral with a physical-state estimate.
In nominal F1/F6, combine the two generalized momenta as
H = p_x + p_theta/r. Internal wheel/body torques cancel and
dH/dt = F + m*p*(g-v*omega)/r, where p is the forward COM projection.
The impulse over the supported pulse window is delta H minus the
trapezoidal integral of the non-force term. The observer never reads the
requested or applied force and does not feed the controller. It is valid
for these zero-external-drag, zero-body-moment matched fixtures only.
The same measurement is made on the matched reference (expected zero).
The existing R2 impulse tolerance is unchanged; tests exercise both signs
in F1 and F6 and suppress the actual physical force in each path.

m-23 checks configured parameters against independent expected values and
the exact frozen gain rationals. O-10 adds only short regression mutation
probes to the existing host job. No full campaign is run in CI.
O-11 uses the F6 PD negative-control contact fixture at +2 degrees and
requires a real Contact stop, separately from the frozen PID matrix.
The independent qualification must repeat the eight detent stress cases,
all mandatory pulse pairs and the physical force suppression challenge.
