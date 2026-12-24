# SIM-09 — observable-ratio identification and prediction

Base: independently qualified SIM-08-R2
`d5d244a60628dd3f1ed06be9f91fc8081f1fe444`.
The frozen design, embedded crates and gains remain authoritative.
This is a synthetic implementation candidate, not identification of Adele.
Neither real data acquisition, STEP import, adaptation nor SIM-10 is started.

## Fixed inverse problem

F4 is an externally anchored axle, not a held energized motor.
With calibrated body-frame IMU, known static release pose, zero initial
rate, centered COM, known gravity and IMU offset, alpha = beta sin(theta).
The sole unknown is beta = m*g*l/C (s^-2); candidate prior [5,100] s^-2
is a broad synthetic interval, not a mass or inertia prior.
The Rust `identify` API accepts time-stamped six-channel calibrated
observations and known fixture metadata. It has no plant state input,
mechanics parameter input, truth seed, STEP-derived motion or controller
dependency. The caller must attest the anchored gravity-only fixture;
unknown mounting, unsupported contact and passive effects cannot be
certified from the ratio. Known static poses can calibrate sensor scale
and biases independently of the fall; the campaign demonstrates this
with six synthetic poses. The release pose is known calibrated metadata,
not a later angle measurement.

RK4 prediction uses the actual nanosecond timestamps, substeps <=100 us;
the likelihood uses all six axes. Eight disjoint initial search brackets
cover the prior, each with a bounded 64-iteration ternary minimization.
Check finite inputs, strict timestamps, excitation, interior solution,
residual, multiple comparable minima, relative sensitivities and the
conditional chi-square profile (1 degree of freedom, independent
Gaussian noise with supplied sigma). Reject a profile wider than 2%
of the estimate; no noise-free confidence interval or physical accuracy
claim. Noise-free residual mean-square limit 1e-12 SI is a numerical
diagnostic; noisy normalized mean-square limit 4 is a model mismatch
screen, not a guarantee of observability. The 0.005 rad excitation
guard is a conservative synthetic admission rule.

## I1: ambiguity, not estimated individual parameters

The forward-only Rust example reuses qualified mechanics, integrator,
IMU transformation. F1, F3 (k=2,3,1.7), CE1, CE2: initial +0.05 rad,
zero rates, 0.04 Nm total known torque (scaled with F3), 0.2 s, stop
if unsupported. The independent Python DOP853 oracle uses the derived
mass matrix. Test identical six-axis observations <=1e-8 SI. For F1
and F3 all nonzero force, torque, mass and inertia are scaled; these
fixtures have zero losses. CE1/CE2 hold A=2.9, ml=0.3, C=0.075,
known torque. No unique absolute mass from either family.
Report relative scaled singular values (algebraic threshold 1e-6),
noise-whitened values and illustrative practical directions at 1%
parameter scaling vs one sigma, with/without known torque and zero
excitation. Exact scale and lump-preserving profiles expose flat
directions; no confidence intervals for the structurally ambiguous
individual parameters. Free, energized held and bounded virtual STEP
excitation are separate forward diagnostics, with stop classification;
no mobile fit, no claim of additional observable parameters.
The active mobile case has causal slew <=20 rad/s² and target 500 steps/s;
it is exploratory, without an active-identification contract.

## I2/I3: local campaign

`python3 scripts/sim09-campaign.py --output /tmp/sim09-results`
requires numpy and scipy, and a Rust host release build. Output directory
must not already exist. The executable may be supplied with --exe.
This is a local qualification aid, not a CI job. The independent solver
is DOP853 with tight tolerances, no link to production mechanics or
the Rust inverse. A qualification agent must additionally rederive
the data/oracles and verify thresholds independently.

At nominal 416 Hz timestamps from release (plus the exact 0.2 s endpoint),
training angles -0.15,-0.05,+0.05,+0.15 rad, clean and independently
noise-corrupted (PCG64 seed 91001..91020, angle-index substream,
sigma gyro 0.002 rad/s and accel 0.02 m/s²). All 20 estimates per
angle count, including rejections; require >=18 successes per angle
within 1%, as well as all four noiseless estimates within 1%.
Record each residual, sensitivity and conditional profile. Freeze
mean of clean training estimates before opening disjoint held-out
angles ±0.1 and ±0.2 rad. Wrong reference = 1.2 times true synthetic
beta, fixed before fitting. Every held trajectory must meet both
absolute and half-wrong-reference vector RMSE gates, with independent
zero-reference tolerance 1e-8. Replacing the identified prediction
with precisely the wrong reference must fail each trajectory. Noisy
training estimates are also evaluated on held trajectories; report
max predictive RMSE, not a new acceptance gate. Angle truth is used
only by evaluation, never by the inverse file. Noiseless and noisy
CSV inputs, per-case results, and SHA-256 hashes are retained locally.
A qualification agent must verify deterministic replay and provenance
(toolchain, SHA, lockfile, manifest, solver version).

## Passive mismatch and conditional PID comparison

F4 gravity-only vs detent (0.03 Nm per wheel), friction (0.005 Nm),
and combined, phase 0, Nf=200, smoothing 0.01 rad/s, phi=-theta,
same four release angles. Compare physical pre-impact trajectories,
fit with the gravity-only model as a mismatch challenge, report
each rejection or fitted bias and prediction differences. These
are synthetic passive amplitudes, not measured bounds. The known
SIM-08-R1 F6 failure at 0.03 Nm is preserved. No real-data fitting
until motor-specific effects, mounting, COM and bias are independently
bounded; real transfer remains BLOCKED.

Conditional closed-loop characterization compares deliberately
wrong nominal beta and identified beta on F1/F6 at ±2 degrees, separate
seed 92001 and 60 s, using the existing production controller and
frozen gains. This mapping to COM inertia holds *all other synthetic
physical parameters fixed* as an explicit prior; it is not unique
real-world inertia identification and no parameters are written to
the nominal manifest. Record stop, angular and motion metrics even
on failure; no new C2 qualification or retuning.

## Regression and follow-up

Existing history and workflows remain; only short SIM-09 tests and
mutation probes are added to the existing host job. The full campaign
is local. Preserve 104 SIM-07 traces, SIM-08 evidence, historical
m-2/m-3/m-4/m-11 and known physical transfer constraints. Report FAIL
if any mandatory I1/I2/I3 gate fails, never loosen thresholds.
