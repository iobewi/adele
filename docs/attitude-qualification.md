# ATT-00 — Qualification summary and final review gate

**Status (2026-12-22):** ATT-00 final independent qualification PASS (ATT-09),
for candidate [`45933db688b59ea8b10bc2b7c7825604c2809fa6`](https://github.com/iobewi/adele/commit/45933db688b59ea8b10bc2b7c7825604c2809fa6).
This maintainer-side synthesis records Claude's independent verdict and the
documentary corrections O1/O2; it does not claim a new independent run on
these corrections. Merge remains subject to maintainer approval.
The qualified executable source and placement baseline is
[`456608d4fbd3c457635ad962476a9a92d4530830`](https://github.com/iobewi/adele/commit/456608d4fbd3c457635ad962476a9a92d4530830).
Subsequent documentation changes must not change executable behavior.

## What the qualification covers

| Stage | Independent stage evidence and disposition |
| --- | --- |
| ATT-01/02 | Revised reduced-attitude model, Q40 contract, mounting/representation and timing interfaces; frozen criteria in [design](attitude-design.md). |
| ATT-03 | Validated calibration, immobility-confirmed initial gyro bias, independent calibration oracles and rejection tests. |
| ATT-04 | Accelerometer reference, integer normalization and pitch; max pitch extraction error 0.509 mdeg versus 2 mdeg limit. Exact rounding test gaps closed in subsequent tests. |
| ATT-05/OPT | Gyro propagation: independent worst single-step error 0.0000751 degrees (limit 0.001), 60 s high-rate error 0.451 degrees (limit 1), slow-rate error 0.0026 mdeg (limit 2); optimization preserves bit identity. |
| ATT-06 | Fusion N6, independently modeled D3 coupled motion and hint rejection; compensated cases pass reported gates, untrusted or false hints cannot certify physical attitude. Two test gaps subsequently closed. |
| ATT-07/OPT/R1 | Lifecycle, timeout/episode budgets, recovery and lightweight control projection; exact optimizations; five independent mutation gaps closed, 151 tests at R1. Historical dynamic reserves retained. |
| ATT-08/R1/R2 | Integrated PD/PID, deadline suppression, sticky fault and no implicit rearm; 178 tests debug/release, R1 original M20/M24/M25 plus N01–N07 detected; R2 only placement/documentation changed. R8 closes cold, nominal SRAM-path and isolated watchdog timing reserves on the synthetic bench. |

The final independent ATT-09 review checked all 22 frozen criteria against
measured evidence, including new independent N1 and C1 oracles. Detailed
reports, traces and mutation patches remain in the stage qualification
records; this summary is not a substitute for their evidence.

## R8 — accepted timing and placement baseline

Independent report: *ATT-08-R2 — Qualification indépendante différentielle*,
2026-12-22, Q01–Q08 PASS; CI push 51121279113 and pull_request 51121298888
on the baseline SHA. Two comparable ESP32-S3 bench images at 240 MHz,
synthetic samples at 416 Hz, inert outputs, verified readback, matching
numerical fingerprints and zero CRC errors. These are measurements of the
bench image, not guaranteed WCET or physical balancing evidence.

| Scenario | R1 max (us) | R2 max (us) |
| --- | ---: | ---: |
| PID nominal (median 108.6 us in both) | 138.5 | 109.7 |
| 8 KiB data pressure | 133.0 | 109.6 |
| 16 KiB instruction pressure | 142.2 | 109.6 |
| 32 KiB instruction pressure (alternate periods) | 180.2 | 124.7 |
| 1 ms INT8 synthetic load | 125.9 | 109.7 |
| INT8 + data pressure | 126.7 | 109.7 |
| Cold, four independent startups (CPU cycles) | 138.6 | 110.8 |

Cold first command wall time was 127 us on R2 (155 us on R1).
No spontaneous deadline fault or missed period in the reported scenarios;
R8 P03 isolated watchdog: median 0.39 us, 10,000 accepted calls. R7 injected
six deadline overruns: all refused and latched; one additional control case
(210 us total) was correctly accepted. The 32 KiB pressure job
exceeded a period in calibration and ran only on alternate periods: do not
claim continuous per-period 32 KiB pressure coverage. Its remaining R2 peak
includes flash-resident calling glue outside the controller path. Ordinary
nominal timing standard deviation was about 0.36–0.37 us; under alternate
32 KiB pressure it was 7.53 us. Neither number is a WCET bound.

R8 audited 55 reachable functions, with 30 nominal functions and 212
literal pools in IRAM; flash-only paths were panic/formatting. Seven
nominal flash data references (five jump table and two constant table
references) identified in R1 were moved to DRAM. The application-specific
clock closure was placed in IRAM. Shared SRAM increment R1 to R2: 41,288
bytes (3,584 instruction bytes + 37,700 initialized data bytes + alignment);
about 81 KiB cumulatively relative to the flash-only V0 bench. Do not
count the mirror reservation twice. See [integration](../integration/esp32-s3/README.md).
The 250 us estimator and full software-cycle deadline contracts remain
unchanged; the 200 us performance goal was achieved on this bench.

## Application gates still required

- Actual sensor calibration, ODR/coherent acquisition and timestamps, gyro
  residual bias/hold-error evidence, thermal and vibration characterization.
- D3 dynamic simulation with physical model and eventual hardware evidence;
  the synthetic D3 oracle is not a real stepper model or a closed-loop
  stability certification. Uncompensated longitudinal acceleration can
  bias attitude or expire gyro-only operation (including large ±8 degree
  oscillation cases); sustained vibration can reject the reference. A
  falsely declared accurate acceleration hint may be undetectable. Keep
  hint and gyro-only authorization disabled until their bounds are qualified.
- Final image ELF/call graph and timing with real acquisition, STEP/DIR,
  interrupts, scheduling and second-core/neural contention. The entire
  nominal control path and constants must use internal memory; required
  ROM routines must be verified. No auto-rearm after fault; independent
  motor inhibition, independent watchdog and physical arming qualification.
- Explicit memory budgets for shared SRAM, stack and DMA, with the module's
  8 MiB PSRAM available for noncritical data/model assets. The broad data
  hook intentionally moves ordinary `.rodata`; keep large noncritical
  weights in explicitly selected separate sections or memory, verify actual
  placement and re-audit. The R8 example placed 200 KiB of pressure/weight
  assets into `.srodata.*` in flash. Real neural inference is unqualified.

## ATT-09 — final independent qualification result

Independent report: *Qualification finale ATT-09 / ATT-00*, 2026-12-22,
on `45933db688b59ea8b10bc2b7c7825604c2809fa6`. Recommendation: merge after
maintainer approval; no blocking findings.

| Check | Result |
| --- | --- |
| Q01–Q12 | 12/12 PASS |
| Frozen design criteria | 22/22 PASS, no FAIL or BLOCKED |
| Repository tests | 178/178 in debug and release, including doc-tests |
| Strict build/check chain | 17/17 PASS, RISC-V and Xtensa included |
| Numerical and dynamic evidence | 39/40 replay result files byte-identical; remaining differences only host timing; external ATT-08-R1 oracle output identical |
| Original mutations replayed | 156 occurrences: 147 non-equivalent detected by repository tests, nine equivalent occurrences (eight distinct mutants, P18 repeated) |
| Additional N1/C1 independent oracles | 24 proper mountings recognized out of 216 combinations; 2,996 valid bias windows accepted (max error 0.254 mdeg/s), 3,000 defective windows rejected |
| R8 timing and internal placement | Preserved by executable baseline identity; no additional flash |

O1/O2: documentation clarifies the six refused R7 overruns plus one
accepted control case and the alternate-period 32 KiB pressure scenario.
O3: four non-equivalent mutants were not detected by the replayed standalone
independent oracles, but every one was detected by the repository tests;
overall mutation coverage is complete in the reported scope. Thirty old
mutants were no longer applicable after earlier code rewrites; subsequent
mutations cover the rewritten paths. The two Q30 regression mutations were
recreated and detected. No new code or numerical qualification is required
for the documentation corrections, provided executable behavior is unchanged.

### Final review checklist (historical protocol)

Use the exact final documentation candidate SHA and the R2 executable
baseline above. The review must not alter code, tests, thresholds, or
acceptance criteria. Execute the current repository tests/builds and
replay or independently verify archived stage evidence with traceability;
report which checks were replayed versus independently verified from prior
exact-SHA evidence. Do not silently waive missing evidence or count a
historical PASS on changed executable behavior. No new flash is required
for an unchanged qualified image baseline; any newly discovered material
hardware gap needs a separate decision and authorization.

| Review | Scope |
| --- | --- |
| Q01 | Exact Git identity, ancestry, scope, PR still Draft; compare all executable sources, test sources, manifests, scripts, linker hooks and frozen design against R2. |
| Q02 | Reconcile all frozen [design](attitude-design.md) N1–N6, C1, S1–S2, D1–D3, P1–P5, T1, B1, A1, R1–R2 with measured independent evidence; replay uncovered checks or report BLOCKED/FAIL. |
| Q03 | Representation/frame/mounting, calibration and gyro bias (C1); no fabricated measurements or timestamps. |
| Q04 | Integer numerical primitives and fusion (N1–N6), signed boundaries, singular/inverted geometry and Q40 precision. |
| Q05 | Static and dynamic truth oracles S1/S2, D1–D3, perturbations P1–P4 and hint/lever-arm A1; distinguish modeled error from real physical accuracy. |
| Q06 | Lifecycle/episode P5, timing T1, integration B1, first command, deadline latches, reset/rearm and legacy PD/PID consistency. |
| Q07 | Independent mutation evidence: required stage mutants detected or equivalent with proof; Q30, episode renewal, expiry, unqualified hint/double compensation and timing guard regression covered; distinguish repository tests from independent oracles. |
| Q08 | 178 historical tests present and passing in debug and release, examples/doc-tests, strict fmt, Clippy, rustdoc and observability. |
| Q09 | RISC-V and Xtensa debug/release builds, integer/no_std/no allocation/no unsafe constraints, bounded state and execution; verify the CI exact SHA. |
| Q10 | Preserve independent R8 SRAM and hardware timing verdicts by exact baseline identity; inspect trace/ELF/map and limitations, including alternate-period pressure, cold and watchdog timing, and no physical motor activity. |
| Q11 | Review documentation and qualification boundaries, numerical/physical observability limitations, dynamic reserves and final image/neural memory policy. |
| Q12 | Consolidated findings and explicit PASS/FAIL/BLOCKED per frozen criterion and review; no merge recommendation until all in-scope criteria have sufficient evidence and nonblocking reserves are explicit. |

Deliver an independent qualification report and evidence archive with exact
candidate identities, reproducible traces or pointers to verified prior
evidence, commands/statuses, mutation evidence and outstanding findings.
The review kept PR #7 Draft until maintainer approval. Neither the final
software verdict nor its eventual merge authorizes motor power or real
self-balancing. SIM-00 and physical
integration remain separate gates.
