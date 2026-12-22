# ESP32-S3 integration — ATT-08-R2 internal SRAM placement

This is an application linker-hook reference, not a firmware or hardware
authorization. The portable crates remain unchanged by the target placement.

ATT-08-DIAG-R6b on the previous software revision found instruction-cache
contention between the estimator and PID/supervisor. V3 put both hot paths
in IRAM, including software wide-division helpers. The independent
240 MHz diagnostic measured approximately 109 us typical, 110 us maximum
in direct operation and 131 us maximum with a calibrated 1 ms synthetic
load plus 8 KiB flash data pressure, with no faults over the corresponding
60 s runs. About 38 KiB of extra IRAM was used. Those are observations for
the diagnostic images, not a WCET or proof for the final application.

## Application build (esp-hal = 1.1.1)

Use both supplied hooks from the application link search path. The pinned
HAL includes `rwtext_hook.x` **inside** `.rwtext` (instruction SRAM) and
`rwdata_hook.x` **inside** `.data` (data SRAM) when their corresponding
configuration switches are enabled. For example, in
the firmware's `.cargo/config.toml`, alongside its existing target flags:

```toml
[env]
ESP_HAL_CONFIG_USE_RWTEXT_LD_HOOK = "true"
ESP_HAL_CONFIG_USE_RWDATA_LD_HOOK = "true"
```

The application can copy both hooks into its manifest directory and add that
directory to the linker script search path using its own `build.rs`:

```rust
fn main() {
    println!("cargo:rerun-if-changed=rwtext_hook.x");
    println!("cargo:rerun-if-changed=rwdata_hook.x");
    println!("cargo:rustc-link-search={}", env!("CARGO_MANIFEST_DIR"));
}
```

Keep the normal HAL linker script (`-Tlinkall.x`), target and startup
configuration. Do not pass either section fragment as a separate `-T`
script. Configure the processor explicitly for 240 MHz. Do not enable the
hooks for other targets by default.

The R7 independent measurement of R1 reached 132.9 us maximum in nominal
continuous operation and 155 us maximum wall time on four cold starts.
Its ELF audit nevertheless found two nominal-path flash callees:
`compiler_builtins::int::specialized_div_rem::u128_div_rem` and the
`<i64 as Ord>::clamp` instantiation. R2 extends the text selection to cover
both, including their literal pools. The data hook puts all ordinary
`.rodata` input sections in internal DRAM for this dedicated control image:
anonymous or merged constants cannot safely be selected by crate name.
This deliberately costs SRAM rather than risking a flash reference. Flash
remains the persistent source of the initialized image; DRAM holds the
runtime copy. The hooks do not use PSRAM as internal-memory replacement.

The independent R8 application (R2 candidate) confirmed all 30 nominal
functions and 212 literal pools in instruction SRAM, with nominal jump
tables and constants in data SRAM. It used an application-owned clock
placement rule. The incremental shared SRAM cost was 41,288 bytes versus
R1 (approximately 81 KiB cumulatively versus flash-only V0, across the
bench images). In R8, 200 KiB of pressure/INT8 test assets were deliberately
kept outside the generic `.rodata.*` input selection in `.srodata.*` and
verified in flash. This is an application policy example, not a blanket
exception for control data or a guarantee for other linker layouts.

Large future model weights or other assets require an explicit memory
budget and an application-specific placement policy; do not silently
remove the broad data selection or assume all 512 KiB is free. Any exclusion
must be shown unreachable from the nominal control path and checked again.

Application-owned clock callbacks (including their callees), and other
nominal-path code outside the matched crates, must also execute from internal
memory. For example, use the pinned HAL's `#[esp_hal::ram]` annotation on a
non-inlined clock callback and inspect its linked instructions/calls. The
annotation alone does not move its callees. ROM routines may be used if
verified not to fetch flash data. Do not assume the names in these hooks
constitute a complete call-graph proof.

## Image gate and qualification

For each actual firmware ELF:

- Produce and inspect its linker map and disassembly, with and without the
  hooks. The nominal control path (including clock callbacks, all direct
  and indirect callees, literal pools, jump tables, constants and referenced
  data) must not fetch from flash or PSRAM. All executable instructions must
  reside in instruction SRAM or verified on-chip ROM; data must be internal.
  Diagnose any remaining flash references, separating unreachable diagnostic
  and panic paths from nominal paths. Do not use the hook as a guarantee of
  cache-disable safety for exception paths. Inspect the final image even if
  all ordinary `.rodata` has moved to `.data`.
- Check the actual linker memory regions, IRAM/DRAM/stack and shared SRAM
  consumption. The measured 38 KiB increment is not a guaranteed footprint
  or a statement that all nominal SRAM is available.
- Compiler, optimization, LTO, section layout and HAL changes can invalidate
  name-based section placement. Missing critical placement is a failed
  integration gate, not permission to assume the hook works.
- Requalify the complete image with real monotonic timestamps, 416 Hz
  nominal operation, cold start and first recovery, watchdog, real driver
  acquisition and interrupts, representative data/instruction cache
  pressure (including deliberate instruction-cache displacement), and eventual
  neural/second-core load. R7 P02 isolated watchdog timing was blocked by a
  bench clock regression; R8 P03 subsequently passed (10,000 calls, median
  0.39 us). Distinguish the estimator
  and full software-cycle deadlines from acquisition, scheduling and motor
  output latency.
- The independent physical/scheduling watchdog remains required. Do not
  automatically reconstruct/rearm following a deadline or safety fault.
  No motor output or arm authorization is supplied by this fragment.

This reference does not implement ATT-09 or remove the physical/dynamic
qualification gates. Flash and motor tests require separate authorization.
