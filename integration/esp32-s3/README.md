# ESP32-S3 integration — V3 IRAM placement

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

Use the supplied `rwtext_hook.x` from the application link search path.
The pinned HAL includes this file **inside** its `.rwtext` output section
when the `use_rwtext_ld_hook` configuration is enabled. For example, in
the firmware's `.cargo/config.toml`, alongside its existing target flags:

```toml
[env]
ESP_HAL_CONFIG_USE_RWTEXT_LD_HOOK = "true"
```

The application can copy the hook into its manifest directory and add that
directory to the linker script search path using its own `build.rs`:

```rust
fn main() {
    println!("cargo:rerun-if-changed=rwtext_hook.x");
    println!("cargo:rustc-link-search={}", env!("CARGO_MANIFEST_DIR"));
}
```

Keep the normal HAL linker script (`-Tlinkall.x`), target and startup
configuration. Do not pass this section fragment as a separate `-T`
script. Configure the processor explicitly for 240 MHz. The hook matches
crate-qualified text and literal sections and wide integer helpers as in V3;
it is intentionally broad rather than an unqualified finer selection.
Do not enable it for other targets by default.

## Image gate and qualification

For each actual firmware ELF:

- Produce and inspect its linker map and disassembly, with and without the
  hook. Confirm the estimator, controller, supervisor, called compiler
  helpers and required literal pools are in the intended internal-memory
  sections; account for transitive calls and any remaining flash accesses.
- Check the actual linker memory regions, IRAM/DRAM/stack and shared SRAM
  consumption. The measured 38 KiB increment is not a guaranteed footprint
  or a statement that all nominal SRAM is available.
- Compiler, optimization, LTO, section layout and HAL changes can invalidate
  name-based section placement. Missing critical placement is a failed
  integration gate, not permission to assume the hook works.
- Requalify the complete image with real monotonic timestamps, 416 Hz
  nominal operation, cold start and first recovery, watchdog, real driver
  acquisition and interrupts, representative data/instruction cache
  pressure, and eventual neural/second-core load. Distinguish the estimator
  and full software-cycle deadlines from acquisition, scheduling and motor
  output latency.
- The independent physical/scheduling watchdog remains required. Do not
  automatically reconstruct/rearm following a deadline or safety fault.
  No motor output or arm authorization is supplied by this fragment.

This reference does not implement ATT-09 or remove the physical/dynamic
qualification gates. Flash and motor tests require separate authorization.
