#!/usr/bin/env python3
"""SIM-06 temporary mutations; compiler rejection is not detection."""
import pathlib
import shutil
import subprocess
import tempfile

ROOT = pathlib.Path(__file__).resolve().parents[1]
MUTANTS = [
    ("sensor.rs", "6 + base + i", "base + i", "sensor", "sim06_m12_brownian"),
    ("sensor.rs", "self.config.drift_sigma_si_sqrt_s[i].value * dt.sqrt()", "self.config.drift_sigma_si_sqrt_s[i].value * dt", "sensor", "sim06_m12_brownian"),
    ("sensor.rs", "interpolation == Interpolation::Hold", "false", "sensor", "sim06_m12_hold"),
    ("sensor.rs", "-1.0 / 6.0", "1.0 / 6.0", "sensor", "sim06_m12_hold"),
    ("sensor.rs", "self.filtered = self.input;", "self.filtered = [0.0; 3];", "sensor", "sim06_m12_hold"),
    ("sensor.rs", "|| self.min_code >= 0", "|| false", "sensor", "sim06_m12_hold"),
    ("sensor.rs", 'q.positive("analog scale")', 'q.validate("analog scale")', "sensor", "s2_transactional"),
    ("sensor.rs", "135.9", "200.0", "sensor", "sim06_m12_hold"),
    ("sensor.rs", "r < 1e-4", "r < 1e-2", "sensor", "sim06_m12_hold"),
    ("sensor.rs", "mix(seed).wrapping_add", "seed.wrapping_add", "sensor", "sim06_m12_brownian"),
    ("sensor_clock.rs", "advance_held_random(at, ideal, interpolation)", "advance_to(at, ideal, interpolation)", "sensor", "sim06_o5"),
    ("control_adapter.rs", "observation.acquisition_ns / 1000", "observation.acquisition_ns / 100", "control_adapter", "observation_boundary"),
    ("control_adapter.rs", "if self.watchdog_deadline_ns()?.is_some_and(|t| t <= at)", "if false", "control_adapter", "t1_watchdog"),
    ("control_adapter.rs", "self.latch(Fault::Production(fault), &mut Vec::new());", "self.fault = Some(Fault::Production(fault));", "control_adapter", "r1_m4"),
    ("control_adapter.rs", "self.transport.insert(", "self.transport.clear(); self.transport.insert(", "control_adapter", "r1_m14_long"),
    ("sensor.rs", "self.drift_stream[i].normal(self.config.drift_sigma_si_sqrt_s[i].value * dt.sqrt());", "self.drift_stream[i].normal(self.config.drift_sigma_si_sqrt_s[i].value * dt);", "sensor", "r1_m16_clocked"),
    ("sensor.rs", "|| self.max_code <= 0", "|| false", "sensor", "r1_m16_clocked"),
    ("observation_pipeline.rs", "Interpolation::Linear", "Interpolation::Hold", "control_adapter", "r1_m16_pipeline"),
    ("observation_pipeline.rs", "next.replace_at_current_time(right)?;", "let _ = right;", "control_adapter", "r1_m16_pipeline"),
    ("control_adapter.rs", "add(add(t, self.max_age_us)?, 1)?", "add(t, self.max_age_us)?", "control_adapter", "r1_m16_watchdog"),
    ("control_adapter.rs", "self.fault = None;", "/* retain fault */", "control_adapter", "r1_m16_watchdog"),
    ("control_adapter.rs", "pub fn reset(&mut self) -> Result<(), Fault> {\n        if self.pending.is_some()", "pub fn reset(&mut self) -> Result<(), Fault> {\n        if false", "control_adapter", "r1_m16_watchdog"),
    ("control_adapter.rs", ".filter(|_| self.demand.is_some())", ".filter(|_| false)", "control_adapter", "r2_m17"),
    ("control_adapter.rs", "at / 1000 - acquisition_ns / 1000 > self.max_age_us", "at / 1000 - acquisition_ns / 1000 > self.max_age_us + 1", "control_adapter", "r2_m18_arriving"),
    ("control_adapter.rs", "at / 1000 - acquisition_ns / 1000 > self.max_age_us", "at / 1000 - acquisition_ns / 1000 >= self.max_age_us", "control_adapter", "r2_m18_arriving"),
    ("control_adapter.rs", "while self\n            .transport", "if self\n            .transport", "control_adapter", "r2_m18_simultaneous"),
    ("control_adapter.rs", "self.gyro_origin_us = None;\n        self.transport.clear();", "self.gyro_origin_us = None;\n        /* retain transport */", "control_adapter", "r2_m18_disarm"),
    ("control_adapter.rs", "self.waiting.clear();\n        self.transport.clear();", "self.waiting.clear();\n        /* retain transport */", "control_adapter", "r2_m18_disarm"),
]
# Re-anchor current names; the Brownian expression occurs in two paths:
# mutate both, because the contractual property applies to both paths.
failed = []
with tempfile.TemporaryDirectory(prefix="adele-sim06-") as directory:
    work = pathlib.Path(directory) / "workspace"
    shutil.copytree(ROOT, work, ignore=shutil.ignore_patterns(".git", "target", "__pycache__"))
    for file, old, new, suite, filt in MUTANTS:
        path = work / "crates/balance-sim/src" / file
        original = path.read_text()
        if old not in original:
            raise RuntimeError(f"missing mutation anchor: {old}")
        path.write_text(original.replace(old, new))
        try:
            result = subprocess.run(["cargo", "test", "-p", "balance-sim", "--test", suite, filt],
                                    cwd=work, capture_output=True, text=True, timeout=60)
        except subprocess.TimeoutExpired:
            print(f"{file}/{old}: BLOCKED (timeout)", flush=True)
            failed.append(old)
            path.write_text(original)
            continue
        killed = result.returncode != 0 and "test result: FAILED" in result.stdout
        print(f"{file}/{old}: {'DETECTED' if killed else 'SURVIVED / BLOCKED'}", flush=True)
        if not killed:
            print(result.stdout + result.stderr)
            failed.append(old)
        path.write_text(original)
print(f"SIM-06: {len(MUTANTS) - len(failed)}/{len(MUTANTS)} detected")
if failed:
    raise SystemExit(1)
