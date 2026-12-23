#!/usr/bin/env python3
"""SIM-05 permanent behavioral mutants in a disposable workspace."""
from pathlib import Path
import shutil
import subprocess
import sys
import tempfile

ROOT = Path(__file__).resolve().parents[1]
# Mutations intentionally alter one physical or numerical contract each.
MUTANTS = [
    ("gravity sign", "- g * sin", "+ g * sin", "s1_static"),
    ("axle sign", "axle * cos -", "-axle * cos -", "s1_static"),
    ("angular lever arm", "+ alpha * sz", "- alpha * sz", "s1_static"),
    ("centripetal sign", "- omega2 * sz", "+ omega2 * sz", "s1_static"),
    ("mounting sign", "* f64::from(axis.signum())", "* 1.0", "s1_world"),
    ("gyro conversion", "180_000.0 / std::f64::consts::PI", "180.0 / std::f64::consts::PI", "s2_physical_conversion"),
    ("local gravity wrongly used", "let g = params.gravity_m_s2.value;", "let g = STANDARD_GRAVITY_M_S2;", "s1_world"),
    ("raw rounding", ".round();", ".trunc();", "s2_raw_quantization"),
    ("saturation lost", "let saturated = rounded < f64::from(self.min_code) || rounded > f64::from(self.max_code);", "let saturated = false;", "s2_raw_quantization"),
    ("API domain ignored", "magnitude <= bound * denominator && integer.abs() <= bound", "true", "s2_api_range"),
    ("bias sign", "+ self.config.bias_si[i].value", "- self.config.bias_si[i].value", "s2_mixing"),
    ("drift sign", "+= self.config.drift_rate_si_s[i].value * dt", "-= self.config.drift_rate_si_s[i].value * dt", "s2_mixing"),
    ("colliding streams", "Stream::new(seed, base + i)", "Stream::new(seed, base + 0 * i)", "s2_noise_distribution"),
    ("filter ignored", "keep * self.filtered[i]", "keep * next[i]", "s2_causal_filter"),
    ("time regression accepted", "time_ns <= self.time_ns", "time_ns < self.time_ns", "s2_transactional"),
    ("invalid contact accepted", "if !evaluation.contact.status.is_supported()", "if false", "s1_supported"),
]

failed = []
with tempfile.TemporaryDirectory(prefix="adele-sim05-mutations-") as directory:
    work = Path(directory) / "workspace"
    shutil.copytree(ROOT, work, ignore=shutil.ignore_patterns(".git", "target", "__pycache__"))
    source = work / "crates/balance-sim/src/sensor.rs"
    original = source.read_text()
    for name, old, new, filt in MUTANTS:
        if original.count(old) != 1:
            raise RuntimeError(f"mutation anchor not unique: {name}")
        source.write_text(original.replace(old, new))
        result = subprocess.run(
            ["cargo", "test", "-p", "balance-sim", "--test", "sensor", filt],
            cwd=work, capture_output=True, text=True,
        )
        log = result.stdout + result.stderr
        killed = result.returncode != 0 and "test result: FAILED" in log
        print(f"S/{name}: {'DETECTED' if killed else 'SURVIVED / BLOCKED'}", flush=True)
        if not killed:
            print(log)
            failed.append(name)
        source.write_text(original)
print(f"SIM-05: {len(MUTANTS) - len(failed)}/{len(MUTANTS)} behavioral mutants detected")
if failed:
    sys.exit(1)
