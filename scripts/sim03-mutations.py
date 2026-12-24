#!/usr/bin/env python3
"""Run temporary, single-site motor mutations; never publish mutant sources."""
from pathlib import Path
import subprocess
import sys
import shutil
import tempfile

root = Path(__file__).resolve().parents[1]
mutations = {
    "A01 reversed phase": (
        "command.position_rad - rotor_angle_rad",
        "rotor_angle_rad - command.position_rad",
    ),
    "A02 absolute speed drag": (
        "(rotor_rate_rad_s - command.rate_rad_s)",
        "rotor_rate_rad_s",
    ),
    "A03 ignore command capacity": (
        "rotor_limit.min(command_limit)",
        "rotor_limit",
    ),
    "A04 ignore rotor capacity": (
        "rotor_limit.min(command_limit)",
        "command_limit",
    ),
    "A05 remove saturation": (
        "raw.clamp(-available, available)",
        "raw",
    ),
    "A06 shift warning boundary": ("delta.abs() > FRAC_PI_2", "delta.abs() >= FRAC_PI_2"),
    "A07 reverse well boundary": ("remainder >= PI", "remainder > PI"),
    "A08 electrical cycles confused with full steps": (
        "f64::from(parameters.full_steps / 4)",
        "f64::from(parameters.full_steps)",
    ),
    "A09 wrong detent frequency": (
        "let steps = f64::from(self.parameters.full_steps);",
        "let steps = f64::from(self.parameters.full_steps / 4);",
    ),
    "A10 omit right wheel": (
        "motor_torque_nm: left.transmitted_nm + right.transmitted_nm,",
        "motor_torque_nm: left.transmitted_nm,",
    ),
    "A11 absolute rotor angle": (
        "let angle = state.position_m / radius - state.pitch_rad;",
        "let angle = state.position_m / radius;",
    ),
    "R1-01 independent quotient and remainder (original defect)": (
        "let well = (delta / TAU).round();\n        let remainder = (-well).mul_add(TAU, delta);",
        "let well = (delta / TAU).trunc();\n        let remainder = delta % TAU;",
    ),
    "R1-02 unfused phase reduction": (
        "(-well).mul_add(TAU, delta)",
        "delta - well * TAU",
    ),
    "R1-03 wrong negative half-open boundary": ("remainder < -PI", "remainder <= -PI"),
    "R1-04 exact unrepresentable well accepted": (
        "well.abs() >= (1_u64 << 53) as f64",
        "well.abs() > (1_u64 << 53) as f64",
    ),
    "A12 reverse passive friction": (
        "-passive.friction_nm.value",
        "passive.friction_nm.value",
    ),
}
command = ["cargo", "test", "-p", "balance-sim", "--test", "mechanics"]
failed = []
# Mutate only a disposable copy. Even SIGKILL cannot modify the checkout.
with tempfile.TemporaryDirectory(prefix="adele-mutations-") as directory:
    work = Path(directory) / "workspace"
    shutil.copytree(
        root, work, ignore=shutil.ignore_patterns(".git", "target", "__pycache__")
    )
    source = work / "crates/balance-sim/src/motor.rs"
    original = source.read_text()
    subprocess.run(command + ["motor_cases::"], cwd=work, check=True)
    subprocess.run(command + ["time_cases::m6_exact_well_limit_rejected"], cwd=work, check=True)
    for name, (old, new) in mutations.items():
        if original.count(old) != 1:
            raise RuntimeError(f"mutation anchor not unique: {name}")
        source.write_text(original.replace(old, new))
        test_filter = (
            "time_cases::m6_exact_well_limit_rejected"
            if name.startswith("R1-04")
            else "motor_cases::"
        )
        result = subprocess.run(
            command + [test_filter], cwd=work, capture_output=True, text=True
        )
        log = result.stdout + result.stderr
        # A compiler failure does not count as a killed behavioral mutation.
        killed = result.returncode != 0 and "test result: FAILED" in log
        print(f"{name}: {'DETECTED' if killed else 'SURVIVED / BLOCKED'}", flush=True)
        if not killed:
            print(log)
            failed.append(name)
        source.write_text(original)
if failed:
    sys.exit(1)
print(f"{len(mutations)}/{len(mutations)} behavioral mutants detected")
