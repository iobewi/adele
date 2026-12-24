#!/usr/bin/env python3
"""SIM-10 preregistered O-14/O-15 probes; no long simulation campaigns."""
from pathlib import Path
import shutil
import subprocess
import tempfile

ADMISSION = "sim10_identification_admission_boundaries"
INERTIA = "sim10_conditional_beta_inertia"
IDENTIFY = "crates/balance-sim/src/identify.rs"
TRIAL = "crates/balance-sim/src/closed_loop/trial.rs"
MUTANTS = (
    ("start_not_zero", IDENTIFY, "|| times.first() != Some(&0)", "", ADMISSION),
    ("horizon_unchecked", IDENTIFY, "|| times.last() != Some(&HORIZON_NS)", "", ADMISSION),
    ("nonfinite_sample", IDENTIFY, ".all(|x| x.is_finite())", ".all(|_| true)", ADMISSION),
    ("mixed_noise", IDENTIFY, "|| (noise.accel_sigma == 0.0) != (noise.gyro_sigma == 0.0)", "", ADMISSION),
    ("pose_guard", IDENTIFY, "|| f.initial_pitch_rad.abs() >= 0.3", "", ADMISSION),
    ("nonzero_low_excitation", IDENTIFY, "if f.initial_pitch_rad.abs() < 0.005 {", "if f.initial_pitch_rad == 0.0 {", ADMISSION),
    ("inertia_sign", TRIAL, "/ beta - m * (l * l + a * a)", "/ beta + m * (l * l + a * a)", INERTIA),
    ("parallel_axis_omitted", TRIAL, "/ beta - m * (l * l + a * a)", "/ beta - 0.0 * m * (l * l + a * a)", INERTIA),
    ("parallel_axis_offset_omitted", TRIAL, "/ beta - m * (l * l + a * a)", "/ beta - m * (l * l + 0.0 * a * a)", INERTIA),
    ("angle_guard_relaxed", "crates/balance-sim/src/closed_loop.rs", "max_abs_angle_mdeg: 30_000,", "max_abs_angle_mdeg: 80_000,", "sim10_closed_loop_safeguards"),
    ("sample_age_relaxed", "crates/balance-sim/src/closed_loop.rs", "max_sample_age_us: 7000,", "max_sample_age_us: 9000,", "sim10_closed_loop_safeguards"),
    ("first_zero_unchecked", TRIAL, "if command != VelocityCommand::ZERO {", "if false { let _ = command;", "sim10_closed_loop_safeguards"),
    ("watchdog_not_forwarded", TRIAL, "actuator.advance(inputs, state, start, end, watchdog)", "actuator.advance(inputs, state, start, end, false)", "sim10_watchdog_precedes_dynamic_step"),
    ("wrong_nominal_factor", "scripts/sim09_checks.py", "WRONG = 1.2 * BETA", "WRONG = 2.0 * BETA", "python"),
)


def main():
    root = Path(__file__).resolve().parents[1]
    for name, file, before, after, test in MUTANTS:
        with tempfile.TemporaryDirectory(prefix="sim10-mutant-") as directory:
            copy = Path(directory) / "repo"
            shutil.copytree(root, copy, ignore=shutil.ignore_patterns(".git", "target", "__pycache__"))
            path = copy / file
            source = path.read_text()
            if source.count(before) != 1:
                raise RuntimeError(f"{name}: nonunique mutation anchor")
            path.write_text(source.replace(before, after))
            if test == "python":
                command = ["python3", "scripts/test_sim09_checks.py", "Gates.test_frozen_wrong_reference"]
            else:
                target = ["--lib"] if test in (INERTIA, "sim10_closed_loop_safeguards", "sim10_watchdog_precedes_dynamic_step") else ["--test", "identification"]
                command = ["cargo", "test", "-p", "balance-sim", *target, test]
            result = subprocess.run(command, cwd=copy, capture_output=True, text=True)
            failed = ("Ran 1 test" in result.stderr and "FAILED (failures=1)" in result.stderr
                      if test == "python" else
                      "running 1 test" in result.stdout and "test result: FAILED" in result.stdout)
            if result.returncode == 0 or not failed:
                raise RuntimeError(f"{name}: not killed by assertion\n{result.stdout}\n{result.stderr}")
            print(f"{name}: KILLED", flush=True)


if __name__ == "__main__":
    main()
