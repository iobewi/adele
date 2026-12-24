#!/usr/bin/env python3
"""Short assertion-only SIM-09 regression mutation probes."""
from pathlib import Path
import shutil
import subprocess
import tempfile

MUTANTS = (
    ("gravity_sign", "src/identify.rs", "let a = beta * theta.sin();", "let a = -beta * theta.sin();", "sim09_prediction_negative_control"),
    ("acceleration_lever_removed", "src/identify.rs", "+ alpha * f.offset_z_m", "+ 0.0 * alpha * f.offset_z_m", "sim09_prediction_negative_control"),
    ("wrong_beta_prediction", "src/identify.rs", "let mut theta = f.initial_pitch_rad;", "let beta = beta * 1.2;\n    let mut theta = f.initial_pitch_rad;", "sim09_prediction_negative_control"),
    ("timestamp_check_removed", "src/identify.rs", "|| times.windows(2).any(|w| w[1] <= w[0])", "", "sim09_inverse_observations_and_rejections"),
    ("fixture_check_removed", "src/identify.rs", "if !f.anchored_gravity_only {", "if false {", "sim09_inverse_observations_and_rejections"),
    ("excitation_check_removed", "src/identify.rs", "if f.initial_pitch_rad.abs() < 0.005 {", "if false {", "sim09_inverse_observations_and_rejections"),
    ("mismatch_check_removed", "src/identify.rs", "if sse / n > limit {", "if false {", "sim09_inverse_observations_and_rejections"),
    ("scaled_inertia_ignored", "src/mechanics.rs", "let wheel_term = jw / r / r;", "let wheel_term = jw / r / r + 0.01;", "sim09_scale_and_lumped_ambiguity"),
    ("constant_truth_beta", "src/identify.rs", "        beta,\n        normalized_sse: sse,", "        beta: 39.2266,\n        normalized_sse: sse,", "sim09_non_nominal_ratio_and_offset"),
    ("longitudinal_lever_removed", "src/identify.rs", "- omega * omega * f.offset_x_m", "- 0.0 * omega * omega * f.offset_x_m", "sim09_non_nominal_ratio_and_offset"),
    ("longitudinal_alpha_removed", "src/identify.rs", "- alpha * f.offset_x_m", "- 0.0 * alpha * f.offset_x_m", "sim09_non_nominal_ratio_and_offset"),
    ("gyro_weight_swapped", "src/identify.rs", "        [noise.accel_sigma, noise.gyro_sigma]", "        [noise.gyro_sigma, noise.accel_sigma]", "sim09_noisy_fit_likelihood_and_profile"),
    ("profile_level_changed", "src/identify.rs", "3.841_459", "1.0", "sim09_noisy_fit_likelihood_and_profile"),
    ("profile_width_loosened", "src/identify.rs", "beta * 0.02", "beta * 0.2", "sim09_bound_residual_and_uncertainty"),
    ("noisy_residual_loosened", "src/identify.rs", "if noisy { 4.0 } else", "if noisy { 5.0 } else", "sim09_bound_residual_and_uncertainty"),
    ("bound_guard_removed", "src/identify.rs", "if beta - lo < 1e-5 || hi - beta < 1e-5 {", "if false {", "sim09_bound_residual_and_uncertainty"),
)

PY_MUTANTS = (
    ("scale_length_wrong", "k*inertia, length, k*torque", "k*inertia, k*length, k*torque"),
    ("profile_gate_ignored", "0 <= x <= PROFILE_TOL_WHITENED", "0 <= x"),
    ("quota_relaxed", "18 <= n <= 20", "17 <= n <= 20"),
    ("relative_prediction_gate_relaxed", "a <= (1e-8 if b == 0 else .5*b)", "a <= (1e-8 if b == 0 else b)"),
)


def main():
    root=Path(__file__).resolve().parents[1]
    for name,file,before,after,test in MUTANTS:
        with tempfile.TemporaryDirectory(prefix="sim09-mutant-") as directory:
            copy=Path(directory)/"repo"
            shutil.copytree(root,copy,ignore=shutil.ignore_patterns(".git","target","__pycache__"))
            path=copy/"crates/balance-sim"/file
            source=path.read_text()
            if source.count(before)!=1:
                raise RuntimeError(f"{name}: nonunique mutation anchor")
            path.write_text(source.replace(before,after))
            r=subprocess.run(["cargo","test","-p","balance-sim","--test","identification",test],cwd=copy,capture_output=True,text=True)
            if r.returncode==0 or "test result: FAILED" not in r.stdout or "running 1 test" not in r.stdout:
                raise RuntimeError(f"{name}: not killed by assertion\n{r.stdout}\n{r.stderr}")
            print(f"{name}: KILLED")
    for name,before,after in PY_MUTANTS:
        with tempfile.TemporaryDirectory(prefix="sim09-gate-mutant-") as directory:
            copy=Path(directory)
            for filename in ("sim09_checks.py","test_sim09_checks.py"):
                shutil.copyfile(root/"scripts"/filename,copy/filename)
            path=copy/"sim09_checks.py"
            source=path.read_text()
            if source.count(before)!=1:
                raise RuntimeError(f"{name}: nonunique mutation anchor")
            path.write_text(source.replace(before,after))
            r=subprocess.run(["python3","test_sim09_checks.py"],cwd=copy,capture_output=True,text=True)
            if r.returncode==0 or "FAILED (failures=" not in r.stderr:
                raise RuntimeError(f"{name}: not killed by assertion\n{r.stdout}\n{r.stderr}")
            print(f"{name}: KILLED")


if __name__=="__main__":
    main()
