#!/usr/bin/env python3
"""Short SIM-08 regression mutations, not full robustness campaigns."""
from pathlib import Path
import shutil
import subprocess
import tempfile

MUTANTS = (
    ("pulse_suppressed", "src/closed_loop/robustness.rs", "=> n as f64,", "=> 0.0,", "sim08_injection_and_drop_train"),
    ("physical_pulse_suppressed", "src/closed_loop/trial.rs", "slew_limit_rad_s2: slew,\n            loads,", "slew_limit_rad_s2: slew,\n            loads: ExternalLoads::default(),", "sim08_injection_and_drop_train"),
    ("physical_f6_pulse_suppressed", "src/closed_loop/trial.rs", "drive.advance_to(\n                        inputs.model,\n                        inputs.motor,\n                        end,\n                        inputs.loads,", "drive.advance_to(\n                        inputs.model,\n                        inputs.motor,\n                        end,\n                        ExternalLoads::default(),", "sim08_injection_and_drop_train"),
    ("detent_reduced", "src/closed_loop/robustness.rs", "detent_nm: q(if case == Case::Friction { 0.0 } else { 0.03 }),", "detent_nm: q(if case == Case::Friction { 0.0 } else { 0.005 }),", "sim08_manifest_values_and_frozen_gains"),
    ("scale_neutralized", "src/closed_loop/robustness.rs", "quantity.value *= 1.0 + f64::from(percent) / 100.0;", "quantity.value *= 1.0;", "sim08_manifest_values_and_frozen_gains"),
    ("frozen_ki_changed", "src/closed_loop/robustness.rs", "ki: Gain::new(8_000_000, 1_000_000),", "ki: Gain::new(7_000_000, 1_000_000),", "sim08_manifest_values_and_frozen_gains"),
    ("slew_neutralized", "src/closed_loop/robustness.rs", "Case::Slew50 => slew = 50.0,", "Case::Slew50 => slew = 20.0,", "sim08_manifest_values_and_frozen_gains"),
    ("late_delivery_suppressed", "src/closed_loop/trial.rs", "Some(9_000_000)", "Some(0)", "sim08_contact_guard_and_late_delivery"),
    ("drops_suppressed", "src/closed_loop/trial.rs", "let missing = due && result.dropped_samples < case.drops();", "let missing = false;", "sim08_injection_and_drop_train"),
    ("inhibition_field_ignored", "src/drive.rs", "Ok(!enabled && rate == 0.0 && next_boundary()?.is_none())", "Ok(rate == 0.0 && next_boundary()?.is_none())", "sim08_inhibition_predicates_are_independent"),
    ("inhibition_rate_ignored", "src/drive.rs", "Ok(!enabled && rate == 0.0 && next_boundary()?.is_none())", "Ok(!enabled && next_boundary()?.is_none())", "sim08_inhibition_predicates_are_independent"),
    ("inhibition_boundary_ignored", "src/drive.rs", "Ok(!enabled && rate == 0.0 && next_boundary()?.is_none())", "Ok(!enabled && rate == 0.0)", "sim08_inhibition_predicates_are_independent"),
    ("terminal_actuator_ignored", "src/closed_loop/trial.rs", "if !actuator.is_inhibited()? || adapter.demand().is_some() {", "if adapter.demand().is_some() {", "sim08_terminal_verification_checks_actuator_and_demand"),
    ("terminal_demand_ignored", "src/closed_loop/trial.rs", "if !actuator.is_inhibited()? || adapter.demand().is_some() {", "if !actuator.is_inhibited()? {", "sim08_terminal_verification_checks_actuator_and_demand"),
    ("terminal_verification_disabled", "src/closed_loop/trial.rs", "if !actuator.is_inhibited()? || adapter.demand().is_some() {", "if false && (!actuator.is_inhibited()? || adapter.demand().is_some()) {", "sim08_terminal_verification_checks_actuator_and_demand"),
    ("ideal_inhibition_bypassed", "src/closed_loop/trial.rs", "inhibition_complete(false, clock.rate_steps_s(), || clock.next_boundary_ns())?", "true", "sim08_terminal_verification_checks_actuator_and_demand"),
    ("dynamic_inhibition_bypassed", "src/closed_loop/trial.rs", "Self::Dynamic(drive) => drive.is_inhibited()?,", "Self::Dynamic(_) => true,", "sim08_terminal_verification_checks_actuator_and_demand"),
)

def main():
    root = Path(__file__).resolve().parents[1]
    for name, file, before, after, test in MUTANTS:
        with tempfile.TemporaryDirectory(prefix="sim08-mutant-") as directory:
            copy = Path(directory) / "repo"
            shutil.copytree(root, copy, ignore=shutil.ignore_patterns(".git", "target", "__pycache__"))
            path = copy / "crates/balance-sim" / file
            source = path.read_text()
            if source.count(before) != 1:
                raise RuntimeError(f"{name}: mutation anchor not unique")
            path.write_text(source.replace(before, after))
            target = ["--lib"] if test in (
                "sim08_contact_guard_and_late_delivery",
                "sim08_manifest_values_and_frozen_gains",
                "sim08_inhibition_predicates_are_independent",
                "sim08_terminal_verification_checks_actuator_and_demand",
            ) else ["--test", "robustness"]
            result = subprocess.run(["cargo", "test", "-p", "balance-sim", *target, test], cwd=copy, capture_output=True, text=True)
            if result.returncode == 0 or "test result: FAILED" not in result.stdout or "running 1 test" not in result.stdout:
                raise RuntimeError(f"{name}: not killed by assertion\n{result.stdout}\n{result.stderr}")
            print(f"{name}: KILLED")

if __name__ == "__main__":
    main()
