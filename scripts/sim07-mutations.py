#!/usr/bin/env python3
"""Isolated SIM-07 mutation probes: tests must fail, not merely compilation."""
from pathlib import Path
import shutil
import subprocess
import tempfile

MUTANTS = (
    ("polarity", "crates/balance-sim/src/closed_loop.rs", "motor_sign: -1,", "motor_sign: 1,", "sim07_signed_training_releases_use_production_feedback"),
    ("slew_metrics", "crates/balance-sim/src/closed_loop/trial.rs", "result.slew_bound_ns += interval_ns;", "result.slew_bound_ns += 0;", "sim07_signed_training_releases_use_production_feedback"),
    ("field_damping", "crates/balance-sim/src/closed_loop.rs", "Fixture::DynamicF6 => 0.05,", "Fixture::DynamicF6 => 0.0,", "sim07_manifest_and_real_adapter"),
    ("angle_partition", "crates/balance-sim/src/closed_loop.rs", "625 + 120 * j", "2000 + 120 * j", "sim07_scenario_partitions_are_disjoint"),
)


def main():
    root = Path(__file__).resolve().parents[1]
    for name, file, before, after, test in MUTANTS:
        with tempfile.TemporaryDirectory(prefix="sim07-mutant-") as temporary:
            repo = Path(temporary) / "repo"
            shutil.copytree(root, repo, ignore=shutil.ignore_patterns(".git", "target", "__pycache__"))
            path = repo / file
            source = path.read_text()
            if source.count(before) != 1:
                raise RuntimeError(f"{name}: mutation anchor is not unique")
            path.write_text(source.replace(before, after))
            result = subprocess.run(["cargo", "test", "-p", "balance-sim", "--test", "closed_loop", test], cwd=repo, capture_output=True, text=True, check=False)
            if result.returncode == 0 or "test result: FAILED" not in result.stdout or "running 1 test" not in result.stdout:
                raise RuntimeError(f"{name}: not killed by a test assertion\n{result.stdout}\n{result.stderr}")
            print(f"{name}: KILLED")


if __name__ == "__main__":
    main()
