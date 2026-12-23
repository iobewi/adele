#!/usr/bin/env python3
"""Short SIM-08 regression mutations, not full robustness campaigns."""
from pathlib import Path
import shutil
import subprocess
import tempfile

MUTANTS = (
    ("pulse_suppressed", "src/closed_loop/robustness.rs", "=> n as f64,", "=> 0.0,", "sim08_injection_and_drop_train"),
    ("drops_suppressed", "src/closed_loop/trial.rs", "let missing = due && result.dropped_samples < case.drops();", "let missing = false;", "sim08_injection_and_drop_train"),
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
            result = subprocess.run(["cargo", "test", "-p", "balance-sim", "--test", "robustness", test], cwd=copy, capture_output=True, text=True)
            if result.returncode == 0 or "test result: FAILED" not in result.stdout or "running 1 test" not in result.stdout:
                raise RuntimeError(f"{name}: not killed by assertion\n{result.stdout}\n{result.stderr}")
            print(f"{name}: KILLED")

if __name__ == "__main__":
    main()
