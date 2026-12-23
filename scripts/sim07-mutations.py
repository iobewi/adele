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
    ("truth_command", "crates/balance-sim/src/closed_loop/trial.rs", "actuator.authorize(rate)?;", "actuator.authorize((state.pitch_rad * 1000.0) as i32)?;", "sim07_replay_observations_and_executed_rate"),
    ("ignored_slip", "crates/balance-sim/src/closed_loop/trial.rs", "Some(Stop::Slip)", "None", "sim07_pd_stops_keep_prefix_and_metrics"),
    ("ignored_fault", "crates/balance-sim/src/closed_loop/trial.rs", "if let Some(fault) = adapter.fault() {\n            actuator.inhibit()?;", "if let Some(fault) = adapter.fault().filter(|_| false) {\n            actuator.inhibit()?;", "sim07_pd_stops_keep_prefix_and_metrics"),
    ("truncated_horizon", "crates/balance-sim/src/closed_loop/trial.rs", "let end = release_ns + horizon_ns;", "let end = release_ns + horizon_ns / 2;", "sim07_replay_observations_and_executed_rate"),
    ("lost_peak", "crates/balance-sim/src/closed_loop/trial.rs", "result.peak_pitch_deg.max(angle.abs())", "result.peak_pitch_deg", "sim07_pd_stops_keep_prefix_and_metrics"),
    ("lost_rms", "crates/balance-sim/src/closed_loop/trial.rs", "rms_integral / rms_duration", "0.0 * rms_integral / rms_duration", "sim07_pd_stops_keep_prefix_and_metrics"),
    ("lost_effort", "crates/balance-sim/src/closed_loop/trial.rs", "f64::from(demand).powi(2) * dt", "0.0", "sim07_pd_stops_keep_prefix_and_metrics"),
    ("lost_displacement", "crates/balance-sim/src/closed_loop/trial.rs", "result.peak_displacement_m.max(state.position_m.abs())", "0.0", "sim07_pd_stops_keep_prefix_and_metrics"),
    ("lost_velocity", "crates/balance-sim/src/closed_loop/trial.rs", "result.peak_velocity_m_s.max(state.velocity_m_s.abs())", "0.0", "sim07_pd_stops_keep_prefix_and_metrics"),
    ("torque_left_only", "crates/balance-sim/src/closed_loop/trial.rs", "(u64::from(start_bound) + u64::from(end_bound)) * interval_ns", "2 * u64::from(end_bound) * interval_ns", "sim07_torque_occupancy_includes_both_limits"),
    ("lost_saturation", "crates/balance-sim/src/closed_loop/trial.rs", "result.saturated_samples += 1;", "result.saturated_samples += 0;", "sim07_saturation_and_speed_occupancy_match_trace"),
    ("lost_speed_occupancy", "crates/balance-sim/src/closed_loop/trial.rs", "result.speed_bound_ns += interval_ns;", "result.speed_bound_ns += 0;", "sim07_saturation_and_speed_occupancy_match_trace"),
    ("lost_torque_occupancy", "crates/balance-sim/src/closed_loop/trial.rs", "result.torque_bound_ns = torque_twice_ns.div_ceil(2);", "result.torque_bound_ns = 0;", "sim07_pd_stops_keep_prefix_and_metrics"),
    ("loose_settling", "crates/balance-sim/src/closed_loop/trial.rs", "if angle.abs() > 1.0 {", "if angle.abs() > 5.0 {", "sim07_signed_training_releases_use_production_feedback"),
    ("missing_fault_inhibition", "crates/balance-sim/src/closed_loop/trial.rs", "if let Some(fault) = adapter.fault() {\n            actuator.inhibit()?;", "if let Some(fault) = adapter.fault() {", "sim07_pd_stops_keep_prefix_and_metrics"),
    ("missing_slip_inhibition", "crates/balance-sim/src/closed_loop/trial.rs", "if stop != Stop::Contact || matches!(&actuator, Actuator::Ideal(_)) {", "if stop != Stop::Contact && stop != Stop::Slip || matches!(&actuator, Actuator::Ideal(_)) {", "sim07_pd_stops_keep_prefix_and_metrics"),
    ("field_not_disabled", "crates/balance-sim/src/closed_loop/trial.rs", "drive.authorize(false, 0)?;", "drive.authorize(true, 0)?;", "sim07_inhibition_clears_pending_target_and_field"),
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
            target = ["--lib"] if test in ("sim07_replay_observations_and_executed_rate", "sim07_torque_occupancy_includes_both_limits", "sim07_inhibition_clears_pending_target_and_field") else ["--test", "closed_loop"]
            result = subprocess.run(["cargo", "test", "-p", "balance-sim", *target, test], cwd=repo, capture_output=True, text=True, check=False)
            if result.returncode == 0 or "test result: FAILED" not in result.stdout or "running 1 test" not in result.stdout:
                raise RuntimeError(f"{name}: not killed by a test assertion\n{result.stdout}\n{result.stderr}")
            print(f"{name}: KILLED")


if __name__ == "__main__":
    main()
