//! Explicit one-scenario runner; no selected or qualified gains are embedded.
use balance_control::Gain;
use balance_sim::closed_loop::{trial::run, Fixture, Gains, HORIZON_NS};
use std::io::{BufWriter, Write};

fn main() -> Result<(), Box<dyn std::error::Error>> {
    let args: Vec<_> = std::env::args().skip(1).collect();
    if !(args.len() == 6 || args.len() == 7) {
        return Err("usage: sim07_trial F1|F6 angle_mdeg kp_num ki_num kd_num seed [trace_path]; denominator=1000000".into());
    }
    let fixture = match args[0].as_str() {
        "F1" => Fixture::IdealF1,
        "F6" => Fixture::DynamicF6,
        _ => return Err("unknown fixture".into()),
    };
    let gains = Gains {
        kp: Gain::new(args[2].parse()?, 1_000_000),
        ki: if args[3].parse::<i32>()? == 0 {
            Gain::new(0, 1)
        } else {
            Gain::new(args[3].parse()?, 1_000_000)
        },
        kd: Gain::new(args[4].parse()?, 1_000_000),
    };
    let trial = run(
        fixture,
        gains,
        args[1].parse()?,
        args[5].parse()?,
        HORIZON_NS,
    )?;
    println!(
        "{:?};{};{};{};{};{};{};{};{};{};{};{};{};{};{};{};{};{}",
        trial.stop,
        trial.duration_ns,
        trial.arm_ns,
        trial.release_ns,
        trial.peak_pitch_deg,
        trial.peak_after_two_s_deg,
        trial.rms_after_two_s_deg.unwrap_or(f64::NAN),
        trial.applied_samples,
        trial.saturated_samples,
        trial.effort_steps2_s,
        trial.peak_displacement_m,
        trial.peak_velocity_m_s,
        trial.final_state.position_m,
        trial.final_state.velocity_m_s,
        trial.settling_ns.map_or(-1, |ns| ns as i64),
        trial.speed_bound_ns,
        trial.slew_bound_ns,
        trial.torque_bound_ns
    );
    if let Some(path) = args.get(6) {
        let mut writer = BufWriter::new(std::fs::File::create(path)?);
        for row in trial.trace {
            writeln!(writer, "{row:?}")?;
        }
        writer.flush()?;
    }
    Ok(())
}
