//! One registered robustness case; gains are fixed and there is no search.
use balance_sim::closed_loop::{
    robustness::{cases, Case, MATCH_NS},
    trial::run_robust,
    Fixture, HORIZON_NS,
};
use std::io::{BufWriter, Write};

fn main() -> Result<(), Box<dyn std::error::Error>> {
    let args: Vec<_> = std::env::args().skip(1).collect();
    if args.len() < 2 {
        return Err("usage: sim08_trial F1|F6 list | CASE angle_mdeg seed output_prefix".into());
    }
    let fixture = match args[0].as_str() {
        "F1" => Fixture::IdealF1,
        "F6" => Fixture::DynamicF6,
        _ => return Err("unknown fixture".into()),
    };
    if args[1] == "list" && args.len() == 2 {
        for case in cases(fixture) {
            println!("{};{}", case.name(), case.required_r1());
        }
        return Ok(());
    }
    if args.len() != 5 {
        return Err("case, angle, seed and output prefix required".into());
    }
    let case = cases(fixture)
        .into_iter()
        .find(|c| c.name() == args[1])
        .ok_or("unknown case")?;
    let t = run_robust(
        fixture,
        args[2].parse()?,
        args[3].parse()?,
        HORIZON_NS,
        case,
    )?;
    println!(
        "{:?};{};{};{};{};{};{};{};{};{};{};{};{};{};{};{};{};{};{};{}",
        t.stop,
        t.duration_ns,
        t.arm_ns,
        t.release_ns,
        t.peak_pitch_deg,
        t.peak_after_two_s_deg,
        t.rms_after_two_s_deg.unwrap_or(f64::NAN),
        t.applied_samples,
        t.saturated_samples,
        t.effort_steps2_s,
        t.peak_displacement_m,
        t.peak_velocity_m_s,
        t.final_state.position_m,
        t.final_state.velocity_m_s,
        t.settling_ns.map_or(-1, |ns| ns as i64),
        t.speed_bound_ns,
        t.slew_bound_ns,
        t.torque_bound_ns,
        t.impulse_n_s,
        t.dropped_samples
    );
    let mut trace = BufWriter::new(std::fs::File::create(format!("{}.trace", args[4]))?);
    for row in &t.trace {
        writeln!(trace, "{row:?}")?;
    }
    trace.flush()?;
    if case.matched() {
        let mut grid = BufWriter::new(std::fs::File::create(format!("{}.grid", args[4]))?);
        for (ns, pitch) in t.comparison {
            // Terminal off-grid points are in the event trace, not paired.
            if ns.is_multiple_of(MATCH_NS) {
                writeln!(grid, "{ns},{pitch}")?;
            }
        }
        grid.flush()?;
    }
    if case == Case::Drop(8) && t.dropped_samples == 0 {
        return Err("drop train never activated".into());
    }
    Ok(())
}
