use adele_web::state::project;
use balance_sim::closed_loop::{trial, Fixture};
use std::sync::{Arc, Mutex};

#[test]
fn nominal_f6_signed_counter_witness() {
    let samples = Arc::new(Mutex::new(Vec::new()));
    let output = samples.clone();
    trial::run_observed(
        Fixture::DynamicF6,
        1500,
        1,
        2_000_000_000,
        Box::new(move |observation| {
            if let Some(w) = observation.wheels {
                let mut list = output.lock().unwrap();
                let target = 500_000 * (list.len() as u64 + 1);
                if list.len() < 3 && w.sample_time_us >= target {
                    let frame = project(observation);
                    assert_eq!(frame["wheels"]["left"]["emitted_steps"], w.emitted_steps);
                    assert_eq!(frame["wheels"]["right"]["emitted_steps"], w.emitted_steps);
                    list.push((w.sample_time_us, w.emitted_steps));
                }
            }
        }),
    )
    .unwrap();
    let samples = samples.lock().unwrap();
    // Frozen nominal F6 witness from the independently qualified
    // GUI-06b base (same SIM-00 sources and seed). A physical-angle
    // or command-derived substitute must not match these exact counts.
    assert_eq!(
        &*samples,
        &[(500_000, 42), (1_000_000, 120), (1_500_000, 125)]
    );
}
