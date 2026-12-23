use balance_sim::closed_loop::{
    mechanics,
    robustness::{cases, Case, Parameter, MATCH_NS},
    trial::{run_robust, Stop},
    Fixture,
};
use balance_sim::integrator::{advance, Limits, Plant};
use balance_sim::mechanics::{Loads, State};

#[test]
fn sim08_manifest_and_uncontrolled_pulse() {
    for fixture in [Fixture::IdealF1, Fixture::DynamicF6] {
        let manifest = cases(fixture);
        assert_eq!(manifest.iter().filter(|c| c.required_r1()).count(), 6);
        for p in [Parameter::Mass, Parameter::Inertia, Parameter::Height] {
            assert!(manifest.contains(&Case::Scale(p, -10)));
            assert!(manifest.contains(&Case::Scale(p, 10)));
        }
    }
    let model = mechanics().unwrap();
    let mut angles = Vec::new();
    for force in [0.0, -1.0, 1.0] {
        let report = advance(
            Plant::Mechanics {
                model: &model,
                loads: Loads {
                    axle_force_n: force,
                    ..Loads::default()
                },
            },
            State::default(),
            0,
            100_000_000,
            Limits::default(),
        )
        .unwrap();
        assert_eq!(report.time_ns, 100_000_000);
        assert!(report.termination.is_none());
        angles.push(report.state.pitch_rad.to_degrees());
    }
    assert!(angles[0].abs() < 1e-12);
    assert!((angles[1] - angles[0]).abs() >= 0.1);
    assert!((angles[2] - angles[0]).abs() >= 0.1);
    assert!((angles[1] + angles[2]).abs() < 1e-8);
}

#[test]
fn sim08_injection_and_drop_train() {
    let base = run_robust(Fixture::IdealF1, 2000, 1, 4_100_000_000, Case::Matched).unwrap();
    let pulse = run_robust(Fixture::IdealF1, 2000, 1, 4_100_000_000, Case::Pulse(1)).unwrap();
    assert_eq!(base.stop, Stop::Horizon);
    // A genuine plant/control stop is a campaign result, not a passing
    // robustness claim. Account for the supported prefix even on a fault.
    let applied = pulse
        .duration_ns
        .saturating_sub(4_000_000_000)
        .min(100_000_000);
    assert!(applied > 0);
    assert!((pulse.impulse_n_s - applied as f64 * 1e-9).abs() <= 1e-6);
    assert_eq!(base.impulse_n_s, 0.0);
    assert!(pulse.comparison.len() <= base.comparison.len());
    assert_eq!(pulse.comparison[1].0, MATCH_NS);
    assert!(base
        .comparison
        .iter()
        .zip(&pulse.comparison)
        .any(|(a, b)| (a.1 - b.1).abs() > 1e-5));
    let missing = run_robust(Fixture::DynamicF6, 2000, 1, 4_100_000_000, Case::Drop(8)).unwrap();
    assert!(matches!(missing.stop, Stop::Control(_)));
    assert!(missing.dropped_samples > 0);
    let last = missing.trace.last().unwrap();
    assert_eq!(last.applied_steps_s, None);
    assert_eq!(last.executed_steps_s, 0.0);
}
