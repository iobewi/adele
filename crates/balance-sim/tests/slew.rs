use balance_sim::clock::{Error, StepEdge};
use balance_sim::slew::SlewClock;

fn advance(clock: &mut SlewClock, end: u64, chunk: u64) -> Vec<StepEdge> {
    let mut edges = Vec::new();
    while clock.time_ns() < end {
        let boundary = clock.next_boundary_ns().unwrap().unwrap_or(end);
        let at = boundary.min(end).min(clock.time_ns() + chunk);
        if let Some(edge) = clock.advance_to(at).unwrap() {
            edges.push(edge);
        }
    }
    edges
}

#[test]
fn ramp_edges_match_integer_quadratic_oracle() {
    // a=2000 steps/s², target=1000 after 0.5 seconds.
    // Ramp phase = 1000*t², then phase = 250+1000*(t-0.5).
    for sign in [-1, 1] {
        let mut clock = SlewClock::new(0, 15_000, 2000.0).unwrap();
        assert!(!clock.authorize(sign * 1000));
        assert_eq!(clock.rate_steps_s(), 0.0);
        let events = advance(&mut clock, 1_000_000_000, 71_321_997);
        assert_eq!(events.len(), 750);
        for (index, edge) in events.iter().enumerate() {
            let n = (index + 1) as u128;
            let tick = u128::from(edge.time_ns);
            if n <= 250 {
                assert!(1000 * tick * tick >= n * 10u128.pow(18));
                assert!(1000 * (tick - 1) * (tick - 1) < n * 10u128.pow(18));
            } else {
                assert_eq!(tick, 500_000_000 + (n - 250) * 1_000_000);
            }
            assert_eq!(edge.direction, sign as i8);
            assert_eq!(edge.count, i64::from(sign) * n as i64);
        }
    }
}

#[test]
fn reversal_hold_and_fractional_knots_are_partition_invariant() {
    let mut a = SlewClock::new(7, 15_000, 3333.123456).unwrap();
    let mut b = a;
    for (target, end) in [
        (812, 500_000_007),
        (-651, 1_000_000_007),
        (0, 1_500_000_007),
        (100, 2_000_000_007),
    ] {
        a.authorize(target);
        b.authorize(target);
        assert_eq!(
            advance(&mut a, end, 17_331),
            advance(&mut b, end, 99_876_543)
        );
        assert_eq!(a, b);
    }
    let count = a.count();
    a.disable();
    assert_eq!(a.rate_steps_s(), 0.0);
    assert_eq!(a.next_boundary_ns().unwrap(), None);
    assert!(advance(&mut a, 3_000_000_007, 100_000_000).is_empty());
    assert_eq!(a.count(), count);
    assert!(a.authorize(20_000));
    assert_eq!(a.rate_steps_s(), 0.0);
}

#[test]
fn acceleration_quantization_never_rounds_above_requested_limit() {
    let mut clock = SlewClock::new(0, 15_000, 1.0000009).unwrap();
    clock.authorize(100);
    assert!(clock.advance_to(100_000_000).unwrap().is_none());
    assert_eq!(clock.rate_steps_s(), 0.1);
}

#[test]
fn disable_discards_partial_ramp_phase_before_rearm() {
    let mut clock = SlewClock::new(0, 15_000, 1000.0).unwrap();
    clock.authorize(100);
    assert!(advance(&mut clock, 20_000_000, 20_000_000).is_empty());
    clock.disable();
    let mut reference = SlewClock::new(20_000_000, 15_000, 1000.0).unwrap();
    clock.authorize(100);
    reference.authorize(100);
    assert_eq!(
        advance(&mut clock, 200_000_000, 41_000_000),
        advance(&mut reference, 200_000_000, 41_000_000)
    );
}

#[test]
fn ramp_rejects_skipped_edges_and_decelerates_before_reversal() {
    let mut clock = SlewClock::new(0, 15_000, 1000.0).unwrap();
    clock.authorize(100);
    advance(&mut clock, 100_000_000, 100_000_000);
    assert_eq!(clock.rate_steps_s(), 100.0);
    clock.authorize(-100);
    let initial = clock;
    assert_eq!(clock.advance_to(300_000_000), Err(Error::SkippedEdge));
    assert_eq!(clock, initial);
    let positive_edges = advance(&mut clock, 200_000_000, 100_000_000);
    assert!(positive_edges.iter().all(|edge| edge.direction == 1));
    assert_eq!(clock.rate_steps_s(), 0.0);
    let negative_edges = advance(&mut clock, 300_000_000, 100_000_000);
    assert!(negative_edges.iter().all(|edge| edge.direction == -1));
    assert_eq!(negative_edges.len(), 5);
    assert_eq!(clock.rate_steps_s(), -100.0);
    assert_eq!(clock.advance_to(0), Err(Error::TimeRegression));
    assert!(SlewClock::new(0, 15_001, 1.0).is_err());
    assert!(SlewClock::new(0, 15_000, f64::NAN).is_err());
}
