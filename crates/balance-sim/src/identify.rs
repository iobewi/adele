//! SIM-09 observation-only fixed-axle gravity identification.
//! The sole fitted quantity is beta = m*g*l/C (s^-2). No plant truth,
//! wheel feedback, individual mass or inertia is accepted by the inverse API.

/// Calibrated SI sample in the known planar body frame.
#[derive(Clone, Copy, Debug, PartialEq)]
pub struct Sample {
    pub time_ns: u64,
    pub accel_m_s2: [f64; 3],
    pub gyro_rad_s: [f64; 3],
}

/// Independently known fixture metadata. Initial pitch is the calibrated
/// static pose before release, not the simulated trajectory's true pitch.
#[derive(Clone, Copy, Debug, PartialEq)]
pub struct Fixture {
    pub gravity: f64,
    pub offset_x_m: f64,
    pub offset_z_m: f64,
    pub initial_pitch_rad: f64,
    pub anchored_gravity_only: bool,
}

#[derive(Clone, Copy, Debug, PartialEq)]
pub struct Noise {
    pub gyro_sigma: f64,
    pub accel_sigma: f64,
}

#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum Error {
    InvalidInput,
    UnsupportedFixture,
    InsufficientExcitation,
    NonConvergence,
    BoundReached,
    ExcessiveUncertainty,
    NonUnique,
    ModelMismatch,
}

impl std::fmt::Display for Error {
    fn fmt(&self, f: &mut std::fmt::Formatter<'_>) -> std::fmt::Result {
        write!(f, "identification: {self:?}")
    }
}
impl std::error::Error for Error {}

/// Model prediction, not a measured angle.
#[derive(Clone, Copy, Debug, PartialEq)]
pub struct Prediction {
    pub pitch_rad: f64,
    pub sample: Sample,
}

#[derive(Clone, Copy, Debug, PartialEq)]
pub struct Estimate {
    pub beta: f64,
    pub normalized_sse: f64,
    pub whitened_sensitivity: f64,
    /// Conditional profile interval for the specified independent Gaussian
    /// noise likelihood. None for noiseless data.
    pub profile_95: Option<[f64; 2]>,
}

pub const BETA_BOUNDS: [f64; 2] = [5.0, 100.0];
pub const HORIZON_NS: u64 = 200_000_000;
const STEP_NS: u64 = 100_000;

fn validate_fixture(f: Fixture) -> Result<(), Error> {
    if !f.anchored_gravity_only {
        return Err(Error::UnsupportedFixture);
    }
    if ![f.gravity, f.offset_x_m, f.offset_z_m, f.initial_pitch_rad]
        .iter()
        .all(|v| v.is_finite())
        || f.gravity <= 0.0
        || f.initial_pitch_rad.abs() >= 0.3
    {
        return Err(Error::InvalidInput);
    }
    Ok(())
}

fn validate_times(times: &[u64]) -> Result<(), Error> {
    if times.len() < 3
        || times.first() != Some(&0)
        || times.last() != Some(&HORIZON_NS)
        || times.windows(2).any(|w| w[1] <= w[0])
    {
        return Err(Error::InvalidInput);
    }
    Ok(())
}

/// Nonlinear anchored prediction from metadata and candidate ratio only.
/// Integrates the candidate model by bounded-step RK4 on the time schedule.
pub fn predict(f: Fixture, beta: f64, times: &[u64]) -> Result<Vec<Prediction>, Error> {
    validate_fixture(f)?;
    validate_times(times)?;
    if !beta.is_finite() || !(BETA_BOUNDS[0]..=BETA_BOUNDS[1]).contains(&beta) {
        return Err(Error::InvalidInput);
    }
    let mut theta = f.initial_pitch_rad;
    let mut omega = 0.0;
    let mut at = 0;
    let mut result = Vec::with_capacity(times.len());
    for &time_ns in times {
        while at < time_ns {
            let ticks = (time_ns - at).min(STEP_NS);
            let h = ticks as f64 * 1e-9;
            let a = beta * theta.sin();
            let b = beta * (theta + h * omega / 2.0).sin();
            let c = beta * (theta + h * (omega + h * a / 2.0) / 2.0).sin();
            let d = beta * (theta + h * (omega + h * b / 2.0)).sin();
            theta += h * (6.0 * omega + h * (a + b + c)) / 6.0;
            omega += h * (a + 2.0 * b + 2.0 * c + d) / 6.0;
            at += ticks;
        }
        let alpha = beta * theta.sin();
        let sample = Sample {
            time_ns,
            accel_m_s2: [
                -f.gravity * theta.sin() + alpha * f.offset_z_m - omega * omega * f.offset_x_m,
                0.0,
                f.gravity * theta.cos() - alpha * f.offset_x_m - omega * omega * f.offset_z_m,
            ],
            gyro_rad_s: [0.0, omega, 0.0],
        };
        // Candidate bounds may cross the synthetic guard, but such a
        // prediction is not a supported observation and cannot be fitted.
        if !theta.is_finite() || theta.abs() >= std::f64::consts::FRAC_PI_3 {
            return Err(Error::UnsupportedFixture);
        }
        result.push(Prediction {
            pitch_rad: theta,
            sample,
        });
    }
    Ok(result)
}

fn residual(a: Sample, b: Sample, scales: [f64; 2]) -> f64 {
    a.accel_m_s2
        .into_iter()
        .zip(b.accel_m_s2)
        .map(|(x, y)| ((x - y) / scales[0]).powi(2))
        .chain(
            a.gyro_rad_s
                .into_iter()
                .zip(b.gyro_rad_s)
                .map(|(x, y)| ((x - y) / scales[1]).powi(2)),
        )
        .sum()
}

fn objective(f: Fixture, beta: f64, times: &[u64], rows: &[Sample], scales: [f64; 2]) -> f64 {
    predict(f, beta, times).map_or(f64::INFINITY, |p| {
        p.into_iter()
            .zip(rows)
            .map(|(a, b)| residual(a.sample, *b, scales))
            .sum()
    })
}

fn minimum(cost: &impl Fn(f64) -> f64, mut lo: f64, mut hi: f64) -> f64 {
    // Independent bounded searches, with no derivative or truth initialization.
    for _ in 0..64 {
        let a = lo + (hi - lo) / 3.0;
        let b = hi - (hi - lo) / 3.0;
        if cost(a) < cost(b) {
            hi = b;
        } else {
            lo = a;
        }
    }
    (lo + hi) / 2.0
}

/// Fit one supported 0.2 s anchored fall. Noise is an explicit conditional
/// likelihood, not an estimated confidence level for real robot data.
pub fn fit(f: Fixture, rows: &[Sample], noise: Noise) -> Result<Estimate, Error> {
    validate_fixture(f)?;
    let times: Vec<_> = rows.iter().map(|r| r.time_ns).collect();
    validate_times(&times)?;
    if !rows.iter().all(|r| {
        r.accel_m_s2
            .iter()
            .chain(&r.gyro_rad_s)
            .all(|x| x.is_finite())
    }) || ![noise.accel_sigma, noise.gyro_sigma]
        .iter()
        .all(|x| x.is_finite() && *x >= 0.0)
        || (noise.accel_sigma == 0.0) != (noise.gyro_sigma == 0.0)
    {
        return Err(Error::InvalidInput);
    }
    let noisy = noise.accel_sigma > 0.0;
    let scales = if noisy {
        [noise.accel_sigma, noise.gyro_sigma]
    } else {
        [1.0, 1.0]
    };
    if f.initial_pitch_rad.abs() < 0.005 {
        return Err(Error::InsufficientExcitation);
    }
    let cost = |b| objective(f, b, &times, rows, scales);
    let [lo, hi] = BETA_BOUNDS;
    let mut minima: Vec<_> = (0..8)
        .map(|i| {
            let left = lo + (hi - lo) * f64::from(i) / 8.0;
            let right = lo + (hi - lo) * f64::from(i + 1) / 8.0;
            let b = minimum(&cost, left, right);
            (b, cost(b))
        })
        .collect();
    minima.sort_by(|a, b| a.1.total_cmp(&b.1));
    let (beta, sse) = minima[0];
    if !sse.is_finite() {
        return Err(Error::NonConvergence);
    }
    if beta - lo < 1e-5 || hi - beta < 1e-5 {
        return Err(Error::BoundReached);
    }
    let n = 6.0 * rows.len() as f64;
    let limit = if noisy { 4.0 } else { 1e-12 };
    if sse / n > limit {
        return Err(Error::ModelMismatch);
    }
    let delta = if noisy { 3.841_459 } else { 1e-9 };
    if minima
        .iter()
        .any(|&(b, c)| (b - beta).abs() > beta * 0.01 && c <= sse + delta)
    {
        return Err(Error::NonUnique);
    }
    let h = beta * 1e-4;
    let left = (beta - h).max(lo);
    let right = (beta + h).min(hi);
    let a = predict(f, left, &times)?;
    let b = predict(f, right, &times)?;
    let sensitivity = (a
        .into_iter()
        .zip(b)
        .map(|(x, y)| residual(x.sample, y.sample, scales))
        .sum::<f64>())
    .sqrt()
        / (right - left);
    if !sensitivity.is_finite() || sensitivity * beta < 1e-6 {
        return Err(Error::InsufficientExcitation);
    }
    let profile = if noisy {
        if cost(lo) <= sse + delta || cost(hi) <= sse + delta {
            return Err(Error::BoundReached);
        }
        let edge = |mut outside: f64, mut inside: f64| {
            for _ in 0..56 {
                let mid = (outside + inside) / 2.0;
                if cost(mid) > sse + delta {
                    outside = mid;
                } else {
                    inside = mid;
                }
            }
            (outside + inside) / 2.0
        };
        let interval = [edge(lo, beta), edge(hi, beta)];
        if interval[1] - interval[0] > beta * 0.02 {
            return Err(Error::ExcessiveUncertainty);
        }
        Some(interval)
    } else {
        None
    };
    Ok(Estimate {
        beta,
        normalized_sse: sse,
        whitened_sensitivity: sensitivity,
        profile_95: profile,
    })
}
