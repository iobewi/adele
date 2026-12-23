//! SIM-05 six-axis synthetic IMU. The planar plant has no yaw or roll.
//! Truth, analog signal and sensor observation are separate types; no
//! acceleration hint or calibrated mounting is supplied to the controller.

use crate::mechanics::{Evaluation, Mechanics, Quantity, State};

pub const STANDARD_GRAVITY_M_S2: f64 = 9.80665;
const ACCEL_UNITS_PER_SI: f64 = 1_000_000.0 / STANDARD_GRAVITY_M_S2;
const GYRO_UNITS_PER_SI: f64 = 180_000.0 / std::f64::consts::PI;
const MAX_ACCEL_UG: i32 = 16_000_000;
const MAX_GYRO_MDEG_S: i32 = 2_000_000;
const GAMMA: u64 = 0x9e37_79b9_7f4a_7c15;

#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum Error {
    InvalidConfiguration,
    NonfiniteInput,
    NonfiniteCalculation,
    UnsupportedContact,
    TimeNotIncreasing,
}

impl std::fmt::Display for Error {
    fn fmt(&self, f: &mut std::fmt::Formatter<'_>) -> std::fmt::Result {
        write!(f, "sensor error: {self:?}")
    }
}

impl std::error::Error for Error {}

/// Kinematic truth at an instant; explicit fixtures may supply this directly.
#[derive(Clone, Copy, Debug, Default, PartialEq)]
pub struct Kinematics {
    pub pitch_rad: f64,
    pub pitch_rate_rad_s: f64,
    pub pitch_acceleration_rad_s2: f64,
    pub axle_acceleration_m_s2: f64,
}

impl Kinematics {
    /// Only supported plant states are eligible for trajectory observations.
    pub fn from_supported(state: State, evaluation: Evaluation) -> Result<Self, Error> {
        if !evaluation.contact.status.is_supported() {
            return Err(Error::UnsupportedContact);
        }
        let result = Self {
            pitch_rad: state.pitch_rad,
            pitch_rate_rad_s: state.pitch_rate_rad_s,
            pitch_acceleration_rad_s2: evaluation.pitch_acceleration_rad_s2,
            axle_acceleration_m_s2: evaluation.axle_acceleration_m_s2,
        };
        if !finite(&[
            result.pitch_rad,
            result.pitch_rate_rad_s,
            result.pitch_acceleration_rad_s2,
            result.axle_acceleration_m_s2,
        ]) {
            return Err(Error::NonfiniteInput);
        }
        Ok(result)
    }
}

/// Specific force and angular velocity in the physical sensor frame.
#[derive(Clone, Copy, Debug, Default, PartialEq)]
pub struct Ideal {
    pub accel_m_s2: [f64; 3],
    pub gyro_rad_s: [f64; 3],
}

fn finite(values: &[f64]) -> bool {
    values.iter().all(|x| x.is_finite())
}

impl Ideal {
    fn validate(self) -> Result<Self, Error> {
        if !finite(&self.accel_m_s2) || !finite(&self.gyro_rad_s) {
            return Err(Error::NonfiniteInput);
        }
        Ok(self)
    }
}

/// Forward rigid-body point acceleration using the validated physical
/// mounting and offset in the mechanics configuration (not calibration).
pub fn forward(model: &Mechanics, truth: Kinematics) -> Result<Ideal, Error> {
    let Kinematics {
        pitch_rad: theta,
        pitch_rate_rad_s: omega,
        pitch_acceleration_rad_s2: alpha,
        axle_acceleration_m_s2: axle,
    } = truth;
    if !finite(&[theta, omega, alpha, axle]) {
        return Err(Error::NonfiniteInput);
    }
    let params = model.parameters();
    let [sx, _, sz] = params.imu_offset_m.map(|q| q.value);
    let g = params.gravity_m_s2.value;
    let (sin, cos) = theta.sin_cos();
    let omega2 = omega * omega;
    let accel_body = [
        axle * cos - g * sin + alpha * sz - omega2 * sx,
        0.0,
        axle * sin + g * cos - alpha * sx - omega2 * sz,
    ];
    let gyro_body = [0.0, omega, 0.0];
    let axes = params.imu_mounting.sensor_axes_in_body;
    let to_sensor = |body: [f64; 3]| {
        axes.map(|axis| body[usize::from(axis.unsigned_abs()) - 1] * f64::from(axis.signum()))
    };
    let ideal = Ideal {
        accel_m_s2: to_sensor(accel_body),
        gyro_rad_s: to_sensor(gyro_body),
    };
    ideal.validate().map_err(|_| Error::NonfiniteCalculation)
}

/// Raw sensitivity in physical API units per signed code, not SI.
/// A datasheet sensitivity does not assert a measured configuration.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum ScaleSource {
    Datasheet,
    Synthetic,
}

#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub struct Quantizer {
    pub units_numerator: u32,
    pub units_denominator: u32,
    pub min_code: i32,
    pub max_code: i32,
    pub source: ScaleSource,
}

impl Quantizer {
    pub const ACCEL_4G: Self = Self {
        units_numerator: 122,
        units_denominator: 1,
        min_code: -32768,
        max_code: 32767,
        source: ScaleSource::Datasheet,
    };
    pub const GYRO_500_DPS: Self = Self {
        units_numerator: 35,
        units_denominator: 2,
        min_code: -32768,
        max_code: 32767,
        source: ScaleSource::Datasheet,
    };

    fn validate(self) -> Result<(), Error> {
        if self.units_numerator == 0
            || self.units_denominator == 0
            || self.min_code >= 0
            || self.max_code <= 0
        {
            return Err(Error::InvalidConfiguration);
        }
        Ok(())
    }

    /// Convert API-unit analog input to a raw code, then convert the clipped
    /// code through exact rational arithmetic. The unrounded analog input
    /// is not used to infer API validity after raw clipping.
    pub fn quantize(self, units: f64, domain: Domain) -> Result<AxisReading, Error> {
        self.validate()?;
        if !units.is_finite() {
            return Err(Error::NonfiniteInput);
        }
        let rounded =
            (units / (f64::from(self.units_numerator) / f64::from(self.units_denominator))).round();
        if !rounded.is_finite() {
            return Err(Error::NonfiniteCalculation);
        }
        let saturated = rounded < f64::from(self.min_code) || rounded > f64::from(self.max_code);
        let raw_code = rounded.clamp(f64::from(self.min_code), f64::from(self.max_code)) as i32;
        let numerator = i128::from(raw_code) * i128::from(self.units_numerator);
        let denominator = i128::from(self.units_denominator);
        let magnitude = numerator.abs();
        // Positive magnitude then restore the sign: exact ties away from zero.
        let integer = (magnitude / denominator
            + i128::from(2 * (magnitude % denominator) >= denominator))
            * numerator.signum();
        // A raw clip and API rejection are independent flags. Reject values
        // beyond the physical domain even when rounding would hide the excess.
        let bound = i128::from(domain.limit());
        let physical = if magnitude <= bound * denominator && integer.abs() <= bound {
            i32::try_from(integer).ok()
        } else {
            None
        };
        Ok(AxisReading {
            raw_code,
            physical,
            saturated,
        })
    }
}

/// The estimator's two distinct physical-unit domains.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum Domain {
    Accel,
    Gyro,
}

impl Domain {
    const fn limit(self) -> i32 {
        match self {
            Self::Accel => MAX_ACCEL_UG,
            Self::Gyro => MAX_GYRO_MDEG_S,
        }
    }
}

#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub struct AxisReading {
    pub raw_code: i32,
    /// None means rejected by the physical API range; never wraps or clamps.
    pub physical: Option<i32>,
    /// True if the rounded raw code needed clipping to the configured range.
    pub saturated: bool,
}

impl AxisReading {
    pub const fn valid(self) -> bool {
        self.physical.is_some() && !self.saturated
    }
}

/// Raw observation only, in ug and mdeg/s. Acquisition time, not delivery.
/// Per-axis flags allow later estimator policy to distinguish invalid accel
/// from invalid gyro. No true acceleration or hidden mounting is present.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub struct Observation {
    pub acquisition_ns: u64,
    pub accel_ug: [AxisReading; 3],
    pub gyro_mdeg_s: [AxisReading; 3],
}

impl Observation {
    pub fn valid(self) -> bool {
        self.accel_ug
            .into_iter()
            .chain(self.gyro_mdeg_s)
            .all(AxisReading::valid)
    }
}

/// Per-triad synthetic analog parameters. Coefficients carry provenance;
/// cross-axis mixing is row-major in sensor coordinates, followed by scale.
#[derive(Clone, Copy, Debug, PartialEq)]
pub struct AnalogConfig {
    pub mixing: [[Quantity; 3]; 3],
    pub scale: [Quantity; 3],
    pub bias_si: [Quantity; 3],
    pub noise_sigma_si: [Quantity; 3],
    pub drift_rate_si_s: [Quantity; 3],
    pub drift_sigma_si_sqrt_s: [Quantity; 3],
    /// None disables filtering; otherwise the causal time constant in seconds.
    pub filter_tau_s: Option<Quantity>,
    pub quantizer: Quantizer,
}

impl AnalogConfig {
    pub fn ideal(quantizer: Quantizer) -> Self {
        let q = Quantity::synthetic;
        Self {
            mixing: [
                [q(1.0), q(0.0), q(0.0)],
                [q(0.0), q(1.0), q(0.0)],
                [q(0.0), q(0.0), q(1.0)],
            ],
            scale: [q(1.0); 3],
            bias_si: [q(0.0); 3],
            noise_sigma_si: [q(0.0); 3],
            drift_rate_si_s: [q(0.0); 3],
            drift_sigma_si_sqrt_s: [q(0.0); 3],
            filter_tau_s: None,
            quantizer,
        }
    }

    fn validate(self) -> Result<(), Error> {
        let map_err = |_| Error::InvalidConfiguration;
        for q in self
            .mixing
            .into_iter()
            .flatten()
            .chain(self.bias_si)
            .chain(self.drift_rate_si_s)
        {
            q.validate("analog coefficient").map_err(map_err)?;
        }
        for q in self.scale {
            q.positive("analog scale").map_err(map_err)?;
        }
        for q in self
            .noise_sigma_si
            .into_iter()
            .chain(self.drift_sigma_si_sqrt_s)
        {
            q.nonnegative("analog noise").map_err(map_err)?;
        }
        if let Some(tau) = self.filter_tau_s {
            tau.positive("filter time constant").map_err(map_err)?;
        }
        self.quantizer.validate()
    }
}

#[derive(Clone, Copy, Debug, PartialEq)]
pub struct Config {
    pub accel: AnalogConfig,
    pub gyro: AnalogConfig,
    pub seed: u64,
}

impl Config {
    /// Nominal ±4 g / ±500 dps sensitivities; synthetic zero-noise filters
    /// are stand-ins, not an asserted hardware transfer function.
    pub fn nominal(seed: u64) -> Self {
        let mut accel = AnalogConfig::ideal(Quantizer::ACCEL_4G);
        let mut gyro = AnalogConfig::ideal(Quantizer::GYRO_500_DPS);
        accel.filter_tau_s = Some(Quantity::synthetic(1.0 / (std::f64::consts::TAU * 200.0)));
        gyro.filter_tau_s = Some(Quantity::synthetic(1.0 / (std::f64::consts::TAU * 135.9)));
        Self { accel, gyro, seed }
    }
}

/// SplitMix64 with fixed stream derivation and Box-Muller (no cached values).
/// Distinct streams 0..5 are white noise, 6..11 Brownian drift, ordered
/// accel X/Y/Z then gyro X/Y/Z. Zero sigma consumes no draws.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
struct Stream(u64);

fn mix(mut z: u64) -> u64 {
    z = (z ^ (z >> 30)).wrapping_mul(0xbf58_476d_1ce4_e5b9);
    z = (z ^ (z >> 27)).wrapping_mul(0x94d0_49bb_1331_11eb);
    z ^ (z >> 31)
}

impl Stream {
    fn new(seed: u64, index: usize) -> Self {
        Self(mix(
            mix(seed).wrapping_add(GAMMA.wrapping_mul(index as u64 + 1))
        ))
    }

    fn next(&mut self) -> u64 {
        self.0 = self.0.wrapping_add(GAMMA);
        mix(self.0)
    }

    fn normal(&mut self, sigma: f64) -> f64 {
        if sigma == 0.0 {
            return 0.0;
        }
        // 52-bit bin midpoints are strictly inside (0, 1).
        let u = (self.next() >> 12) as f64 + 0.5;
        let v = (self.next() >> 12) as f64 + 0.5;
        let unit = 1.0 / 4_503_599_627_370_496.0;
        sigma * (-2.0 * (u * unit).ln()).sqrt() * (std::f64::consts::TAU * v * unit).cos()
    }
}

/// Analog interpolation between successive physical-time knots. Linear is
/// the exact filter solution for linearly interpolated analog values; Hold
/// is the exact solution for the previous value held until the endpoint.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum Interpolation {
    Linear,
    Hold,
}

#[derive(Clone, Copy, Debug, PartialEq)]
struct Channel {
    config: AnalogConfig,
    noise_stream: [Stream; 3],
    drift_stream: [Stream; 3],
    noise: [f64; 3],
    drift: [f64; 3],
    input: [f64; 3],
    filtered: [f64; 3],
}

impl Channel {
    fn new(config: AnalogConfig, seed: u64, base: usize, ideal: [f64; 3]) -> Result<Self, Error> {
        let mut channel = Self {
            config,
            noise_stream: std::array::from_fn(|i| Stream::new(seed, base + i)),
            drift_stream: std::array::from_fn(|i| Stream::new(seed, 6 + base + i)),
            noise: [0.0; 3],
            drift: [0.0; 3],
            input: [0.0; 3],
            filtered: [0.0; 3],
        };
        channel.draw_noise();
        channel.input = channel.analog(ideal)?;
        // Steady initialization from held observation, no fictitious delay.
        channel.filtered = channel.input;
        Ok(channel)
    }

    fn draw_noise(&mut self) {
        for i in 0..3 {
            self.noise[i] = self.noise_stream[i].normal(self.config.noise_sigma_si[i].value);
        }
    }

    fn analog(&self, ideal: [f64; 3]) -> Result<[f64; 3], Error> {
        let result = std::array::from_fn(|i| {
            let mixed: f64 = self.config.mixing[i]
                .iter()
                .zip(ideal)
                .map(|(coefficient, x)| coefficient.value * x)
                .sum();
            mixed * self.config.scale[i].value
                + self.config.bias_si[i].value
                + self.drift[i]
                + self.noise[i]
        });
        if !finite(&result) {
            return Err(Error::NonfiniteCalculation);
        }
        Ok(result)
    }

    fn advance(
        &mut self,
        dt: f64,
        ideal: [f64; 3],
        interpolation: Interpolation,
    ) -> Result<(), Error> {
        for i in 0..3 {
            self.drift[i] += self.config.drift_rate_si_s[i].value * dt
                + self.drift_stream[i]
                    .normal(self.config.drift_sigma_si_sqrt_s[i].value * dt.sqrt());
        }
        self.draw_noise();
        self.filter(dt, ideal, interpolation)
    }

    fn filter(
        &mut self,
        dt: f64,
        ideal: [f64; 3],
        interpolation: Interpolation,
    ) -> Result<(), Error> {
        let next = self.analog(ideal)?;
        self.filtered = if let Some(tau) = self.config.filter_tau_s {
            let r = dt / tau.value;
            // Convex weights for the exact first-order response. expm1
            // avoids cancellation for small intervals; use series for
            // the ramp weight 1 - (1-exp(-r))/r near zero.
            let keep = (-r).exp();
            let gain = -(-r).exp_m1();
            let ramp = if interpolation == Interpolation::Hold {
                0.0
            } else if r < 1e-4 {
                r * (0.5 + r * (-1.0 / 6.0 + r / 24.0))
            } else {
                1.0 - gain / r
            };
            std::array::from_fn(|i| {
                keep * self.filtered[i] + (gain - ramp) * self.input[i] + ramp * next[i]
            })
        } else {
            next
        };
        if !finite(&self.filtered) {
            return Err(Error::NonfiniteCalculation);
        }
        self.input = next;
        Ok(())
    }

    fn advance_held_random(
        &mut self,
        dt: f64,
        ideal: [f64; 3],
        interpolation: Interpolation,
    ) -> Result<(), Error> {
        for i in 0..3 {
            let increment = self.config.drift_rate_si_s[i].value * dt;
            self.drift[i] += increment;
        }
        self.filter(dt, ideal, interpolation)
    }

    fn renew_random(&mut self, dt: f64, ideal: [f64; 3]) -> Result<(), Error> {
        for i in 0..3 {
            self.drift[i] +=
                self.drift_stream[i].normal(self.config.drift_sigma_si_sqrt_s[i].value * dt.sqrt());
        }
        self.draw_noise();
        self.replace(ideal)
    }

    fn replace(&mut self, ideal: [f64; 3]) -> Result<(), Error> {
        self.input = self.analog(ideal)?;
        if self.config.filter_tau_s.is_none() {
            self.filtered = self.input;
        }
        Ok(())
    }

    fn read(&self, factor: f64, domain: Domain) -> Result<[AxisReading; 3], Error> {
        let convert = |i: usize| {
            self.config
                .quantizer
                .quantize(self.filtered[i] * factor, domain)
        };
        Ok([convert(0)?, convert(1)?, convert(2)?])
    }
}

/// Stateful synthetic sensor, advanced by the physical event timeline
/// before acquisition. Noise and Brownian drift are sampled at declared
/// analog knots, not by reading the observation. Identical knot schedule
/// and seed reproduce exactly on the same build/target.
#[derive(Clone, Copy, Debug, PartialEq)]
pub struct Sensor {
    time_ns: u64,
    accel: Channel,
    gyro: Channel,
}

impl Sensor {
    pub fn new(config: Config, start_ns: u64, ideal: Ideal) -> Result<Self, Error> {
        config.accel.validate()?;
        config.gyro.validate()?;
        ideal.validate()?;
        Ok(Self {
            time_ns: start_ns,
            accel: Channel::new(config.accel, config.seed, 0, ideal.accel_m_s2)?,
            gyro: Channel::new(config.gyro, config.seed, 3, ideal.gyro_rad_s)?,
        })
    }

    pub const fn time_ns(&self) -> u64 {
        self.time_ns
    }

    /// Advance physical time, independently of IMU reads. Transactional:
    /// any error leaves the entire state (including RNG streams) unchanged.
    pub fn advance_to(
        &mut self,
        time_ns: u64,
        ideal: Ideal,
        interpolation: Interpolation,
    ) -> Result<(), Error> {
        if time_ns <= self.time_ns {
            return Err(Error::TimeNotIncreasing);
        }
        ideal.validate()?;
        let dt = (time_ns - self.time_ns) as f64 / 1e9;
        let mut next = *self;
        next.accel.advance(dt, ideal.accel_m_s2, interpolation)?;
        next.gyro.advance(dt, ideal.gyro_rad_s, interpolation)?;
        next.time_ns = time_ns;
        *self = next;
        Ok(())
    }

    /// Advance the analog state while holding its stochastic input. Use
    /// through the clocked sensor, not in combination with legacy advance_to.
    pub(crate) fn advance_held_random(
        &mut self,
        time_ns: u64,
        ideal: Ideal,
        interpolation: Interpolation,
    ) -> Result<(), Error> {
        if self.time_ns >= time_ns {
            return Err(Error::TimeNotIncreasing);
        }
        ideal.validate()?;
        let dt = (time_ns - self.time_ns) as f64 / 1e9;
        let mut next = *self;
        next.accel
            .advance_held_random(dt, ideal.accel_m_s2, interpolation)?;
        next.gyro
            .advance_held_random(dt, ideal.gyro_rad_s, interpolation)?;
        next.time_ns = time_ns;
        *self = next;
        Ok(())
    }

    pub(crate) fn renew_random(&mut self, elapsed_ns: u64, ideal: Ideal) -> Result<(), Error> {
        ideal.validate()?;
        let mut next = *self;
        let dt = elapsed_ns as f64 / 1e9;
        next.accel.renew_random(dt, ideal.accel_m_s2)?;
        next.gyro.renew_random(dt, ideal.gyro_rad_s)?;
        *self = next;
        Ok(())
    }

    /// Apply a discontinuous truth change at the current physical instant,
    /// preserving noise, drift and enabled filter state. No hidden time step.
    pub fn replace_at_current_time(&mut self, ideal: Ideal) -> Result<(), Error> {
        ideal.validate()?;
        let mut next = *self;
        next.accel.replace(ideal.accel_m_s2)?;
        next.gyro.replace(ideal.gyro_rad_s)?;
        *self = next;
        Ok(())
    }

    /// Diagnostic only: pre-quantization, filtered signal in sensor-frame SI.
    pub fn analog_si(&self) -> Ideal {
        Ideal {
            accel_m_s2: self.accel.filtered,
            gyro_rad_s: self.gyro.filtered,
        }
    }

    /// Acquire exactly at the current physical instant; no random draw or
    /// filter advance. The scheduler/production adapter remains SIM-06.
    pub fn acquire(&self) -> Result<Observation, Error> {
        Ok(Observation {
            acquisition_ns: self.time_ns,
            accel_ug: self.accel.read(ACCEL_UNITS_PER_SI, Domain::Accel)?,
            gyro_mdeg_s: self.gyro.read(GYRO_UNITS_PER_SI, Domain::Gyro)?,
        })
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn splitmix64_reference_vector() {
        let mut s = Stream(0);
        assert_eq!(s.next(), 0xe220_a839_7b1d_cdaf);
        assert_eq!(s.next(), 0x6e78_9e6a_a1b9_65f4);
        assert_eq!(s.next(), 0x06c4_5d18_8009_454f);
        let expected = [
            0xa886_d2dd_43b1_3959,
            0xb2f2_bdbf_d3ee_4ac8,
            0xad59_78a6_db0e_f7a3,
            0x3380_98f0_36de_bb99,
            0xa96b_cb2c_c56b_606c,
            0x2b4e_bd8b_a2d3_f7ec,
            0x9fb2_20a4_3e50_5bb2,
            0x68d3_f289_e850_0816,
            0x6c84_7c64_c6ef_530f,
            0xdbf6_9469_cbe5_dd9e,
            0xc1a0_061a_bf96_832e,
            0x390a_f3d1_8295_10b9,
        ];
        for (i, value) in expected.into_iter().enumerate() {
            assert_eq!(Stream::new(0x5349_4d30_3500_0001, i).next(), value);
        }
    }
}
