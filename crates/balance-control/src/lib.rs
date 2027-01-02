#![no_std]
#![forbid(unsafe_code)]

//! A bounded, hardware-independent pitch PD/PID control core for self-balancing robots.
//! Input: mdeg and mdeg/s. Output: signed steps/s.
//! This crate never enables or drives hardware.

use pid_core::{Derivative, Gains, Limits, Pd, Pid, PidConfig, Sample, Snapshot};

pub use pid_core::Gain;

mod estimated;
pub use estimated::*;

/// Legacy trusted-input fused IMU observation. No estimator eligibility checks.
/// Prefer the explicit EstimatedBalanceController path for sensor integration.
#[derive(Clone, Copy, Debug, Eq, PartialEq)]
pub struct Attitude {
    pub angle_mdeg: i32,
    pub gyro_mdeg_s: i32,
    /// Timestamp of the sample in a monotonic microsecond clock.
    pub sample_us: u64,
}

/// Symmetric wheel velocity demand. No yaw control in this stage.
#[derive(Clone, Copy, Debug, Eq, PartialEq)]
pub struct VelocityCommand {
    pub left_steps_s: i32,
    pub right_steps_s: i32,
}

impl VelocityCommand {
    pub const ZERO: Self = Self {
        left_steps_s: 0,
        right_steps_s: 0,
    };
}

/// Values are subject to later physical-bench qualification.
#[derive(Clone, Copy, Debug, Eq, PartialEq)]
pub struct Config {
    pub kp: Gain,
    pub kd: Gain,
    pub max_steps_s: i32,
    pub max_abs_angle_mdeg: i32,
    pub max_sample_age_us: u64,
    pub min_interval_us: u64,
    pub max_interval_us: u64,
    /// +1 or -1. Determined from physical wheel/IMU orientation.
    pub motor_sign: i8,
}

impl Config {
    pub fn validate(self) -> Result<Self, Fault> {
        if !self.kp.is_valid()
            || !self.kd.is_valid()
            || self.max_steps_s <= 0
            || self.max_abs_angle_mdeg <= 0
            || self.max_sample_age_us == 0
            || self.min_interval_us == 0
            || self.max_interval_us < self.min_interval_us
            || !matches!(self.motor_sign, -1 | 1)
        {
            return Err(Fault::InvalidConfig);
        }
        Ok(self)
    }
}

#[derive(Clone, Copy, Debug, Eq, PartialEq)]
pub enum Fault {
    InvalidConfig,
    NotArmed,
    TimeRegression,
    StaleSample,
    BadSampleInterval,
    ExcessiveTilt,
    OutputOverflow,
}

/// Fails closed. The integration must independently disable motor drivers.
pub struct BalanceController {
    config: Config,
    pd: Pd,
    pid: Option<Pid>,
    armed: bool,
    last_sample_us: Option<u64>,
    fault: Option<Fault>,
}

impl BalanceController {
    pub fn new(config: Config) -> Result<Self, Fault> {
        let config = config.validate()?;
        let pd = Pd::new(config.kp, config.kd).map_err(|_| Fault::InvalidConfig)?;
        Ok(Self {
            config,
            pd,
            pid: None,
            armed: false,
            last_sample_us: None,
            fault: None,
        })
    }

    /// Explicit opt-in stateful control. The default constructor remains PD.
    /// Integral limits are expressed in pre-polarity signed steps/s.
    /// The generic PID uses u32 microsecond intervals, so this constructor
    /// rejects configurations whose maximum accepted interval exceeds u32::MAX.
    /// No gains are physically qualified by this constructor.
    pub fn new_with_pid(config: Config, ki: Gain, integral_limits: Limits) -> Result<Self, Fault> {
        let mut controller = Self::new(config)?;
        let limit = config.max_steps_s;
        let pid = Pid::new(PidConfig {
            gains: Gains {
                kp: config.kp,
                ki,
                kd: config.kd,
            },
            output_limits: Limits::new(-limit, limit),
            integral_limits,
            min_dt_us: u32::try_from(config.min_interval_us).map_err(|_| Fault::InvalidConfig)?,
            max_dt_us: u32::try_from(config.max_interval_us).map_err(|_| Fault::InvalidConfig)?,
        })
        .map_err(|_| Fault::InvalidConfig)?;
        controller.pid = Some(pid);
        Ok(controller)
    }

    /// The last accepted stateful cycle, in pre-polarity output coordinates.
    /// None in the legacy PD mode or after reset/arm/disarm/fault.
    pub fn pid_snapshot(&self) -> Option<&Snapshot> {
        self.pid.as_ref().and_then(Pid::last_snapshot)
    }

    fn reset_pid(&mut self) {
        if let Some(pid) = &mut self.pid {
            pid.reset();
        }
    }

    /// The caller must independently inhibit hardware.
    pub fn disarm(&mut self) {
        self.armed = false;
        self.last_sample_us = None;
        self.fault = None;
        self.reset_pid();
    }

    /// Explicit arm; the first valid sample only establishes time origin.
    /// Calling arm again while armed preserves the existing sample history.
    pub fn arm(&mut self) -> Result<(), Fault> {
        if let Some(fault) = self.fault {
            return Err(fault);
        }
        if !self.armed {
            self.armed = true;
            self.last_sample_us = None;
            self.reset_pid();
        }
        Ok(())
    }

    pub const fn fault(&self) -> Option<Fault> {
        self.fault
    }

    pub const fn is_armed(&self) -> bool {
        self.armed
    }

    /// Run once per NEW IMU sample; do not infer new data from a timer tick.
    pub fn update(&mut self, attitude: Attitude, now_us: u64) -> Result<VelocityCommand, Fault> {
        self.update_with_reference(attitude, now_us, 0)
    }

    /// Experimental navigation input in mdeg. The measured tilt, never the
    /// tracking error, is used for the absolute safety guard. Derivative
    /// remains on measurement (no reference derivative kick).
    pub fn update_with_reference(
        &mut self,
        attitude: Attitude,
        now_us: u64,
        reference_mdeg: i32,
    ) -> Result<VelocityCommand, Fault> {
        if let Some(fault) = self.fault {
            return Err(fault);
        }
        if !self.armed {
            return Err(Fault::NotArmed);
        }
        if now_us < attitude.sample_us {
            return self.fail(Fault::TimeRegression);
        }
        if now_us - attitude.sample_us > self.config.max_sample_age_us {
            return self.fail(Fault::StaleSample);
        }
        if i64::from(attitude.angle_mdeg).abs() > i64::from(self.config.max_abs_angle_mdeg) {
            return self.fail(Fault::ExcessiveTilt);
        }

        let Some(previous) = self.last_sample_us else {
            // Establish the real time origin without evaluating either law.
            self.reset_pid();
            self.last_sample_us = Some(attitude.sample_us);
            return Ok(VelocityCommand::ZERO);
        };
        let Some(interval) = attitude.sample_us.checked_sub(previous) else {
            return self.fail(Fault::TimeRegression);
        };
        if interval < self.config.min_interval_us || interval > self.config.max_interval_us {
            return self.fail(Fault::BadSampleInterval);
        }

        // The separate reference is bounded; never modify the IMU observation.
        let reference = reference_mdeg.clamp(-2_000, 2_000);
        let Some(error) = attitude.angle_mdeg.checked_sub(reference) else {
            return self.fail(Fault::OutputOverflow);
        };
        // Maintain the historical measured pitch/rate convention and apply
        // motor polarity afterwards. This avoids negating i32::MIN as i32.
        // On the stateful path the output is already bounded symmetrically.
        let sum = if let Some(pid) = &mut self.pid {
            let Ok(elapsed_us) = u32::try_from(interval) else {
                return self.fail(Fault::BadSampleInterval);
            };
            let Ok(result) = pid.step(Sample {
                error,
                elapsed_us,
                derivative: Derivative::External(attitude.gyro_mdeg_s),
            }) else {
                return self.fail(Fault::BadSampleInterval);
            };
            i64::from(result.output)
        } else {
            let Ok(sum) = self.pd.evaluate(error, attitude.gyro_mdeg_s) else {
                return self.fail(Fault::OutputOverflow);
            };
            sum
        };
        let Some(negative) = sum.checked_neg() else {
            return self.fail(Fault::OutputOverflow);
        };
        let signed = if self.config.motor_sign == -1 {
            let Some(inverted) = negative.checked_neg() else {
                return self.fail(Fault::OutputOverflow);
            };
            inverted
        } else {
            negative
        };
        let limit = i64::from(self.config.max_steps_s);
        let value = signed.clamp(-limit, limit) as i32;
        // Only a fully accepted command advances the temporal reference.
        self.last_sample_us = Some(attitude.sample_us);
        Ok(VelocityCommand {
            left_steps_s: value,
            right_steps_s: value,
        })
    }

    fn fail<T>(&mut self, fault: Fault) -> Result<T, Fault> {
        self.fault = Some(fault);
        self.armed = false;
        self.reset_pid();
        Err(fault)
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    fn config() -> Config {
        Config {
            kp: Gain::new(1, 100),
            kd: Gain::new(1, 1000),
            max_steps_s: 400,
            max_abs_angle_mdeg: 20_000,
            max_sample_age_us: 3_000,
            min_interval_us: 2_000,
            max_interval_us: 3_000,
            motor_sign: 1,
        }
    }

    fn sample(angle: i32, gyro: i32, time: u64) -> Attitude {
        Attitude {
            angle_mdeg: angle,
            gyro_mdeg_s: gyro,
            sample_us: time,
        }
    }

    fn armed() -> BalanceController {
        let mut controller = BalanceController::new(config()).unwrap();
        controller.arm().unwrap();
        controller
    }

    #[test]
    fn navigation_reference_is_bounded_and_cannot_hide_actual_tilt() {
        let mut c = armed();
        assert_eq!(
            c.update_with_reference(sample(0, 0, 1000), 1000, 2000),
            Ok(VelocityCommand::ZERO)
        );
        assert_eq!(
            c.update_with_reference(sample(0, 0, 3400), 3400, 99_000)
                .unwrap()
                .left_steps_s,
            20
        );
        assert_eq!(
            c.update_with_reference(sample(20_001, 0, 5800), 5800, 2000),
            Err(Fault::ExcessiveTilt)
        );
        assert!(!c.is_armed());
        let mut legacy = armed();
        let mut zero = armed();
        for (t, a, g) in [(1000, 1000, 0), (3400, 500, 40), (5800, -100, 20)] {
            assert_eq!(
                legacy.update(sample(a, g, t), t),
                zero.update_with_reference(sample(a, g, t), t, 0)
            );
        }
    }

    #[test]
    fn rejects_invalid_configuration() {
        let mut bad = config();
        bad.kp.denominator = 0;
        assert!(matches!(
            BalanceController::new(bad),
            Err(Fault::InvalidConfig)
        ));
    }

    #[test]
    fn requires_explicit_arm() {
        let mut c = BalanceController::new(config()).unwrap();
        assert_eq!(c.update(sample(0, 0, 0), 0), Err(Fault::NotArmed));
        assert!(!c.is_armed());
    }

    #[test]
    fn first_sample_and_zero() {
        let mut c = armed();
        assert_eq!(
            c.update(sample(1000, 0, 1000), 1000),
            Ok(VelocityCommand::ZERO)
        );
        assert_eq!(
            c.update(sample(0, 0, 3400), 3400),
            Ok(VelocityCommand::ZERO)
        );
    }

    #[test]
    fn proportional_and_damping_signs() {
        let mut c = armed();
        c.update(sample(0, 0, 1000), 1000).unwrap();
        let cmd = c.update(sample(1000, 2000, 3400), 3400).unwrap();
        assert_eq!(cmd.left_steps_s, -12);
        assert_eq!(cmd.right_steps_s, -12);
    }

    #[test]
    fn motor_sign_can_reverse_polarity() {
        let mut cfg = config();
        cfg.motor_sign = -1;
        let mut c = BalanceController::new(cfg).unwrap();
        c.arm().unwrap();
        c.update(sample(0, 0, 1000), 1000).unwrap();
        assert_eq!(
            c.update(sample(1000, 0, 3400), 3400).unwrap().left_steps_s,
            10
        );
    }

    #[test]
    fn output_is_saturated() {
        let mut c = armed();
        c.update(sample(0, 0, 1000), 1000).unwrap();
        assert_eq!(
            c.update(sample(20_000, 500_000, 3400), 3400)
                .unwrap()
                .left_steps_s,
            -400
        );
    }

    #[test]
    fn tilt_fault_is_latched_until_disarm() {
        let mut c = armed();
        assert_eq!(
            c.update(sample(20_001, 0, 1000), 1000),
            Err(Fault::ExcessiveTilt)
        );
        assert_eq!(c.arm(), Err(Fault::ExcessiveTilt));
        c.disarm();
        assert!(c.arm().is_ok());
    }

    #[test]
    fn stale_sample_is_rejected() {
        let mut c = armed();
        assert_eq!(c.update(sample(0, 0, 1000), 4001), Err(Fault::StaleSample));
    }

    #[test]
    fn repeated_sample_is_rejected() {
        let mut c = armed();
        c.update(sample(0, 0, 1000), 1000).unwrap();
        assert_eq!(
            c.update(sample(0, 0, 1000), 1000),
            Err(Fault::BadSampleInterval)
        );
    }

    #[test]
    fn repeated_arm_preserves_temporal_checks() {
        let cases = [
            (1000_u64, 1000_u64, Fault::BadSampleInterval),
            (999, 3400, Fault::TimeRegression),
            (1100, 3400, Fault::BadSampleInterval),
            (5000, 5000, Fault::BadSampleInterval),
        ];
        for (next_sample_us, now_us, fault) in cases {
            let mut c = armed();
            c.update(sample(0, 0, 1000), 1000).unwrap();
            assert!(c.arm().is_ok());
            assert!(c.is_armed());
            assert_eq!(c.update(sample(0, 0, next_sample_us), now_us), Err(fault));
            assert_eq!(c.fault(), Some(fault));
            assert!(!c.is_armed());
        }
    }

    #[test]
    fn repeated_arm_does_not_skip_first_sample_or_invalidate_valid_next_sample() {
        let mut c = armed();
        assert!(c.arm().is_ok());
        assert_eq!(
            c.update(sample(1000, 0, 1000), 1000),
            Ok(VelocityCommand::ZERO)
        );
        assert!(c.arm().is_ok());
        assert_eq!(
            c.update(sample(1000, 0, 3400), 3400),
            Ok(VelocityCommand {
                left_steps_s: -10,
                right_steps_s: -10,
            })
        );
    }

    #[test]
    fn backwards_sample_time_is_rejected() {
        let mut c = armed();
        c.update(sample(0, 0, 3400), 3400).unwrap();
        assert_eq!(
            c.update(sample(0, 0, 1000), 3400),
            Err(Fault::TimeRegression)
        );
    }

    #[test]
    fn interval_outside_bounds_is_rejected() {
        let mut c = armed();
        c.update(sample(0, 0, 1000), 1000).unwrap();
        assert_eq!(
            c.update(sample(0, 0, 5000), 5000),
            Err(Fault::BadSampleInterval)
        );
    }

    #[test]
    fn no_overflow_with_extreme_gyro_and_gains() {
        let mut cfg = config();
        cfg.kp = Gain::new(i32::MAX, 1);
        cfg.kd = Gain::new(i32::MAX, 1);
        let mut c = BalanceController::new(cfg).unwrap();
        c.arm().unwrap();
        c.update(sample(0, 0, 1000), 1000).unwrap();
        assert_eq!(
            c.update(sample(0, i32::MAX, 3400), 3400)
                .unwrap()
                .left_steps_s,
            -400
        );
    }

    #[test]
    fn matches_original_pd_formula() {
        let gains = [
            (Gain::new(0, 1), Gain::new(0, 1)),
            (Gain::new(1, 100), Gain::new(1, 1000)),
            (Gain::new(3, 7), Gain::new(11, 13)),
            (Gain::new(i32::MAX, 1), Gain::new(i32::MAX, 1)),
        ];
        let angles = [-20_000, -999, -1, 0, 1, 999, 20_000];
        let rates = [i32::MIN, -1001, -1, 0, 1, 1001, i32::MAX];

        for motor_sign in [-1, 1] {
            for (kp, kd) in gains {
                for angle in angles {
                    for rate in rates {
                        let cfg = Config {
                            kp,
                            kd,
                            motor_sign,
                            ..config()
                        };
                        let mut c = BalanceController::new(cfg).unwrap();
                        c.arm().unwrap();
                        assert_eq!(
                            c.update(sample(0, 0, 1000), 1000),
                            Ok(VelocityCommand::ZERO)
                        );

                        // Independent wide-integer oracle of the original law.
                        let p = i128::from(kp.numerator) * i128::from(angle)
                            / i128::from(kp.denominator);
                        let d = i128::from(kd.numerator) * i128::from(rate)
                            / i128::from(kd.denominator);
                        let limit = i128::from(cfg.max_steps_s);
                        let signed = -i128::from(motor_sign) * (p + d);
                        let expected = signed.clamp(-limit, limit) as i32;
                        assert_eq!(
                            c.update(sample(angle, rate, 3400), 3400),
                            Ok(VelocityCommand {
                                left_steps_s: expected,
                                right_steps_s: expected,
                            })
                        );
                    }
                }
            }
        }
    }
}
