#![no_std]
#![forbid(unsafe_code)]

//! A bounded, hardware-independent pitch PD control core for self-balancing robots.
//! Input: mdeg and mdeg/s. Output: signed steps/s.
//! This crate never enables or drives hardware.

/// One coherent fused IMU observation.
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

/// Non-negative gain = numerator / denominator.
#[derive(Clone, Copy, Debug, Eq, PartialEq)]
pub struct Gain {
    pub numerator: i32,
    pub denominator: i32,
}

impl Gain {
    pub const fn new(numerator: i32, denominator: i32) -> Self {
        Self {
            numerator,
            denominator,
        }
    }

    fn apply(self, value: i32) -> i64 {
        // i32 * i32 is representable by i64.
        i64::from(self.numerator) * i64::from(value) / i64::from(self.denominator)
    }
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
        if self.kp.denominator <= 0
            || self.kd.denominator <= 0
            || self.kp.numerator < 0
            || self.kd.numerator < 0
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
    armed: bool,
    last_sample_us: Option<u64>,
    fault: Option<Fault>,
}

impl BalanceController {
    pub fn new(config: Config) -> Result<Self, Fault> {
        Ok(Self {
            config: config.validate()?,
            armed: false,
            last_sample_us: None,
            fault: None,
        })
    }

    /// The caller must independently inhibit hardware.
    pub fn disarm(&mut self) {
        self.armed = false;
        self.last_sample_us = None;
        self.fault = None;
    }

    /// Explicit arm; the first valid sample only establishes time origin.
    pub fn arm(&mut self) -> Result<(), Fault> {
        if let Some(fault) = self.fault {
            return Err(fault);
        }
        self.armed = true;
        self.last_sample_us = None;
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

        let first = self.last_sample_us.is_none();
        if let Some(previous) = self.last_sample_us {
            let Some(interval) = attitude.sample_us.checked_sub(previous) else {
                return self.fail(Fault::TimeRegression);
            };
            if interval < self.config.min_interval_us || interval > self.config.max_interval_us {
                return self.fail(Fault::BadSampleInterval);
            }
        }
        self.last_sample_us = Some(attitude.sample_us);
        if first {
            return Ok(VelocityCommand::ZERO);
        }

        // u = -sign * (Kp * pitch + Kd * gyro_pitch).
        let p = self.config.kp.apply(attitude.angle_mdeg);
        let d = self.config.kd.apply(attitude.gyro_mdeg_s);
        let Some(sum) = p.checked_add(d) else {
            return self.fail(Fault::OutputOverflow);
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
        Ok(VelocityCommand {
            left_steps_s: value,
            right_steps_s: value,
        })
    }

    fn fail<T>(&mut self, fault: Fault) -> Result<T, Fault> {
        self.fault = Some(fault);
        self.armed = false;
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
}
