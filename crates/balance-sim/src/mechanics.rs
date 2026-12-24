//! Nonlinear planar mechanics, using the qualified SIM-01-R2 conventions.
//!
//! +X forward, +Y left, +Z up; positive pitch about +Y is nose down.
//! The wheels roll without slipping, with symmetric motion and no yaw.
//! An applied wheel torque acts on the body with the opposite sign.

/// Origin of a physical quantity; assumed intervals must contain its value.
#[derive(Clone, Copy, Debug, PartialEq)]
pub enum Provenance {
    Measured,
    Datasheet,
    Synthetic,
    AssumedInterval { lower: f64, upper: f64 },
}

/// A scalar SI quantity with explicit provenance.
#[derive(Clone, Copy, Debug, PartialEq)]
pub struct Quantity {
    pub value: f64,
    pub provenance: Provenance,
}

impl Quantity {
    pub const fn synthetic(value: f64) -> Self {
        Self {
            value,
            provenance: Provenance::Synthetic,
        }
    }

    pub(crate) fn validate(self, name: &'static str) -> Result<f64, Error> {
        if !self.value.is_finite() {
            return Err(Error::InvalidParameter(name));
        }
        if let Provenance::AssumedInterval { lower, upper } = self.provenance {
            if !lower.is_finite()
                || !upper.is_finite()
                || lower > upper
                || self.value < lower
                || self.value > upper
            {
                return Err(Error::InvalidParameter(name));
            }
        }
        Ok(self.value)
    }

    pub(crate) fn positive(self, name: &'static str) -> Result<f64, Error> {
        let value = self.validate(name)?;
        if value <= 0.0
            || matches!(self.provenance, Provenance::AssumedInterval { lower, .. } if lower <= 0.0)
        {
            return Err(Error::InvalidParameter(name));
        }
        Ok(value)
    }

    pub(crate) fn nonnegative(self, name: &'static str) -> Result<f64, Error> {
        let value = self.validate(name)?;
        if value < 0.0
            || matches!(self.provenance, Provenance::AssumedInterval { lower, .. } if lower < 0.0)
        {
            return Err(Error::InvalidParameter(name));
        }
        Ok(value)
    }
}

/// Mounting metadata: signed body-axis index for each sensor axis (1..=3).
/// A proper right-handed signed permutation is required, not a reflection.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub struct Mounting {
    pub sensor_axes_in_body: [i8; 3],
    pub provenance: MountingProvenance,
}

#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum MountingProvenance {
    Measured,
    Datasheet,
    Synthetic,
}

impl Mounting {
    fn validate(self) -> Result<(), Error> {
        let mut matrix = [[0_i32; 3]; 3];
        let mut seen = [false; 3];
        for (sensor, signed) in self.sensor_axes_in_body.into_iter().enumerate() {
            let axis = usize::from(signed.unsigned_abs());
            if !(1..=3).contains(&axis) || seen[axis - 1] {
                return Err(Error::InvalidMounting);
            }
            seen[axis - 1] = true;
            matrix[axis - 1][sensor] = i32::from(signed.signum());
        }
        let [a, b, c] = matrix;
        let determinant = a[0] * (b[1] * c[2] - b[2] * c[1]) - a[1] * (b[0] * c[2] - b[2] * c[0])
            + a[2] * (b[0] * c[1] - b[1] * c[0]);
        if determinant != 1 {
            return Err(Error::InvalidMounting);
        }
        Ok(())
    }
}

/// Unvalidated configuration. Wheel masses and inertias are totals for both
/// wheels/rotors; body inertia is about the body COM, not the axle.
#[derive(Clone, Debug, PartialEq)]
pub struct Parameters {
    pub body_mass_kg: Quantity,
    pub wheel_mass_kg: Quantity,
    pub wheel_inertia_kg_m2: Quantity,
    pub body_inertia_com_kg_m2: Quantity,
    pub com_forward_m: Quantity,
    pub com_height_m: Quantity,
    pub wheel_radius_m: Quantity,
    pub track_width_m: Quantity,
    pub gravity_m_s2: Quantity,
    pub translation_damping_n_s_m: Quantity,
    pub pitch_damping_nm_s_rad: Quantity,
    pub relative_damping_nm_s_rad: Quantity,
    pub rolling_resistance_n: Quantity,
    pub rolling_smoothing_m_s: Quantity,
    pub static_friction: Quantity,
    pub imu_offset_m: [Quantity; 3],
    pub imu_mounting: Mounting,
    /// Body-fixed vertices relative to the axle, including provenance per axis.
    pub body_vertices_m: Vec<[Quantity; 3]>,
    /// Optional positive absolute pitch guard, in radians; not a collision.
    pub pitch_guard_rad: Option<Quantity>,
}

/// Physical state, with continuous unwrapped pitch and signed axle velocity.
#[derive(Clone, Copy, Debug, Default, PartialEq)]
pub struct State {
    pub position_m: f64,
    pub pitch_rad: f64,
    pub velocity_m_s: f64,
    pub pitch_rate_rad_s: f64,
}

/// Instantaneous external loads. Motor torque is the sum for both wheels.
/// No motor model is implied; the force acts at the axle.
#[derive(Clone, Copy, Debug, Default, PartialEq)]
pub struct Loads {
    pub motor_torque_nm: f64,
    pub axle_force_n: f64,
    pub body_moment_nm: f64,
}

#[derive(Clone, Copy, Debug, PartialEq)]
pub enum Error {
    InvalidParameter(&'static str),
    InvalidMounting,
    InvalidGeometry,
    IllConditionedMassMatrix,
    NonfiniteState,
    NonfiniteLoads,
    NonfiniteCalculation,
    ExcessiveSolveResidual,
    UnsupportedInitialState(ContactStatus),
}

impl std::fmt::Display for Error {
    fn fmt(&self, f: &mut std::fmt::Formatter<'_>) -> std::fmt::Result {
        match self {
            Self::InvalidParameter(name) => write!(f, "invalid parameter: {name}"),
            Self::InvalidMounting => f.write_str("invalid sensor mounting"),
            Self::InvalidGeometry => f.write_str("invalid contact geometry"),
            Self::IllConditionedMassMatrix => f.write_str("ill-conditioned mass matrix"),
            Self::NonfiniteState => f.write_str("nonfinite state"),
            Self::NonfiniteLoads => f.write_str("nonfinite loads"),
            Self::NonfiniteCalculation => f.write_str("nonfinite calculation"),
            Self::ExcessiveSolveResidual => f.write_str("excessive solve residual"),
            Self::UnsupportedInitialState(status) => {
                write!(f, "unsupported initial state: {status:?}")
            }
        }
    }
}

impl std::error::Error for Error {}

/// Symmetric mass matrix in (axle displacement, pitch) coordinates.
#[derive(Clone, Copy, Debug, PartialEq)]
pub struct MassMatrix {
    pub a_kg: f64,
    pub b_kg_m: f64,
    pub c_kg_m2: f64,
}

/// Validity flags. Adhesion is evaluated only with positive normal contact.
#[derive(Clone, Copy, Debug, Default, PartialEq, Eq)]
pub struct ContactStatus {
    pub lost_normal_contact: bool,
    /// True only when normal force is positive and the adhesion limit is exceeded.
    /// False with lost normal contact means not evaluated, not sufficient grip.
    pub exceeds_adhesion: bool,
    pub body_contact: bool,
    pub pitch_guard: bool,
}

impl ContactStatus {
    pub const fn is_supported(self) -> bool {
        !self.lost_normal_contact
            && !self.exceeds_adhesion
            && !self.body_contact
            && !self.pitch_guard
    }
}

/// Required ground forces, not forces produced by a slip/collision model.
#[derive(Clone, Copy, Debug, PartialEq)]
pub struct Contact {
    pub normal_n: f64,
    pub tangential_n: f64,
    pub adhesion_limit_n: f64,
    pub min_body_clearance_m: f64,
    pub status: ContactStatus,
}

/// Pointwise algebraic result. It remains available for M2 residual tests
/// even if contact is unsupported. An integrator must stop at that boundary.
#[derive(Clone, Copy, Debug, PartialEq)]
pub struct Evaluation {
    pub mass: MassMatrix,
    pub axle_acceleration_m_s2: f64,
    pub pitch_acceleration_rad_s2: f64,
    pub wheel_angle_rad: f64,
    pub wheel_rate_rad_s: f64,
    pub rotor_angle_rad: f64,
    pub rotor_rate_rad_s: f64,
    pub com_relative_m: [f64; 2],
    pub com_acceleration_m_s2: [f64; 2],
    pub kinetic_j: f64,
    /// Gravity potential relative to the axle height.
    pub potential_j: f64,
    pub energy_j: f64,
    pub generalized_momentum_kg_m_s: f64,
    pub power_w: f64,
    pub contact: Contact,
}

/// Immutable validated model. Construct a new model to change parameters.
#[derive(Clone, Debug)]
pub struct Mechanics {
    parameters: Parameters,
    a: f64,
    c: f64,
    sqrt_a: f64,
    sqrt_c: f64,
}

const MIN_NORMALIZED_DETERMINANT: f64 = 1e-8;
const RESIDUAL_LIMIT: f64 = 1e-10;

fn finite(values: &[f64]) -> bool {
    values.iter().all(|value| value.is_finite())
}

impl Mechanics {
    pub fn new(parameters: Parameters) -> Result<Self, Error> {
        let m = parameters.body_mass_kg.positive("body mass")?;
        let mw = parameters.wheel_mass_kg.positive("wheel mass")?;
        let jw = parameters.wheel_inertia_kg_m2.positive("wheel inertia")?;
        let i = parameters.body_inertia_com_kg_m2.positive("body inertia")?;
        let offset = parameters.com_forward_m.validate("COM offset")?;
        let l = parameters.com_height_m.positive("COM height")?;
        let r = parameters.wheel_radius_m.positive("wheel radius")?;
        parameters.track_width_m.positive("track width")?;
        parameters.gravity_m_s2.positive("gravity")?;
        parameters
            .translation_damping_n_s_m
            .nonnegative("translation damping")?;
        parameters
            .pitch_damping_nm_s_rad
            .nonnegative("pitch damping")?;
        parameters
            .relative_damping_nm_s_rad
            .nonnegative("relative damping")?;
        parameters
            .rolling_resistance_n
            .nonnegative("rolling resistance")?;
        parameters
            .rolling_smoothing_m_s
            .positive("rolling smoothing")?;
        parameters.static_friction.nonnegative("friction")?;
        for coordinate in parameters.imu_offset_m {
            coordinate.validate("IMU offset")?;
        }
        parameters.imu_mounting.validate()?;
        if parameters.body_vertices_m.is_empty() {
            return Err(Error::InvalidGeometry);
        }
        for vertex in &parameters.body_vertices_m {
            for coordinate in vertex {
                coordinate.validate("body vertex")?;
            }
            if !(r + vertex[0].value.hypot(vertex[2].value)).is_finite() {
                return Err(Error::InvalidGeometry);
            }
        }
        if let Some(guard) = parameters.pitch_guard_rad {
            if guard.positive("pitch guard")? > std::f64::consts::PI
                || matches!(guard.provenance, Provenance::AssumedInterval { upper, .. } if upper > std::f64::consts::PI)
            {
                return Err(Error::InvalidParameter("pitch guard"));
            }
        }
        let arm = offset.hypot(l);
        let wheel_term = jw / r / r;
        let parallel_axis = m * arm * arm;
        let a = m + mw + wheel_term;
        let c = i + parallel_axis;
        let sqrt_a = a.sqrt();
        let sqrt_c = c.sqrt();
        // Worst-case normalized coupling over every possible pitch.
        let rho = m * arm / sqrt_a / sqrt_c;
        if !finite(&[arm, wheel_term, parallel_axis, a, c, sqrt_a, sqrt_c, rho])
            || wheel_term <= 0.0
            || parallel_axis <= 0.0
            || sqrt_a <= 0.0
            || sqrt_c <= 0.0
            || 1.0 - rho * rho < MIN_NORMALIZED_DETERMINANT
        {
            return Err(Error::IllConditionedMassMatrix);
        }
        Ok(Self {
            parameters,
            a,
            c,
            sqrt_a,
            sqrt_c,
        })
    }

    pub const fn parameters(&self) -> &Parameters {
        &self.parameters
    }

    /// Check the initial state against all planar validity conditions.
    pub fn validate_initial(&self, state: State, loads: Loads) -> Result<Evaluation, Error> {
        let sample = self.evaluate(state, loads)?;
        if !sample.contact.status.is_supported() {
            return Err(Error::UnsupportedInitialState(sample.contact.status));
        }
        Ok(sample)
    }

    /// Evaluate the constrained equations algebraically, without taking a
    /// time step. Never interpret unsupported contact as a valid trajectory.
    pub fn evaluate(&self, state: State, loads: Loads) -> Result<Evaluation, Error> {
        let State {
            position_m: x,
            pitch_rad: theta,
            velocity_m_s: v,
            pitch_rate_rad_s: omega,
        } = state;
        let Loads {
            motor_torque_nm: tau,
            axle_force_n: force,
            body_moment_nm: moment,
        } = loads;
        if !finite(&[x, theta, v, omega]) {
            return Err(Error::NonfiniteState);
        }
        if !finite(&[tau, force, moment]) {
            return Err(Error::NonfiniteLoads);
        }

        let params = &self.parameters;
        let m = params.body_mass_kg.value;
        let mw = params.wheel_mass_kg.value;
        let r = params.wheel_radius_m.value;
        let g = params.gravity_m_s2.value;
        let offset = params.com_forward_m.value;
        let l = params.com_height_m.value;
        let (sin, cos) = theta.sin_cos();
        let p = offset * cos + l * sin;
        let z = -offset * sin + l * cos;
        let b = m * z;
        let wheel_angle = x / r;
        let wheel_rate = v / r;
        let rotor_angle = wheel_angle - theta;
        let relative_rate = wheel_rate - omega;
        let relative_torque = -params.relative_damping_nm_s_rad.value * relative_rate;
        let qx = -params.translation_damping_n_s_m.value * v
            - params.rolling_resistance_n.value * (v / params.rolling_smoothing_m_s.value).tanh();
        let qtheta = -params.pitch_damping_nm_s_rad.value * omega;
        let omega2 = omega * omega;
        let rhs_x = (tau + relative_torque) / r + qx + force + m * p * omega2;
        let rhs_theta = -(tau + relative_torque) + qtheta + moment + m * g * p;

        // Diagonal scaling produces [[1,rho],[rho,1]], avoiding the
        // dimensioned product A*C and its overflow/underflow risk.
        let rho = b / self.sqrt_a / self.sqrt_c;
        let det = 1.0 - rho * rho;
        if !finite(&[rho, det]) || det < MIN_NORMALIZED_DETERMINANT {
            return Err(Error::IllConditionedMassMatrix);
        }
        let fx = rhs_x / self.sqrt_a;
        let ft = rhs_theta / self.sqrt_c;
        let xdd = (fx - rho * ft) / det / self.sqrt_a;
        let tdd = (ft - rho * fx) / det / self.sqrt_c;
        let terms = [self.a * xdd, b * tdd, b * xdd, self.c * tdd];
        let residual_x = terms[0] + terms[1] - rhs_x;
        let residual_theta = terms[2] + terms[3] - rhs_theta;
        if !finite(&[
            rhs_x,
            rhs_theta,
            xdd,
            tdd,
            terms[0],
            terms[1],
            terms[2],
            terms[3],
            residual_x,
            residual_theta,
        ]) {
            return Err(Error::NonfiniteCalculation);
        }
        if residual_x.abs() > RESIDUAL_LIMIT * rhs_x.abs().max(1.0)
            || residual_theta.abs() > RESIDUAL_LIMIT * rhs_theta.abs().max(1.0)
        {
            return Err(Error::ExcessiveSolveResidual);
        }

        let com_xdd = xdd + z * tdd - p * omega2;
        let com_zdd = -p * tdd - z * omega2;
        let normal = (m + mw) * g + m * com_zdd;
        let tangential = (m + mw) * xdd + m * (z * tdd - p * omega2) - force;
        let adhesion_limit = params.static_friction.value * normal.max(0.0);
        let mut clearance = f64::INFINITY;
        for vertex in &params.body_vertices_m {
            let height = r - sin * vertex[0].value + cos * vertex[2].value;
            if !height.is_finite() {
                return Err(Error::NonfiniteCalculation);
            }
            clearance = clearance.min(height);
        }
        let kinetic = 0.5 * self.a * v * v + b * v * omega + 0.5 * self.c * omega2;
        let potential = m * g * z;
        let energy = kinetic + potential;
        let momentum = self.a * v + b * omega;
        let power = tau * relative_rate
            + relative_torque * relative_rate
            + qx * v
            + qtheta * omega
            + force * v
            + moment * omega;
        if !finite(&[
            wheel_angle,
            wheel_rate,
            rotor_angle,
            relative_rate,
            p,
            z,
            com_xdd,
            com_zdd,
            normal,
            tangential,
            adhesion_limit,
            clearance,
            kinetic,
            potential,
            energy,
            momentum,
            power,
        ]) {
            return Err(Error::NonfiniteCalculation);
        }
        Ok(Evaluation {
            mass: MassMatrix {
                a_kg: self.a,
                b_kg_m: b,
                c_kg_m2: self.c,
            },
            axle_acceleration_m_s2: xdd,
            pitch_acceleration_rad_s2: tdd,
            wheel_angle_rad: wheel_angle,
            wheel_rate_rad_s: wheel_rate,
            rotor_angle_rad: rotor_angle,
            rotor_rate_rad_s: relative_rate,
            com_relative_m: [p, z],
            com_acceleration_m_s2: [com_xdd, com_zdd],
            kinetic_j: kinetic,
            potential_j: potential,
            energy_j: energy,
            generalized_momentum_kg_m_s: momentum,
            power_w: power,
            contact: Contact {
                normal_n: normal,
                tangential_n: tangential,
                adhesion_limit_n: adhesion_limit,
                min_body_clearance_m: clearance,
                status: ContactStatus {
                    lost_normal_contact: normal <= 0.0,
                    exceeds_adhesion: normal > 0.0 && tangential.abs() > adhesion_limit,
                    body_contact: clearance <= 0.0,
                    pitch_guard: params
                        .pitch_guard_rad
                        .is_some_and(|guard| theta.abs() >= guard.value),
                },
            },
        })
    }
}
