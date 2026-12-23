#![forbid(unsafe_code)]

//! Host-only scientific simulation components for a planar two-wheel robot.
//!
//! Algebraic mechanics, stepper torque and host-side integration primitives.
//! Six-axis virtual IMU; production control integration is deferred. Physics uses SI.
//! The contact constraints are validity conditions, not a collision or slip model.

pub mod clock;
pub mod constraint;
pub mod drive;
pub mod integrator;
pub mod mechanics;
pub mod motor;
pub mod scheduler;
pub mod sensor;
pub mod slew;
