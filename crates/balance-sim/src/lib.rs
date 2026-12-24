#![forbid(unsafe_code)]

//! Host-only scientific simulation components for a planar two-wheel robot.
//!
//! Algebraic mechanics, stepper torque and host-side integration primitives.
//! Six-axis virtual IMU and production observation adapter. Physics uses SI.
//! The contact constraints are validity conditions, not a collision or slip model.

pub mod acquisition;
pub mod clock;
pub mod closed_loop;
pub mod constraint;
pub mod control_adapter;
pub mod drive;
pub mod identify;
pub mod integrator;
pub mod mechanics;
pub mod motor;
pub mod observation_pipeline;
pub mod scheduler;
pub mod sensor;
pub mod sensor_clock;
pub mod slew;
