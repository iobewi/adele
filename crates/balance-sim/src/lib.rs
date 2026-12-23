#![forbid(unsafe_code)]

//! Host-only scientific simulation components for a planar two-wheel robot.
//!
//! SIM-02 and SIM-03 implement algebraic mechanics and stepper torque.
//! They do not integrate time or simulate sensors or the balance controller. All units are SI.
//! The contact constraints are validity conditions, not a collision or slip model.

pub mod mechanics;
pub mod motor;
