#![forbid(unsafe_code)]

//! Host-only scientific simulation components for a planar two-wheel robot.
//!
//! SIM-02 implements algebraic mechanics only: it neither integrates time
//! nor simulates drivers, sensors or the balance controller. All units are SI.
//! The contact constraints are validity conditions, not a collision or slip model.

pub mod mechanics;
