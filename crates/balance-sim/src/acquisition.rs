//! Rational acquisition calendar and independent deterministic latency jitter.
//! Missing acquisitions still consume their index; no data is interpolated.
use crate::clock::{self, periodic_deadline_ns};
use crate::control_adapter::Latency;

#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub struct Schedule {
    pub origin_ns: u64,
    pub hz: u32,
    pub latency: Latency,
    /// Uniform nonnegative additional delivery delay, in nanoseconds.
    pub delivery_jitter_ns: u32,
    pub seed: u64,
}

impl Schedule {
    pub fn at(self, index: u64) -> Result<(u64, Latency), clock::Error> {
        let acquisition = periodic_deadline_ns(self.origin_ns, index, self.hz)?;
        // A counter-based stream reserved for delivery jitter; independent
        // of sensor time knots, missing samples and the number of reads.
        let mut z = self.seed ^ 0x5349_4d30_364c_4154 ^ index.wrapping_mul(0x9e37_79b9_7f4a_7c15);
        z = (z ^ (z >> 30)).wrapping_mul(0xbf58_476d_1ce4_e5b9);
        z = (z ^ (z >> 27)).wrapping_mul(0x94d0_49bb_1331_11eb);
        z ^= z >> 31;
        let jitter = ((u128::from(z) * (u128::from(self.delivery_jitter_ns) + 1)) >> 64) as u64;
        let mut latency = self.latency;
        latency.delivery_ns = latency
            .delivery_ns
            .checked_add(jitter)
            .ok_or(clock::Error::Overflow)?;
        acquisition
            .checked_add(latency.delivery_ns)
            .ok_or(clock::Error::Overflow)?;
        Ok((acquisition, latency))
    }
}
