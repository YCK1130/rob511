//! A tiny, dependency-free xorshift64* PRNG. Not cryptographic; used only
//! to sample `/ik_trial` targets. Seeded explicitly (`seeded`) so trials
//! are reproducible in tests, or from OS-backed entropy (`from_entropy`) in
//! production -- the "inject ... a random-target generator" testing
//! guideline this project follows elsewhere.

use std::collections::hash_map::RandomState;
use std::hash::{BuildHasher, Hasher};
use std::time::{SystemTime, UNIX_EPOCH};

pub struct Rng(u64);

impl Rng {
    pub fn seeded(seed: u64) -> Self {
        Self(if seed == 0 { 0x9E3779B97F4A7C15 } else { seed })
    }

    pub fn from_entropy() -> Self {
        let nanos = SystemTime::now().duration_since(UNIX_EPOCH).unwrap_or_default().as_nanos() as u64;
        let mut hasher = RandomState::new().build_hasher();
        hasher.write_u64(nanos);
        Self::seeded(hasher.finish())
    }

    fn next_u64(&mut self) -> u64 {
        let mut x = self.0;
        x ^= x >> 12;
        x ^= x << 25;
        x ^= x >> 27;
        self.0 = x;
        x.wrapping_mul(0x2545_F491_4F6C_DD1D)
    }

    /// Uniform in `[0, 1)`.
    pub fn next_f64(&mut self) -> f64 {
        (self.next_u64() >> 11) as f64 * (1.0 / (1u64 << 53) as f64)
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn seeded_streams_are_reproducible() {
        let mut a = Rng::seeded(42);
        let mut b = Rng::seeded(42);
        let sequence_a: Vec<f64> = (0..10).map(|_| a.next_f64()).collect();
        let sequence_b: Vec<f64> = (0..10).map(|_| b.next_f64()).collect();
        assert_eq!(sequence_a, sequence_b);
    }

    #[test]
    fn next_f64_stays_in_the_unit_range() {
        let mut rng = Rng::seeded(7);
        for _ in 0..1000 {
            let value = rng.next_f64();
            assert!((0.0..1.0).contains(&value), "{value} out of range");
        }
    }

    #[test]
    fn different_seeds_produce_different_streams() {
        let mut a = Rng::seeded(1);
        let mut b = Rng::seeded(2);
        assert_ne!(a.next_f64(), b.next_f64());
    }
}
