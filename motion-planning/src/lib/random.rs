pub const DEFAULT_SEED: u64 = 0x5eed_0f_2a11;

pub struct Xorshift {
    state: u64,
}

impl Xorshift {
    pub fn seeded(seed: u64) -> Xorshift {
        Xorshift { state: splitmix(seed).max(1) }
    }

    pub fn next_u64(&mut self) -> u64 {
        let mut x = self.state;
        x ^= x << 13;
        x ^= x >> 7;
        x ^= x << 17;
        self.state = x;
        x
    }

    pub fn unit(&mut self) -> f64 {
        (self.next_u64() >> 11) as f64 / (1u64 << 53) as f64
    }

    pub fn uniform(&mut self, low: f64, high: f64) -> f64 {
        low + (high - low) * self.unit()
    }
}

fn splitmix(seed: u64) -> u64 {
    let mut z = seed.wrapping_add(0x9e37_79b9_7f4a_7c15);
    z = (z ^ (z >> 30)).wrapping_mul(0xbf58_476d_1ce4_e5b9);
    z = (z ^ (z >> 27)).wrapping_mul(0x94d0_49bb_1331_11eb);
    z ^ (z >> 31)
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn same_seed_same_stream_and_samples_stay_in_range() {
        let mut first = Xorshift::seeded(7);
        let mut second = Xorshift::seeded(7);
        for _ in 0..1000 {
            let value = first.uniform(-2.0, 3.0);
            assert_eq!(value, second.uniform(-2.0, 3.0));
            assert!((-2.0..3.0).contains(&value));
        }
        assert_ne!(Xorshift::seeded(0).next_u64(), 0);
    }
}
