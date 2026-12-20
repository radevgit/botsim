//! The random numbers of a run.

/// SplitMix64: tiny, fast, good enough for scenario randomness. Our own, not a
/// crate's, so a seed gives the same run on every platform and in every future
/// version.
#[derive(Debug, Clone, PartialEq, Eq)]
pub struct Rng(u64);

impl Rng {
    pub fn new(seed: u64) -> Rng {
        Rng(seed)
    }

    /// An independent stream for one purpose (e.g. "jobs", "disturbances"):
    /// the same seed and name always give the same stream.
    pub fn stream(seed: u64, purpose: &str) -> Rng {
        // FNV-1a hash of the name, mixed into the seed
        let mut h: u64 = 0xcbf29ce484222325;
        for b in purpose.bytes() {
            h = (h ^ u64::from(b)).wrapping_mul(0x100000001b3);
        }
        let mut r = Rng(seed ^ h);
        r.next_u64(); // spread the mix
        r
    }

    pub fn next_u64(&mut self) -> u64 {
        self.0 = self.0.wrapping_add(0x9e3779b97f4a7c15);
        let mut z = self.0;
        z = (z ^ (z >> 30)).wrapping_mul(0xbf58476d1ce4e5b9);
        z = (z ^ (z >> 27)).wrapping_mul(0x94d049bb133111eb);
        z ^ (z >> 31)
    }

    /// Uniform in [0, 1).
    pub fn next_f64(&mut self) -> f64 {
        (self.next_u64() >> 11) as f64 / (1u64 << 53) as f64
    }

    /// Uniform in 0..n (`n` > 0).
    pub fn below(&mut self, n: usize) -> usize {
        ((u128::from(self.next_u64()) * n as u128) >> 64) as usize
    }
}
