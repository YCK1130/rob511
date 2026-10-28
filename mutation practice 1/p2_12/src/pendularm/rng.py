import os
import time

MASK = (1 << 64) - 1
DEFAULT_SEED = 0x9E3779B97F4A7C15
MULTIPLIER = 0x2545F4914F6CDD1D


class Rng:
    def __init__(self, seed):
        self.state = (seed & MASK) or DEFAULT_SEED

    @classmethod
    def seeded(cls, seed):
        return cls(seed)

    @classmethod
    def from_entropy(cls):
        return cls(time.time_ns() ^ int.from_bytes(os.urandom(8), "little"))

    def next_u64(self):
        x = self.state
        x ^= x >> 12
        x ^= (x << 25) & MASK
        x ^= x >> 27
        self.state = x
        return (x * MULTIPLIER) & MASK

    def next_f64(self):
        return (self.next_u64() >> 11) * (1.0 / (1 << 53))
