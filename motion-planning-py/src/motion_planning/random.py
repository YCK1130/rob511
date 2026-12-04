MASK = (1 << 64) - 1
DEFAULT_SEED = 0x5eed0f2a11


def splitmix(seed):
    z = (seed + 0x9E3779B97F4A7C15) & MASK
    z = ((z ^ (z >> 30)) * 0xBF58476D1CE4E5B9) & MASK
    z = ((z ^ (z >> 27)) * 0x94D049BB133111EB) & MASK
    return z ^ (z >> 31)


class Xorshift:
    def __init__(self, seed):
        self.state = max(splitmix(seed & MASK), 1)

    def next_u64(self):
        x = self.state
        x ^= (x << 13) & MASK
        x ^= x >> 7
        x ^= (x << 17) & MASK
        self.state = x
        return x

    def unit(self):
        return (self.next_u64() >> 11) / float(1 << 53)

    def uniform(self, low, high):
        return low + (high - low) * self.unit()
