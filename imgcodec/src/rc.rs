//! Adaptive binary range coder (the LZMA one). Bytes past the end of the input read as zero, so
//! the encoder ends on a value with as many trailing zero bytes as possible and drops them.

const BITS: u32 = 12;
const ONE: u32 = 1 << BITS;
const SHIFT: u32 = 4;
const TOP: u32 = 1 << 24;

/// Adaptive probability that the next bit is 0, in 1/4096.
#[derive(Clone, Copy)]
pub struct Bit(u16);

impl Bit {
    pub const fn new(p0: u16) -> Self {
        Self(p0)
    }

    fn update(&mut self, bit: bool) {
        if bit {
            self.0 -= self.0 >> SHIFT;
        } else {
            self.0 += ((ONE - self.0 as u32) >> SHIFT) as u16;
        }
    }
}

impl Default for Bit {
    fn default() -> Self {
        Self((ONE / 2) as u16)
    }
}

pub struct Encoder {
    low: u64,
    range: u32,
    cache: u8,
    pending: u32,
    out: Vec<u8>,
}

impl Encoder {
    pub fn new() -> Self {
        Self { low: 0, range: u32::MAX, cache: 0, pending: 1, out: Vec::new() }
    }

    pub fn bit(&mut self, m: &mut Bit, bit: bool) {
        let bound = (self.range >> BITS) * m.0 as u32;
        if bit {
            self.low += bound as u64;
            self.range -= bound;
        } else {
            self.range = bound;
        }
        m.update(bit);
        self.normalize();
    }

    /// A bit with probability 1/2.
    pub fn direct(&mut self, bit: bool) {
        self.range >>= 1;
        if bit {
            self.low += self.range as u64;
        }
        self.normalize();
    }

    pub fn finish(mut self) -> Vec<u8> {
        // Any value in [low, low + range) decodes the same: take the one with most trailing zeros
        let high = self.low + self.range as u64 - 1;
        for k in (0..=32).rev() {
            let mask = (1u64 << k) - 1;
            let v = (self.low + mask) & !mask;
            if v <= high {
                self.low = v;
                break;
            }
        }
        for _ in 0..5 {
            self.shift_low();
        }
        // The first byte is the initial cache, always 0
        let mut out = self.out.split_off(1);
        while out.last() == Some(&0) {
            out.pop();
        }
        out
    }

    fn normalize(&mut self) {
        while self.range < TOP {
            self.range <<= 8;
            self.shift_low();
        }
    }

    fn shift_low(&mut self) {
        if (self.low as u32) < 0xFF00_0000 || self.low >> 32 != 0 {
            let carry = (self.low >> 32) as u8;
            let mut byte = self.cache;
            while self.pending > 0 {
                self.out.push(byte.wrapping_add(carry));
                byte = 0xFF;
                self.pending -= 1;
            }
            self.cache = (self.low >> 24) as u8;
        }
        self.pending += 1;
        self.low = (self.low & 0x00FF_FFFF) << 8;
    }
}

pub struct Decoder<'a> {
    data: &'a [u8],
    pos: usize,
    range: u32,
    code: u32,
}

impl<'a> Decoder<'a> {
    pub fn new(data: &'a [u8]) -> Self {
        let mut d = Self { data, pos: 0, range: u32::MAX, code: 0 };
        for _ in 0..4 {
            d.code = d.code << 8 | d.next();
        }
        d
    }

    pub fn bit(&mut self, m: &mut Bit) -> bool {
        let bound = (self.range >> BITS) * m.0 as u32;
        let bit = self.code >= bound;
        if bit {
            self.code -= bound;
            self.range -= bound;
        } else {
            self.range = bound;
        }
        m.update(bit);
        self.normalize();
        bit
    }

    pub fn direct(&mut self) -> bool {
        self.range >>= 1;
        let bit = self.code >= self.range;
        if bit {
            self.code -= self.range;
        }
        self.normalize();
        bit
    }

    fn normalize(&mut self) {
        while self.range < TOP {
            self.range <<= 8;
            self.code = self.code << 8 | self.next();
        }
    }

    fn next(&mut self) -> u32 {
        let b = self.data.get(self.pos).copied().unwrap_or(0);
        self.pos += 1;
        b as u32
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn round_trip() {
        let mut x = 0x1234_5678u32;
        let mut bits = Vec::new();
        for i in 0..20_000 {
            x ^= x << 13;
            x ^= x >> 17;
            x ^= x << 5;
            // Skewed bits so the models adapt, plus some direct ones
            bits.push((x % 100 < (i % 7) * 10, i % 5 == 0));
        }
        let mut models = [Bit::default(); 7];
        let mut e = Encoder::new();
        for (i, &(b, direct)) in bits.iter().enumerate() {
            if direct { e.direct(b) } else { e.bit(&mut models[i % 7], b) }
        }
        let out = e.finish();
        let mut models = [Bit::default(); 7];
        let mut d = Decoder::new(&out);
        for (i, &(b, direct)) in bits.iter().enumerate() {
            let got = if direct { d.direct() } else { d.bit(&mut models[i % 7]) };
            assert_eq!(got, b, "bit {i}");
        }
    }

    #[test]
    fn short_messages() {
        for n in 0..40 {
            let bits: Vec<bool> = (0..n).map(|i| i % 3 == 0).collect();
            let mut m = Bit::default();
            let mut e = Encoder::new();
            bits.iter().for_each(|&b| e.bit(&mut m, b));
            let out = e.finish();
            let mut m = Bit::default();
            let mut d = Decoder::new(&out);
            assert!(bits.iter().all(|&b| d.bit(&mut m) == b), "{n} bits");
        }
    }
}
