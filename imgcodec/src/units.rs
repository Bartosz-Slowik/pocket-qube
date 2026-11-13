//! Codes one unit: a square region of quantized coefficients, either of the thumbnail (LL) or of
//! one detail level (its HL, LH and HH bands together). Models start afresh in every unit and only
//! look at coefficients inside it, so each unit decodes without any other.

use crate::rc::{Bit, Decoder, Encoder};

const CTXS: usize = 6;
/// Initial chance of a zero coefficient per context, in 1/4096: zeros are common when the
/// neighbours are zero, which units too short to learn it would otherwise pay for.
const ZERO_INIT: [u16; CTXS] = [3900, 3300, 2700, 2048, 1400, 800];

/// Where a unit's coefficients are: `plane[(oy + y) * stride + ox + x]` for each band's offset,
/// with `x0..x1`, `y0..y1` in band coordinates.
pub struct Region {
    pub stride: usize,
    pub offs: [(usize, usize); 3],
    pub bands: usize,
    pub x0: usize,
    pub y0: usize,
    pub x1: usize,
    pub y1: usize,
}

impl Region {
    fn at(&self, band: usize, x: usize, y: usize) -> usize {
        let (ox, oy) = self.offs[band];
        (oy + y) * self.stride + ox + x
    }

    pub fn all_zero(&self, p: &[i16]) -> bool {
        (0..self.bands).all(|b| (self.y0..self.y1).all(|y| (self.x0..self.x1).all(|x| p[self.at(b, x, y)] == 0)))
    }
}

#[derive(Clone, Copy)]
struct Mag {
    unary: [Bit; 16],
    mant: [Bit; 16],
}

struct Models {
    /// [HL and LH, or the thumbnail | HH][context]
    zero: [[Bit; CTXS]; 2],
    mag: [[Mag; CTXS]; 2],
}

impl Models {
    fn new() -> Self {
        let zero = ZERO_INIT.map(Bit::new);
        let mag = Mag { unary: [Bit::default(); 16], mant: [Bit::default(); 16] };
        Self { zero: [zero; 2], mag: [[mag; CTXS]; 2] }
    }
}

/// Encodes the region's coefficients; detail regions unless `ll`.
pub fn encode(p: &[i16], r: &Region, ll: bool) -> Vec<u8> {
    let mut e = Encoder::new();
    let mut m = Models::new();
    for b in 0..r.bands {
        let g = (b == 2) as usize;
        for y in r.y0..r.y1 {
            for x in r.x0..r.x1 {
                let v = p[r.at(b, x, y)] as i32;
                let (pred, c) = if ll { ll_context(p, r, x, y) } else { (0, detail_context(p, r, b, x, y)) };
                let res = v - pred;
                e.bit(&mut m.zero[g][c], res != 0);
                if res != 0 {
                    e.direct(res < 0);
                    put_mag(&mut e, &mut m.mag[g][c], res.unsigned_abs());
                }
            }
        }
    }
    e.finish()
}

/// Decodes into the region of `p`, which must be zero there.
pub fn decode(data: &[u8], p: &mut [i16], r: &Region, ll: bool) {
    let mut d = Decoder::new(data);
    let mut m = Models::new();
    for b in 0..r.bands {
        let g = (b == 2) as usize;
        for y in r.y0..r.y1 {
            for x in r.x0..r.x1 {
                let (pred, c) = if ll { ll_context(p, r, x, y) } else { (0, detail_context(p, r, b, x, y)) };
                let mut res = 0;
                if d.bit(&mut m.zero[g][c]) {
                    let negative = d.direct();
                    let mag = get_mag(&mut d, &mut m.mag[g][c]) as i32;
                    res = if negative { -mag } else { mag };
                }
                p[r.at(b, x, y)] = (pred + res).clamp(i16::MIN as i32, i16::MAX as i32) as i16;
            }
        }
    }
}

/// Activity around a detail coefficient: already coded neighbours, and the same spot in the
/// unit's earlier bands (edges show up in all of them).
fn detail_context(p: &[i16], r: &Region, b: usize, x: usize, y: usize) -> usize {
    let at = |b: usize, x: usize, y: usize| p[r.at(b, x, y)].unsigned_abs() as u32;
    let mut s = 0;
    if x > r.x0 {
        s += 2 * at(b, x - 1, y);
    }
    if y > r.y0 {
        s += 2 * at(b, x, y - 1);
        if x > r.x0 {
            s += at(b, x - 1, y - 1);
        }
        if x + 1 < r.x1 {
            s += at(b, x + 1, y - 1);
        }
    }
    s += (0..b).map(|earlier| 2 * at(earlier, x, y)).sum::<u32>();
    match s {
        0 => 0,
        1..=2 => 1,
        3..=4 => 2,
        5..=8 => 3,
        9..=16 => 4,
        _ => 5,
    }
}

/// Thumbnail prediction (LOCO-I's median of left, up and left + up - up-left) and a context from
/// how much those neighbours differ.
fn ll_context(p: &[i16], r: &Region, x: usize, y: usize) -> (i32, usize) {
    let at = |x: usize, y: usize| p[r.at(0, x, y)] as i32;
    match (x > r.x0, y > r.y0) {
        (false, false) => (0, CTXS - 1),
        (true, false) => (at(x - 1, y), 3),
        (false, true) => (at(x, y - 1), 3),
        (true, true) => {
            let (a, b, c) = (at(x - 1, y), at(x, y - 1), at(x - 1, y - 1));
            let pred = if c >= a.max(b) {
                a.min(b)
            } else if c <= a.min(b) {
                a.max(b)
            } else {
                a + b - c
            };
            let activity = (a - c).abs() + (b - c).abs();
            let ctx = match activity {
                0 => 0,
                1..=2 => 1,
                3..=6 => 2,
                7..=14 => 3,
                15..=30 => 4,
                _ => 5,
            };
            (pred, ctx)
        }
    }
}

/// Exp-Golomb with adaptive prefix bits: `n` = floor(log2 v) in unary, then v's `n` lower bits.
fn put_mag(e: &mut Encoder, m: &mut Mag, v: u32) {
    let n = 31 - v.leading_zeros();
    for i in 0..n {
        e.bit(&mut m.unary[i.min(15) as usize], true);
    }
    e.bit(&mut m.unary[n.min(15) as usize], false);
    if n > 0 {
        e.bit(&mut m.mant[n.min(15) as usize], (v >> (n - 1)) & 1 == 1);
        for i in (0..n - 1).rev() {
            e.direct((v >> i) & 1 == 1);
        }
    }
}

fn get_mag(d: &mut Decoder, m: &mut Mag) -> u32 {
    let mut n = 0;
    // Capped so damaged data can't overflow
    while n < 16 && d.bit(&mut m.unary[n.min(15)]) {
        n += 1;
    }
    if n == 0 {
        return 1;
    }
    let mut v = 2 | d.bit(&mut m.mant[n.min(15)]) as u32;
    for _ in 1..n {
        v = v << 1 | d.direct() as u32;
    }
    v
}
