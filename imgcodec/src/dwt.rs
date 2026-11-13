//! Reversible CDF 5/3 lifting wavelet (lossless JPEG 2000), Mallat layout: after each level the
//! low-pass half of every row and column comes first. Sizes must be divisible by 2^levels.
//! Coefficients are stored as i16 to keep a 1024x768 frame within the camera's PSRAM.

/// Columns transformed together, so each row is read from (PSRAM) memory in one contiguous run.
const COLS: usize = 16;

pub fn forward(p: &mut [i16], w: usize, h: usize, levels: u32) {
    let mut lines = vec![0i32; COLS * w.max(h)];
    let mut tmp = vec![0i32; w.max(h)];
    for l in 0..levels {
        let (lw, lh) = (w >> l, h >> l);
        for y in 0..lh {
            let line = &mut lines[..lw];
            let row = &mut p[y * w..][..lw];
            row.iter().zip(line.iter_mut()).for_each(|(&v, o)| *o = v as i32);
            forward_1d(line, &mut tmp);
            row.iter_mut().zip(line.iter()).for_each(|(o, &v)| *o = clamp(v));
        }
        columns(p, w, lw, lh, &mut lines, |line| forward_1d(line, &mut tmp));
    }
}

pub fn inverse(p: &mut [i16], w: usize, h: usize, levels: u32) {
    let mut lines = vec![0i32; COLS * w.max(h)];
    let mut tmp = vec![0i32; w.max(h)];
    for l in (0..levels).rev() {
        let (lw, lh) = (w >> l, h >> l);
        columns(p, w, lw, lh, &mut lines, |line| inverse_1d(line, &mut tmp));
        for y in 0..lh {
            let line = &mut lines[..lw];
            let row = &mut p[y * w..][..lw];
            row.iter().zip(line.iter_mut()).for_each(|(&v, o)| *o = v as i32);
            inverse_1d(line, &mut tmp);
            row.iter_mut().zip(line.iter()).for_each(|(o, &v)| *o = clamp(v));
        }
    }
}

/// Applies `f` to each of the first `lw` columns (`lh` long), `COLS` columns at a time.
fn columns(p: &mut [i16], w: usize, lw: usize, lh: usize, lines: &mut [i32], mut f: impl FnMut(&mut [i32])) {
    for x0 in (0..lw).step_by(COLS) {
        let n = COLS.min(lw - x0);
        for y in 0..lh {
            for (c, &v) in p[y * w + x0..][..n].iter().enumerate() {
                lines[c * lh + y] = v as i32;
            }
        }
        for c in 0..n {
            f(&mut lines[c * lh..][..lh]);
        }
        for y in 0..lh {
            for (c, o) in p[y * w + x0..][..n].iter_mut().enumerate() {
                *o = clamp(lines[c * lh + y]);
            }
        }
    }
}

fn clamp(v: i32) -> i16 {
    v.clamp(i16::MIN as i32, i16::MAX as i32) as i16
}

/// `x` (even length) becomes `low.. high..`; edges are mirrored.
fn forward_1d(x: &mut [i32], tmp: &mut [i32]) {
    let n = x.len();
    let half = n / 2;
    let (s, d) = tmp[..n].split_at_mut(half);
    for i in 0..half {
        let right = if 2 * i + 2 < n { x[2 * i + 2] } else { x[n - 2] };
        d[i] = x[2 * i + 1] - ((x[2 * i] + right) >> 1);
    }
    for i in 0..half {
        let left = if i > 0 { d[i - 1] } else { d[0] };
        s[i] = x[2 * i] + ((left + d[i] + 2) >> 2);
    }
    x.copy_from_slice(&tmp[..n]);
}

fn inverse_1d(x: &mut [i32], tmp: &mut [i32]) {
    let n = x.len();
    let half = n / 2;
    let (s, d) = x.split_at(half);
    for i in 0..half {
        let left = if i > 0 { d[i - 1] } else { d[0] };
        tmp[2 * i] = s[i] - ((left + d[i] + 2) >> 2);
    }
    for i in 0..half {
        let right = if 2 * i + 2 < n { tmp[2 * i + 2] } else { tmp[n - 2] };
        tmp[2 * i + 1] = d[i] + ((tmp[2 * i] + right) >> 1);
    }
    x.copy_from_slice(&tmp[..n]);
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn lossless_round_trip() {
        let (w, h) = (64, 96);
        let orig: Vec<i16> = (0..w * h).map(|i| ((i * 7919 + (i / w) * 31) % 256) as i16 - 128).collect();
        let mut p = orig.clone();
        forward(&mut p, w, h, 5);
        assert_ne!(p, orig);
        inverse(&mut p, w, h, 5);
        assert_eq!(p, orig);
    }

    /// Energy of one coefficient's basis image matches the 5/3 norms the quantizer uses.
    #[test]
    fn basis_norms() {
        let (w, h, levels) = (256, 256, 5);
        let norm = |x: usize, y: usize| {
            let mut p = vec![0i16; w * h];
            p[y * w + x] = 1000;
            // Out of range values would clip, 1000 keeps them small but well above rounding
            let mut f: Vec<f64> = vec![0.0; w * h];
            inverse(&mut p, w, h, levels);
            f.iter_mut().zip(&p).for_each(|(o, &v)| *o = v as f64 / 1000.0);
            f.iter().map(|v| v * v).sum::<f64>().sqrt()
        };
        // LL at level 5, and HL/HH at levels 1 and 3 (positions near the band centres)
        let ll = norm(4, 4);
        assert!((ll / 21.34 - 1.0).abs() < 0.05, "LL5 {ll}");
        let hl1 = norm(w / 2 + 64, 64);
        assert!((hl1 / 1.038 - 1.0).abs() < 0.05, "HL1 {hl1}");
        let hh1 = norm(w / 2 + 64, h / 2 + 64);
        assert!((hh1 / 0.7186 - 1.0).abs() < 0.05, "HH1 {hh1}");
        let hl3 = norm(w / 8 + 8, 8);
        assert!((hl3 / 2.919 - 1.0).abs() < 0.05, "HL3 {hl3}");
    }
}
