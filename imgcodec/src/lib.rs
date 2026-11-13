//! Loss-tolerant image coding for the camera → satellite → ground link, where packets are lost
//! without anyone knowing and nothing is ever resent.
//!
//! A 5/3 wavelet splits each colour plane into a thumbnail (1/64 size) and detail levels, and each
//! of those into small square regions ("units") coded on their own. A lost packet only removes its
//! units: a missing detail unit leaves that patch of the picture at a lower resolution, smoothly,
//! without blocks or seams. The coarser a layer, the more copies of it are spread through the
//! stream (and the coarser it is quantized, as each of its bytes is paid for several times), so
//! even heavy or bursty loss leaves a whole low-resolution picture. Units of a layer go out in a
//! bit-reversed Morton order, so whatever arrives is spread evenly over the frame.
//!
//! There are no header packets; every packet is self-describing:
//! `A5 id 03 width/8 height/8 quality packets(u16 LE) index(u16 LE) burst` then units
//! `len c|l|s x/4 y/4 data..`,
//! where `burst` is 0, or the photos in a burst (high nibble) and which one this is (low nibble,
//! from 0), and `c|l|s` is the component (2 bits: Y, Cb, Cr), level (3 bits: 0 = thumbnail, 1 =
//! finest detail) and log2 of the unit size in coefficients (3 bits). Width and height are
//! multiples of 8 up to `MAX_SIZE`; inside, the picture is padded to multiples of 64 by repeating
//! its edges, and the decoder cuts that off again.

mod dwt;
mod rc;
mod units;

use std::collections::HashSet;

use units::Region;

pub const MAGIC: u8 = 0xA5;
pub const KIND: u8 = 3;
/// Leaves room in a 255-byte FLRC packet for the satellite's 2-byte timing prefix
pub const MAX_PACKET: usize = 253;
/// Packet header bytes before the units
pub const HEADER: usize = 11;
/// Largest width or height: unit positions (x/4 of the finest level) must fit a byte
pub const MAX_SIZE: usize = 1984;

/// Wavelet levels for Y, Cb, Cr: all three thumbnails end up 1/64 of the picture
const LEVELS: [u32; 3] = [6, 5, 5];
/// The wavelet works on multiples of this; pictures are padded up to it
const ALIGN: usize = 1 << LEVELS[0];
/// Layers of the stream: the thumbnail, then detail from coarsest (1/64 scale) to finest (1/2)
pub const TIERS: usize = LEVELS[0] as usize + 1;
/// Copies of each unit by tier
const REPEATS: [u32; TIERS] = [16, 8, 4, 2, 1, 1, 1];
/// A unit bigger than this is split in four (smaller units mean finer-grained loss)
const MAX_UNIT: usize = 120;
const MIN_UNIT: usize = 4;
/// How far ahead the packer looks for a unit that fits the space left in a packet
const LOOKAHEAD: usize = 24;

/// Synthesis basis norms of the 5/3 wavelet x1000 (OpenJPEG's table, checked in `dwt` tests):
/// a coefficient's error shows up in the picture scaled by these.
const NORM_LL: [u32; 7] = [1000, 1500, 2750, 5375, 10680, 21340, 42670];
const NORM_HV: [u32; 6] = [1038, 1592, 2919, 5703, 11330, 22640];
const NORM_HH: [u32; 6] = [719, 922, 1586, 3043, 6019, 12010];

/// Pixel scale (log2) of a level's coefficients; chroma is half size, so one level coarser.
fn scale(comp: usize, level: u32) -> u32 {
    if level == 0 { LEVELS[0] } else { level + (comp > 0) as u32 }
}

fn tier(comp: usize, level: u32) -> usize {
    if level == 0 { 0 } else { TIERS - scale(comp, level) as usize }
}

/// Tier of a unit from its header byte.
pub fn unit_tier(hdr: u8) -> usize {
    tier((hdr >> 6) as usize, (hdr >> 3 & 7) as u32)
}

/// An 8-bit YCbCr picture with half-size chroma (4:2:0).
pub struct Planes {
    pub width: usize,
    pub height: usize,
    pub y: Vec<u8>,
    pub cb: Vec<u8>,
    pub cr: Vec<u8>,
}

impl Planes {
    pub fn from_rgb(rgb: &[u8], width: usize, height: usize) -> Self {
        let px = |x: usize, y: usize| {
            let i = (y * width + x) * 3;
            [rgb[i] as f32, rgb[i + 1] as f32, rgb[i + 2] as f32]
        };
        let y = (0..width * height)
            .map(|i| {
                let [r, g, b] = px(i % width, i / width);
                (0.299 * r + 0.587 * g + 0.114 * b).round() as u8
            })
            .collect();
        let (cw, ch) = (width / 2, height / 2);
        let (mut cb, mut cr) = (Vec::with_capacity(cw * ch), Vec::with_capacity(cw * ch));
        for cy in 0..ch {
            for cx in 0..cw {
                let mut s = [0f32; 3];
                for (dx, dy) in [(0, 0), (1, 0), (0, 1), (1, 1)] {
                    let p = px(cx * 2 + dx, cy * 2 + dy);
                    (0..3).for_each(|c| s[c] += p[c] / 4.0);
                }
                let [r, g, b] = s;
                cb.push((128.0 - 0.168736 * r - 0.331264 * g + 0.5 * b).round().clamp(0.0, 255.0) as u8);
                cr.push((128.0 + 0.5 * r - 0.418688 * g - 0.081312 * b).round().clamp(0.0, 255.0) as u8);
            }
        }
        Self { width, height, y, cb, cr }
    }

    pub fn to_rgb(&self) -> Vec<u8> {
        let (w, h) = (self.width, self.height);
        let (cw, ch) = (w / 2, h / 2);
        // Chroma sample centres sit between the pixel pairs; bilinear between them
        let sample = |plane: &[u8], x: usize, y: usize| {
            let fx = ((x as f32 - 0.5) / 2.0).clamp(0.0, (cw - 1) as f32);
            let fy = ((y as f32 - 0.5) / 2.0).clamp(0.0, (ch - 1) as f32);
            let (x0, y0) = (fx as usize, fy as usize);
            let (x1, y1) = ((x0 + 1).min(cw - 1), (y0 + 1).min(ch - 1));
            let (tx, ty) = (fx - x0 as f32, fy - y0 as f32);
            let at = |x: usize, y: usize| plane[y * cw + x] as f32;
            let top = at(x0, y0) + (at(x1, y0) - at(x0, y0)) * tx;
            let bottom = at(x0, y1) + (at(x1, y1) - at(x0, y1)) * tx;
            top + (bottom - top) * ty - 128.0
        };
        let mut rgb = Vec::with_capacity(w * h * 3);
        for y in 0..h {
            for x in 0..w {
                let l = self.y[y * w + x] as f32;
                let (cb, cr) = (sample(&self.cb, x, y), sample(&self.cr, x, y));
                rgb.extend([l + 1.402 * cr, l - 0.344136 * cb - 0.714136 * cr, l + 1.772 * cb].map(|v| v.round().clamp(0.0, 255.0) as u8));
            }
        }
        rgb
    }

    fn plane(&self, comp: usize) -> (&[u8], usize, usize) {
        match comp {
            0 => (&self.y, self.width, self.height),
            1 => (&self.cb, self.width / 2, self.height / 2),
            _ => (&self.cr, self.width / 2, self.height / 2),
        }
    }
}

/// Where `encode` gets its picture from, one plane at a time: a big photo never needs more than
/// one plane as wavelet coefficients, and a source can free each plane's data once it's taken.
pub trait Source {
    fn width(&self) -> usize;
    fn height(&self) -> usize;
    /// Plane `comp` (0 = Y, 1 = Cb, 2 = Cr; chroma half size) as `value - 128`, padded to `w` x `h`
    /// by repeating its last column and row (see `pad`). Called once per plane, in that order.
    fn plane(&mut self, comp: usize, w: usize, h: usize) -> Vec<i16>;
}

impl Source for &Planes {
    fn width(&self) -> usize {
        self.width
    }
    fn height(&self) -> usize {
        self.height
    }
    fn plane(&mut self, comp: usize, w: usize, h: usize) -> Vec<i16> {
        let (src, sw, sh) = Planes::plane(self, comp);
        pad(src, sw, sh, w, h)
    }
}

/// `src` (`sw` x `sh`) as `value - 128`, padded to `w` x `h` by repeating its last column and row.
pub fn pad(src: &[u8], sw: usize, sh: usize, w: usize, h: usize) -> Vec<i16> {
    let mut out = Vec::with_capacity(w * h);
    for y in 0..h {
        let row = &src[y.min(sh - 1) * sw..][..sw];
        out.extend(row.iter().map(|&v| v as i16 - 128));
        out.extend(std::iter::repeat_n(row[sw - 1] as i16 - 128, w - sw));
    }
    out
}

/// Size the wavelet works on: `width` x `height` rounded up to multiples of 64.
fn padded(width: usize, height: usize) -> (usize, usize) {
    (width.div_ceil(ALIGN) * ALIGN, height.div_ceil(ALIGN) * ALIGN)
}

/// The `burst` header byte for photo `index` (from 0) of a burst of `count` (up to 15).
pub fn burst(index: u8, count: u8) -> u8 {
    count.min(15) << 4 | index.min(15)
}

/// Quantizer step x256 for a band; quality 100 is near-lossless, every 12 lower doubles the step.
/// Repeated layers get √repeats coarser steps: each of their bytes goes on air that many times.
/// Integer-only so the camera and the monitor always agree.
fn step(quality: u8, comp: usize, level: u32, band: usize) -> u32 {
    let mut base: u32 = 256;
    for _ in quality.min(100)..100 {
        base = base * 10595 / 10000;
    }
    if comp > 0 {
        base = base * 3 / 2;
    }
    base = base * isqrt(REPEATS[tier(comp, level)] * 10_000) / 100;
    let norm = match (level, band) {
        (0, _) => NORM_LL[LEVELS[comp] as usize],
        (l, 2) => NORM_HH[l as usize - 1],
        (l, _) => NORM_HV[l as usize - 1],
    };
    (base * 1000 / norm).max(256)
}

fn isqrt(n: u32) -> u32 {
    let mut r = 0;
    while (r + 1) * (r + 1) <= n {
        r += 1;
    }
    r
}

fn quantize(c: i16, step: u32, ll: bool) -> i16 {
    let mag = c.unsigned_abs() as u32 * 256;
    // The thumbnail rounds; details round towards zero, which zeroes more of the small ones
    let q = if ll { (mag + step / 2) / step } else { mag / step } as i16;
    if c < 0 { -q } else { q }
}

fn dequantize(q: i16, step: u32, ll: bool) -> i16 {
    if q == 0 {
        return 0;
    }
    let mag = q.unsigned_abs() as i64;
    // Details reconstruct 3/8 into the step: their values cluster towards zero
    let v = if ll { (mag * step as i64 + 128) >> 8 } else { ((8 * mag + 3) * step as i64 + 1024) >> 11 };
    let v = v.min(i16::MAX as i64) as i16;
    if q < 0 { -v } else { v }
}

/// Calls `f(level, band, x, y, w, h)` for each band of a plane: the thumbnail as level 0 band 0,
/// then each detail level's HL, LH and HH as bands 0, 1, 2.
fn bands(w: usize, h: usize, levels: u32, mut f: impl FnMut(u32, usize, usize, usize, usize, usize)) {
    f(0, 0, 0, 0, w >> levels, h >> levels);
    for l in 1..=levels {
        let (bw, bh) = (w >> l, h >> l);
        for (band, (x, y)) in detail_offsets(bw, bh).into_iter().enumerate() {
            f(l, band, x, y, bw, bh);
        }
    }
}

/// Size of the thumbnail (level 0) or of each band of a detail level.
fn band_size(w: usize, h: usize, comp: usize, level: u32) -> (usize, usize) {
    let shift = if level == 0 { LEVELS[comp] } else { level };
    (w >> shift, h >> shift)
}

fn detail_offsets(bw: usize, bh: usize) -> [(usize, usize); 3] {
    [(bw, 0), (0, bh), (bw, bh)]
}

fn region(stride: usize, level: u32, bw: usize, bh: usize, x0: usize, y0: usize, size: usize) -> Region {
    let (offs, bands) = if level == 0 { ([(0, 0); 3], 1) } else { (detail_offsets(bw, bh), 3) };
    Region { stride, offs, bands, x0, y0, x1: (x0 + size).min(bw), y1: (y0 + size).min(bh) }
}

struct Unit {
    bytes: Vec<u8>,
    tier: usize,
    key: u32,
}

/// Encodes a picture into packets for image `id`; `burst` marks it as part of a burst (see
/// `burst()`), else 0. Width and height must be multiples of 8 up to `MAX_SIZE`.
pub fn encode(mut src: impl Source, quality: u8, id: u8, burst: u8) -> Vec<Vec<u8>> {
    let (width, height) = (src.width(), src.height());
    assert!(width.is_multiple_of(8) && height.is_multiple_of(8) && (8..=MAX_SIZE).contains(&width) && (8..=MAX_SIZE).contains(&height));
    let (pw, ph) = padded(width, height);
    let mut units = Vec::new();
    for comp in 0..3 {
        let (w, h) = if comp == 0 { (pw, ph) } else { (pw / 2, ph / 2) };
        let levels = LEVELS[comp];
        let mut p = src.plane(comp, w, h);
        assert_eq!(p.len(), w * h, "plane {comp} has the wrong size");
        dwt::forward(&mut p, w, h, levels);
        bands(w, h, levels, |level, band, ox, oy, bw, bh| {
            let s = step(quality, comp, level, band);
            for y in oy..oy + bh {
                for v in &mut p[y * w + ox..][..bw] {
                    *v = quantize(*v, s, level == 0);
                }
            }
        });
        for level in 0..=levels {
            let (bw, bh) = band_size(w, h, comp, level);
            // Coarser layers in smaller units, so a lost one leaves a smaller patch
            let start = match scale(comp, level) {
                _ if level == 0 => 8,
                1 | 2 => 16,
                3 | 4 => 8,
                _ => 4,
            };
            for y0 in (0..bh).step_by(start) {
                for x0 in (0..bw).step_by(start) {
                    split(&mut units, &p, w, comp, level, bw, bh, x0, y0, start);
                }
            }
        }
    }
    pack(units, width, height, quality, id, burst)
}

/// Codes the region as one unit, or as four smaller ones if it's too big. All-zero detail is left
/// out: the decoder treats it like a lost unit, which reads as zero anyway.
#[allow(clippy::too_many_arguments)]
fn split(units: &mut Vec<Unit>, p: &[i16], stride: usize, comp: usize, level: u32, bw: usize, bh: usize, x0: usize, y0: usize, size: usize) {
    let r = region(stride, level, bw, bh, x0, y0, size);
    if level > 0 && r.all_zero(p) {
        return;
    }
    let data = units::encode(p, &r, level == 0);
    if data.len() + 3 > MAX_UNIT && size > MIN_UNIT {
        let half = size / 2;
        for (dx, dy) in [(0, 0), (half, 0), (0, half), (half, half)] {
            if x0 + dx < bw && y0 + dy < bh {
                split(units, p, stride, comp, level, bw, bh, x0 + dx, y0 + dy, half);
            }
        }
        return;
    }
    let mut bytes = vec![(comp as u8) << 6 | (level as u8) << 3 | size.trailing_zeros() as u8, (x0 / 4) as u8, (y0 / 4) as u8];
    bytes.extend(data);
    if bytes.len() + 1 > MAX_PACKET - HEADER {
        return; // Can't happen at sane qualities: a 4x4 unit is at most a few dozen bytes
    }
    // Spread order: bit-reversed Morton code of the unit's centre on a 16-pixel grid
    let s = scale(comp, level);
    let cx = ((x0 * 2 + size) << s >> 1) >> 4;
    let cy = ((y0 * 2 + size) << s >> 1) >> 4;
    let morton = (0..8).fold(0u32, |m, i| m | ((cx as u32 >> i) & 1) << (2 * i) | ((cy as u32 >> i) & 1) << (2 * i + 1));
    let key = (morton.reverse_bits() >> 16) << 2 | comp as u32;
    units.push(Unit { bytes, tier: tier(comp, level), key });
}

/// Orders units coarse to fine, adds the repeats spread through the stream, and fills packets.
fn pack(mut units: Vec<Unit>, width: usize, height: usize, quality: u8, id: u8, burst: u8) -> Vec<Vec<u8>> {
    units.sort_by_key(|u| (u.tier, u.key));
    let mut order = Vec::new();
    let mut offset = 0u64;
    for (i, u) in units.iter().enumerate() {
        order.push((offset, i));
        offset += u.bytes.len() as u64 + 1;
    }
    let total = offset;
    // Copy k of a unit sent r times goes k/r of the way through the stream
    for i in 0..order.len() {
        let (offset, u) = order[i];
        let r = REPEATS[units[u].tier] as u64;
        for k in 1..r {
            order.push((total * k / r + offset, u));
        }
    }
    order.sort_by_key(|&(pos, _)| pos);
    let mut queue: Vec<&[u8]> = order.into_iter().map(|(_, u)| units[u].bytes.as_slice()).collect();

    let mut packets: Vec<Vec<u8>> = Vec::new();
    let mut start = 0;
    while start < queue.len() {
        let mut p = vec![MAGIC, id, KIND, (width / 8) as u8, (height / 8) as u8, quality, 0, 0, 0, 0, burst];
        // Fill with the next unit that fits, looking a little ahead; taken units are swapped forward
        let mut i = start;
        while i < queue.len() && i < start + LOOKAHEAD {
            if p.len() + 1 + queue[i].len() <= MAX_PACKET {
                p.push(queue[i].len() as u8);
                p.extend_from_slice(queue[i]);
                queue[start..=i].rotate_right(1);
                start += 1;
            }
            i += 1;
        }
        packets.push(p);
    }
    let count = (packets.len() as u16).to_le_bytes();
    for (i, p) in packets.iter_mut().enumerate() {
        p[6..8].copy_from_slice(&count);
        p[8..10].copy_from_slice(&(i as u16).to_le_bytes());
    }
    packets
}

/// What a packet says about its image (the same in all of the image's packets).
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub struct Info {
    pub id: u8,
    pub width: usize,
    pub height: usize,
    pub quality: u8,
    /// Packets the image was sent in
    pub packets: u16,
    /// 0, or the photos in its burst (high nibble) and which one it is (low nibble)
    pub burst: u8,
}

impl Info {
    /// Which photo of its burst this is (from 0) and how many the burst has, if it's part of one.
    pub fn burst(&self) -> Option<(u8, u8)> {
        (self.burst >> 4 > 0).then_some((self.burst & 15, self.burst >> 4))
    }
}

pub fn info(packet: &[u8]) -> Option<Info> {
    let [MAGIC, id, KIND, w, h, quality, c0, c1, _, _, burst, ..] = *packet else { return None };
    let (width, height) = (w as usize * 8, h as usize * 8);
    ((8..=MAX_SIZE).contains(&width) && (8..=MAX_SIZE).contains(&height)).then_some(Info {
        id,
        width,
        height,
        quality,
        packets: u16::from_le_bytes([c0, c1]),
        burst,
    })
}

/// Position of a packet in its image's stream, 0 to `Info::packets` - 1: shows how far the image
/// has got, and gaps are lost packets.
pub fn index(packet: &[u8]) -> Option<u16> {
    info(packet).map(|_| u16::from_le_bytes([packet[8], packet[9]]))
}

/// Rebuilds one image from whichever of its packets arrive, in any order.
pub struct Decoder {
    pub info: Info,
    /// Quantized coefficients per component
    planes: [Vec<i16>; 3],
    /// Thumbnail coefficients that arrived, per component
    have_ll: [Vec<bool>; 3],
    seen: HashSet<[u8; 3]>,
    /// Packets taken, and distinct units in them
    pub packets: u32,
    pub units: u32,
    /// How far the image has been sent: 1 + the highest packet index seen
    pub sent: u16,
}

impl Decoder {
    pub fn new(info: Info) -> Self {
        let size = |comp: usize| {
            let (w, h) = dims(&info, comp);
            (w * h, (w >> LEVELS[comp]) * (h >> LEVELS[comp]))
        };
        Self {
            info,
            planes: [0, 1, 2].map(|c| vec![0; size(c).0]),
            have_ll: [0, 1, 2].map(|c| vec![false; size(c).1]),
            seen: HashSet::new(),
            packets: 0,
            units: 0,
            sent: 0,
        }
    }

    /// Takes a packet of this image; false if it isn't one. Damaged units are skipped.
    pub fn add(&mut self, packet: &[u8]) -> bool {
        if info(packet) != Some(self.info) {
            return false;
        }
        self.packets += 1;
        self.sent = self.sent.max(index(packet).unwrap_or(0).saturating_add(1)).min(self.info.packets);
        let mut rest = &packet[HEADER..];
        while let [len, tail @ ..] = rest {
            let Some(unit) = tail.get(..*len as usize) else { break };
            rest = &tail[unit.len()..];
            if let [hdr, x, y, data @ ..] = unit {
                self.add_unit(*hdr, *x, *y, data);
            }
        }
        true
    }

    fn add_unit(&mut self, hdr: u8, x: u8, y: u8, data: &[u8]) {
        let (comp, level, log2) = ((hdr >> 6) as usize, (hdr >> 3 & 7) as u32, hdr & 7);
        if comp > 2 || level > LEVELS[comp] || !(2..=7).contains(&log2) || !self.seen.insert([hdr, x, y]) {
            return;
        }
        let (w, h) = dims(&self.info, comp);
        let (bw, bh) = band_size(w, h, comp, level);
        let (x0, y0) = (x as usize * 4, y as usize * 4);
        if x0 >= bw || y0 >= bh {
            return;
        }
        let r = region(w, level, bw, bh, x0, y0, 1 << log2);
        units::decode(data, &mut self.planes[comp], &r, level == 0);
        if level == 0 {
            for y in r.y0..r.y1 {
                (r.x0..r.x1).for_each(|x| self.have_ll[comp][y * bw + x] = true);
            }
        }
        self.units += 1;
    }

    /// The picture so far: lost details are left out, lost thumbnail parts filled from neighbours.
    pub fn render(&self) -> Planes {
        let (width, height) = (self.info.width, self.info.height);
        let out: Vec<Vec<u8>> = (0..3)
            .map(|comp| {
                let (w, h) = dims(&self.info, comp);
                let levels = LEVELS[comp];
                let mut p = self.planes[comp].clone();
                bands(w, h, levels, |level, band, ox, oy, bw, bh| {
                    let s = step(self.info.quality, comp, level, band);
                    for y in oy..oy + bh {
                        for v in &mut p[y * w + ox..][..bw] {
                            *v = dequantize(*v, s, level == 0);
                        }
                    }
                });
                fill_thumbnail(&mut p, w, w >> levels, h >> levels, &self.have_ll[comp]);
                dwt::inverse(&mut p, w, h, levels);
                // Without the padding
                let (cw, ch) = if comp == 0 { (width, height) } else { (width / 2, height / 2) };
                (0..ch).flat_map(|y| &p[y * w..][..cw]).map(|&v| (v as i32 + 128).clamp(0, 255) as u8).collect()
            })
            .collect();
        let [y, cb, cr] = <[Vec<u8>; 3]>::try_from(out).unwrap();
        Planes { width, height, y, cb, cr }
    }
}

/// Size of a component's coefficient plane: the padded picture, chroma at half size.
fn dims(info: &Info, comp: usize) -> (usize, usize) {
    let (w, h) = padded(info.width, info.height);
    if comp == 0 { (w, h) } else { (w / 2, h / 2) }
}

/// Fills missing thumbnail values smoothly from the known ones (a harmonic fill: each missing value
/// ends up the average of its neighbours, so there are no streaks or edges). With none known the
/// plane stays 0, mid grey.
fn fill_thumbnail(p: &mut [i16], stride: usize, w: usize, h: usize, have: &[bool]) {
    let Some(first) = have.iter().position(|&h| h) else { return };
    if !have.contains(&false) {
        return;
    }
    let mut v: Vec<f32> = (0..w * h).map(|i| p[i / w * stride + i % w] as f32).collect();
    let start = v[first];
    have.iter().zip(&mut v).filter(|(h, _)| !**h).for_each(|(_, v)| *v = start);
    // Gauss-Seidel; the thumbnail is tiny (16x12 for 1024x768), so plenty of passes are cheap
    for _ in 0..4 * (w + h) {
        for y in 0..h {
            for x in 0..w {
                if have[y * w + x] {
                    continue;
                }
                let (mut sum, mut n) = (0f32, 0f32);
                for (nx, ny) in [(x.wrapping_sub(1), y), (x + 1, y), (x, y.wrapping_sub(1)), (x, y + 1)] {
                    if nx < w && ny < h {
                        sum += v[ny * w + nx];
                        n += 1.0;
                    }
                }
                v[y * w + x] = sum / n;
            }
        }
    }
    for i in 0..w * h {
        if !have[i] {
            p[i / w * stride + i % w] = v[i].round() as i16;
        }
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    fn test_image(w: usize, h: usize) -> Planes {
        let rgb: Vec<u8> = (0..w * h)
            .flat_map(|i| {
                let (x, y) = ((i % w) as f32, (i / w) as f32);
                let r = 128.0 + 100.0 * (x / 23.0).sin() * (y / 31.0).cos();
                let g = 128.0 + 60.0 * ((x + y) / 50.0).sin() + if (x as usize / 40 + y as usize / 40) % 2 == 0 { 40.0 } else { -40.0 };
                let b = (x + y) / (w + h) as f32 * 255.0;
                [r as u8, g as u8, b as u8]
            })
            .collect();
        Planes::from_rgb(&rgb, w, h)
    }

    fn psnr(a: &[u8], b: &[u8]) -> f64 {
        let mse = a.iter().zip(b).map(|(&x, &y)| (x as f64 - y as f64).powi(2)).sum::<f64>() / a.len() as f64;
        10.0 * (255.0 * 255.0 / mse.max(1e-9)).log10()
    }

    fn decode(packets: &[Vec<u8>]) -> Planes {
        let mut d = Decoder::new(info(&packets[0]).unwrap());
        packets.iter().for_each(|p| assert!(d.add(p)));
        d.render()
    }

    #[test]
    fn packets_fit_and_describe_the_image() {
        let img = test_image(320, 256);
        let packets = encode(&img, 70, 9, 0);
        assert!(packets.iter().all(|p| p.len() <= MAX_PACKET));
        let i = info(&packets[0]).unwrap();
        assert_eq!(i, Info { id: 9, width: 320, height: 256, quality: 70, packets: packets.len() as u16, burst: 0 });
        assert!(packets.iter().enumerate().all(|(n, p)| index(p) == Some(n as u16)));
        let mut d = Decoder::new(i);
        d.add(&packets[2]);
        d.add(&packets[1]);
        assert_eq!((d.packets, d.sent), (2, 3));
    }

    #[test]
    fn all_packets_give_a_good_picture() {
        let img = test_image(320, 256);
        let out = decode(&encode(&img, 90, 1, 0));
        assert!(psnr(&img.y, &out.y) > 40.0, "{}", psnr(&img.y, &out.y));
        assert!(psnr(&img.cb, &out.cb) > 38.0);
        let out = decode(&encode(&img, 60, 1, 0));
        assert!(psnr(&img.y, &out.y) > 30.0, "{}", psnr(&img.y, &out.y));
    }

    #[test]
    fn near_lossless_at_quality_100() {
        let img = test_image(64, 64);
        let out = decode(&encode(&img, 100, 1, 0));
        assert!(psnr(&img.y, &out.y) > 50.0, "{}", psnr(&img.y, &out.y));
    }

    #[test]
    fn loss_lowers_quality_gracefully() {
        let img = test_image(320, 256);
        let packets = encode(&img, 80, 1, 0);
        let full = psnr(&img.y, &decode(&packets).y);
        // Every other packet lost: still a whole picture, just softer
        let half: Vec<_> = packets.iter().step_by(2).cloned().collect();
        let out = decode(&half);
        let lossy = psnr(&img.y, &out.y);
        assert!(lossy > 20.0 && lossy < full, "{lossy} vs {full}");
        // Packets in any order give the same result
        let mut shuffled = packets.clone();
        shuffled.reverse();
        assert_eq!(decode(&shuffled).y, decode(&packets).y);
    }

    #[test]
    fn rejects_other_images_and_damaged_units() {
        let img = test_image(64, 64);
        let a = encode(&img, 70, 1, 0);
        let b = encode(&img, 70, 2, 0);
        let mut d = Decoder::new(info(&a[0]).unwrap());
        assert!(!d.add(&b[0]));
        let mut damaged = a[0].clone();
        damaged[HEADER + 1] = 0xFF; // impossible unit header
        damaged.truncate(HEADER + 10);
        assert!(d.add(&damaged));
        d.render();
    }

    #[test]
    fn any_multiple_of_8_size() {
        // Full HD (1080 isn't a multiple of 64) and QVGA (240 isn't), padded inside and cut back
        for (w, h) in [(1920, 1080), (320, 240), (200, 152)] {
            let img = test_image(w, h);
            let packets = encode(&img, 70, 3, burst(2, 5));
            let i = info(&packets[0]).unwrap();
            assert_eq!((i.width, i.height, i.burst()), (w, h, Some((2, 5))));
            let out = decode(&packets);
            assert_eq!((out.width, out.height, out.y.len(), out.cb.len()), (w, h, w * h, w * h / 4));
            // The padded edge doesn't hurt the last rows and columns
            assert!(psnr(&img.y, &out.y) > 32.0, "{w}x{h}: {}", psnr(&img.y, &out.y));
        }
        assert_eq!(info(&encode(&test_image(64, 64), 70, 1, 0)[0]).unwrap().burst(), None);
    }
}
