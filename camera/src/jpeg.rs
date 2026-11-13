//! Decodes the sensor's JPEG photos with TJpgDec in the ESP32-S3's ROM, block by block straight
//! into what `imgcodec` encodes: a Full HD photo never exists as a whole RGB or YCbCr image, which
//! wouldn't fit in PSRAM next to the encoder's coefficients. It can also scale down by 2, 4 or 8
//! while decoding, which is how the smaller photos are made from Full HD frames.
use std::ffi::c_void;

use esp_idf_svc::sys::camera::{JDEC, JRECT, JRESULT_JDR_OK, jd_decomp, jd_prepare};
use imgcodec::Source;

/// TJpgDec's working memory; ~3.1 KB for RGB output with a 512-byte input buffer
const POOL_WORDS: usize = 1024;

/// A JPEG photo, decoded when `imgcodec::encode` asks for its first plane.
pub struct Jpeg {
    data: Vec<u8>,
    /// Decoded at 1/2^scale size (TJpgDec scales while decoding, for free)
    scale: u8,
    width: usize,
    height: usize,
    /// Chroma, filled in with Y
    cb: Vec<u8>,
    cr: Vec<u8>,
    /// Called now and then while decoding, for the watchdog
    tick: fn(),
}

impl Jpeg {
    /// The photo at 1/2^`scale` (0-3) of the JPEG's size, cut down to multiples of 8 (what
    /// `imgcodec` takes). None if TJpgDec can't read it.
    pub fn new(data: Vec<u8>, scale: u8, tick: fn()) -> Option<Self> {
        let mut session = Session { data: &data, pos: 0, out: None };
        let (ok, width, height) = session.run(None);
        let (width, height) = ((width >> scale) / 8 * 8, (height >> scale) / 8 * 8);
        (ok && width > 0 && height > 0).then_some(Self { data, scale, width, height, cb: Vec::new(), cr: Vec::new(), tick })
    }

    /// Decodes into Y (`value - 128`, `w` x `h` with the padding filled in) and the chroma planes;
    /// false if the JPEG turns out damaged.
    fn decode(&mut self, y: &mut [i16], w: usize, h: usize) -> bool {
        let Self { data, scale, width, height, cb, cr, tick } = self;
        let (width, height) = (*width, *height);
        let (cw, ch) = (width / 2, height / 2);
        *cb = vec![128; cw * ch];
        *cr = vec![128; cw * ch];
        let out = Output { y: &mut *y, w, cb, cr, cw, ch, width, height, blocks: 0, tick: *tick };
        let (ok, ..) = Session { data, pos: 0, out: Some(out) }.run(Some(*scale));
        // Repeats the last column and row into the padding
        for row in y.chunks_exact_mut(w).take(height) {
            let last = row[width - 1];
            row[width..].fill(last);
        }
        let (top, bottom) = y.split_at_mut(height * w);
        let last = &top[(height - 1) * w..];
        bottom.chunks_exact_mut(w).take(h - height).for_each(|row| row.copy_from_slice(last));
        ok
    }
}

impl Source for Jpeg {
    fn width(&self) -> usize {
        self.width
    }

    fn height(&self) -> usize {
        self.height
    }

    fn plane(&mut self, comp: usize, w: usize, h: usize) -> Vec<i16> {
        (self.tick)();
        if comp == 0 {
            let mut y = vec![0i16; w * h];
            if !self.decode(&mut y, w, h) {
                log::warn!("JPEG damaged, its photo has a grey patch");
            }
            // Only the decoded planes are needed from here on
            self.data = Vec::new();
            return y;
        }
        let plane = if comp == 1 { std::mem::take(&mut self.cb) } else { std::mem::take(&mut self.cr) };
        imgcodec::pad(&plane, self.width / 2, self.height / 2, w, h)
    }
}

/// One TJpgDec run; the callbacks reach it through `JDEC::device`.
struct Session<'a> {
    data: &'a [u8],
    pos: usize,
    /// Where decoded blocks go; None to only read the header
    out: Option<Output<'a>>,
}

impl Session<'_> {
    /// Reads the header, and decodes at 1/2^scale if given one; returns whether that worked and
    /// the JPEG's full size.
    fn run(&mut self, decode_at: Option<u8>) -> (bool, usize, usize) {
        let mut pool = vec![0u32; POOL_WORDS];
        let mut jd: JDEC = unsafe { std::mem::zeroed() };
        let me = self as *mut Self as *mut c_void;
        let mut ok = unsafe { jd_prepare(&mut jd, Some(read), pool.as_mut_ptr() as *mut c_void, (POOL_WORDS * 4) as u32, me) } == JRESULT_JDR_OK;
        if let (true, Some(scale)) = (ok, decode_at) {
            ok = unsafe { jd_decomp(&mut jd, Some(write), scale) } == JRESULT_JDR_OK;
        }
        (ok, jd.width as usize, jd.height as usize)
    }
}

/// Where decoded blocks go.
struct Output<'a> {
    y: &'a mut [i16],
    /// Y row length (padded)
    w: usize,
    cb: &'a mut [u8],
    cr: &'a mut [u8],
    cw: usize,
    ch: usize,
    width: usize,
    height: usize,
    blocks: u32,
    tick: fn(),
}

/// TJpgDec's input: copies (or with no buffer, skips) the next `n` bytes; returns how many.
unsafe extern "C" fn read(jd: *mut JDEC, buf: *mut u8, n: u32) -> u32 {
    let s = unsafe { &mut *((*jd).device as *mut Session) };
    let n = (n as usize).min(s.data.len() - s.pos);
    if !buf.is_null() {
        unsafe { std::ptr::copy_nonoverlapping(s.data[s.pos..].as_ptr(), buf, n) };
    }
    s.pos += n;
    n as u32
}

/// TJpgDec's output: one decoded block of RGB888. Converts it to YCbCr (JFIF): Y per pixel,
/// chroma averaged over 2x2 pixels (blocks start on even pixels). Parts beyond the size cut to
/// multiples of 8 are dropped. Returns 1 to go on.
unsafe extern "C" fn write(jd: *mut JDEC, bitmap: *mut c_void, rect: *mut JRECT) -> u32 {
    let s = unsafe { &mut *((*jd).device as *mut Session) };
    let Some(out) = s.out.as_mut() else { return 0 };
    let r = unsafe { &*rect };
    let (left, top) = (r.left as usize, r.top as usize);
    let (bw, bh) = ((r.right as usize + 1).saturating_sub(left), (r.bottom as usize + 1).saturating_sub(top));
    let rgb = unsafe { std::slice::from_raw_parts(bitmap as *const u8, bw * bh * 3) };
    // The part of the block inside the picture
    let (vw, vh) = (bw.min(out.width.saturating_sub(left)), bh.min(out.height.saturating_sub(top)));
    let px = |x: usize, y: usize| {
        let i = (y * bw + x) * 3;
        (rgb[i] as i32, rgb[i + 1] as i32, rgb[i + 2] as i32)
    };
    for y in 0..vh {
        for x in 0..vw {
            let (r, g, b) = px(x, y);
            out.y[(top + y) * out.w + left + x] = (((77 * r + 150 * g + 29 * b + 128) >> 8) - 128) as i16;
        }
    }
    for y in 0..vh / 2 {
        for x in 0..vw / 2 {
            let (mut r, mut g, mut b) = (0, 0, 0);
            for (dx, dy) in [(0, 0), (1, 0), (0, 1), (1, 1)] {
                let p = px(2 * x + dx, 2 * y + dy);
                (r, g, b) = (r + p.0, g + p.1, b + p.2);
            }
            let (cx, cy) = (left / 2 + x, top / 2 + y);
            if cx < out.cw && cy < out.ch {
                // Sums of 4 pixels, so 4 x 256 = 1024 in the fixed point
                out.cb[cy * out.cw + cx] = (128 + ((-43 * r - 85 * g + 128 * b + 512) >> 10)).clamp(0, 255) as u8;
                out.cr[cy * out.cw + cx] = (128 + ((128 * r - 107 * g - 21 * b + 512) >> 10)).clamp(0, 255) as u8;
            }
        }
    }
    out.blocks += 1;
    if out.blocks.is_multiple_of(256) {
        (out.tick)();
    }
    1
}
