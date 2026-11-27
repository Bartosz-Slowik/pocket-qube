//! Rebuilds images from image packets and saves each photo to `images/`: the satellite's stored
//! restart-marker JPEGs (types 0 and 1, layout in the satellite's `src/image.rs`; lost blocks are
//! filled in) and the camera's wavelet photos (type 3, decoded by `imgcodec`).
use image::ImageFormat;

use crate::web::unix_secs;

/// One all-grey 16x16 block (4:2:0, standard Huffman tables); keeps the JPEG decodable until
/// `conceal` paints over it.
const GREY_BLOCK: [u8; 4] = [0x28, 0xA2, 0x8A, 0x00];
/// Camera photos of at most this many pixels (the 512x384 bursts) aren't decoded while they
/// arrive: they take only a few seconds, so the page just moves its progress bar and shows the
/// photo once it's complete
const NO_PREVIEW_MAX_PIXELS: usize = 512 * 384;

/// A photo just saved to `images/`.
pub struct Saved {
    pub name: String,
    /// Share of its packets (or blocks) that arrived
    pub percent: u8,
    /// What kind of camera photo it is (see `PhotoLabel`); None for the satellite's stored ones
    pub label: Option<String>,
}

/// What kind of camera photo an image is: the camera takes bursts of small ones, normal ones and
/// Full HD ones.
pub struct PhotoLabel {
    /// For people, e.g. "burst 3/5 · 512×384" or "Full HD 1920×1080"
    pub text: String,
    /// For file names, e.g. "burst3of5" or "fullhd"
    pub slug: String,
}

impl PhotoLabel {
    pub fn of(info: &imgcodec::Info) -> Self {
        let (w, h) = (info.width, info.height);
        let (size, size_slug) = match (w, h) {
            (1024, 768) => (format!("XGA {w}×{h}"), "xga".to_string()),
            (1920, 1080) => (format!("Full HD {w}×{h}"), "fullhd".to_string()),
            _ => (format!("{w}×{h}"), format!("{w}x{h}")),
        };
        match info.burst() {
            Some((i, n)) => Self { text: format!("burst {}/{n} · {size}", i + 1), slug: format!("burst{}of{n}", i + 1) },
            None => Self { text: size, slug: size_slug },
        }
    }
}

#[derive(Default)]
pub struct ImageRx {
    id: Option<u8>,
    header: Vec<Option<Vec<u8>>>,
    blocks: Vec<Option<Vec<u8>>>,
    /// The camera's wavelet photo being received, instead of `header` and `blocks`
    wavelet: Option<imgcodec::Decoder>,
    last_saved: Vec<u8>,
    pub status: String,
    /// Latest picture with lost blocks filled in
    pub rgba: Option<image::RgbaImage>,
    /// `rgba` changed since the web page last got it
    pub dirty: bool,
    /// Whether this image was saved complete
    complete: bool,
    /// File name in `images/` of a just-saved photo, and the % of its blocks that arrived
    pub saved: Option<Saved>,
    /// Blocks (packets, for wavelet photos) received and lost since the counters were last reset
    pub blocks_got: u32,
    pub blocks_lost: u32,
    /// Block the next image packet should start with; None after joining mid-image
    next_block: Option<usize>,
    /// Last complete header and its image's block count, used when a header is lost
    fallback_header: Option<(usize, Vec<u8>)>,
    /// Packets arrived since the last redraw
    changed: bool,
}

impl ImageRx {
    pub fn add(&mut self, packet: &[u8], crc_ok: bool) {
        let [_magic, id, kind, rest @ ..] = packet else { return };
        if *kind == imgcodec::KIND {
            // A damaged unit would decode as garbage; a lost one only lowers the resolution there
            if crc_ok {
                self.add_wavelet(packet);
            }
            return;
        }
        // A corrupted header or image id would break the whole image, so only blocks may be corrupted
        if !crc_ok && (*kind == 0 || self.id != Some(*id)) {
            return;
        }
        if self.id != Some(*id) {
            self.start(*id, *kind == 0);
        }
        match kind {
            0 => {
                let [index, count, data @ ..] = rest else { return };
                self.header.resize(*count as usize, None);
                if let Some(slot) = self.header.get_mut(*index as usize) {
                    *slot = Some(data.to_vec());
                }
            }
            1 => {
                let [f0, f1, t0, t1, data @ ..] = rest else { return };
                let first = u16::from_le_bytes([*f0, *f1]) as usize;
                let total = u16::from_le_bytes([*t0, *t1]) as usize;
                let mut parsed = Vec::new();
                let mut data = data;
                while let [len, tail @ ..] = data {
                    let Some(block) = tail.get(..*len as usize) else { return };
                    parsed.push(block);
                    data = &tail[block.len()..];
                }
                if total > 4096 || first + parsed.len() > total {
                    return;
                }
                // Packets carry consecutive blocks, so a jump means packets were lost
                if crc_ok {
                    if let Some(expected) = self.next_block {
                        self.blocks_lost += first.saturating_sub(expected) as u32;
                    }
                    self.blocks_got += parsed.len() as u32;
                    self.next_block = Some(first + parsed.len());
                }
                self.blocks.resize(total, None);
                for (j, block) in parsed.into_iter().enumerate() {
                    let slot = &mut self.blocks[first + j];
                    // A corrupted block only fills a gap, never replaces a good one
                    if !block.is_empty() && (crc_ok || slot.is_none()) {
                        *slot = Some(block.to_vec());
                    }
                }
            }
            _ => return,
        }
        // Decoding takes longer than the gap between packets, so it's done only when needed
        self.changed = true;
        if !self.blocks.is_empty() && self.blocks.iter().all(Option::is_some) {
            self.redraw();
        }
    }

    pub fn redraw_if_changed(&mut self) {
        if self.changed {
            self.redraw();
        }
    }

    /// Packets arrived since the picture was last drawn.
    pub fn changed(&self) -> bool {
        self.changed
    }

    fn add_wavelet(&mut self, packet: &[u8]) {
        let (Some(info), Some(index)) = (imgcodec::info(packet), imgcodec::index(packet)) else { return };
        if self.id != Some(info.id) || self.wavelet.as_ref().is_none_or(|d| d.info != info) {
            // Packets before the first one heard count as lost, unless the monitor just started
            let joined = self.id.is_none();
            self.start(info.id, !joined);
            self.wavelet = Some(imgcodec::Decoder::new(info));
        }
        let Some(d) = &mut self.wavelet else { return };
        if d.add(packet) {
            let index = index as usize;
            // Packets go out in index order, so a jump means packets were lost
            if let Some(expected) = self.next_block {
                self.blocks_lost += index.saturating_sub(expected) as u32;
            }
            self.next_block = Some(self.next_block.unwrap_or(0).max(index + 1));
            self.blocks_got += 1;
            self.changed = true;
            if d.packets >= info.packets as u32 {
                self.redraw();
            }
        }
    }

    /// Starts image `id`, saving the previous one if it never completed.
    fn start(&mut self, id: u8, from_header: bool) {
        self.redraw_if_changed();
        if let Some(expected) = self.next_block {
            let total = self.wavelet.as_ref().map_or(self.blocks.len(), |d| d.info.packets as usize);
            self.blocks_lost += total.saturating_sub(expected) as u32;
        }
        self.next_block = from_header.then_some(0);
        // Small photos have no preview to save, so what arrived of them is decoded now
        let unpreviewed = || self.wavelet.as_ref().filter(|d| d.packets > 0).and_then(render_wavelet);
        if !self.complete
            && let Some(img) = self.rgba.take().or_else(unpreviewed)
        {
            let label = self.wavelet.as_ref().map(|d| PhotoLabel::of(&d.info));
            let name = match &label {
                Some(l) => format!("{}-{}-partial.jpg", unix_secs(), l.slug),
                None => format!("{}-partial.jpg", unix_secs()),
            };
            let percent = match &self.wavelet {
                Some(d) => 100 * d.packets as usize / (d.info.packets as usize).max(1),
                None => 100 * self.blocks.iter().filter(|b| b.is_some()).count() / self.blocks.len().max(1),
            };
            if std::fs::create_dir_all("images").and_then(|()| std::fs::write(format!("images/{name}"), to_jpeg(&img, 85))).is_ok() {
                self.saved = Some(Saved { name, percent: percent.min(100) as u8, label: label.map(|l| l.text) });
            }
        }
        self.id = Some(id);
        self.header.clear();
        self.blocks.clear();
        self.wavelet = None;
        self.complete = false;
        self.rgba = None;
    }

    /// Shows the wavelet photo so far, saving it once all its packets arrived. Small photos only
    /// update `status` (the page's progress bar) until they're complete.
    fn redraw_wavelet(&mut self) {
        let Some(d) = &self.wavelet else { return };
        let info = d.info;
        let label = PhotoLabel::of(&info);
        let complete = d.packets >= info.packets as u32;
        self.status = format!(
            "Image {}: {}, packet {}/{}, {} arrived ({} units)",
            info.id, label.text, d.sent, info.packets, d.packets, d.units
        );
        if !complete && info.width * info.height <= NO_PREVIEW_MAX_PIXELS {
            return;
        }
        let Some(img) = render_wavelet(d) else { return };
        if complete && !self.complete {
            let name = format!("{}-{}.jpg", unix_secs(), label.slug);
            let path = format!("images/{name}");
            match std::fs::create_dir_all("images").and_then(|()| std::fs::write(&path, to_jpeg(&img, 95))) {
                Ok(()) => {
                    self.status += &format!(" (saved {path})");
                    self.saved = Some(Saved { name, percent: 100, label: Some(label.text) });
                    self.complete = true;
                }
                Err(e) => self.status += &format!(" (save failed: {e})"),
            }
        }
        self.rgba = Some(img);
        self.dirty = true;
    }

    fn redraw(&mut self) {
        self.changed = false;
        if self.wavelet.is_some() {
            return self.redraw_wavelet();
        }
        let have = |v: &[Option<Vec<u8>>]| v.iter().filter(|s| s.is_some()).count();
        self.status = format!(
            "Image {}: header {}/{}, blocks {}/{}",
            self.id.unwrap_or(0),
            have(&self.header),
            self.header.len(),
            have(&self.blocks),
            self.blocks.len()
        );
        if have(&self.blocks) == 0 {
            return;
        }
        let mut jpeg = match self.header.iter().cloned().collect::<Option<Vec<_>>>().filter(|h| !h.is_empty()) {
            Some(header) => {
                let header = header.concat();
                self.fallback_header = Some((self.blocks.len(), header.clone()));
                header
            }
            // Photos of the same size and quality have identical headers
            None => match &self.fallback_header {
                Some((total, header)) if *total == self.blocks.len() => {
                    self.status += " (previous header)";
                    header.clone()
                }
                _ => return,
            },
        };
        for (i, block) in self.blocks.iter().enumerate() {
            if i > 0 {
                jpeg.extend([0xFF, 0xD0 + (i - 1) as u8 % 8]);
            }
            jpeg.extend_from_slice(block.as_deref().unwrap_or(&GREY_BLOCK));
        }
        jpeg.extend([0xFF, 0xD9]);

        let mut img = match image::load_from_memory_with_format(&jpeg, ImageFormat::Jpeg) {
            Ok(img) => img.to_rgba8(),
            Err(e) => {
                self.status += &format!(" (decode failed: {e})");
                return;
            }
        };
        let missing: Vec<bool> = self.blocks.iter().map(Option::is_none).collect();
        conceal(&mut img, &missing);
        self.rgba = Some(img);
        self.dirty = true;

        if have(&self.blocks) == self.blocks.len() && jpeg != self.last_saved {
            let secs = unix_secs();
            let path = format!("images/{secs}.jpg");
            match std::fs::create_dir_all("images").and_then(|()| std::fs::write(&path, &jpeg)) {
                Ok(()) => {
                    self.status += &format!(" (saved {path})");
                    self.saved = Some(Saved { name: format!("{secs}.jpg"), percent: 100, label: None });
                    self.complete = true;
                }
                Err(e) => self.status += &format!(" (save failed: {e})"),
            }
            self.last_saved = jpeg;
        }
    }
}

fn render_wavelet(d: &imgcodec::Decoder) -> Option<image::RgbaImage> {
    let rgb = image::RgbImage::from_raw(d.info.width as u32, d.info.height as u32, d.render().to_rgb())?;
    Some(image::DynamicImage::ImageRgb8(rgb).to_rgba8())
}

/// Straight from RGBA with `jpeg-encoder`: no copy to RGB first, and faster than `image`'s encoder.
pub fn to_jpeg(img: &image::RgbaImage, quality: u8) -> Vec<u8> {
    let mut out = Vec::new();
    let (w, h) = (img.width() as u16, img.height() as u16);
    let _ = jpeg_encoder::Encoder::new(&mut out, quality).encode(img.as_raw(), w, h, jpeg_encoder::ColorType::Rgba);
    out
}

/// The live picture for the web page: wider photos are scaled down to this, as the page shows
/// them at most this wide and full size would be several times the bytes to every phone
const LIVE_MAX_WIDTH: u32 = 1024;

/// JPEG of `img` for the live view, halved until it's at most `LIVE_MAX_WIDTH` wide (Full HD:
/// 960 x 540).
pub fn live_jpeg(img: &image::RgbaImage) -> Vec<u8> {
    let mut small;
    let mut img = img;
    while img.width() > LIVE_MAX_WIDTH {
        small = halve(img);
        img = &small;
    }
    to_jpeg(img, 70)
}

/// Half the size, each pixel the average of 2 x 2: much faster than a general resize.
fn halve(img: &image::RgbaImage) -> image::RgbaImage {
    let (w, h) = (img.width() / 2, (img.height() / 2).max(1));
    let (src, stride) = (img.as_raw(), img.width() as usize * 4);
    let mut out = Vec::with_capacity(w as usize * h as usize * 4);
    for y in 0..h as usize {
        let (top, bottom) = (2 * y * stride, ((2 * y + 1).min(img.height() as usize - 1)) * stride);
        for x in 0..w as usize {
            let (a, b) = (top + 8 * x, bottom + 8 * x);
            for c in 0..4 {
                let sum = src[a + c] as u16 + src[a + 4 + c] as u16 + src[b + c] as u16 + src[b + 4 + c] as u16;
                out.push(((sum + 2) / 4) as u8);
            }
        }
    }
    image::RgbaImage::from_raw(w, h, out).expect("w x h x 4 bytes")
}

/// Paints each missing 16x16 block as a smooth blend of block colours: received blocks' average
/// colours are spread into the gaps, then blended between block centres. A half-arrived image
/// looks like a blurred preview instead of streaks.
fn conceal(img: &mut image::RgbaImage, missing: &[bool]) {
    let (w, h) = (img.width(), img.height());
    let (cols, rows) = (w.div_ceil(16), h.div_ceil(16));
    let at = |bx: u32, by: u32| (by * cols + bx) as usize;
    let lost = |i: usize| missing.get(i).copied().unwrap_or(true);

    let mut avg: Vec<Option<[f32; 3]>> = vec![None; (cols * rows) as usize];
    for by in 0..rows {
        for bx in 0..cols {
            if lost(at(bx, by)) {
                continue;
            }
            let (mut sum, mut n) = ([0f32; 3], 0f32);
            for y in by * 16..(by * 16 + 16).min(h) {
                for x in bx * 16..(bx * 16 + 16).min(w) {
                    let p = img.get_pixel(x, y);
                    (0..3).for_each(|c| sum[c] += p[c] as f32);
                    n += 1.0;
                }
            }
            avg[at(bx, by)] = Some(sum.map(|s| s / n));
        }
    }
    if avg.iter().all(Option::is_none) {
        return;
    }
    // One ring of neighbours per pass
    while avg.iter().any(Option::is_none) {
        let prev = avg.clone();
        for by in 0..rows {
            for bx in 0..cols {
                if prev[at(bx, by)].is_some() {
                    continue;
                }
                let (mut sum, mut n) = ([0f32; 3], 0f32);
                for (nx, ny) in [(bx.wrapping_sub(1), by), (bx + 1, by), (bx, by.wrapping_sub(1)), (bx, by + 1)] {
                    if nx < cols && ny < rows
                        && let Some(c) = prev[at(nx, ny)]
                    {
                        (0..3).for_each(|i| sum[i] += c[i]);
                        n += 1.0;
                    }
                }
                if n > 0.0 {
                    avg[at(bx, by)] = Some(sum.map(|s| s / n));
                }
            }
        }
    }

    let colour = |bx: u32, by: u32| avg[at(bx, by)].unwrap_or_default();
    for by in 0..rows {
        for bx in 0..cols {
            if !lost(at(bx, by)) {
                continue;
            }
            for y in by * 16..(by * 16 + 16).min(h) {
                for x in bx * 16..(bx * 16 + 16).min(w) {
                    // Position in block-centre coordinates
                    let fx = ((x as f32 - 7.5) / 16.0).clamp(0.0, (cols - 1) as f32);
                    let fy = ((y as f32 - 7.5) / 16.0).clamp(0.0, (rows - 1) as f32);
                    let (x0, y0) = (fx as u32, fy as u32);
                    let (x1, y1) = ((x0 + 1).min(cols - 1), (y0 + 1).min(rows - 1));
                    let (tx, ty) = (fx - x0 as f32, fy - y0 as f32);
                    let (a, b, c, d) = (colour(x0, y0), colour(x1, y0), colour(x0, y1), colour(x1, y1));
                    let rgb = [0, 1, 2].map(|i| {
                        let top = a[i] + (b[i] - a[i]) * tx;
                        let bottom = c[i] + (d[i] - c[i]) * tx;
                        (top + (bottom - top) * ty).round() as u8
                    });
                    img.put_pixel(x, y, image::Rgba([rgb[0], rgb[1], rgb[2], 255]));
                }
            }
        }
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    /// Packs `assets/image1.jpg` like the satellite (one block per packet here) and checks that the
    /// monitor rebuilds a decodable image even with lost blocks.
    #[test]
    fn rebuilds_image_with_lost_blocks() {
        let jpeg = std::fs::read("../assets/image1.jpg").unwrap();
        let sos = jpeg.windows(2).position(|w| w == [0xFF, 0xDA]).unwrap();
        let header_end = sos + 2 + u16::from_be_bytes([jpeg[sos + 2], jpeg[sos + 3]]) as usize;
        let (header, scan) = (&jpeg[..header_end], &jpeg[header_end..jpeg.len() - 2]);

        let mut blocks = vec![Vec::new()];
        let mut i = 0;
        while i < scan.len() {
            if scan[i] == 0xFF && (0xD0..=0xD7).contains(scan.get(i + 1).unwrap_or(&0)) {
                blocks.push(Vec::new());
                i += 2;
            } else {
                blocks.last_mut().unwrap().push(scan[i]);
                i += 1;
            }
        }

        let mut rx = ImageRx::default();
        let chunks: Vec<_> = header.chunks(240).collect();
        for (n, chunk) in chunks.iter().enumerate() {
            rx.add(&[&[0xA5, 7, 0, n as u8, chunks.len() as u8][..], chunk].concat(), true);
        }
        // Image 7 with its header, then image 8 without one
        for id in [7, 8] {
            // Keeps image 7 from being saved to images/ as a partial photo
            rx.complete = true;
            rx.blocks_got = 0;
            rx.blocks_lost = 0;
            let total = (blocks.len() as u16).to_le_bytes();
            for (n, block) in blocks.iter().enumerate() {
                if n % 3 == 1 {
                    continue; // lost
                }
                let first = (n as u16).to_le_bytes();
                let packet = [&[0xA5, id, 1, first[0], first[1], total[0], total[1], block.len() as u8][..], block].concat();
                rx.add(&packet, true);
            }
            rx.redraw_if_changed();

            let img = rx.rgba.as_ref().unwrap_or_else(|| panic!("image did not decode: {}", rx.status));
            assert_eq!(img.dimensions(), (640, 480), "{}", rx.status);
            // Every third of the 1200 blocks was dropped
            assert_eq!((rx.blocks_got, rx.blocks_lost), (800, 400));
        }
        assert!(rx.status.contains("previous header"), "{}", rx.status);
    }

    #[test]
    fn rebuilds_wavelet_photo_with_lost_packets() {
        let (w, h) = (640, 480);
        let rgb: Vec<u8> = (0..w * h * 3).map(|i| (i % 251) as u8).collect();
        let packets = imgcodec::encode(&imgcodec::Planes::from_rgb(&rgb, w, h), 60, 0x85, imgcodec::burst(2, 5));
        let mut rx = ImageRx::default();
        for (n, p) in packets.iter().enumerate() {
            match n % 3 {
                0 => {} // lost
                1 => rx.add(p, false), // damaged: ignored
                _ => rx.add(p, true),
            }
        }
        rx.redraw_if_changed();
        let img = rx.rgba.as_ref().unwrap_or_else(|| panic!("no picture: {}", rx.status));
        assert_eq!(img.dimensions(), (w as u32, h as u32));
        assert_eq!(rx.blocks_got as usize, packets.len() / 3);
        assert!(rx.status.starts_with("Image 133: burst 3/5 · 640×480, packet "), "{}", rx.status);
        // Of every 3 packets one was lost and one damaged; those before the first one heard don't
        // count, as the monitor had only just started
        let got = (0..packets.len()).filter(|n| n % 3 == 2).count();
        assert_eq!(rx.blocks_lost as usize, 2 * (got - 1));
    }

    /// A burst-sized photo has no picture while it arrives, only a status for the progress bar;
    /// cut short by the next photo, what arrived of it is still saved.
    #[test]
    fn small_photo_has_no_preview_but_is_saved_partial() {
        let (w, h) = (512, 384);
        let rgb: Vec<u8> = (0..w * h * 3).map(|i| (i % 249) as u8).collect();
        let packets = imgcodec::encode(&imgcodec::Planes::from_rgb(&rgb, w, h), 60, 0x90, imgcodec::burst(0, 5));
        let mut rx = ImageRx::default();
        for p in &packets[..packets.len() / 2] {
            rx.add(p, true);
        }
        rx.redraw_if_changed();
        assert!(rx.rgba.is_none() && !rx.dirty, "{}", rx.status);
        assert!(rx.status.contains(&format!("packet {}/{}", packets.len() / 2, packets.len())), "{}", rx.status);

        // The next photo starts: the half-arrived one is decoded and saved as partial
        let next = imgcodec::encode(&imgcodec::Planes::from_rgb(&rgb, w, h), 60, 0x91, imgcodec::burst(1, 5));
        rx.add(&next[0], true);
        let saved = rx.saved.take().expect("partial photo saved");
        assert!(saved.name.ends_with("-burst1of5-partial.jpg") && saved.percent < 100, "{}", saved.name);
        let _ = std::fs::remove_file(format!("images/{}", saved.name));
    }

    /// Full HD live pictures go out at 960 x 540, each pixel the average of 2 x 2.
    #[test]
    fn live_picture_is_halved() {
        let img = image::RgbaImage::from_fn(1920, 1080, |x, y| image::Rgba([(x % 2 * 100) as u8, (y % 2 * 40) as u8, 7, 255]));
        let small = halve(&img);
        assert_eq!(small.dimensions(), (960, 540));
        assert_eq!(small.get_pixel(10, 10).0, [50, 20, 7, 255]);
        let live = image::load_from_memory(&live_jpeg(&img)).unwrap();
        assert_eq!((live.width(), live.height()), (960, 540));
        // Up to LIVE_MAX_WIDTH stays full size
        let xga = image::RgbaImage::new(1024, 768);
        assert_eq!(image::load_from_memory(&live_jpeg(&xga)).unwrap().width(), 1024);
    }

    #[test]
    fn conceal_blends_neighbours() {
        // Left half black, right half white, 32x16 = two blocks; block 1 (right) is lost
        let mut img = image::RgbaImage::from_fn(32, 16, |x, _| {
            image::Rgba(if x < 16 { [0, 0, 0, 255] } else { [128, 128, 128, 255] })
        });
        conceal(&mut img, &[false, true]);
        // Only the left neighbour is usable, so the lost block continues it
        assert_eq!(img.get_pixel(20, 8).0, [0, 0, 0, 255]);
    }
}
