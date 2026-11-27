//! Packet-loss simulator for the wavelet codec: sends real photos through it, drops packets like a
//! fading radio link, and prints PSNR; the decoded pictures go to `target/image_sim/`.
//! Run: `cargo test --release image_sim -- --ignored --nocapture`
use image::{RgbImage, imageops};
use imgcodec::Planes;

const PHOTOS: [&str; 3] = ["images/1794533385.jpg", "images/1794533364.jpg", "../assets/photo1.jpg"];
/// Average loss and mean burst length in packets (1 = independent losses)
const SCENARIOS: [(f64, f64); 9] = [(0.0, 1.0), (0.1, 1.0), (0.3, 1.0), (0.3, 8.0), (0.5, 1.0), (0.5, 8.0), (0.7, 1.0), (0.7, 8.0), (0.9, 12.0)];
const SEEDS: u32 = 4;
/// The camera's quality
const QUALITY: u8 = 62;
const A: u32 = 8;

#[test]
#[ignore]
fn image_sim() {
    let out = std::path::Path::new(env!("CARGO_MANIFEST_DIR")).join("target/image_sim");
    std::fs::create_dir_all(&out).unwrap();
    let photos: Vec<RgbImage> = PHOTOS
        .iter()
        .filter_map(|p| image::open(std::path::Path::new(env!("CARGO_MANIFEST_DIR")).join(p)).ok())
        .map(|img| {
            let img = img.to_rgb8();
            let (w, h) = ((img.width() / A * A).min(1024), (img.height() / A * A).min(768));
            imageops::crop_imm(&img, 0, 0, w, h).to_image()
        })
        .collect();

    for (n, photo) in photos.iter().enumerate() {
        let (w, h) = photo.dimensions();
        let planes = Planes::from_rgb(photo.as_raw(), w as usize, h as usize);
        let t = std::time::Instant::now();
        let packets = imgcodec::encode(&planes, QUALITY, 1, 0);
        let encode_ms = t.elapsed().as_secs_f64() * 1000.0;
        let bytes: usize = packets.iter().map(Vec::len).sum();
        let t = std::time::Instant::now();
        new_scheme(&packets, &vec![false; packets.len()]);
        let decode_ms = t.elapsed().as_secs_f64() * 1000.0;
        println!(
            "\nPhoto {n} ({w}x{h}): q{QUALITY} {} packets {bytes} B, encode {encode_ms:.0} ms, decode {decode_ms:.0} ms",
            packets.len()
        );
        println!("  bytes by tier (thumbnail, then detail from coarsest), repeats included: {:?}", tier_bytes(&packets));
        println!("  loss  burst |  PSNR       worst-10%");
        for (rate, burst) in SCENARIOS {
            let mut sum = [0.0; 2];
            for seed in 0..SEEDS {
                let img = new_scheme(&packets, &lost(packets.len(), rate, burst, seed));
                let s = score(photo, &img);
                (0..2).for_each(|i| sum[i] += s[i] / SEEDS as f64);
                if seed == 0 && n == 0 {
                    img.save(out.join(format!("loss{:02}_burst{}.png", (rate * 100.0) as u32, burst as u32))).unwrap();
                }
            }
            println!("  {:>3.0}%  {burst:>5} |  {:>6.2} dB  {:>6.2} dB", rate * 100.0, sum[0], sum[1]);
        }
    }
}

/// How the live picture builds up: decodes the first part of a photo's packets and writes the
/// frames side by side to `target/image_sim/progression.png`.
/// Run: `cargo test --release image_progression -- --ignored --nocapture`
#[test]
#[ignore]
fn image_progression() {
    let out = std::path::Path::new(env!("CARGO_MANIFEST_DIR")).join("target/image_sim");
    std::fs::create_dir_all(&out).unwrap();
    let photo = image::open(std::path::Path::new(env!("CARGO_MANIFEST_DIR")).join(PHOTOS[0])).unwrap().to_rgb8();
    let (w, h) = (photo.width() / A * A, photo.height() / A * A);
    let photo = imageops::crop_imm(&photo, 0, 0, w, h).to_image();
    let packets = imgcodec::encode(&Planes::from_rgb(photo.as_raw(), w as usize, h as usize), 62, 1, 0);
    let steps = [5, 10, 20, 35, 50, 65, 80, 100];
    let (tw, th) = (w / 2, h / 2);
    let mut strip = RgbImage::new(tw * 4, th * 2);
    for (i, percent) in steps.iter().enumerate() {
        let n = packets.len() * percent / 100;
        let lost: Vec<bool> = (0..packets.len()).map(|p| p >= n).collect();
        let img = new_scheme(&packets, &lost);
        println!("first {percent:>3}% of packets ({n:>3}): {:.2} dB", score(&photo, &img)[0]);
        let small = imageops::resize(&img, tw, th, imageops::FilterType::Triangle);
        imageops::replace(&mut strip, &small, (i as u32 % 4 * tw) as i64, (i as u32 / 4 * th) as i64);
    }
    strip.save(out.join("progression.png")).unwrap();
}

fn new_scheme(packets: &[Vec<u8>], lost: &[bool]) -> RgbImage {
    let info = imgcodec::info(&packets[0]).unwrap();
    let mut d = imgcodec::Decoder::new(info);
    for (p, &lost) in packets.iter().zip(lost) {
        if !lost {
            d.add(p);
        }
    }
    RgbImage::from_raw(info.width as u32, info.height as u32, d.render().to_rgb()).unwrap()
}

/// Bytes of units per tier, read from the unit headers.
fn tier_bytes(packets: &[Vec<u8>]) -> [usize; imgcodec::TIERS] {
    let mut tiers = [0; imgcodec::TIERS];
    for p in packets {
        let mut rest = &p[imgcodec::HEADER..];
        while let [len, tail @ ..] = rest {
            tiers[imgcodec::unit_tier(tail[0])] += *len as usize + 1;
            rest = &tail[*len as usize..];
        }
    }
    tiers
}

/// Gilbert-Elliott channel: every packet is lost in the bad state, none in the good one; bad spells
/// last `burst` packets on average (which must be at least rate / (1 - rate)). A burst of 1 means
/// independent losses.
fn lost(n: usize, rate: f64, burst: f64, seed: u32) -> Vec<bool> {
    let mut x = 0x2545_F491u32 ^ seed.wrapping_mul(0x9E37_79B9) ^ (rate * 1000.0) as u32;
    let mut random = move || {
        x ^= x << 13;
        x ^= x >> 17;
        x ^= x << 5;
        x as f64 / u32::MAX as f64
    };
    if burst <= 1.0 {
        return (0..n).map(|_| random() < rate).collect();
    }
    let to_good = 1.0 / burst;
    let to_bad = (rate * to_good / (1.0 - rate)).min(1.0);
    let mut bad = random() < rate;
    (0..n)
        .map(|_| {
            let was = bad;
            bad = if bad { random() >= to_good } else { random() < to_bad };
            was
        })
        .collect()
}

/// Luma PSNR of the whole picture and the mean of its worst 10% of 64x64 tiles.
fn score(a: &RgbImage, b: &RgbImage) -> [f64; 2] {
    let luma = |p: &image::Rgb<u8>| 0.299 * p[0] as f64 + 0.587 * p[1] as f64 + 0.114 * p[2] as f64;
    let psnr = |mse: f64| 10.0 * (255.0 * 255.0 / mse.max(1e-6)).log10();
    let (w, h) = a.dimensions();
    let mut tiles = Vec::new();
    let mut total = 0.0;
    for ty in 0..h / 64 {
        for tx in 0..w / 64 {
            let mut se = 0.0;
            for y in ty * 64..ty * 64 + 64 {
                for x in tx * 64..tx * 64 + 64 {
                    se += (luma(a.get_pixel(x, y)) - luma(b.get_pixel(x, y))).powi(2);
                }
            }
            total += se;
            tiles.push(psnr(se / 4096.0));
        }
    }
    tiles.sort_by(f64::total_cmp);
    let worst = &tiles[..tiles.len().div_ceil(10)];
    [psnr(total / (tiles.len() * 4096) as f64), worst.iter().sum::<f64>() / worst.len() as f64]
}

/// Cost of one live-view frame: decode and render, then JPEG for the page.
/// Run: `cargo test [--release] live_frame_cost -- --ignored --nocapture`
#[test]
#[ignore]
fn live_frame_cost() {
    let photo = image::open(std::path::Path::new(env!("CARGO_MANIFEST_DIR")).join(PHOTOS[0])).unwrap().to_rgb8();
    let photo = imageops::crop_imm(&photo, 0, 0, 1024, 768).to_image();
    let packets = imgcodec::encode(&Planes::from_rgb(photo.as_raw(), 1024, 768), 62, 1, 0);
    let mut d = imgcodec::Decoder::new(imgcodec::info(&packets[0]).unwrap());
    packets.iter().for_each(|p| assert!(d.add(p)));
    let t = std::time::Instant::now();
    let rgb = d.render().to_rgb();
    let render = t.elapsed();
    let img = image::DynamicImage::ImageRgb8(RgbImage::from_raw(1024, 768, rgb).unwrap()).to_rgba8();
    let t = std::time::Instant::now();
    let jpeg = crate::image_rx::to_jpeg(&img, 70);
    println!("render {render:?}, jpeg {:?} ({} bytes)", t.elapsed(), jpeg.len());
}

/// Cost of the live picture's JPEG for a Full HD frame: the old `image` encoder (with its RGBA to
/// RGB copy), `jpeg-encoder` straight from RGBA, and halved for the live view first.
/// Run: `cargo test live_jpeg_cost -- --ignored --nocapture`
#[test]
#[ignore]
fn live_jpeg_cost() {
    let photo = image::open(std::path::Path::new(env!("CARGO_MANIFEST_DIR")).join(PHOTOS[2])).unwrap();
    let img = photo.resize_exact(1920, 1080, imageops::FilterType::Triangle).to_rgba8();
    let time = |name: &str, f: &dyn Fn() -> Vec<u8>| {
        let t = std::time::Instant::now();
        let n = (0..5).map(|_| f().len()).last().unwrap();
        println!("{name}: {:?} per frame, {n} bytes", t.elapsed() / 5);
    };
    time("image crate, full size", &|| {
        let mut out = Vec::new();
        let rgb = image::DynamicImage::ImageRgba8(img.clone()).to_rgb8();
        image::codecs::jpeg::JpegEncoder::new_with_quality(&mut out, 70).encode_image(&rgb).unwrap();
        out
    });
    time("to_jpeg, full size", &|| crate::image_rx::to_jpeg(&img, 70));
    time("live_jpeg (scaled)", &|| crate::image_rx::live_jpeg(&img));
}

/// Packets per photo at the camera's sizes (a real photo scaled to each).
/// Run: `cargo test --release photo_sizes -- --ignored --nocapture`
#[test]
#[ignore]
fn photo_sizes() {
    let photo = image::open(std::path::Path::new(env!("CARGO_MANIFEST_DIR")).join(PHOTOS[0])).unwrap();
    for (w, h, q) in [(512, 384, 62), (1024, 768, 62), (1920, 1080, 62)] {
        let img = photo.resize_exact(w, h, imageops::FilterType::Lanczos3).to_rgb8();
        let packets = imgcodec::encode(&Planes::from_rgb(img.as_raw(), w as usize, h as usize), q, 1, 0);
        let bytes: usize = packets.iter().map(Vec::len).sum();
        println!("{w}x{h} q{q}: {} packets, {bytes} bytes", packets.len());
    }
}

/// What the sensor's JPEG step costs: the wavelet straight from pixels vs from a JPEG of them,
/// at several JPEG qualities (the sensor's 0-63 scale is roughly libjpeg's 100 down to ~10).
/// Run: `cargo test --release jpeg_first_cost -- --ignored --nocapture`
#[test]
#[ignore]
fn jpeg_first_cost() {
    for path in PHOTOS {
        let Ok(photo) = image::open(std::path::Path::new(env!("CARGO_MANIFEST_DIR")).join(path)) else { continue };
        // Half size first, so the photos' own JPEG artifacts are averaged away
        let photo = photo.resize_exact(512, 384, imageops::FilterType::Lanczos3).to_rgb8();
        let (w, h) = (photo.width() as usize, photo.height() as usize);
        let wavelet = |rgb: &[u8]| {
            let packets = imgcodec::encode(&Planes::from_rgb(rgb, w, h), 62, 1, 0);
            let out = new_scheme(&packets, &vec![false; packets.len()]);
            (packets.len(), score(&photo, &out)[0])
        };
        let (n, direct) = wavelet(photo.as_raw());
        println!("{path}: raw pixels -> wavelet: {n} packets, {direct:.2} dB");
        for q in [95u8, 90, 85, 80] {
            let mut jpeg = Vec::new();
            jpeg_encoder::Encoder::new(&mut jpeg, q).encode(photo.as_raw(), w as u16, h as u16, jpeg_encoder::ColorType::Rgb).unwrap();
            let via = image::load_from_memory(&jpeg).unwrap().to_rgb8();
            let jpeg_only = score(&photo, &via)[0];
            let (n, db) = wavelet(via.as_raw());
            println!("  JPEG q{q} ({:>6} B, {jpeg_only:.2} dB alone) -> wavelet: {n} packets, {db:.2} dB ({:+.2} dB)", jpeg.len(), db - direct);
        }
    }
}
