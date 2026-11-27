//! Ground station: reads the receiver's USB-UART, rebuilds the images, logs everything and serves
//! it as a web page for phones and laptops (see `web.rs`), and uploads positions to SondeHub
//! (see `sondehub.rs`). Stop it with Ctrl+C.
//! Usage: `cargo run --release` (auto-detects the port) or `cargo run --release -- COM5`.
//! After a restart it continues the last flight's logs; add `--new` to start a new flight.
use std::sync::mpsc::{RecvTimeoutError, Sender, channel};
use std::thread::spawn;
use std::time::{Duration, Instant};

use serde_json::json;

use image_rx::{ImageRx, live_jpeg};
use telemetry::Telemetry;

mod image_rx;
#[cfg(test)]
mod image_sim;
mod serial;
mod sondehub;
mod telemetry;
mod web;

/// A live picture costs ~40 ms (decode and JPEG), so it isn't made for every packet
const LIVE_IMAGE_EVERY: Duration = Duration::from_millis(200);
/// Share of the gap to the GPS-derived sea level pressure closed per telemetry row (every 3 s):
/// ~10 minutes to follow the weather, long enough to average out GPS altitude noise
const REFERENCE_FOLLOW: f32 = 1.0 / 200.0;
/// Satellites used before GPS altitude is trusted as the barometer's reference
const MIN_SATS_FOR_REFERENCE: u32 = 5;

/// What the other threads send to the main loop.
pub enum Msg {
    Text(String),
    Image { data: Vec<u8>, crc_ok: bool, rssi: i16 },
    /// Status line from the web page, tunnel or SondeHub uploader, already tagged
    Status(String),
    /// KEY2 on the receiver: start a new flight log
    NewFlight,
}

fn main() {
    // images/, logs/ and tiles/ go next to the monitor's source wherever it's started from
    let _ = std::env::set_current_dir(env!("CARGO_MANIFEST_DIR"));
    let (tx, rx) = channel();
    let (web_tx, web_rx) = channel();
    let report = |tx: Sender<Msg>, tag: &'static str| {
        move |text: String| {
            let _ = tx.send(Msg::Status(format!("[{tag}] {text}")));
        }
    };
    let web_report = report(tx.clone(), "web");
    let new_flight = std::env::args().any(|a| a == "--new");
    let requests = web_tx.clone();
    spawn(move || web::serve(web_rx, requests, new_flight, web_report));
    let tunnel_report = report(tx.clone(), "web");
    spawn(move || web::tunnel(tunnel_report));
    report(tx.clone(), "web")(web::local_link());
    let sondehub = match sondehub::Config::load() {
        Ok(config) => {
            let (sondehub_tx, sondehub_rx) = channel();
            let sondehub_report = report(tx.clone(), "sondehub");
            spawn(move || sondehub::upload(sondehub_rx, config, sondehub_report));
            Some(sondehub_tx)
        }
        Err(why) => {
            report(tx.clone(), "sondehub")(why);
            None
        }
    };
    spawn(move || serial::read(tx));

    let mut station = Station {
        web: web_tx,
        sondehub,
        telemetry: None,
        sea_level_pa: None,
        image: ImageRx::default(),
        rssi: 0,
        link: LinkStats::default(),
        last_live_image: None,
        last_status: String::new(),
        last_line: String::new(),
    };
    // Waking up regularly shows the last packets of an image even when no more arrive
    loop {
        match rx.recv_timeout(station.until_live_image()) {
            Ok(msg) => {
                station.handle(msg);
                // Everything already waiting first, so the picture drawn next is the newest
                for msg in rx.try_iter() {
                    station.handle(msg);
                }
                station.send_image();
            }
            Err(RecvTimeoutError::Timeout) => station.send_image(),
            Err(RecvTimeoutError::Disconnected) => break,
        }
    }
}

struct Station {
    web: Sender<web::Update>,
    /// None when SondeHub uploading is off
    sondehub: Option<Sender<serde_json::Value>>,
    telemetry: Option<Telemetry>,
    /// Barometric altitude is calibrated to the first GPS fix, like on the satellite
    sea_level_pa: Option<f32>,
    image: ImageRx,
    /// Of the latest image packet
    rssi: i16,
    link: LinkStats,
    last_live_image: Option<Instant>,
    /// Image status the web page last got
    last_status: String,
    last_line: String,
}

/// Link quality between two telemetry packets; sent with the second one.
#[derive(Default)]
struct LinkStats {
    last_seq: Option<u8>,
    flrc_ok: u32,
    flrc_bad: u32,
    flrc_rssi_sum: f32,
}

impl LinkStats {
    /// Average over the cycle's image packets
    fn flrc_rssi(&self) -> Option<f32> {
        let packets = self.flrc_ok + self.flrc_bad;
        (packets > 0).then(|| self.flrc_rssi_sum / packets as f32)
    }
}

impl Station {
    fn handle(&mut self, msg: Msg) {
        let line = match msg {
            // Too many to log; the image status shows progress
            Msg::Image { data, crc_ok, rssi } => {
                self.image.add(&data, crc_ok);
                self.rssi = rssi;
                match crc_ok {
                    true => self.link.flrc_ok += 1,
                    false => self.link.flrc_bad += 1,
                }
                self.link.flrc_rssi_sum += rssi as f32;
                return;
            }
            Msg::Status(text) => text,
            Msg::NewFlight => {
                let _ = self.web.send(web::Update::NewFlight);
                (self.telemetry, self.sea_level_pa, self.link) = (None, None, LinkStats::default());
                "[monitor] New flight log (KEY2 on the receiver)".to_string()
            }
            Msg::Text(line) => line,
        };
        if line == self.last_line {
            return;
        }
        println!("{line}");
        if let Some(t) = Telemetry::parse(&line) {
            // The barometer gives smooth altitude changes; GPS keeps its reference right. Sea level
            // pressure changes with the weather (several hPa a day, ~8 m per hPa), so it slowly
            // follows what the GPS altitude says instead of staying at its first value
            let good_fix = t.sats.parse::<u32>().is_ok_and(|s| s >= MIN_SATS_FOR_REFERENCE);
            if t.has_fix() && good_fix && t.alt.is_finite() && t.pressure.is_finite() {
                let p0 = t.pressure / (1.0 - t.alt / 44330.0).powf(5.255);
                self.sea_level_pa = Some(self.sea_level_pa.map_or(p0, |old| old + (p0 - old) * REFERENCE_FOLLOW));
            }
            let p0 = self.sea_level_pa.unwrap_or(101_325.0);
            let baro_alt = t.pressure.is_finite().then(|| 44330.0 * (1.0 - (t.pressure / p0).powf(0.1903)));
            let (heading, pitch, roll) = t.heading_pitch_roll().map_or((None, None, None), |(h, p, r)| (Some(h), Some(p), Some(r)));
            let [qw, qx, qy, qz] = t.quat.map_or([None; 4], |q| q.map(Some));
            let row = json!({
                "time": web::unix_secs(), "seq": t.seq, "heading": heading, "roll": roll, "pitch": pitch,
                "qw": qw, "qx": qx, "qy": qy, "qz": qz, "attitude": t.attitude(),
                "pressure": t.pressure, "temp": t.temp, "lat": t.lat, "lon": t.lon,
                "alt": t.alt, "baro_alt": baro_alt, "sats": t.sats, "fix": t.fix, "cn0": t.cn0, "radio": t.radio,
                "rssi": t.rssi(), "snr": t.snr(), "lora_lost": self.lora_lost(&t),
                "flrc_ok": self.link.flrc_ok, "flrc_bad": self.link.flrc_bad, "flrc_rssi": self.link.flrc_rssi(),
                "blocks_got": self.image.blocks_got, "blocks_lost": self.image.blocks_lost,
            });
            self.link = LinkStats { last_seq: self.link.last_seq, ..LinkStats::default() };
            (self.image.blocks_got, self.image.blocks_lost) = (0, 0);
            if let Some(sondehub) = &self.sondehub {
                let _ = sondehub.send(row.clone());
            }
            let _ = self.web.send(web::Update::Telemetry(row));
            self.telemetry = Some(t);
        }
        let _ = self.web.send(web::Update::Log(line.clone()));
        self.last_line = line;
    }

    /// Telemetry packets missed since the previous one, from the satellite's sequence number
    /// (counts mod 256; a big jump is a satellite restart, not loss).
    fn lora_lost(&mut self, t: &Telemetry) -> u8 {
        let Ok(seq) = t.seq.parse::<u8>() else { return 0 };
        let gap = self.link.last_seq.map_or(0, |last| seq.wrapping_sub(last).wrapping_sub(1));
        self.link.last_seq = Some(seq);
        if gap < 100 { gap } else { 0 }
    }

    /// How long until the next live picture may be made, so one waiting for that goes out on time.
    fn until_live_image(&self) -> Duration {
        if !self.image.changed() {
            return LIVE_IMAGE_EVERY;
        }
        let left = self.last_live_image.map_or(Duration::ZERO, |t| LIVE_IMAGE_EVERY.saturating_sub(t.elapsed()));
        left.max(Duration::from_millis(1))
    }

    /// Passes saved photos and the live image to the web page.
    fn send_image(&mut self) {
        // A finished image goes out at once, one in progress only every LIVE_IMAGE_EVERY
        let due = self.last_live_image.is_none_or(|t| t.elapsed() >= LIVE_IMAGE_EVERY);
        if due {
            self.image.redraw_if_changed();
        }
        let saved = self.image.saved.take();
        if let Some(s) = &saved {
            let t = self.telemetry.as_ref().filter(|t| t.has_fix());
            let _ = self.web.send(web::Update::Photo(json!({
                "name": s.name, "time": web::unix_secs(), "partial": s.percent < 100, "complete": s.percent,
                "label": s.label, "alt": t.map(|t| t.alt), "lat": t.map(|t| t.lat), "lon": t.map(|t| t.lon),
            })));
        }
        let status = || format!("{} | RSSI {} dBm", self.image.status, self.rssi);
        if self.image.dirty && (due || saved.is_some()) {
            if let Some(img) = &self.image.rgba {
                let _ = self.web.send(web::Update::Image(live_jpeg(img), status()));
            }
            self.image.dirty = false;
            self.last_live_image = Some(Instant::now());
            self.last_status = self.image.status.clone();
        } else if due && self.image.status != self.last_status {
            // Small photos have no preview while they arrive: only the progress bar moves
            let _ = self.web.send(web::Update::Status(status()));
            self.last_live_image = Some(Instant::now());
            self.last_status = self.image.status.clone();
        }
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    /// While a camera photo arrives, the web page gets a new live picture at least every
    /// `LIVE_IMAGE_EVERY`, with a status its progress bar reads (`packet <sent>/<total>`).
    #[test]
    fn live_image_while_photo_arrives() {
        let (w, h) = (640, 480);
        let rgb: Vec<u8> = (0..w * h * 3).map(|i| (i % 253) as u8).collect();
        let packets = imgcodec::encode(&imgcodec::Planes::from_rgb(&rgb, w, h), 60, 0x81, 0);
        let (web, updates) = channel();
        let mut station = Station {
            web,
            sondehub: None,
            telemetry: None,
            sea_level_pa: None,
            image: ImageRx::default(),
            rssi: 0,
            link: LinkStats::default(),
            last_live_image: None,
            last_status: String::new(),
            last_line: String::new(),
        };
        let mut progress = Vec::new();
        for chunk in packets[..packets.len() - 1].chunks(packets.len() / 4) {
            for p in chunk {
                station.handle(Msg::Image { data: p.clone(), crc_ok: true, rssi: -90 });
            }
            // As if LIVE_IMAGE_EVERY passed
            station.last_live_image = Some(Instant::now() - LIVE_IMAGE_EVERY);
            station.send_image();
            for u in updates.try_iter() {
                if let web::Update::Image(jpeg, status) = u {
                    assert!(image::load_from_memory(&jpeg).is_ok());
                    let (_, rest) = status.split_once("packet ").expect(&status);
                    let (sent, rest) = rest.split_once('/').unwrap();
                    let total: u32 = rest.split(',').next().unwrap().parse().unwrap();
                    progress.push((sent.parse::<u32>().unwrap(), total));
                }
            }
        }
        assert!(progress.len() >= 4, "{progress:?}");
        assert!(progress.windows(2).all(|p| p[0].0 < p[1].0), "{progress:?}");
        assert!(progress.iter().all(|&(_, total)| total as usize == packets.len()));
    }

    /// A burst-sized photo sends only status lines (the progress bar) while it arrives, and its
    /// picture once complete.
    #[test]
    fn small_photo_sends_progress_then_picture() {
        let (w, h) = (512, 384);
        let rgb: Vec<u8> = (0..w * h * 3).map(|i| (i % 247) as u8).collect();
        let packets = imgcodec::encode(&imgcodec::Planes::from_rgb(&rgb, w, h), 60, 0x92, imgcodec::burst(4, 5));
        let (web, updates) = channel();
        let mut station = Station {
            web,
            sondehub: None,
            telemetry: None,
            sea_level_pa: None,
            image: ImageRx::default(),
            rssi: 0,
            link: LinkStats::default(),
            last_live_image: None,
            last_status: String::new(),
            last_line: String::new(),
        };
        let (mut statuses, mut pictures) = (0, 0);
        for chunk in packets.chunks(packets.len() / 4) {
            for p in chunk {
                station.handle(Msg::Image { data: p.clone(), crc_ok: true, rssi: -90 });
            }
            station.last_live_image = Some(Instant::now() - LIVE_IMAGE_EVERY);
            station.send_image();
            for u in updates.try_iter() {
                match u {
                    web::Update::Status(_) => statuses += 1,
                    web::Update::Image(..) => pictures += 1,
                    web::Update::Photo(p) => {
                        let _ = std::fs::remove_file(format!("images/{}", p["name"].as_str().unwrap()));
                    }
                    _ => {}
                }
            }
        }
        assert!(statuses >= 3 && pictures == 1, "{statuses} statuses, {pictures} pictures");
    }
}
