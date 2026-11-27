//! XIAO ESP32S3 Sense camera for the PocketQube: takes OV3660 photos, encodes them with the
//! loss-tolerant wavelet codec (`imgcodec`) and hands their packets to the STM32 over SPI (slave,
//! mode 0, pins in `board.rs`).
//! It takes photos in a repeating `SCHEDULE`: a quick burst of small ones and two XGA ones in the
//! sensor's XGA mode, then a Full HD one (see `Shot`). The sensor delivers JPEGs (raw Full HD
//! wouldn't fit in PSRAM twice); `jpeg.rs` decodes them block by block into the encoder, scaling
//! down for the burst. The next shot is taken while the current photos go out, started as far
//! ahead as that kind of shot needed last time (for a burst: so each of its photos is ready by
//! the time the ones before it have gone out), so the STM32 never waits for a photo and the photo
//! is no older than it has to be. A whole burst can wait in the queue, so the photo thread is free
//! for the next shot the moment it's asked for.
//! Each 260-byte transfer is `seq len packet.. crc16(BE) zeros..`; the STM32 drops frames with a
//! bad CRC.
use std::sync::atomic::{AtomicU32, Ordering::Relaxed};
use std::sync::mpsc::{Receiver, RecvTimeoutError, SyncSender, TrySendError, sync_channel};
use std::thread;
use std::time::{Duration, Instant};

use esp_idf_svc::hal::delay::BLOCK;
use esp_idf_svc::sys::{self, EspError, camera, esp};
use imgcodec::Source;
use log::{error, info, warn};

mod board;
mod jpeg;

/// About the same bytes on air per pixel as the JPEG quality 70 it replaced
/// (see `monitor/src/image_sim.rs`)
const QUALITY: u8 = 62;
/// The sensor's own JPEG quality (0-63, lower is better): good enough that its artifacts vanish in
/// the wavelet's, small enough that a Full HD frame fits the driver's buffer (width x height / 5)
const SENSOR_JPEG_QUALITY: i32 = 12;
/// Longest exposure for photos; shorter blurs less but needs more gain (noise)
const MAX_EXPOSURE_US: u32 = 2000;
/// Frames a normal or Full HD photo is picked from: the biggest JPEG, as the sharpest frame has
/// the most detail to compress
const SHARPEST_OF: usize = 5;
/// Photos in a burst; they're taken as fast as the sensor gives frames
const BURST_PHOTOS: u8 = 5;
/// Packets per second the satellite takes (~93 per 3 s cycle), for timing the next photo
const SEND_RATE: u32 = 30;
/// `seq`, `len`, a packet of up to 253 bytes and a CRC-16 fit; a multiple of 4 for SPI DMA
const FRAME: usize = 260;
/// Missing or broken frames in a row before the camera counts as stuck and the board reboots
const MAX_BAD_FRAMES: u32 = 10;
/// Most frames to wait for auto exposure to settle before a photo (~1-2 s)
const SETTLE_FRAMES: usize = 30;
/// Pause before rebooting, so a camera that keeps failing can still be flashed over USB
const REBOOT_DELAY: Duration = Duration::from_secs(3);

/// What the camera takes, in turn, over and over
const SCHEDULE: [Shot; 4] = [Shot::Burst, Shot::Normal, Shot::Normal, Shot::FullHd];

#[derive(Clone, Copy, PartialEq)]
enum Shot {
    /// `BURST_PHOTOS` small photos in quick succession, 512 x 384
    Burst,
    /// 1024 x 768
    Normal,
    /// 1920 x 1080
    FullHd,
}

impl Shot {
    /// The sensor's mode. XGA is 2x2 binned from the whole 2048 x 1536 sensor: the full view, low
    /// noise and right colours. Full HD is a native 1:1 crop of its centre, which comes out purple
    /// with its own auto white balance, so it borrows XGA's (see `main`). Switching modes resets
    /// exposure and white balance, so the sensor stays in XGA except for the Full HD shot.
    fn frame_size(self) -> camera::framesize_t {
        match self {
            Shot::Burst | Shot::Normal => camera::framesize_t_FRAMESIZE_XGA,
            Shot::FullHd => camera::framesize_t_FRAMESIZE_FHD,
        }
    }

    /// Decoded at 1/2^this of the sensor's size
    fn scale(self) -> u8 {
        match self {
            Shot::Burst => 1,
            Shot::Normal | Shot::FullHd => 0,
        }
    }

    fn name(self) -> &'static str {
        match self {
            Shot::Burst => "burst",
            Shot::Normal => "normal",
            Shot::FullHd => "Full HD",
        }
    }

    /// Guess of how long taking and encoding it takes, before it has been timed
    fn first_guess_ms(self) -> u32 {
        match self {
            Shot::Burst => 3000,
            Shot::Normal => 3000,
            Shot::FullHd => 6000,
        }
    }
}

/// Photos handed over but not yet being sent: a whole burst fits, so the photo thread never waits
/// on the SPI thread mid-burst and can start the next shot as soon as it's asked for
const QUEUE_PHOTOS: usize = BURST_PHOTOS as usize;

/// How long ahead the next shot in the schedule has to be started so none of its photos is late,
/// from last time; `serve_spi` asks for it that long before what it has to send runs out
static NEXT_SHOT_MS: AtomicU32 = AtomicU32::new(3000);
/// Packets of the photos waiting in the queue, so `serve_spi` knows how much it has left to send
static QUEUED_PACKETS: AtomicU32 = AtomicU32::new(0);

/// SPI DMA needs word-aligned buffers.
#[repr(align(4))]
struct Frame([u8; FRAME]);

/// A photo's number and its packets.
type Photo = (u32, Vec<Vec<u8>>);

fn main() {
    sys::link_patches();
    esp_idf_svc::log::EspLogger::initialize_default();

    let mut tries = 0;
    while let Err(e) = init_camera() {
        tries += 1;
        if tries >= 10 {
            reboot(&format!("camera init failed {tries} times: {e}"));
        }
        error!("Camera init failed: {e}, retrying in 1 s");
        thread::sleep(Duration::from_secs(1));
    }
    // The frame buffers were sized for Full HD at init; the sensor mostly works in XGA
    set_frame_size(camera::framesize_t_FRAMESIZE_XGA);
    // The first frames after start are dark or partial
    skip_frames(10);
    if let Err(e) = init_spi() {
        reboot(&format!("SPI slave init failed: {e}"));
    }
    info!("Camera and SPI ready");

    let (want_tx, want_rx) = sync_channel(1);
    let (photo_tx, photo_rx) = sync_channel(QUEUE_PHOTOS);
    if let Err(e) = thread::Builder::new().stack_size(8192).spawn(move || serve_spi(want_tx, photo_rx)) {
        reboot(&format!("can't start the SPI thread: {e}"));
    }

    // Takes the next shot of the schedule whenever `serve_spi` asks for one
    watch();
    let mut took_ms = SCHEDULE.map(Shot::first_guess_ms);
    NEXT_SHOT_MS.store(took_ms[0], Relaxed);
    let mut photo = 0u32;
    for (n, &shot) in SCHEDULE.iter().enumerate().cycle() {
        wait(&want_rx);
        let start = Instant::now();
        let mut waited = Duration::ZERO;
        // How long ahead this shot has to start: each photo must be ready by the time the ones
        // before it in the shot have gone out (`sent_before_ms`)
        let (mut lead_ms, mut sent_before_ms) = (0u32, 0u32);
        let other_mode = shot.frame_size() != camera::framesize_t_FRAMESIZE_XGA;
        if other_mode {
            // XGA's white balance is right; locked to it, Full HD should be too
            let gains = awb_gains();
            set_frame_size(shot.frame_size());
            set_manual_awb(Some(gains));
        }
        let frame_us = settle_exposure();
        let frames = if shot == Shot::Burst {
            take_burst(BURST_PHOTOS as usize, frame_us)
        } else {
            vec![take_sharpest(SHARPEST_OF, frame_us)]
        };
        if other_mode {
            set_frame_size(camera::framesize_t_FRAMESIZE_XGA);
            set_manual_awb(None);
        }
        let count = frames.len() as u8;
        for (i, data) in frames.into_iter().enumerate() {
            feed();
            let Some(jpeg) = jpeg::Jpeg::new(data, shot.scale(), feed) else {
                warn!("Photo {photo}: the sensor's JPEG is unreadable, skipped");
                continue;
            };
            let (w, h) = (jpeg.width(), jpeg.height());
            let burst = if shot == Shot::Burst { imgcodec::burst(i as u8, count) } else { 0 };
            let encoding = Instant::now();
            // Image ids 0x80.. belong to the camera, so they never clash with the STM32's stored images
            let packets = imgcodec::encode(jpeg, QUALITY, 0x80 | (photo & 0x7F) as u8, burst);
            feed();
            let bytes: usize = packets.iter().map(Vec::len).sum();
            let which = if shot == Shot::Burst { format!("burst {}/{count}", i + 1) } else { shot.name().to_string() };
            info!(
                "Photo {photo} ({which}, {w}x{h}): {bytes} bytes in {} packets, encoded in {} ms",
                packets.len(),
                encoding.elapsed().as_millis()
            );
            // Only the work counts: waiting for the SPI thread to take a photo isn't time it needs
            let ready_ms = start.elapsed().saturating_sub(waited).as_millis() as u32;
            lead_ms = lead_ms.max(ready_ms.saturating_sub(sent_before_ms));
            sent_before_ms += packets.len() as u32 * 1000 / SEND_RATE;
            waited += hand_over(&photo_tx, (photo, packets));
            photo += 1;
        }
        took_ms[n] = lead_ms;
        NEXT_SHOT_MS.store(took_ms[(n + 1) % SCHEDULE.len()], Relaxed);
    }
}

/// Queues a photo for the SPI thread. Only waits if `QUEUE_PHOTOS` are already waiting (the
/// schedule never gets that far ahead), feeding the watchdog meanwhile. Returns how long that took.
fn hand_over(tx: &SyncSender<Photo>, photo: Photo) -> Duration {
    let start = Instant::now();
    let mut photo = photo;
    loop {
        feed();
        let packets = photo.1.len() as u32;
        // Counted before it's in the queue, so the SPI thread never takes it uncounted
        QUEUED_PACKETS.fetch_add(packets, Relaxed);
        match tx.try_send(photo) {
            Ok(()) => return start.elapsed(),
            Err(TrySendError::Full(p)) => {
                QUEUED_PACKETS.fetch_sub(packets, Relaxed);
                photo = p;
                thread::sleep(Duration::from_millis(10));
            }
            Err(TrySendError::Disconnected(_)) => reboot("the SPI thread stopped"),
        }
    }
}

/// Waits for the other thread's next message, feeding the watchdog; reboots if that thread died.
fn wait<T>(rx: &Receiver<T>) -> T {
    loop {
        match rx.recv_timeout(Duration::from_secs(1)) {
            Ok(v) => return v,
            Err(RecvTimeoutError::Timeout) => feed(),
            Err(RecvTimeoutError::Disconnected) => reboot("the other thread stopped"),
        }
    }
}

/// Hands out one packet per SPI transfer as the STM32 reads them. Asks for the next shot when
/// what's left to send (the current photo and the queued ones) takes about as long as that shot
/// needs to start ahead.
fn serve_spi(want: SyncSender<()>, photos: Receiver<Photo>) {
    watch();
    let mut tx = Frame([0; FRAME]);
    let mut seq = 0u8;
    // Never blocks: one request waiting is enough
    let ask = || {
        if let Err(TrySendError::Disconnected(())) = want.try_send(()) {
            reboot("the photo thread stopped");
        }
    };
    ask();
    loop {
        let (photo, packets) = wait(&photos);
        QUEUED_PACKETS.fetch_sub(packets.len() as u32, Relaxed);
        let start = Instant::now();
        // Bits the STM32 clocked per transfer: all of them, some, or none
        let (mut full, mut short, mut none) = (0u32, 0u32, 0u32);
        for (i, packet) in packets.iter().enumerate() {
            feed();
            // 20% and 10 packets to spare
            let early = (NEXT_SHOT_MS.load(Relaxed) * SEND_RATE / 1000 * 6 / 5 + 10) as usize;
            if QUEUED_PACKETS.load(Relaxed) as usize + packets.len() - i <= early {
                ask();
            }
            fill(&mut tx, seq, packet);
            seq = seq.wrapping_add(1);
            match transfer(&tx) {
                bits if bits >= FRAME * 8 => full += 1,
                0 => none += 1,
                _ => short += 1,
            }
        }
        info!(
            "Photo {photo} sent in {} ms: {full} transfers complete, {short} cut short, {none} with no clock",
            start.elapsed().as_millis()
        );
    }
}

/// Switches the sensor's mode; drops the frames still on the way in the old one.
fn set_frame_size(size: camera::framesize_t) {
    let s = unsafe { camera::esp_camera_sensor_get() };
    if unsafe { (*s).set_framesize.unwrap()(s, size) } != 0 {
        warn!("Camera: can't switch frame size to {size}");
    }
    skip_frames(2);
}

/// White balance gains (red, green, blue, in 1/1024) auto white balance chose. OV3660: 12 bits
/// each at 0x3400..0x3405.
fn awb_gains() -> [u32; 3] {
    [0x3400, 0x3402, 0x3404].map(|r| (get_reg(r) & 0xF) << 8 | get_reg(r + 1))
}

/// Locks the white balance to `gains`, or with None hands it back to auto white balance
/// (manual bit: 0x3406 bit 0).
fn set_manual_awb(gains: Option<[u32; 3]>) {
    match gains {
        Some(gains) => {
            for (reg, gain) in [0x3400, 0x3402, 0x3404].into_iter().zip(gains) {
                set_reg(reg, gain >> 8);
                set_reg(reg + 1, gain & 0xFF);
            }
            set_reg(0x3406, 0x01);
        }
        None => set_reg(0x3406, 0x00),
    }
}

/// Waits until auto exposure is steady (exposure and gain within 5% for 3 frames in a row, at most
/// `SETTLE_FRAMES`): after the last photo's capped exposure, or as the light changes. Returns the
/// frame period in µs, measured from the frames' timestamps.
fn settle_exposure() -> u32 {
    let (mut last, mut steady, mut period, mut prev_us) = (None, 0, u32::MAX, None::<i64>);
    for _ in 0..SETTLE_FRAMES {
        feed();
        let fb = unsafe { camera::esp_camera_fb_get() };
        if fb.is_null() {
            continue;
        }
        let ts = unsafe { (*fb).timestamp };
        unsafe { camera::esp_camera_fb_return(fb) };
        let us = ts.tv_sec as i64 * 1_000_000 + ts.tv_usec as i64;
        // The shortest gap is one frame; longer ones had frames dropped in between
        if let Some(prev) = prev_us.filter(|&p| us > p) {
            period = period.min((us - prev) as u32);
        }
        prev_us = Some(us);
        let now = (exposure_lines(), gain_16ths());
        let close = |a: u32, b: u32| a.abs_diff(b) * 20 <= a.max(b);
        steady = if last.is_some_and(|(e, g)| close(e, now.0) && close(g, now.1)) { steady + 1 } else { 0 };
        last = Some(now);
        if steady >= 2 && period != u32::MAX {
            break;
        }
    }
    if steady < 2 {
        warn!("Camera: auto exposure still changing after {SETTLE_FRAMES} frames");
    }
    // 15 fps if no two frames were timed
    if period == u32::MAX { 66_667 } else { period }
}

/// The JPEG of the frame among the next `frames` with the most detail: the payload swings and
/// spins, so some frames are blurred, and blurred frames compress smaller.
fn take_sharpest(frames: usize, frame_us: u32) -> Vec<u8> {
    let exposure = cap_exposure(frame_us);
    // Frames already exposed before the change
    skip_frames(2);
    let mut best = Vec::new();
    let mut sizes = Vec::new();
    for _ in 0..frames {
        let jpeg = grab_frame();
        sizes.push(jpeg.len());
        if jpeg.len() > best.len() {
            best = jpeg;
        }
    }
    // Back to auto exposure, so it follows the light until the next photo
    set_reg(0x3503, 0);
    info!("Sharpest of {frames} frames (JPEG bytes {sizes:?}), {exposure}, white balance R G B {:?}/1024", awb_gains());
    best
}

/// The JPEGs of the next `photos` frames, as fast as they come.
fn take_burst(photos: usize, frame_us: u32) -> Vec<Vec<u8>> {
    let exposure = cap_exposure(frame_us);
    skip_frames(2);
    let frames = (0..photos).map(|_| grab_frame()).collect();
    set_reg(0x3503, 0);
    info!("Burst of {photos} frames, {exposure}, white balance R G B {:?}/1024", awb_gains());
    frames
}

/// The next complete frame's JPEG, copied out of the driver: holding its buffer would starve the
/// 2-buffer driver. Reboots if the camera keeps failing.
fn grab_frame() -> Vec<u8> {
    for _ in 0..MAX_BAD_FRAMES {
        feed();
        let fb = unsafe { camera::esp_camera_fb_get() };
        if fb.is_null() {
            warn!("Frame: none arrived");
            continue;
        }
        let f = unsafe { &*fb };
        let data = unsafe { std::slice::from_raw_parts(f.buf, f.len) };
        let jpeg = data.starts_with(&[0xFF, 0xD8]).then(|| data.to_vec());
        unsafe { camera::esp_camera_fb_return(fb) };
        match jpeg {
            Some(jpeg) => return jpeg,
            None => warn!("Frame: not a JPEG ({} bytes)", f.len),
        }
    }
    reboot("the camera gives no complete frames")
}

fn skip_frames(n: usize) {
    for _ in 0..n {
        feed();
        let fb = unsafe { camera::esp_camera_fb_get() };
        if !fb.is_null() {
            unsafe { camera::esp_camera_fb_return(fb) };
        }
    }
}

/// Caps the exposure auto exposure chose at `MAX_EXPOSURE_US` and raises the gain to match, so
/// the brightness stays but moving things blur less (at the cost of noise). Returns a summary.
/// OV3660: exposure in 1/16 lines at 0x3500..0x3502, gain in 1/16 at 0x350A..0x350B, manual
/// AEC/AGC bits at 0x3503. A line lasts the frame period over the lines per frame (VTS,
/// 0x380E..0x380F): the sensor's clock differs between sizes and JPEG or raw output, so it's
/// measured (`frame_us`, from frame timestamps) rather than assumed.
fn cap_exposure(frame_us: u32) -> String {
    let exposure = exposure_lines();
    let gain = gain_16ths();
    let vts = (get_reg(0x380E) << 8 | get_reg(0x380F)).max(1);
    let line_us = frame_us as f32 / vts as f32;
    let us = |lines: u32| (lines as f32 * line_us) as u32;
    let max = ((MAX_EXPOSURE_US as f32 / line_us) as u32).max(1);
    if exposure <= max {
        return format!("exposure {} us (auto), gain {:.1}x", us(exposure), gain as f32 / 16.0);
    }
    let new_gain = (gain * exposure / max).min(0x3FF);
    set_reg(0x3503, 0x03);
    set_reg(0x3500, (max >> 12) & 0xF);
    set_reg(0x3501, (max >> 4) & 0xFF);
    set_reg(0x3502, (max << 4) & 0xF0);
    set_reg(0x350A, new_gain >> 8);
    set_reg(0x350B, new_gain & 0xFF);
    format!(
        "exposure {} us capped from {} us, gain {:.1}x from {:.1}x (frame {} us, {vts} lines)",
        us(max),
        us(exposure),
        new_gain as f32 / 16.0,
        gain as f32 / 16.0,
        frame_us
    )
}

/// Exposure auto exposure chose, in lines.
fn exposure_lines() -> u32 {
    (get_reg(0x3500) & 0xF) << 12 | get_reg(0x3501) << 4 | get_reg(0x3502) >> 4
}

/// Gain auto exposure chose, in 1/16.
fn gain_16ths() -> u32 {
    (get_reg(0x350A) & 0x3) << 8 | get_reg(0x350B)
}

fn get_reg(reg: i32) -> u32 {
    let s = unsafe { camera::esp_camera_sensor_get() };
    unsafe { (*s).get_reg.unwrap()(s, reg, 0xFF).max(0) as u32 }
}

fn set_reg(reg: i32, value: u32) {
    let s = unsafe { camera::esp_camera_sensor_get() };
    unsafe { (*s).set_reg.unwrap()(s, reg, 0xFF, value as i32) };
}

fn init_camera() -> Result<(), EspError> {
    let d = board::CAM_DATA;
    let mut config = camera::camera_config_t {
        pin_pwdn: -1,
        pin_reset: -1,
        pin_xclk: board::CAM_XCLK,
        pin_d7: d[7],
        pin_d6: d[6],
        pin_d5: d[5],
        pin_d4: d[4],
        pin_d3: d[3],
        pin_d2: d[2],
        pin_d1: d[1],
        pin_d0: d[0],
        pin_vsync: board::CAM_VSYNC,
        pin_href: board::CAM_HREF,
        pin_pclk: board::CAM_PCLK,
        xclk_freq_hz: board::CAM_XCLK_HZ,
        ledc_timer: camera::ledc_timer_t_LEDC_TIMER_0,
        ledc_channel: camera::ledc_channel_t_LEDC_CHANNEL_0,
        // JPEG: raw Full HD frames (4 MB each) wouldn't fit in PSRAM twice. `jpeg.rs` decodes them
        pixel_format: camera::pixformat_t_PIXFORMAT_JPEG,
        jpeg_quality: SENSOR_JPEG_QUALITY,
        // The largest size taken, so the frame buffers are big enough for it; `main` then
        // switches to XGA, where the sensor mostly works
        frame_size: camera::framesize_t_FRAMESIZE_FHD,
        fb_count: 2,
        fb_location: camera::camera_fb_location_t_CAMERA_FB_IN_PSRAM,
        grab_mode: camera::camera_grab_mode_t_CAMERA_GRAB_LATEST,
        ..Default::default()
    };
    config.__bindgen_anon_1.pin_sccb_sda = board::CAM_SDA;
    config.__bindgen_anon_2.pin_sccb_scl = board::CAM_SCL;
    esp!(unsafe { camera::esp_camera_init(&config) })?;

    Ok(())
}

/// Writes `seq len packet.. crc16(BE) zeros..` into `f`; the CRC covers `seq`, `len` and the packet.
fn fill(f: &mut Frame, seq: u8, packet: &[u8]) {
    let end = 2 + packet.len();
    f.0.fill(0);
    f.0[0] = seq;
    f.0[1] = packet.len() as u8;
    f.0[2..end].copy_from_slice(packet);
    let crc = crc16(&f.0[..end]);
    f.0[end..end + 2].copy_from_slice(&crc.to_be_bytes());
}

/// CRC-16/CCITT-FALSE; must match the satellite's `crc16`.
fn crc16(data: &[u8]) -> u16 {
    let mut crc = 0xFFFFu16;
    for &b in data {
        crc ^= (b as u16) << 8;
        for _ in 0..8 {
            crc = if crc & 0x8000 != 0 { (crc << 1) ^ 0x1021 } else { crc << 1 };
        }
    }
    crc
}

/// Waits until the STM32 has read `frame`; returns how many bits it clocked. Waits as long as it
/// takes (the STM32 may be off), feeding the watchdog meanwhile.
fn transfer(frame: &Frame) -> usize {
    let mut t = sys::spi_slave_transaction_t {
        length: FRAME * 8,
        tx_buffer: frame.0.as_ptr() as *const _,
        ..Default::default()
    };
    if let Err(e) = esp!(unsafe { sys::spi_slave_queue_trans(sys::spi_host_device_t_SPI2_HOST, &mut t, BLOCK) }) {
        reboot(&format!("SPI queue failed: {e}"));
    }
    let mut done = std::ptr::null_mut();
    loop {
        match esp!(unsafe { sys::spi_slave_get_trans_result(sys::spi_host_device_t_SPI2_HOST, &mut done, 1000) }) {
            Ok(()) => return unsafe { (*done).trans_len },
            Err(e) if e.code() == sys::ESP_ERR_TIMEOUT as i32 => feed(),
            Err(e) => reboot(&format!("SPI transfer failed: {e}")),
        }
    }
}

/// Logs why and reboots. Waits first, so the USB port stays up long enough to flash new firmware
/// even if the camera keeps failing right after starting.
fn reboot(why: &str) -> ! {
    error!("Rebooting in {} s: {why}", REBOOT_DELAY.as_secs());
    thread::sleep(REBOOT_DELAY);
    unsafe { sys::esp_restart() }
}

/// Puts the calling thread under the task watchdog: if it doesn't `feed` it for 15 s
/// (`CONFIG_ESP_TASK_WDT_TIMEOUT_S`), the camera reboots.
fn watch() {
    unsafe { sys::esp_task_wdt_add(std::ptr::null_mut()) };
}

fn feed() {
    unsafe { sys::esp_task_wdt_reset() };
}

fn init_spi() -> Result<(), EspError> {
    let mut bus = sys::spi_bus_config_t {
        sclk_io_num: board::SPI_SCK,
        data4_io_num: -1,
        data5_io_num: -1,
        data6_io_num: -1,
        data7_io_num: -1,
        ..Default::default()
    };
    bus.__bindgen_anon_1.mosi_io_num = board::SPI_MOSI;
    bus.__bindgen_anon_2.miso_io_num = board::SPI_MISO;
    bus.__bindgen_anon_3.quadwp_io_num = -1;
    bus.__bindgen_anon_4.quadhd_io_num = -1;
    let slave =
        sys::spi_slave_interface_config_t { spics_io_num: board::SPI_CS, mode: 0, queue_size: 1, ..Default::default() };
    esp!(unsafe {
        sys::spi_slave_initialize(sys::spi_host_device_t_SPI2_HOST, &bus, &slave, sys::spi_common_dma_t_SPI_DMA_CH_AUTO)
    })?;
    // Keeps CS idle while the STM32 is resetting, so no transfer eats a packet
    esp!(unsafe { sys::gpio_set_pull_mode(board::SPI_CS, sys::gpio_pull_mode_t_GPIO_PULLUP_ONLY) })
}

