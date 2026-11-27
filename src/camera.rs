//! Reads image packets from the ESP32 camera over SPI2 (PB12 CS, PB13 SCK, PB14 MISO, PB15 MOSI).
//! Each 260-byte transfer is `seq len packet.. crc16(BE) zeros..`; damaged frames are dropped.
use embassy_stm32::gpio::Output;
use embassy_stm32::mode::Async;
use embassy_stm32::spi::{Spi, mode::Master};
use embassy_time::{Duration, Instant, Timer};
use heapless::Vec;

use crate::image::MAX_PACKET;

/// After this long without a packet the camera counts as dead and stored images are sent instead
const DEAD_AFTER: Duration = Duration::from_secs(10);
const FRAME: usize = 260;

pub struct Camera {
    spi: Spi<'static, Async, Master>,
    cs: Output<'static>,
    last_packet: Option<Instant>,
    /// Reads since the last `report`: intact, damaged, and empty (all 00/FF: ESP32 not sending)
    good: u32,
    damaged: u32,
    empty: u32,
    /// Packet read early by `prefetch`, handed out by the next `next`; kept across cycles, so a
    /// packet read just before a cycle ends isn't lost
    pending: Option<Vec<u8, MAX_PACKET>>,
}

impl Camera {
    pub fn new(spi: Spi<'static, Async, Master>, cs: Output<'static>) -> Self {
        Self { spi, cs, last_packet: None, good: 0, damaged: 0, empty: 0, pending: None }
    }

    /// The next packet into `out`; false if there was no intact one.
    pub async fn next(&mut self, out: &mut Vec<u8, MAX_PACKET>) -> bool {
        if let Some(packet) = self.pending.take() {
            *out = packet;
            return true;
        }
        self.read(out).await
    }

    /// Reads the next packet now, for `next` to hand out: done while the radio sends the previous
    /// one, so the radio doesn't sit idle during the SPI read.
    pub async fn prefetch(&mut self) {
        if self.pending.is_none() {
            let mut packet = Vec::new();
            if self.read(&mut packet).await {
                self.pending = Some(packet);
            }
        }
    }

    /// Reads a packet from the ESP32 into `out`; false if there was no intact one.
    async fn read(&mut self, out: &mut Vec<u8, MAX_PACKET>) -> bool {
        let mut frame = [0u8; FRAME];
        self.cs.set_low();
        Timer::after_micros(10).await;
        let ok = self.spi.transfer(&mut frame, &[0u8; FRAME]).await.is_ok();
        self.cs.set_high();

        let len = frame[1] as usize;
        let valid = ok
            && (1..=MAX_PACKET).contains(&len)
            && frame[2] == 0xA5
            && crc16(&frame[..2 + len]).to_be_bytes() == frame[2 + len..4 + len];
        if !valid {
            if frame.iter().all(|b| *b == 0) || frame.iter().all(|b| *b == 0xFF) {
                self.empty += 1;
            } else {
                self.damaged += 1;
            }
            return false;
        }
        if !self.alive() {
            defmt::info!("Camera: packets arriving");
        }
        self.last_packet = Some(Instant::now());
        self.good += 1;
        out.clear();
        let _ = out.extend_from_slice(&frame[2..2 + len]);
        true
    }

    pub fn alive(&self) -> bool {
        self.last_packet.is_some_and(|t| t.elapsed() < DEAD_AFTER)
    }

    /// Logs and clears the read counts, and what went on air.
    pub fn report(&mut self, stored: u32) {
        defmt::info!(
            "Camera reads: {} good, {} damaged, {} empty | on air: {} camera, {} stored test photo packets",
            self.good, self.damaged, self.empty, self.good, stored
        );
        (self.good, self.damaged, self.empty) = (0, 0, 0);
    }
}

/// CRC-16/CCITT-FALSE; must match the camera's `crc16`.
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