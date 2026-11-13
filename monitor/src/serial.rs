//! Reads the receiver's USB-UART: COBS frames ending in 0x00, first byte = type
//! (`T` text line, `I` image packet, `N` new flight). Format in `receiver/src/main.rs`.
use std::io::{BufRead, BufReader, ErrorKind};
use std::sync::mpsc::Sender;
use std::thread::sleep;
use std::time::Duration;

use serialport::SerialPortType;

use crate::Msg;

/// Reconnects whenever the receiver is unplugged; runs until the program ends.
pub fn read(tx: Sender<Msg>) {
    let send = |msg: Msg| {
        let _ = tx.send(msg);
    };
    let text = |s: String| send(Msg::Text(s));
    loop {
        let Some(port) = std::env::args().skip(1).find(|a| !a.starts_with("--")).or_else(find_usb_port) else {
            let ports: Vec<_> = serialport::available_ports().unwrap_or_default().into_iter().map(|p| p.port_name).collect();
            text(format!("[monitor] Waiting for receiver USB... (visible ports: {ports:?})"));
            sleep(Duration::from_secs(1));
            continue;
        };

        match serialport::new(&port, 921_600).timeout(Duration::from_secs(3600)).open() {
            Ok(serial) => {
                text(format!("[monitor] Connected to {port}"));
                let mut reader = BufReader::new(serial);
                let mut frame = Vec::new();
                loop {
                    frame.clear();
                    match reader.read_until(0, &mut frame) {
                        Ok(0) => {
                            text("[monitor] Disconnected".into());
                            break;
                        }
                        Ok(_) => match cobs_decode(&frame).as_deref() {
                            Some([b'T', s @ ..]) => text(String::from_utf8_lossy(s).into_owned()),
                            Some([b'N', ..]) => send(Msg::NewFlight),
                            Some([b'I', crc_ok, r0, r1, data @ ..]) => send(Msg::Image {
                                data: data.to_vec(),
                                crc_ok: *crc_ok != 0,
                                rssi: i16::from_le_bytes([*r0, *r1]),
                            }),
                            // Garbage from joining mid-frame or a receiver reset
                            _ => {}
                        },
                        Err(e) if e.kind() == ErrorKind::TimedOut => continue,
                        Err(e) => {
                            text(format!("[monitor] Disconnected: {e}"));
                            break;
                        }
                    }
                }
            }
            Err(e) => text(format!("[monitor] Can't open {port}: {e} (unplugged, or open in another program?)")),
        }
        sleep(Duration::from_secs(1));
    }
}

/// Decodes one COBS frame (with or without its trailing 0x00).
fn cobs_decode(frame: &[u8]) -> Option<Vec<u8>> {
    let frame = frame.strip_suffix(&[0]).unwrap_or(frame);
    let mut out = Vec::with_capacity(frame.len());
    let mut i = 0;
    while i < frame.len() {
        let code = frame[i] as usize;
        if code == 0 || i + code > frame.len() {
            return None;
        }
        out.extend_from_slice(&frame[i + 1..i + code]);
        i += code;
        if code < 0xFF && i < frame.len() {
            out.push(0);
        }
    }
    Some(out)
}

/// The receiver's USB-UART; skips the camera's ESP32 (Espressif USB id 0x303A).
fn find_usb_port() -> Option<String> {
    serialport::available_ports()
        .ok()?
        .into_iter()
        .find(|p| matches!(&p.port_type, SerialPortType::UsbPort(u) if u.vid != 0x303A))
        .map(|p| p.port_name)
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn cobs_decodes() {
        assert_eq!(cobs_decode(&[3, 0x11, 0x22, 2, 0x33, 0]), Some(vec![0x11, 0x22, 0, 0x33]));
        assert_eq!(cobs_decode(&[1, 1, 0]), Some(vec![0]));
        let mut long = vec![0xFF];
        long.extend(1..=254u8);
        long.extend([1, 0]);
        assert_eq!(cobs_decode(&long), Some((1..=254u8).collect()));
    }

    /// The receiver's `send_frame` (receiver/src/output.rs), to test the whole ground path.
    fn receiver_frame(kind: u8, head: &[u8], body: &[u8]) -> Vec<u8> {
        let mut out = vec![0];
        let (mut code_at, mut code) = (0, 1u8);
        for &b in [kind].iter().chain(head).chain(body) {
            if b == 0 {
                out[code_at] = code;
                code_at = out.len();
                out.push(0);
                code = 1;
                continue;
            }
            out.push(b);
            code += 1;
            if code == 0xFF {
                out[code_at] = code;
                code_at = out.len();
                out.push(0);
                code = 1;
            }
        }
        out[code_at] = code;
        out.push(0);
        out
    }

    /// Camera encoder → receiver serial frames → this decoder → `ImageRx`, with packets lost.
    #[test]
    fn camera_photo_through_receiver_frames() {
        let photo = image::open("../assets/photo1.jpg").unwrap().to_rgb8();
        let photo = image::imageops::crop_imm(&photo, 0, 0, 640, 448).to_image();
        let packets = imgcodec::encode(&imgcodec::Planes::from_rgb(photo.as_raw(), 640, 448), 62, 0x80, 0);
        assert!(packets.iter().all(|p| p.len() <= imgcodec::MAX_PACKET));

        let mut rx = crate::image_rx::ImageRx::default();
        let mut direct = imgcodec::Decoder::new(imgcodec::info(&packets[0]).unwrap());
        for (n, p) in packets.iter().enumerate() {
            if n % 4 == 0 {
                continue; // lost on air
            }
            let frame = receiver_frame(b'I', &[1, 0xB0, 0xFF], p);
            // The receiver's COBS buffer is 320 bytes
            assert!(frame.len() <= 320, "{}", frame.len());
            let decoded = cobs_decode(&frame).unwrap();
            let [b'I', crc_ok, _, _, data @ ..] = decoded.as_slice() else { panic!("bad frame") };
            rx.add(data, *crc_ok != 0);
            direct.add(p);
        }
        rx.redraw_if_changed();
        let shown = rx.rgba.as_ref().expect("no picture");
        let expected = direct.render().to_rgb();
        assert!(shown.pixels().zip(expected.chunks(3)).all(|(a, b)| a.0[..3] == *b), "{}", rx.status);
        assert_eq!(rx.blocks_got as usize, packets.len() - packets.len().div_ceil(4));
    }
}
