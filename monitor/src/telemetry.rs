//! The receiver's decoded telemetry line (see `print_telemetry` in `receiver/src/main.rs`).

pub struct Telemetry {
    pub seq: String,
    /// BNO055 orientation quaternion w, x, y, z
    pub quat: Option<[f32; 4]>,
    pub pressure: f32,
    pub temp: f32,
    pub lat: f32,
    pub lon: f32,
    pub alt: f32,
    pub sats: String,
    pub fix: String,
    /// Strongest GPS satellite, dBHz
    pub cn0: f32,
    pub radio: String,
}

impl Telemetry {
    /// Parses `[CRC! ]#014 Q0.0012/-0.7071/0.0030 99798Pa 26.1C 50.09921,19.95716 233m S12 F1 38dBHz | RSSI ..`
    pub fn parse(line: &str) -> Option<Telemetry> {
        let line = line.strip_prefix("CRC! ").unwrap_or(line);
        let (data, radio) = line.split_once(" | ")?;
        let seq = data.split_whitespace().next()?.strip_prefix('#')?;
        let num = |s: &str| s.parse::<f32>().unwrap_or(f32::NAN);
        let mut t = Telemetry {
            seq: seq.to_string(),
            quat: None,
            pressure: f32::NAN,
            temp: f32::NAN,
            lat: f32::NAN,
            lon: f32::NAN,
            alt: f32::NAN,
            sats: String::new(),
            fix: String::new(),
            cn0: f32::NAN,
            radio: radio.to_string(),
        };
        for tok in data.split_whitespace().skip(1) {
            // Suffixes first so e.g. "99798Pa" isn't read as something else
            if let Some(v) = tok.strip_suffix("dBHz") {
                t.cn0 = num(v);
            } else if let Some(v) = tok.strip_prefix('Q') {
                let xyz: Vec<f32> = v.split('/').map(num).collect();
                if let [x, y, z] = xyz[..]
                    && [x, y, z].iter().all(|c| c.is_finite())
                {
                    // The satellite sends w >= 0, the rest of the unit length
                    let w = (1.0 - x * x - y * y - z * z).max(0.0).sqrt();
                    t.quat = Some([w, x, y, z]);
                }
            } else if let Some(v) = tok.strip_suffix("Pa") {
                t.pressure = num(v);
            } else if let Some(v) = tok.strip_suffix('C') {
                t.temp = num(v);
            } else if let Some(v) = tok.strip_suffix('m') {
                t.alt = num(v);
            } else if let Some((a, b)) = tok.split_once(',') {
                (t.lat, t.lon) = (num(a), num(b));
            } else if let Some(v) = tok.strip_prefix('S') {
                t.sats = v.to_string();
            } else if let Some(v) = tok.strip_prefix('F') {
                t.fix = v.to_string();
            }
        }
        Some(t)
    }

    pub fn has_fix(&self) -> bool {
        self.fix == "1"
    }

    /// The payload's orientation as a rotation matrix (rows) in the web page's model frame:
    /// x west, y up, z north, the payload's front facing +z when level and heading north.
    /// The BNO055's quaternion turns its own axes (x right, y forward, z up when flat) into the
    /// world's (east, north, up); the chip sits upside down in the payload, turned 180° about
    /// its forward axis.
    pub fn attitude(&self) -> Option<[[f32; 3]; 3]> {
        let [w, x, y, z] = self.quat?;
        let r = [
            [1.0 - 2.0 * (y * y + z * z), 2.0 * (x * y - w * z), 2.0 * (x * z + w * y)],
            [2.0 * (x * y + w * z), 1.0 - 2.0 * (x * x + z * z), 2.0 * (y * z - w * x)],
            [2.0 * (x * z - w * y), 2.0 * (y * z + w * x), 1.0 - 2.0 * (x * x + y * y)],
        ];
        // World (east, north, up) to model (west, up, north)
        const WORLD: [[f32; 3]; 3] = [[-1.0, 0.0, 0.0], [0.0, 0.0, 1.0], [0.0, 1.0, 0.0]];
        // Model body axes to the upside-down chip's: model x, y, z are chip x, -z, y
        const BODY: [[f32; 3]; 3] = [[1.0, 0.0, 0.0], [0.0, 0.0, 1.0], [0.0, -1.0, 0.0]];
        Some(mul(&mul(&WORLD, &r), &BODY))
    }

    /// Compass heading of the payload's front (0-360°, clockwise from north), how far its front
    /// points up and how far its right side is down, in degrees: for the table and logs. The
    /// 3D model uses `attitude` itself, which has no jumps.
    pub fn heading_pitch_roll(&self) -> Option<(f32, f32, f32)> {
        let m = self.attitude()?;
        // Front and left (+x) axes in the model frame
        let (front, left) = ([m[0][2], m[1][2], m[2][2]], [m[0][0], m[1][0], m[2][0]]);
        let heading = (-front[0]).atan2(front[2]).to_degrees().rem_euclid(360.0);
        Some((heading, front[1].clamp(-1.0, 1.0).asin().to_degrees(), left[1].clamp(-1.0, 1.0).asin().to_degrees()))
    }

    /// From the receiver's "RSSI -27dBm SNR 15dB".
    pub fn rssi(&self) -> Option<f32> {
        radio_value(&self.radio, "RSSI ", "dBm")
    }

    pub fn snr(&self) -> Option<f32> {
        radio_value(&self.radio, "SNR ", "dB")
    }
}

/// The number between `before` and `after`.
fn radio_value(radio: &str, before: &str, after: &str) -> Option<f32> {
    radio.split(before).nth(1)?.split(after).next()?.trim().parse().ok()
}

fn mul(a: &[[f32; 3]; 3], b: &[[f32; 3]; 3]) -> [[f32; 3]; 3] {
    std::array::from_fn(|i| std::array::from_fn(|j| (0..3).map(|k| a[i][k] * b[k][j]).sum()))
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn parses_line() {
        let t = Telemetry::parse("#014 Q0.0000/0.0000/0.0000 99798Pa 26.1C 50.09921,19.95716 233m S12 F1 38dBHz | RSSI -27dBm SNR 15dB")
            .unwrap();
        assert_eq!((t.seq.as_str(), t.alt, t.pressure, t.lat, t.cn0), ("014", 233.0, 99798.0, 50.09921, 38.0));
        assert_eq!(t.quat, Some([1.0, 0.0, 0.0, 0.0]));
        assert!(t.has_fix());
        assert_eq!((t.rssi(), t.snr()), (Some(-27.0), Some(15.0)));
        assert!(Telemetry::parse("#015 QNaN/NaN/NaN 99798Pa 26.1C 0.0,0.0 0m S0 F0 0dBHz | RSSI -27dBm SNR 15dB").unwrap().quat.is_none());
    }

    /// The chip upside down (turned 180° about its forward y axis) with its front facing north:
    /// the payload hangs level, facing north.
    #[test]
    fn upside_down_chip_means_level_payload() {
        let t = Telemetry { quat: Some([0.0, 0.0, 1.0, 0.0]), ..Telemetry::parse("#0 0Pa | RSSI 0dBm").unwrap() };
        let (h, p, r) = t.heading_pitch_roll().unwrap();
        assert!((h.rem_euclid(360.0) < 0.1 || h > 359.9) && p.abs() < 0.1 && r.abs() < 0.1, "{h} {p} {r}");
        // The same chip turned 90° clockwise seen from above (about world up by -90°): facing east
        let s = std::f32::consts::FRAC_1_SQRT_2;
        let turn = [s, 0.0, 0.0, -s];
        let q = [0.0, 0.0, 1.0, 0.0];
        // turn ⊗ q
        let quat = [
            turn[0] * q[0] - turn[3] * q[3],
            turn[0] * q[1] - turn[3] * q[2],
            turn[0] * q[2] + turn[3] * q[1],
            turn[0] * q[3] + turn[3] * q[0],
        ];
        let t = Telemetry { quat: Some(quat), ..t };
        let (h, p, r) = t.heading_pitch_roll().unwrap();
        assert!((h - 90.0).abs() < 0.1 && p.abs() < 0.1 && r.abs() < 0.1, "{h} {p} {r}");
    }
}
