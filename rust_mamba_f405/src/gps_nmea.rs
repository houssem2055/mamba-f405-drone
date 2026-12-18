#[derive(Debug, Clone, Copy, Default, PartialEq)]
pub struct GpsFix {
    pub fix_valid: bool,
    pub satellites: u8,
    pub lat_deg: f64,
    pub lon_deg: f64,
    pub alt_m: f32,
}

pub struct GpsNmeaParser {
    buf: [u8; 128],
    idx: usize,
}

impl Default for GpsNmeaParser {
    fn default() -> Self {
        Self::new()
    }
}

impl GpsNmeaParser {
    pub const fn new() -> Self {
        Self {
            buf: [0; 128],
            idx: 0,
        }
    }

    pub fn process_byte(&mut self, byte: u8) -> Option<GpsFix> {
        if byte == b'$' {
            self.idx = 0;
        }
        if byte == b'\r' || byte == b'\n' {
            if self.idx > 6 {
                let len = self.idx;
                self.idx = 0;
                if self.buf[..len].starts_with(b"$GPGGA,") || self.buf[..len].starts_with(b"$GNGGA,") {
                    return Self::parse_gga(&self.buf[..len]);
                }
            }
            self.idx = 0;
            return None;
        }
        if self.idx < self.buf.len() {
            self.buf[self.idx] = byte;
            self.idx += 1;
        } else {
            self.idx = 0;
        }
        None
    }

    fn parse_gga(line: &[u8]) -> Option<GpsFix> {
        let s = core::str::from_utf8(line).ok()?;
        let mut fields = [""; 15];
        let mut n = 0;
        for part in s.split([',', '*']) {
            if n < fields.len() {
                fields[n] = part;
                n += 1;
            }
        }
        if n < 10 {
            return None;
        }
        let fix: u8 = fields[6].parse().unwrap_or(0);
        let sats: u8 = fields[7].parse().unwrap_or(0);
        let fix_valid = fix > 0 && sats >= 4;
        let (lat_deg, lon_deg, alt_m) = if fix_valid {
            (
                Self::nmea_to_deg(fields[2], fields[3].as_bytes().first().copied().unwrap_or(b'N')),
                Self::nmea_to_deg(fields[4], fields[5].as_bytes().first().copied().unwrap_or(b'E')),
                fields[9].parse::<f32>().unwrap_or(0.0),
            )
        } else {
            (0.0, 0.0, 0.0)
        };
        Some(GpsFix {
            fix_valid,
            satellites: sats,
            lat_deg,
            lon_deg,
            alt_m,
        })
    }

    fn nmea_to_deg(coord: &str, hemi: u8) -> f64 {
        let raw: f64 = coord.parse().unwrap_or(0.0);
        let deg = (raw / 100.0) as i32;
        let mins = raw - (deg as f64) * 100.0;
        let mut res = (deg as f64) + mins / 60.0;
        if hemi == b'S' || hemi == b'W' {
            res = -res;
        }
        res
    }
}
