#[derive(Debug, Clone, Copy, PartialEq, Eq)]
#[repr(u8)]
pub enum LoraPacketType {
    Telemetry = 0x01,
    Command = 0x02,
    Ack = 0x03,
}

#[derive(Debug, Clone, Copy, Default, PartialEq)]
pub struct LoraTelemetryPayload {
    pub roll_cdeg: i16,
    pub pitch_cdeg: i16,
    pub yaw_cdeg: i16,
    pub vbat_mv: u16,
    pub armed: bool,
    pub health_pct: u8,
}

#[derive(Debug, Clone, Copy, Default, PartialEq)]
pub struct LoraCommandPayload {
    pub throttle_pct: u8,
    pub roll_cdeg: i16,
    pub pitch_cdeg: i16,
    pub yaw_cdeg: i16,
    pub arm_cmd: bool,
    pub rth_cmd: bool,
}

pub const LORA_MAX_FRAME_LEN: usize = 32;

pub struct LoraLink {
    rx_buf: [u8; LORA_MAX_FRAME_LEN],
    rx_idx: usize,
    expected_len: usize,
    pub rx_valid_packets: u32,
    pub rx_crc_errors: u32,
}

impl Default for LoraLink {
    fn default() -> Self {
        Self::new()
    }
}

impl LoraLink {
    pub const fn new() -> Self {
        Self {
            rx_buf: [0; LORA_MAX_FRAME_LEN],
            rx_idx: 0,
            expected_len: 0,
            rx_valid_packets: 0,
            rx_crc_errors: 0,
        }
    }

    pub fn crc16_ccitt(data: &[u8]) -> u16 {
        let mut crc: u16 = 0xFFFF;
        for &b in data {
            crc ^= (b as u16) << 8;
            for _ in 0..8 {
                if (crc & 0x8000) != 0 {
                    crc = (crc << 1) ^ 0x1021;
                } else {
                    crc <<= 1;
                }
            }
        }
        crc
    }

    /// Encodes a 16-byte LoRa telemetry frame: [0xAA, 0x55, TYPE, LEN, PAYLOAD(10B), CRC16(2B)]
    pub fn encode_telemetry(seq: u8, tlm: &LoraTelemetryPayload, out: &mut [u8; 16]) -> usize {
        out[0] = 0xAA;
        out[1] = 0x55;
        out[2] = LoraPacketType::Telemetry as u8;
        out[3] = 10; // payload length
        out[4] = seq;
        out[5..7].copy_from_slice(&tlm.roll_cdeg.to_le_bytes());
        out[7..9].copy_from_slice(&tlm.pitch_cdeg.to_le_bytes());
        out[9..11].copy_from_slice(&tlm.yaw_cdeg.to_le_bytes());
        out[11..13].copy_from_slice(&tlm.vbat_mv.to_le_bytes());
        out[13] = ((tlm.armed as u8) & 0x01) | ((tlm.health_pct.min(100) & 0x7F) << 1);
        let crc = Self::crc16_ccitt(&out[2..14]);
        out[14..16].copy_from_slice(&crc.to_le_bytes());
        16
    }

    /// Feeds one UART byte from the LoRa module and returns decoded telemetry when a valid frame arrives
    pub fn process_telemetry_byte(&mut self, byte: u8) -> Option<LoraTelemetryPayload> {
        match self.rx_idx {
            0 => {
                if byte == 0xAA {
                    self.rx_buf[0] = byte;
                    self.rx_idx = 1;
                }
            }
            1 => {
                if byte == 0x55 {
                    self.rx_buf[1] = byte;
                    self.rx_idx = 2;
                } else {
                    self.rx_idx = if byte == 0xAA { 1 } else { 0 };
                }
            }
            2 => {
                self.rx_buf[2] = byte;
                self.rx_idx = 3;
            }
            3 => {
                let len = byte as usize;
                if len == 10 && (4 + len + 2) <= LORA_MAX_FRAME_LEN {
                    self.rx_buf[3] = byte;
                    self.expected_len = 4 + len + 2;
                    self.rx_idx = 4;
                } else {
                    self.rx_idx = 0;
                }
            }
            _ => {
                self.rx_buf[self.rx_idx] = byte;
                self.rx_idx += 1;
                if self.rx_idx >= self.expected_len {
                    let end = self.expected_len;
                    self.rx_idx = 0;
                    let calc_crc = Self::crc16_ccitt(&self.rx_buf[2..end - 2]);
                    let rx_crc = u16::from_le_bytes([self.rx_buf[end - 2], self.rx_buf[end - 1]]);
                    if calc_crc == rx_crc && self.rx_buf[2] == LoraPacketType::Telemetry as u8 {
                        self.rx_valid_packets += 1;
                        return Some(LoraTelemetryPayload {
                            roll_cdeg: i16::from_le_bytes([self.rx_buf[5], self.rx_buf[6]]),
                            pitch_cdeg: i16::from_le_bytes([self.rx_buf[7], self.rx_buf[8]]),
                            yaw_cdeg: i16::from_le_bytes([self.rx_buf[9], self.rx_buf[10]]),
                            vbat_mv: u16::from_le_bytes([self.rx_buf[11], self.rx_buf[12]]),
                            armed: (self.rx_buf[13] & 0x01) != 0,
                            health_pct: (self.rx_buf[13] >> 1) & 0x7F,
                        });
                    } else {
                        self.rx_crc_errors += 1;
                    }
                }
            }
        }
        None
    }
}
