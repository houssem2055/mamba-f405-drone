use crate::flight_controller::MotorOutputs;

pub const AI_WINDOW_SIZE: usize = 32;

#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum AiFaultClass {
    Normal = 0,
    PropVibration = 1,
    MotorLoss = 2,
    Collision = 3,
}

#[derive(Debug, Clone, Copy)]
pub struct AiDiagnostics {
    pub fault_class: AiFaultClass,
    pub health_score: f32,
    pub feat_gyro_jitter: f32,
    pub feat_accel_dev: f32,
    pub feat_motor_asym: f32,
    pub feat_rate_err: f32,
    pub feat_peak_g: f32,
}

impl Default for AiDiagnostics {
    fn default() -> Self {
        Self {
            fault_class: AiFaultClass::Normal,
            health_score: 1.0,
            feat_gyro_jitter: 0.0,
            feat_accel_dev: 0.0,
            feat_motor_asym: 0.0,
            feat_rate_err: 0.0,
            feat_peak_g: 1.0,
        }
    }
}

pub struct AiFaultDetector {
    vib_buf: [f32; AI_WINDOW_SIZE],
    acc_dev_buf: [f32; AI_WINDOW_SIZE],
    asym_buf: [f32; AI_WINDOW_SIZE],
    rerr_buf: [f32; AI_WINDOW_SIZE],
    acc_mag_buf: [f32; AI_WINDOW_SIZE],
    win_idx: usize,
    win_count: usize,
    last_diag: AiDiagnostics,
}

impl Default for AiFaultDetector {
    fn default() -> Self {
        Self::new()
    }
}

impl AiFaultDetector {
    pub fn new() -> Self {
        Self {
            vib_buf: [0.0; AI_WINDOW_SIZE],
            acc_dev_buf: [0.0; AI_WINDOW_SIZE],
            asym_buf: [0.0; AI_WINDOW_SIZE],
            rerr_buf: [0.0; AI_WINDOW_SIZE],
            acc_mag_buf: [0.0; AI_WINDOW_SIZE],
            win_idx: 0,
            win_count: 0,
            last_diag: AiDiagnostics::default(),
        }
    }

    #[allow(clippy::too_many_arguments)]
    pub fn update(
        &mut self,
        gx_raw: f32,
        gy_raw: f32,
        gx_filt: f32,
        gy_filt: f32,
        ax: f32,
        ay: f32,
        az: f32,
        err_p: f32,
        err_q: f32,
        motors: &MotorOutputs,
        is_armed: bool,
    ) -> AiDiagnostics {
        let dvx = gx_raw - gx_filt;
        let dvy = gy_raw - gy_filt;
        let vib_sq = dvx * dvx + dvy * dvy;

        let acc_mag = libm::sqrtf(ax * ax + ay * ay + az * az);
        let acc_dev = libm::fabsf(acc_mag - 9.81);

        let asym = if is_armed {
            let roll_asym = libm::fabsf((motors.m1 + motors.m2) - (motors.m3 + motors.m4));
            let pitch_asym = libm::fabsf((motors.m1 + motors.m3) - (motors.m2 + motors.m4));
            0.5 * (roll_asym + pitch_asym)
        } else {
            0.0
        };

        let rerr_sq = err_p * err_p + err_q * err_q;

        self.vib_buf[self.win_idx] = vib_sq;
        self.acc_dev_buf[self.win_idx] = acc_dev;
        self.asym_buf[self.win_idx] = asym;
        self.rerr_buf[self.win_idx] = rerr_sq;
        self.acc_mag_buf[self.win_idx] = acc_mag;

        self.win_idx = (self.win_idx + 1) % AI_WINDOW_SIZE;
        if self.win_count < AI_WINDOW_SIZE {
            self.win_count += 1;
        }

        if self.win_count == AI_WINDOW_SIZE && (self.win_idx % 10) == 0 {
            let mut sum_vib = 0.0;
            let mut sum_adev = 0.0;
            let mut sum_asym = 0.0;
            let mut sum_rerr = 0.0;
            let mut peak_g = 0.0f32;

            for i in 0..AI_WINDOW_SIZE {
                sum_vib += self.vib_buf[i];
                sum_adev += self.acc_dev_buf[i];
                sum_asym += self.asym_buf[i];
                sum_rerr += self.rerr_buf[i];
                if self.acc_mag_buf[i] > peak_g {
                    peak_g = self.acc_mag_buf[i];
                }
            }

            let inv_n = 1.0 / (AI_WINDOW_SIZE as f32);
            let jitter = libm::sqrtf(sum_vib * inv_n);
            let accel_dev = sum_adev * inv_n;
            let motor_asym = sum_asym * inv_n;
            let rate_err = libm::sqrtf(sum_rerr * inv_n);
            let peak_g_norm = peak_g / 9.81;

            let (fault_class, health_score) = if peak_g_norm > 3.5 || accel_dev > 12.0 {
                (AiFaultClass::Collision, 0.10)
            } else if motor_asym > 180.0 && rate_err > 0.8 {
                (AiFaultClass::MotorLoss, 0.25)
            } else if jitter > 0.65 {
                (AiFaultClass::PropVibration, 0.55)
            } else {
                (AiFaultClass::Normal, 1.0)
            };

            self.last_diag = AiDiagnostics {
                fault_class,
                health_score,
                feat_gyro_jitter: jitter,
                feat_accel_dev: accel_dev,
                feat_motor_asym: motor_asym,
                feat_rate_err: rate_err,
                feat_peak_g: peak_g_norm,
            };
        }

        self.last_diag
    }
}
