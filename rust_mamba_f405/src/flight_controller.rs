use core::f32::consts::PI;
use crate::{BiquadFilter, BiquadType, MahonyAhrs, TinyNnModel};

const MOTOR_MIN_PWM_US: f32 = 1000.0;
const MOTOR_IDLE_PWM_US: f32 = 1060.0;
const MOTOR_MAX_PWM_US: f32 = 2000.0;
const MIN_THROTTLE_FOR_ARM: f32 = 0.05;
const TPA_BREAKPOINT: f32 = 0.50;
const TPA_RATE: f32 = 0.25;
const VBAT_NOMINAL_4S: f32 = 16.0;

#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum FlightMode {
    Acro = 0,
    Angle = 1,
    Horizon = 2,
}

#[derive(Debug, Clone, Copy, Default)]
pub struct ImuData {
    pub ax: f32,
    pub ay: f32,
    pub az: f32,
    pub gx: f32,
    pub gy: f32,
    pub gz: f32,
}

#[derive(Debug, Clone, Copy)]
pub struct RcChannels {
    pub throttle: f32,
    pub roll_cmd: f32,
    pub pitch_cmd: f32,
    pub yaw_cmd: f32,
    pub flight_mode: FlightMode,
}

#[derive(Debug, Clone, Copy, Default)]
pub struct MotorOutputs {
    pub m1: f32,
    pub m2: f32,
    pub m3: f32,
    pub m4: f32,
}

#[derive(Debug, Clone, Copy, Default)]
pub struct Attitude {
    pub roll: f32,
    pub pitch: f32,
    pub yaw: f32,
    pub roll_deg: f32,
    pub pitch_deg: f32,
    pub yaw_deg: f32,
    pub ai_du: [f32; 3],
}

#[derive(Debug, Clone, Copy)]
pub struct PidGains {
    pub kp_angle: f32,
    pub kp_p: f32, pub ki_p: f32, pub kd_p: f32, pub kf_p: f32,
    pub kp_q: f32, pub ki_q: f32, pub kd_q: f32, pub kf_q: f32,
    pub kp_r: f32, pub ki_r: f32, pub kd_r: f32, pub kf_r: f32,
}

impl Default for PidGains {
    fn default() -> Self {
        Self {
            kp_angle: 6.0,
            kp_p: 0.13, ki_p: 0.05, kd_p: 0.0014, kf_p: 0.0020,
            kp_q: 0.13, ki_q: 0.05, kd_q: 0.0014, kf_q: 0.0020,
            kp_r: 0.50, ki_r: 0.20, kd_r: 0.0000, kf_r: 0.0020,
        }
    }
}

pub struct FlightController {
    pub gains: PidGains,
    pub ai_enabled: bool,
    pub neuro_comp: TinyNnModel,
    ahrs: MahonyAhrs,
    gyro_lpf: [BiquadFilter; 3],
    gyro_notch: [BiquadFilter; 3],
    dterm_lpf: [BiquadFilter; 3],
    i_term: [f32; 3],
    prev_gyro: [f32; 3],
    prev_sp: [f32; 3],
    sp_dot: [f32; 3],
}

impl FlightController {
    pub fn new(loop_freq_hz: f32) -> Self {
        let q_bw = 0.70710678;
        let mut neuro_comp = TinyNnModel::new(6, 12, 8, 3, true);
        neuro_comp.init_default_weights();
        Self {
            gains: PidGains::default(),
            ai_enabled: true,
            neuro_comp,
            ahrs: MahonyAhrs::new(2.5, 0.05),
            gyro_lpf: [BiquadFilter::new(BiquadType::LowPass, 90.0, loop_freq_hz, q_bw); 3],
            gyro_notch: [BiquadFilter::new(BiquadType::Notch, 220.0, loop_freq_hz, 2.5); 3],
            dterm_lpf: [BiquadFilter::new(BiquadType::LowPass, 70.0, loop_freq_hz, q_bw); 3],
            i_term: [0.0; 3],
            prev_gyro: [0.0; 3],
            prev_sp: [0.0; 3],
            sp_dot: [0.0; 3],
        }
    }

    pub fn update(
        &mut self,
        rc: &RcChannels,
        imu: &ImuData,
        is_armed: bool,
        airmode: bool,
        vbat_volts: f32,
        dt: f32,
    ) -> (MotorOutputs, Attitude) {
        let p_meas = self.gyro_notch[0].apply(self.gyro_lpf[0].apply(imu.gx));
        let q_meas = self.gyro_notch[1].apply(self.gyro_lpf[1].apply(imu.gy));
        let r_meas = self.gyro_notch[2].apply(self.gyro_lpf[2].apply(imu.gz));

        let (est_roll, est_pitch, est_yaw) = self.ahrs.update(p_meas, q_meas, r_meas, imu.ax, imu.ay, imu.az, dt);
        let mut att = Attitude {
            roll: est_roll,
            pitch: est_pitch,
            yaw: est_yaw,
            roll_deg: est_roll * (180.0 / PI),
            pitch_deg: est_pitch * (180.0 / PI),
            yaw_deg: est_yaw * (180.0 / PI),
            ai_du: [0.0; 3],
        };

        let throttle_in = rc.throttle.clamp(0.0, 1.0);
        if !is_armed || (throttle_in < MIN_THROTTLE_FOR_ARM && !airmode) {
            self.i_term = [0.0; 3];
            self.prev_gyro = [p_meas, q_meas, r_meas];
            self.prev_sp = [0.0; 3];
            self.sp_dot = [0.0; 3];
            for f in &mut self.dterm_lpf {
                f.reset(0.0);
            }
        }

        if !is_armed {
            return (
                MotorOutputs {
                    m1: MOTOR_MIN_PWM_US,
                    m2: MOTOR_MIN_PWM_US,
                    m3: MOTOR_MIN_PWM_US,
                    m4: MOTOR_MIN_PWM_US,
                },
                att,
            );
        }

        let max_angle = 0.7854;
        let max_rate_rp = 4.5;
        let max_rate_y = 3.5;

        let (err_roll_ang, err_pitch_ang, mut p_des, mut q_des, mut r_des) = match rc.flight_mode {
            FlightMode::Angle => {
                let er = rc.roll_cmd.clamp(-max_angle, max_angle) - est_roll;
                let ep = rc.pitch_cmd.clamp(-max_angle, max_angle) - est_pitch;
                (er, ep, self.gains.kp_angle * er, self.gains.kp_angle * ep, rc.yaw_cmd)
            }
            FlightMode::Horizon => {
                let blend = (libm::fabsf(rc.roll_cmd).max(libm::fabsf(rc.pitch_cmd)) / max_angle).clamp(0.0, 1.0);
                let er = rc.roll_cmd.clamp(-max_angle, max_angle) - est_roll;
                let ep = rc.pitch_cmd.clamp(-max_angle, max_angle) - est_pitch;
                let p_ang = self.gains.kp_angle * er;
                let q_ang = self.gains.kp_angle * ep;
                let p_acro = (rc.roll_cmd / max_angle) * max_rate_rp;
                let q_acro = (rc.pitch_cmd / max_angle) * max_rate_rp;
                (er, ep, (1.0 - blend) * p_ang + blend * p_acro, (1.0 - blend) * q_ang + blend * q_acro, rc.yaw_cmd)
            }
            FlightMode::Acro => (0.0, 0.0, rc.roll_cmd, rc.pitch_cmd, rc.yaw_cmd),
        };

        p_des = p_des.clamp(-max_rate_rp, max_rate_rp);
        q_des = q_des.clamp(-max_rate_rp, max_rate_rp);
        r_des = r_des.clamp(-max_rate_y, max_rate_y);

        let err_p = p_des - p_meas;
        let err_q = q_des - q_meas;
        let err_r = r_des - r_meas;

        let pwm_scale = 800.0;
        let max_i = 120.0 / pwm_scale;
        if throttle_in >= MIN_THROTTLE_FOR_ARM || airmode {
            self.i_term[0] = (self.i_term[0] + self.gains.ki_p * err_p * dt).clamp(-max_i, max_i);
            self.i_term[1] = (self.i_term[1] + self.gains.ki_q * err_q * dt).clamp(-max_i, max_i);
            self.i_term[2] = (self.i_term[2] + self.gains.ki_r * err_r * dt).clamp(-max_i, max_i);
        }

        let d_p = self.dterm_lpf[0].apply(-self.gains.kd_p * (p_meas - self.prev_gyro[0]) / dt);
        let d_q = self.dterm_lpf[1].apply(-self.gains.kd_q * (q_meas - self.prev_gyro[1]) / dt);
        let d_r = self.dterm_lpf[2].apply(-self.gains.kd_r * (r_meas - self.prev_gyro[2]) / dt);
        self.prev_gyro = [p_meas, q_meas, r_meas];

        let sp_alpha = 0.05;
        self.sp_dot[0] += sp_alpha * ((p_des - self.prev_sp[0]) / dt - self.sp_dot[0]);
        self.sp_dot[1] += sp_alpha * ((q_des - self.prev_sp[1]) / dt - self.sp_dot[1]);
        self.sp_dot[2] += sp_alpha * ((r_des - self.prev_sp[2]) / dt - self.sp_dot[2]);
        self.prev_sp = [p_des, q_des, r_des];

        let ff_p = self.gains.kf_p * self.sp_dot[0];
        let ff_q = self.gains.kf_q * self.sp_dot[1];
        let ff_r = self.gains.kf_r * self.sp_dot[2];

        let mut du_ai = [0.0f32; 3];
        if self.ai_enabled {
            let nn_in = [err_roll_ang, err_pitch_ang, err_p, err_q, p_meas, q_meas];
            let mut nn_out = [0.0f32; 3];
            self.neuro_comp.forward(&nn_in, &mut nn_out);
            /* Wider bounded authority for extreme wind/hurricane disturbance rejection */
            du_ai[0] = nn_out[0].clamp(-0.35, 0.35);
            du_ai[1] = nn_out[1].clamp(-0.35, 0.35);
            du_ai[2] = nn_out[2].clamp(-0.25, 0.25);
            if throttle_in >= MIN_THROTTLE_FOR_ARM || airmode {
                /* Fast Lyapunov-safe online adaptation to reject sustained crosswinds */
                self.neuro_comp.adapt_output(&[err_p, err_q, err_r], 0.45, 0.05, 0.65, dt);
            }
        }
        att.ai_du = du_ai;

        let tpa_scale = if throttle_in > TPA_BREAKPOINT {
            1.0 - TPA_RATE * ((throttle_in - TPA_BREAKPOINT) / (1.0 - TPA_BREAKPOINT))
        } else {
            1.0
        };
        let vbat_scale = if (12.0..=17.2).contains(&vbat_volts) {
            (VBAT_NOMINAL_4S / vbat_volts).clamp(0.90, 1.25)
        } else {
            1.0
        };

        let pid_scale = pwm_scale * tpa_scale * vbat_scale;
        let u_roll = (self.gains.kp_p * err_p + d_p + ff_p + du_ai[0]) * pid_scale + self.i_term[0] * pwm_scale * vbat_scale;
        let u_pitch = (self.gains.kp_q * err_q + d_q + ff_q + du_ai[1]) * pid_scale + self.i_term[1] * pwm_scale * vbat_scale;
        let u_yaw = (self.gains.kp_r * err_r + d_r + ff_r + du_ai[2]) * pid_scale + self.i_term[2] * pwm_scale * vbat_scale;

        let base_thrust = MOTOR_IDLE_PWM_US + throttle_in * (MOTOR_MAX_PWM_US - MOTOR_IDLE_PWM_US);
        let mut m1 = base_thrust - u_roll - u_pitch - u_yaw;
        let mut m2 = base_thrust - u_roll + u_pitch + u_yaw;
        let mut m3 = base_thrust + u_roll - u_pitch + u_yaw;
        let mut m4 = base_thrust + u_roll + u_pitch - u_yaw;

        if airmode {
            let mut m_min = m1.min(m2).min(m3.min(m4));
            let mut m_max = m1.max(m2).max(m3.max(m4));
            let range_avail = MOTOR_MAX_PWM_US - MOTOR_IDLE_PWM_US;
            let span = m_max - m_min;
            if span > range_avail && span > 1e-3 {
                let s = range_avail / span;
                m1 = base_thrust + (m1 - base_thrust) * s;
                m2 = base_thrust + (m2 - base_thrust) * s;
                m3 = base_thrust + (m3 - base_thrust) * s;
                m4 = base_thrust + (m4 - base_thrust) * s;
                m_min = m1.min(m2).min(m3.min(m4));
                m_max = m1.max(m2).max(m3.max(m4));
            }
            let shift = if m_max > MOTOR_MAX_PWM_US {
                MOTOR_MAX_PWM_US - m_max
            } else if m_min < MOTOR_IDLE_PWM_US {
                MOTOR_IDLE_PWM_US - m_min
            } else {
                0.0
            };
            m1 += shift; m2 += shift; m3 += shift; m4 += shift;
        }

        (
            MotorOutputs {
                m1: m1.clamp(MOTOR_IDLE_PWM_US, MOTOR_MAX_PWM_US),
                m2: m2.clamp(MOTOR_IDLE_PWM_US, MOTOR_MAX_PWM_US),
                m3: m3.clamp(MOTOR_IDLE_PWM_US, MOTOR_MAX_PWM_US),
                m4: m4.clamp(MOTOR_IDLE_PWM_US, MOTOR_MAX_PWM_US),
            },
            att,
        )
    }
}
