#[derive(Debug, Clone, Copy)]
pub struct MahonyAhrs {
    pub q: [f32; 4],
    ix: f32,
    iy: f32,
    iz: f32,
    kp: f32,
    ki: f32,
    initialized: bool,
}

impl MahonyAhrs {
    pub fn new(kp: f32, ki: f32) -> Self {
        Self {
            q: [1.0, 0.0, 0.0, 0.0],
            ix: 0.0,
            iy: 0.0,
            iz: 0.0,
            kp,
            ki,
            initialized: false,
        }
    }

    pub fn reset_from_accel(&mut self, ax: f32, ay: f32, az: f32) {
        let norm_acc = libm::sqrtf(ax * ax + ay * ay + az * az);
        if !(3.0..=18.0).contains(&norm_acc) {
            self.q = [1.0, 0.0, 0.0, 0.0];
        } else {
            let roll0 = libm::atan2f(ay, az);
            let pitch0 = libm::atan2f(-ax, libm::sqrtf(ay * ay + az * az));
            let cr = libm::cosf(roll0 * 0.5);
            let sr = libm::sinf(roll0 * 0.5);
            let cp = libm::cosf(pitch0 * 0.5);
            let sp = libm::sinf(pitch0 * 0.5);
            self.q = [cr * cp, sr * cp, cr * sp, -sr * sp];
        }
        self.ix = 0.0;
        self.iy = 0.0;
        self.iz = 0.0;
        self.initialized = true;
    }

    pub fn update(&mut self, mut gx: f32, mut gy: f32, mut gz: f32, ax: f32, ay: f32, az: f32, dt: f32) -> (f32, f32, f32) {
        if dt <= 0.0 {
            return (0.0, 0.0, 0.0);
        }
        if !self.initialized {
            self.reset_from_accel(ax, ay, az);
        }

        let [mut q0, mut q1, mut q2, mut q3] = self.q;
        let norm_acc = libm::sqrtf(ax * ax + ay * ay + az * az);
        if norm_acc > 3.0 && norm_acc < 18.0 {
            let inv_norm = 1.0 / norm_acc;
            let (ax_n, ay_n, az_n) = (ax * inv_norm, ay * inv_norm, az * inv_norm);

            let vx = 2.0 * (q1 * q3 - q0 * q2);
            let vy = 2.0 * (q0 * q1 + q2 * q3);
            let vz = q0 * q0 - q1 * q1 - q2 * q2 + q3 * q3;

            let ex = ay_n * vz - az_n * vy;
            let ey = az_n * vx - ax_n * vz;
            let ez = ax_n * vy - ay_n * vx;

            let g_err = libm::fabsf(norm_acc - 9.81) / 9.81;
            let weight = (1.0 - g_err * 1.5).max(0.0);

            if self.ki > 0.0 {
                self.ix += self.ki * weight * ex * dt;
                self.iy += self.ki * weight * ey * dt;
                self.iz += self.ki * weight * ez * dt;
            }

            gx += self.kp * weight * ex + self.ix;
            gy += self.kp * weight * ey + self.iy;
            gz += self.kp * weight * ez + self.iz;
        }

        let half_dt = 0.5 * dt;
        let q0_new = q0 + half_dt * (-q1 * gx - q2 * gy - q3 * gz);
        let q1_new = q1 + half_dt * (q0 * gx + q2 * gz - q3 * gy);
        let q2_new = q2 + half_dt * (q0 * gy - q1 * gz + q3 * gx);
        let q3_new = q3 + half_dt * (q0 * gz + q1 * gy - q2 * gx);

        let q_norm = libm::sqrtf(q0_new * q0_new + q1_new * q1_new + q2_new * q2_new + q3_new * q3_new);
        if q_norm > 1e-8 {
            let inv_q = 1.0 / q_norm;
            q0 = q0_new * inv_q;
            q1 = q1_new * inv_q;
            q2 = q2_new * inv_q;
            q3 = q3_new * inv_q;
        }
        self.q = [q0, q1, q2, q3];

        let roll = libm::atan2f(2.0 * (q0 * q1 + q2 * q3), 1.0 - 2.0 * (q1 * q1 + q2 * q2));
        let pitch = libm::asinf((2.0 * (q0 * q2 - q3 * q1)).clamp(-1.0, 1.0));
        let yaw = libm::atan2f(2.0 * (q0 * q3 + q1 * q2), 1.0 - 2.0 * (q2 * q2 + q3 * q3));
        (roll, pitch, yaw)
    }
}
