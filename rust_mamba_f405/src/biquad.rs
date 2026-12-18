use core::f32::consts::PI;

#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum BiquadType {
    LowPass,
    Notch,
}

#[derive(Debug, Clone, Copy)]
pub struct BiquadFilter {
    b0: f32,
    b1: f32,
    b2: f32,
    a1: f32,
    a2: f32,
    z1: f32,
    z2: f32,
}

impl BiquadFilter {
    pub fn new(filter_type: BiquadType, mut cutoff_hz: f32, sample_rate_hz: f32, mut q_factor: f32) -> Self {
        if sample_rate_hz <= 0.0 || cutoff_hz <= 0.0 {
            return Self {
                b0: 1.0, b1: 0.0, b2: 0.0, a1: 0.0, a2: 0.0, z1: 0.0, z2: 0.0,
            };
        }

        let nyquist = 0.48 * sample_rate_hz;
        if cutoff_hz > nyquist {
            cutoff_hz = nyquist;
        }
        if q_factor < 0.1 {
            q_factor = 0.70710678;
        }

        let omega = (2.0 * PI * cutoff_hz) / sample_rate_hz;
        let sn = libm::sinf(omega);
        let cs = libm::cosf(omega);
        let alpha = sn / (2.0 * q_factor);

        let (b0, b1, b2, a0, a1, a2) = match filter_type {
            BiquadType::Notch => (
                1.0,
                -2.0 * cs,
                1.0,
                1.0 + alpha,
                -2.0 * cs,
                1.0 - alpha,
            ),
            BiquadType::LowPass => (
                (1.0 - cs) * 0.5,
                1.0 - cs,
                (1.0 - cs) * 0.5,
                1.0 + alpha,
                -2.0 * cs,
                1.0 - alpha,
            ),
        };

        let inv_a0 = 1.0 / a0;
        Self {
            b0: b0 * inv_a0,
            b1: b1 * inv_a0,
            b2: b2 * inv_a0,
            a1: a1 * inv_a0,
            a2: a2 * inv_a0,
            z1: 0.0,
            z2: 0.0,
        }
    }

    pub fn reset(&mut self, initial_value: f32) {
        if initial_value == 0.0 {
            self.z1 = 0.0;
            self.z2 = 0.0;
        } else {
            self.z2 = (self.b2 - self.a2) * initial_value;
            self.z1 = (self.b1 - self.a1) * initial_value + self.z2;
        }
    }

    #[inline]
    pub fn apply(&mut self, input: f32) -> f32 {
        let output = self.b0 * input + self.z1;
        self.z1 = self.b1 * input - self.a1 * output + self.z2;
        self.z2 = self.b2 * input - self.a2 * output;
        output
    }
}
