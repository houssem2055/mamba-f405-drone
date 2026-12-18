pub const TINYNN_MAX_IN: usize = 8;
pub const TINYNN_MAX_H1: usize = 16;
pub const TINYNN_MAX_H2: usize = 12;
pub const TINYNN_MAX_OUT: usize = 4;

#[derive(Debug, Clone)]
pub struct TinyNnModel {
    pub n_in: usize,
    pub n_h1: usize,
    pub n_h2: usize,
    pub n_out: usize,
    pub online_adapt_enabled: bool,
    pub in_mean: [f32; TINYNN_MAX_IN],
    pub in_inv_std: [f32; TINYNN_MAX_IN],
    pub w1: [f32; TINYNN_MAX_H1 * TINYNN_MAX_IN],
    pub b1: [f32; TINYNN_MAX_H1],
    pub w2: [f32; TINYNN_MAX_H2 * TINYNN_MAX_H1],
    pub b2: [f32; TINYNN_MAX_H2],
    pub w_out_base: [f32; TINYNN_MAX_OUT * TINYNN_MAX_H2],
    pub w_out_live: [f32; TINYNN_MAX_OUT * TINYNN_MAX_H2],
    pub b_out: [f32; TINYNN_MAX_OUT],
    last_features: [f32; TINYNN_MAX_H2],
}

impl TinyNnModel {
    pub fn new(n_in: usize, n_h1: usize, n_h2: usize, n_out: usize, online_adapt_enabled: bool) -> Self {
        Self {
            n_in: n_in.min(TINYNN_MAX_IN),
            n_h1: n_h1.min(TINYNN_MAX_H1),
            n_h2: n_h2.min(TINYNN_MAX_H2),
            n_out: n_out.min(TINYNN_MAX_OUT),
            online_adapt_enabled,
            in_mean: [0.0; TINYNN_MAX_IN],
            in_inv_std: [1.0; TINYNN_MAX_IN],
            w1: [0.0; TINYNN_MAX_H1 * TINYNN_MAX_IN],
            b1: [0.0; TINYNN_MAX_H1],
            w2: [0.0; TINYNN_MAX_H2 * TINYNN_MAX_H1],
            b2: [0.0; TINYNN_MAX_H2],
            w_out_base: [0.0; TINYNN_MAX_OUT * TINYNN_MAX_H2],
            w_out_live: [0.0; TINYNN_MAX_OUT * TINYNN_MAX_H2],
            b_out: [0.0; TINYNN_MAX_OUT],
            last_features: [0.0; TINYNN_MAX_H2],
        }
    }

    pub fn reset_live_weights(&mut self) {
        self.w_out_live = self.w_out_base;
        self.last_features = [0.0; TINYNN_MAX_H2];
    }

    /// Initializes balanced non-zero residual weights for immediate online adaptation
    pub fn init_default_weights(&mut self) {
        for j in 0..self.n_h1 {
            for i in 0..self.n_in {
                let sign = if (i + j) % 2 == 0 { 1.0 } else { -1.0 };
                self.w1[j * self.n_in + i] = sign * 0.12;
            }
        }
        for j in 0..self.n_h2 {
            for i in 0..self.n_h1 {
                let sign = if (i + j) % 2 == 0 { 1.0 } else { -1.0 };
                self.w2[j * self.n_h1 + i] = sign * 0.10;
            }
        }
        self.reset_live_weights();
    }

    pub fn forward(&mut self, inputs: &[f32], outputs: &mut [f32]) {
        let mut x_norm = [0.0f32; TINYNN_MAX_IN];
        for i in 0..self.n_in {
            x_norm[i] = ((inputs[i] - self.in_mean[i]) * self.in_inv_std[i]).clamp(-6.0, 6.0);
        }

        let mut h1 = [0.0f32; TINYNN_MAX_H1];
        for j in 0..self.n_h1 {
            let mut sum = self.b1[j];
            let row = j * self.n_in;
            for i in 0..self.n_in {
                sum += self.w1[row + i] * x_norm[i];
            }
            h1[j] = libm::tanhf(sum);
        }

        let mut last_dim = self.n_h1;
        let mut last_h = [0.0f32; TINYNN_MAX_H1];
        last_h[..self.n_h1].copy_from_slice(&h1[..self.n_h1]);

        if self.n_h2 > 0 {
            let mut h2 = [0.0f32; TINYNN_MAX_H2];
            for j in 0..self.n_h2 {
                let mut sum = self.b2[j];
                let row = j * self.n_h1;
                for i in 0..self.n_h1 {
                    sum += self.w2[row + i] * h1[i];
                }
                h2[j] = libm::tanhf(sum);
            }
            last_dim = self.n_h2;
            last_h[..self.n_h2].copy_from_slice(&h2[..self.n_h2]);
        }

        self.last_features[..last_dim].copy_from_slice(&last_h[..last_dim]);

        let w_out = if self.online_adapt_enabled { &self.w_out_live } else { &self.w_out_base };
        for k in 0..self.n_out {
            let mut sum = self.b_out[k];
            let row = k * last_dim;
            for i in 0..last_dim {
                sum += w_out[row + i] * last_h[i];
            }
            outputs[k] = sum;
        }
    }

    pub fn adapt_output(
        &mut self,
        rate_error: &[f32],
        learning_rate: f32,
        leakage_sigma: f32,
        max_delta_weight: f32,
        dt: f32,
    ) {
        if !self.online_adapt_enabled || dt <= 0.0 {
            return;
        }
        let feat_dim = if self.n_h2 > 0 { self.n_h2 } else { self.n_h1 };
        for k in 0..self.n_out {
            let err = rate_error[k].clamp(-4.0, 4.0);
            let offset = k * feat_dim;
            for i in 0..feat_dim {
                let w_base = self.w_out_base[offset + i];
                let w_curr = self.w_out_live[offset + i];
                let feat = self.last_features[i];
                let dw = (learning_rate * err * feat - leakage_sigma * (w_curr - w_base)) * dt;
                self.w_out_live[offset + i] = (w_curr + dw).clamp(w_base - max_delta_weight, w_base + max_delta_weight);
            }
        }
    }
}
