#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum RthState {
    Idle = 0,
    Climb = 1,
    Return = 2,
    Land = 3,
    LandInPlace = 4,
}

#[derive(Debug, Clone, Copy, Default)]
pub struct RthOutput {
    pub active: bool,
    pub state: RthState,
    pub target_pitch_deg: f32,
    pub target_yaw_deg: f32,
    pub target_climb_mps: f32,
    pub dist_to_home_m: f32,
}

impl Default for RthState {
    fn default() -> Self {
        Self::Idle
    }
}

pub struct AltHoldController {
    est_alt_m: f32,
    est_vz_mps: f32,
    pub target_alt_m: f32,
    vz_int: f32,
}

impl AltHoldController {
    pub fn new(initial_alt_m: f32) -> Self {
        Self {
            est_alt_m: initial_alt_m,
            est_vz_mps: 0.0,
            target_alt_m: initial_alt_m,
            vz_int: 0.0,
        }
    }

    pub fn update(&mut self, active: bool, baro_alt_m: f32, az_world_mps2: f32, dt: f32) -> f32 {
        if dt <= 0.0 {
            return 0.0;
        }
        let pred_alt = self.est_alt_m + self.est_vz_mps * dt + 0.5 * az_world_mps2 * dt * dt;
        let pred_vz = self.est_vz_mps + az_world_mps2 * dt;
        let err_alt = baro_alt_m - pred_alt;

        self.est_alt_m = pred_alt + 0.04 * err_alt;
        self.est_vz_mps = pred_vz + 0.02 * (err_alt / dt);

        if !active {
            self.vz_int = 0.0;
            return 0.0;
        }

        let target_vz = (1.2 * (self.target_alt_m - self.est_alt_m)).clamp(-2.5, 2.5);
        let vz_err = target_vz - self.est_vz_mps;
        self.vz_int = (self.vz_int + 0.15 * vz_err * dt).clamp(-0.15, 0.15);
        (0.18 * vz_err + self.vz_int).clamp(-0.25, 0.25)
    }

    pub fn altitude_m(&self) -> f32 {
        self.est_alt_m
    }
}

pub struct RthController {
    home_set: bool,
    home_lat: f64,
    home_lon: f64,
    home_alt: f32,
}

impl Default for RthController {
    fn default() -> Self {
        Self::new()
    }
}

impl RthController {
    pub const fn new() -> Self {
        Self {
            home_set: false,
            home_lat: 0.0,
            home_lon: 0.0,
            home_alt: 0.0,
        }
    }

    pub fn set_home(&mut self, lat_deg: f64, lon_deg: f64, alt_m: f32) {
        self.home_lat = lat_deg;
        self.home_lon = lon_deg;
        self.home_alt = alt_m;
        self.home_set = true;
    }

    pub fn update(&mut self, armed: bool, link_ok: bool, gps_valid: bool, lat_deg: f64, lon_deg: f64, alt_m: f32) -> RthOutput {
        let mut out = RthOutput::default();
        if !armed {
            return out;
        }
        if link_ok && gps_valid && !self.home_set {
            self.set_home(lat_deg, lon_deg, alt_m);
        }
        if link_ok {
            return out;
        }
        out.active = true;
        if !gps_valid || !self.home_set {
            out.state = RthState::LandInPlace;
            out.target_climb_mps = -0.6;
            return out;
        }

        let dlat_m = (self.home_lat - lat_deg) * 111320.0;
        let cos_lat = libm::cos(lat_deg * core::f64::consts::PI / 180.0);
        let dlon_m = (self.home_lon - lon_deg) * 111320.0 * cos_lat;
        let dist_m = libm::sqrt(dlat_m * dlat_m + dlon_m * dlon_m) as f32;
        out.dist_to_home_m = dist_m;

        if dist_m <= 2.5 {
            out.state = RthState::Land;
            out.target_climb_mps = -0.5;
            return out;
        }
        if (alt_m - self.home_alt) < 20.0 {
            out.state = RthState::Climb;
            out.target_climb_mps = 1.5;
            return out;
        }

        out.state = RthState::Return;
        let mut bearing = (libm::atan2(dlon_m, dlat_m) * 180.0 / core::f64::consts::PI) as f32;
        if bearing < 0.0 {
            bearing += 360.0;
        }
        out.target_yaw_deg = bearing;
        out.target_pitch_deg = -(dist_m * 0.4).clamp(3.0, 20.0);
        out
    }
}
