use mamba_f405_core::{
    AiFaultClass, AiFaultDetector, AltHoldController, BiquadFilter, BiquadType, FlightController,
    FlightMode, GlobalLinkManager, GpsNmeaParser, ImuData, LinkHealth, LinkTransport, LoraLink,
    LoraTelemetryPayload, MahonyAhrs, MotorOutputs, RcChannels, RthController, RthState,
};

#[test]
fn test_biquad_lowpass_dc_gain() {
    let mut lpf = BiquadFilter::new(BiquadType::LowPass, 90.0, 1000.0, 0.70710678);
    let mut out = 0.0;
    for _ in 0..200 {
        out = lpf.apply(1.0);
    }
    assert!((out - 1.0).abs() < 1e-4, "LPF DC gain should converge to 1.0, got {out}");
}

#[test]
fn test_mahony_level_hover() {
    let mut ahrs = MahonyAhrs::new(2.5, 0.05);
    let mut roll = 0.0;
    let mut pitch = 0.0;
    for _ in 0..100 {
        let (r, p, _) = ahrs.update(0.0, 0.0, 0.0, 0.0, 0.0, 9.81, 0.001);
        roll = r;
        pitch = p;
    }
    assert!(roll.abs() < 1e-3 && pitch.abs() < 1e-3);
}

#[test]
fn test_flight_controller_ai_pid_armed_and_disarmed() {
    let mut fc = FlightController::new(1000.0);
    let imu = ImuData {
        ax: 0.0, ay: 0.0, az: 9.81,
        gx: 0.0, gy: 0.0, gz: 0.0,
    };
    let rc_disarmed = RcChannels {
        throttle: 0.5,
        roll_cmd: 0.0,
        pitch_cmd: 0.0,
        yaw_cmd: 0.0,
        flight_mode: FlightMode::Angle,
    };

    let (m_disarmed, _) = fc.update(&rc_disarmed, &imu, false, true, 16.0, 0.001);
    assert_eq!(m_disarmed.m1, 1000.0);
    assert_eq!(m_disarmed.m4, 1000.0);

    let rc_armed = RcChannels {
        throttle: 0.35,
        roll_cmd: 0.1,
        pitch_cmd: 0.0,
        yaw_cmd: 0.0,
        flight_mode: FlightMode::Angle,
    };
    let (m_armed, att) = fc.update(&rc_armed, &imu, true, true, 16.0, 0.001);
    assert!(m_armed.m1 >= 1060.0 && m_armed.m1 <= 2000.0);
    assert!(m_armed.m3 > m_armed.m1, "Positive roll_cmd should increase left motors (m3/m4)");
    assert!(att.ai_du[0].abs() <= 0.18);
}

#[test]
fn test_ai_fault_detector_collision() {
    let mut det = AiFaultDetector::new();
    let motors = MotorOutputs { m1: 1200.0, m2: 1200.0, m3: 1200.0, m4: 1200.0 };
    let mut diag = det.update(0.0, 0.0, 0.0, 0.0, 0.0, 0.0, 9.81, 0.0, 0.0, &motors, true);
    for _ in 0..40 {
        diag = det.update(0.0, 0.0, 0.0, 0.0, 0.0, 0.0, 45.0, 0.0, 0.0, &motors, true);
    }
    assert_eq!(diag.fault_class, AiFaultClass::Collision);
    assert!(diag.health_score < 0.5);
}

#[test]
fn test_hurricane_disturbance_rejection() {
    let mut fc = FlightController::new(1000.0);
    let rc = RcChannels {
        throttle: 0.55,
        roll_cmd: 0.0,
        pitch_cmd: 0.0,
        yaw_cmd: 0.0,
        flight_mode: FlightMode::Angle,
    };

    let mut roll_rad = 0.25f32; // Initial 14.3 deg gust hit
    let mut p_rate = 1.2f32;    // Strong roll rate disturbance
    let dt = 0.001f32;
    let mut att = mamba_f405_core::Attitude::default();

    for _ in 0..1500 {
        let imu = ImuData {
            ax: 0.0,
            ay: 9.81 * libm::sinf(roll_rad),
            az: 9.81 * libm::cosf(roll_rad),
            gx: p_rate,
            gy: 0.0,
            gz: 0.0,
        };
        let (motors, new_att) = fc.update(&rc, &imu, true, true, 16.0, dt);
        att = new_att;

        // Simple rigid-body roll plant + sustained hurricane gust torque
        let u_roll_pwm = ((motors.m3 + motors.m4) - (motors.m1 + motors.m2)) * 0.5;
        let control_accel = u_roll_pwm * 0.08;
        let hurricane_gust = 8.0; // Sustained crosswind torque
        p_rate += (control_accel + hurricane_gust - 1.5 * p_rate) * dt;
        roll_rad += p_rate * dt;
    }

    assert!(
        att.roll_deg.abs() < 3.0,
        "Drone should stabilize near level under hurricane gust, got {} deg",
        att.roll_deg
    );
}

#[test]
fn test_lora_encode_decode_and_crc() {
    let mut link = LoraLink::new();
    let tlm = LoraTelemetryPayload {
        roll_cdeg: 1250,
        pitch_cdeg: -430,
        yaw_cdeg: 9000,
        vbat_mv: 15800,
        armed: true,
        health_pct: 98,
    };
    let mut frame = [0u8; 16];
    let len = LoraLink::encode_telemetry(1, &tlm, &mut frame);
    assert_eq!(len, 16);

    let mut decoded = None;
    for &b in &frame {
        decoded = link.process_telemetry_byte(b);
    }
    assert_eq!(decoded, Some(tlm));
    assert_eq!(link.rx_valid_packets, 1);
    assert_eq!(link.rx_crc_errors, 0);
}

#[test]
fn test_gps_nmea_gga_parser() {
    let mut gps = GpsNmeaParser::new();
    let nmea = b"$GPGGA,123519,3645.0000,N,00303.0000,E,1,09,0.9,54.2,M,46.9,M,,*47\r\n";
    let mut fix = None;
    for &b in nmea {
        if let Some(f) = gps.process_byte(b) {
            fix = Some(f);
        }
    }
    let f = fix.expect("Should parse valid GGA sentence");
    assert!(f.fix_valid);
    assert_eq!(f.satellites, 9);
    assert!((f.lat_deg - 36.75).abs() < 1e-4);
    assert!((f.lon_deg - 3.05).abs() < 1e-4);
    assert!((f.alt_m - 54.2).abs() < 0.1);
}

#[test]
fn test_global_link_4g_sat_lora_failover() {
    let mut mgr = GlobalLinkManager::new(1500);
    let h_4g = LinkHealth { lte_4g_ok: true, lte_rssi_dbm: -75, sat_ok: true, sat_latency_ms: 480, lora_ok: true, lora_rssi_dbm: -62 };
    assert_eq!(mgr.select_best_link(&h_4g, 100), LinkTransport::Lte4G);

    let h_sat = LinkHealth { lte_4g_ok: false, lte_rssi_dbm: -120, sat_ok: true, sat_latency_ms: 480, lora_ok: true, lora_rssi_dbm: -62 };
    assert_eq!(mgr.select_best_link(&h_sat, 200), LinkTransport::Satellite);

    let h_lora = LinkHealth { lte_4g_ok: false, lte_rssi_dbm: -120, sat_ok: false, sat_latency_ms: 0, lora_ok: true, lora_rssi_dbm: -70 };
    assert_eq!(mgr.select_best_link(&h_lora, 300), LinkTransport::LoRa);
}

#[test]
fn test_rth_and_alt_hold_controllers() {
    let mut alt = AltHoldController::new(10.0);
    alt.target_alt_m = 15.0;
    let delta = alt.update(true, 10.0, 0.0, 0.01);
    assert!(delta > 0.0, "AltHold should command positive throttle to climb");

    let mut rth = RthController::new();
    let _ = rth.update(true, true, true, 36.75, 3.05, 10.0); // Set home
    let out = rth.update(true, false, true, 36.751, 3.051, 35.0);
    assert!(out.active);
    assert_eq!(out.state, RthState::Return);
    assert!(out.dist_to_home_m > 50.0);
}
