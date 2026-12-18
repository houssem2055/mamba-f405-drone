use mamba_f405_core::{
    AiFaultDetector, FlightController, FlightMode, ImuData, RcChannels,
};

fn main() {
    let mut fc = FlightController::new(1000.0);
    let mut fault_det = AiFaultDetector::new();

    let rc = RcChannels {
        throttle: 0.55,
        roll_cmd: 0.0,
        pitch_cmd: 0.0,
        yaw_cmd: 0.0,
        flight_mode: FlightMode::Angle,
    };

    let mut roll_rad = 0.0f32;
    let mut p_rate = 0.0f32;
    let dt = 0.001f32;

    println!("============================================================");
    println!("  MAMBA F405 Rust 1kHz 6-DOF + Hurricane + AI Simulator     ");
    println!("============================================================");

    for step in 0..3000 {
        let t = (step as f32) * dt;
        // Inject hurricane crosswind gust between t = 0.5s and t = 2.0s
        let gust_torque = if (0.5..=2.0).contains(&t) { 8.0 } else { 0.0 };

        let imu = ImuData {
            ax: 0.0,
            ay: 9.81 * libm::sinf(roll_rad),
            az: 9.81 * libm::cosf(roll_rad),
            gx: p_rate,
            gy: 0.0,
            gz: 0.0,
        };

        let (motors, att) = fc.update(&rc, &imu, true, true, 16.0, dt);
        let diag = fault_det.update(
            imu.gx, imu.gy, att.roll, att.pitch, imu.ax, imu.ay, imu.az,
            0.0, 0.0, &motors, true,
        );

        let u_roll_pwm = ((motors.m3 + motors.m4) - (motors.m1 + motors.m2)) * 0.5;
        let control_accel = u_roll_pwm * 0.08;
        p_rate += (control_accel + gust_torque - 1.5 * p_rate) * dt;
        roll_rad += p_rate * dt;

        if step % 500 == 0 || step == 2999 {
            println!(
                "t={:.2}s | Roll={:+.2} deg | AI_du={:+.3} | M=[{:.0},{:.0},{:.0},{:.0}] | Fault={:?} (Health={:.2})",
                t, att.roll_deg, att.ai_du[0],
                motors.m1, motors.m2, motors.m3, motors.m4,
                diag.fault_class, diag.health_score
            );
        }
    }
}
