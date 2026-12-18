# 🦀 MAMBA F405 MK2 V2 — Rust (`no_std`) Flight Control Stack

The `mamba_f405_core` crate is a `#![no_std]` flight control, Edge-AI, and global-connectivity stack written in **Rust**, targeting both embedded microcontrollers (`STM32F405`) and host desktop simulation / GCS binaries (`.exe`).

---

## 📂 Crate Structure (`src/`)

| File | Engineering Role |
| :--- | :--- |
| `src/lib.rs` | `#![no_std]` crate root exporting all flight, AI, and communications modules. |
| `src/biquad.rs` | 2nd-order digital filters (`90 Hz LPF`, `220 Hz Notch`, `70 Hz D-LPF`) in *Transposed Direct Form II*. |
| `src/mahony.rs` | Singularity-free Quaternion **Mahony AHRS** (immune to gimbal lock during `360°` flips). |
| `src/tiny_nn.rs` | Embedded **TinyMLP (`6→12→8→3`)** engine with Lyapunov-safe $\sigma$-modification online adaptation. |
| `src/flight_controller.rs` | `1 kHz` flight controller (`Acro / Angle / Horizon` + `Rate PID` + `AI PID` + `TPA` + `Vbat` + `Airmode`). |
| `src/ai_fault_detector.rs` | `32 ms` rolling-window 4-class fault detector (`Normal`, `PropVibration`, `MotorLoss`, `Collision`). |
| `src/lora_link.rs` | Compact `16-byte` **LoRa** telemetry & command protocol protected by `CRC-16/CCITT`. |
| `src/gps_nmea.rs` | **GPS NMEA (`$GPGGA` / `$GNGGA`)** sentence parser for coordinates, satellites, and altitude. |
| `src/global_link.rs` | `GlobalLinkManager` with automatic failover: **4G LTE $\rightarrow$ Satellite $\rightarrow$ LoRa**. |
| `src/rth_alt_hold.rs` | Autonomous Return-to-Home (**RTH**) and Baro+Accel Altitude Hold (**AltHold**). |
| `src/bin/sim_cli.rs` | `1 kHz` CLI simulator for testing hurricane-level crosswind disturbance rejection. |
| `src/bin/mamba_gcs_pro.rs` | Standalone **`mamba_gcs_pro.exe`** Figma-style Desktop GCS + live Unity UDP bridge (`127.0.0.1:9005`). |

---

## 🧪 Build, Test & Run

```powershell
# Run all 9 unit & disturbance-rejection tests
cargo test

# Run the 1 kHz hurricane CLI simulator
cargo run --bin sim_cli

# Build and launch the standalone Desktop GCS (.exe)
cargo build --release --bin mamba_gcs_pro
.\target\release\mamba_gcs_pro.exe
```
