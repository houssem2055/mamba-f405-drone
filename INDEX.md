# 📑 Master Project Index (`INDEX.md`)

## ⚡ One-Command Full Installation & Verification (Windows PowerShell)

```powershell
powershell -ExecutionPolicy Bypass -File .\install_all.ps1
```

[install_all.ps1](install_all.ps1) automatically installs and configures (`Git`, `MinGW64/GCC`, `Rust`, `pyserial`), runs all **C (13 test suites)** and **Rust (9 unit tests)**, and builds the standalone **`mamba_gcs_pro.exe`** desktop application.

---

## 🗂️ Detailed Repository Index

### 1. Root Documentation & Build Scripts
* [README.md](README.md) — Main repository overview, verification plots, and quick-start commands.
* [PROJECT_MASTER_OVERVIEW.md](PROJECT_MASTER_OVERVIEW.md) — Architectural overview and Mermaid system diagram.
* [FULL_PROJECT_GUIDE_AR.md](FULL_PROJECT_GUIDE_AR.md) — Extended Arabic reference for hardware, math, and firmware.
* [INDEX.md](INDEX.md) — This detailed index and unified installer guide.
* [install_all.ps1](install_all.ps1) — One-command installer and verifier script.
* [build.bat](build.bat) — C firmware build & test script (`test`, `firmware`, `bench`, `flash`).

### 2. Rust `no_std` Flight Stack & Desktop GCS (`rust_mamba_f405/`)
* [rust_mamba_f405/README.md](rust_mamba_f405/README.md) — Rust crate documentation.
* [rust_mamba_f405/Cargo.toml](rust_mamba_f405/Cargo.toml) — `mamba_f405_core` (`#![no_std]`) manifest.
* [rust_mamba_f405/src/lib.rs](rust_mamba_f405/src/lib.rs) — Library root exports.
* [rust_mamba_f405/src/biquad.rs](rust_mamba_f405/src/biquad.rs) — 2nd-order Biquad filters (`90 Hz LPF`, `220 Hz Notch`, `70 Hz D-LPF`).
* [rust_mamba_f405/src/mahony.rs](rust_mamba_f405/src/mahony.rs) — Singularity-free Quaternion Mahony AHRS.
* [rust_mamba_f405/src/tiny_nn.rs](rust_mamba_f405/src/tiny_nn.rs) — Embedded `TinyMLP` engine with online Lyapunov adaptation.
* [rust_mamba_f405/src/flight_controller.rs](rust_mamba_f405/src/flight_controller.rs) — `1 kHz` AI PID + Hurricane rejection + Airmode mixer.
* [rust_mamba_f405/src/ai_fault_detector.rs](rust_mamba_f405/src/ai_fault_detector.rs) — 4-class rolling-window (`32 ms`) fault & crash detector.
* [rust_mamba_f405/src/lora_link.rs](rust_mamba_f405/src/lora_link.rs) — Compact `16-byte` LoRa protocol with `CRC-16/CCITT`.
* [rust_mamba_f405/src/gps_nmea.rs](rust_mamba_f405/src/gps_nmea.rs) — GPS NMEA (`$GPGGA` / `$GNGGA`) parser.
* [rust_mamba_f405/src/global_link.rs](rust_mamba_f405/src/global_link.rs) — Global multi-link failover manager (`4G LTE -> Satellite -> LoRa`).
* [rust_mamba_f405/src/rth_alt_hold.rs](rust_mamba_f405/src/rth_alt_hold.rs) — Return-to-Home (`RTH`) and Altitude Hold (`AltHold`).
* [rust_mamba_f405/src/bin/sim_cli.rs](rust_mamba_f405/src/bin/sim_cli.rs) — `1 kHz` CLI hurricane & AI simulation runner.
* [rust_mamba_f405/src/bin/mamba_gcs_pro.rs](rust_mamba_f405/src/bin/mamba_gcs_pro.rs) — Standalone `mamba_gcs_pro.exe` Figma-style GCS + Unity UDP bridge.
* [rust_mamba_f405/tests/flight_tests.rs](rust_mamba_f405/tests/flight_tests.rs) — 9 unit and disturbance-rejection tests.

### 3. Embedded C Firmware (`firmware/` & `arduino_mamba_f405/`)
* `firmware/inc/` & `firmware/src/` — Full `C11` flight control stack (`main.c`, `flight_controller.c`, `tiny_nn.c`, `ai_fault_detector.c`, `attitude_mahony.c`, `biquad.c`, `mpu6000.c`, `motors.c`, `rc_receiver.c`, `telemetry.c`, `blackbox.c`, `safety_monitor.c`, `rth_failsafe.c`, `alt_hold.c`, `gps_nav.c`).
* `firmware/bsp/` — Bare-metal STM32F405RGT6 startup, HAL, and linker script (`STM32F405RGTx_FLASH.ld`).
* [tests/test_firmware.c](tests/test_firmware.c) — 13-suite C unit & 6-DOF SIL verification harness.

### 4. MATLAB / Simulink Suite (`matlab/`)
* [matlab/run_all_simulations.m](matlab/run_all_simulations.m) — 7-stage master runner (`init_drone_parameters`, `ai_train_and_export`, `drone_simulation`, `lqr_and_bode_analysis`, `build_simulink_model`, `verify_c_vs_matlab_sil`, `run_verification`).
* [matlab/ai_rl_agent_train.m](matlab/ai_rl_agent_train.m) — DDPG Reinforcement Learning trainer & AI vs PID benchmark.

### 5. Ground Control & Mobile Apps (`tools/`)
* [tools/README.md](tools/README.md) — Ground tools documentation.
* [tools/mobile_app.py](tools/mobile_app.py) — Touch-enabled Mobile Pilot PWA (`http://<PC_IP>:8085`).
* [tools/web_gcs.py](tools/web_gcs.py) — Betaflight-style Web Configurator (`http://127.0.0.1:8080`).
* [tools/test_serial.py](tools/test_serial.py) & [tools/gcs_dashboard.py](tools/gcs_dashboard.py) — CSV telemetry logger & desktop dashboard.

### 6. 3D CAD & Realistic Simulation (`cad/` & `unity_sim/`)
* [cad/README.md](cad/README.md) — Fusion 360 3D CAD documentation.
* [cad/mamba_f405_quad_frame_fusion360.py](cad/mamba_f405_quad_frame_fusion360.py) — Standard `250mm Quad-X` carbon frame assembly.
* [cad/mamba_f405_aero_frame_fusion360.py](cad/mamba_f405_aero_frame_fusion360.py) — Ultra-lightweight aerodynamic frame + cooling ducts + 4G/Sat/GPS mounts.
* [unity_sim/README.md](unity_sim/README.md) & [unity_sim/MambaDroneController.cs](unity_sim/MambaDroneController.cs) — Unity 6-DOF physics + live UDP telemetry bridge (`127.0.0.1:9005`).
