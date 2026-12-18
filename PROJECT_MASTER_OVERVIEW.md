# 🚁 MAMBA F405 MK2 V2 — Master Project Architecture Overview

> [!NOTE]
> This document provides a unified architectural overview connecting every component of the project: Bare-Metal Embedded C (`C11`), `no_std` Rust Flight Core (`rust_mamba_f405/`), Edge AI (`TinyMLP + DDPG`), Global Connectivity (`4G LTE + Satellite + LoRa + GPS`), Desktop `.exe` & Mobile PWA Ground Stations, `MATLAB/Simulink` & `Unity 3D` simulations, and `Fusion 360` aerodynamic 3D CAD.

---

## 🧭 System Architecture

```mermaid
flowchart TB
    subgraph HARDWARE["Airframe & Avionics (MAMBA F405 MK2 V2)"]
        IMU["MPU6000 / ICM42688-P\n(SPI1 @ 1 kHz)"]
        GPS["GPS NMEA\n(UART4)"]
        LORA["LoRa 915/433MHz\n(UART3)"]
        LTE["4G LTE / Satellite\n(Global Failover)"]
        MOT["4x Brushless Motors\n(PWM 400Hz / DShot600)"]
    end

    subgraph CORE["Flight Control & Edge AI (C11 & Rust no_std)"]
        FILT["Biquad 90Hz LPF + 220Hz Notch"]
        AHRS["Quaternion Mahony AHRS\n(Gimbal-Lock Free)"]
        AIPID["Cascaded P-PID + TinyMLP\n(Lyapunov Online Adaptation)"]
        FAULT["AI 4-Class Fault Detector\n(32ms Rolling Window)"]
        RTH["RTH Failsafe & AltHold"]
    end

    subgraph APPS["Ground Stations & 3D Simulation"]
        EXE["mamba_gcs_pro.exe\n(Figma-Style Desktop GCS)"]
        MOB["tools/mobile_app.py\n(Mobile Pilot PWA)"]
        MATLAB["MATLAB / Simulink\n(6-DOF + LQR + DDPG RL)"]
        UNITY["Unity 3D\n(Live UDP 127.0.0.1:9005)"]
        CAD["Autodesk Fusion 360\n(Aero Carbon Frame + Cooling)"]
    end

    IMU --> FILT --> AHRS --> AIPID --> MOT
    AIPID --> FAULT
    GPS --> RTH --> AIPID
    LORA <--> EXE
    LTE <--> EXE
    EXE -- "UDP 9005" --> UNITY
    MOB <--> CORE
    MATLAB -. "Export Weights & SIL Verify" .-> CORE
```

---

## 🧩 Module Breakdown

| Module | Path | Language / Tool | Summary | Detailed Docs |
| :--- | :--- | :--- | :--- | :--- |
| **Rust Flight Core** | `rust_mamba_f405/` | `Rust (no_std)` | `AI PID`, `Biquad`, `Mahony`, Fault Detector, `LoRa`, `GPS`, `GlobalLink (4G/Sat)`, `RTH/AltHold`, and `mamba_gcs_pro.exe`. | [rust_mamba_f405/README.md](rust_mamba_f405/README.md) |
| **STM32F405 Firmware** | `firmware/` | `C11` | Bare-metal firmware for MAMBA F405 (SPI1, TIM2/3, USART1/6, ADC1, Blackbox). | [README.md](README.md) |
| **MATLAB/Simulink** | `matlab/` | `MATLAB` | `6-DOF` flight simulator, `LQR & Bode`, `TinyMLP` & `DDPG RL` training, and `SIL` verification. | [matlab/run_all_simulations.m](matlab/run_all_simulations.m) |
| **Mobile & Web GCS** | `tools/` | `Python 3` | Touch Mobile Pilot PWA (`mobile_app.py`), Web Configurator (`web_gcs.py`), CSV logger. | [tools/README.md](tools/README.md) |
| **Unity 3D Simulator** | `unity_sim/` | `C# (Unity)` | `6-DOF` rigid-body physics, hurricane wind injection, and live UDP bridge. | [unity_sim/README.md](unity_sim/README.md) |
| **3D Aero CAD** | `cad/` | `Fusion 360 API` | Lightweight `Quad-X 250mm` carbon frame with cooling ducts and `4G/Sat/GPS` mounts. | [cad/README.md](cad/README.md) |
| **Unit & SIL Tests** | `tests/` | `C11 + GCC` | `13` automated unit and `6-DOF SIL` verification suites. | [tests/test_firmware.c](tests/test_firmware.c) |

---

## 🌐 Global Connectivity & Extreme Wind Stability

1. **Multi-Link Global Failover (`GlobalLinkManager`)**:
   - Continuously monitors signal health and automatically fails over without dropping control:
     $$\text{4G LTE Global} \longrightarrow \text{Satellite (Iridium/Starlink)} \longrightarrow \text{LoRa 915/433MHz}$$
2. **Hurricane-Grade Stability (`AI Neuro-Adaptive PID`)**:
   - Combines `Cascaded P-PID` with an online-adapting `TinyMLP (6→12→8→3)` (`1 kHz`) to reject sustained crosswinds and motor asymmetry, paired with `Airmode` dynamic desaturation.

---

## ⚡ Quick Start

```powershell
# 1. One-command full install & verification
powershell -ExecutionPolicy Bypass -File .\install_all.ps1

# 2. Launch Desktop GCS (.exe)
.\rust_mamba_f405\target\release\mamba_gcs_pro.exe

# 3. Launch Mobile Pilot PWA
python tools/mobile_app.py
```

```matlab
% 4. Run all 7 MATLAB/Simulink simulation & verification stages
cd('matlab');
run_all_simulations
```

> [!CAUTION]
> **Bench Safety Rule**: ALWAYS remove all 4 propeller blades before connecting USB, ST-Link, or a LiPo battery!
