# 🔌 MAMBA F405 MK2 V2 — Custom Carrier PCB (`pcb/`)

A **36 × 36 mm** 2-layer KiCad PCB ([mamba_f405_carrier.kicad_pcb](mamba_f405_carrier.kicad_pcb)) designed with standard **30.5 × 30.5 mm (M3)** stack mounting holes for the **MAMBA F405 MK2 V2** flight controller.

## 📋 Connectors & Pinout (Matched with `firmware/inc/config.h`)

| Reference | Function | Pins / Signals |
| :--- | :--- | :--- |
| **Mounting Holes** | Stack Mount | 4× `3.2 mm` (`M3`) at `(2.75, 2.75)`, `(33.25, 2.75)`, `(2.75, 33.25)`, `(33.25, 33.25)` |
| **J2_CRSF** | CRSF Receiver (`UART1`) | `+5V`, `GND`, `PA9 (TX1)`, `PA10 (RX1)` |
| **J3_LORA** | LoRa Telemetry (`UART3`) | `+3V3`, `GND`, `PB10 (TX3)`, `PB11 (RX3)` |
| **J4_GPS** | GPS NMEA (`UART4`) | `+5V`, `GND`, `PA0 (TX4)`, `PA1 (RX4)` |
| **J5_ESC** | 4-in-1 ESC & Motors | `VBAT`, `GND`, `M1 (PB0)`, `M2 (PB1)`, `M3 (PA3)`, `M4 (PA2)` |
| **R1_10K / R2_1K** | `11:1` VBAT Divider | `VBAT` $\rightarrow$ `ADC1_IN10 (PC0)` $\rightarrow$ `GND` |

## 🛠️ Viewing & Manufacturing
* **Interactive 2D View**: Opened in the Antigravity **CAD Viewport** (`gemcad_viewer_file`).
* **KiCad**: Open `pcb/mamba_f405_carrier.kicad_pcb` in KiCad 8+ to run `kicad-cli pcb drc` and export Gerbers/STEP for fabrication (JLCPCB / PCBWay).
