# 📐 3D Mechanical CAD — Autodesk Fusion 360 (`cad/`)

This directory contains **Autodesk Fusion 360 Python API** scripts that procedurally generate **250mm Quad-X** carbon-fiber airframes tailored for the **MAMBA F405 MK2 V2** (`30.5 × 30.5 mm` stack).

---

## 📂 Available Designs

### 1. [mamba_f405_quad_frame_fusion360.py](mamba_f405_quad_frame_fusion360.py) (Standard Structural Frame)
* `4.0 mm` carbon-fiber bottom plate with `250 mm` Quad-X arms.
* `30.5 × 30.5 mm` (`M3`) flight controller stack mounting holes.
* `16 × 19 mm` brushless motor mounts with `8 mm` center shaft clearances.
* `4x 25 mm` aluminum standoffs, `2.0 mm` top plate, and a `35 mm` rear GPS/LoRa mast.

### 2. [mamba_f405_aero_frame_fusion360.py](mamba_f405_aero_frame_fusion360.py) (Ultra-Lightweight Aerodynamic Frame)
* `3.5 mm` lightweight carbon base plate with tapered arms to minimize weight and aerodynamic drag.
* Mid-span weight-reduction truss cutouts along each arm.
* Lofted low-drag streamlined canopy (`Aero_Canopy_LowDrag`).
* **Cooling Air Intake Slots** integrated into the canopy to cool the `STM32F405` MCU and `4G LTE` modem.
* Dual global antenna mount for **4G LTE SMA** and **Satellite / GPS**.

---

## 🚀 How to Run in Fusion 360
1. Open **Autodesk Fusion 360**.
2. Press `Shift + S` to open **Scripts and Add-Ins**.
3. Click `+` next to **My Scripts** and select the `cad/` folder.
4. Select the script and click **Run** to generate the 3D assembly.
