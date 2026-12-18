# 📑 الفهرس الشامل والتفصيلي للمشروع (`INDEX.md`)

## ⚡ أمر واحد لتثبيت وتشغيل النظام بالكامل (Windows PowerShell)

```powershell
powershell -ExecutionPolicy Bypass -File .\install_all.ps1
```

يقوم [install_all.ps1](install_all.ps1) تلقائياً بتثبيت وتجهيز (`Git`, `MinGW64/GCC`, `Rust`, `pyserial`) ثم تشغيل اختبارات **C (13 اختباراً)** و**Rust (9 اختبارات)** وبناء التطبيق التنفيذي **`mamba_gcs_pro.exe`**.

---

## 🗂️ الفهرس التفصيلي لكل ملف ومجلد

### 1. الوثائق والأدلة الرئيسية (Root)
* [README.md](README.md) — الواجهة الرئيسية للمشروع والنتائج البيانية.
* [PROJECT_MASTER_OVERVIEW.md](PROJECT_MASTER_OVERVIEW.md) — الدليل الهيكلي العام ومخطط `Mermaid` للمنظومة.
* [FULL_PROJECT_GUIDE_AR.md](FULL_PROJECT_GUIDE_AR.md) — الشرح العربي الموسع للعتاد والرياضيات والفيرموير.
* [INDEX.md](INDEX.md) — هذا الفهرس التفصيلي وأمر التثبيت الموحد.
* [install_all.ps1](install_all.ps1) — سكريبت التثبيت والتحقق بأمر واحد.
* [build.bat](build.bat) — نظام البناء والاختبار لفيرموير C (`test`, `firmware`, `bench`, `flash`).

### 2. نواة التحكم الحديثة بلغة Rust (`rust_mamba_f405/`)
* [rust_mamba_f405/README.md](rust_mamba_f405/README.md) — دليل حزمة Rust.
* [rust_mamba_f405/Cargo.toml](rust_mamba_f405/Cargo.toml) — إعدادات حزمة `mamba_f405_core` (`#![no_std]`).
* [rust_mamba_f405/src/lib.rs](rust_mamba_f405/src/lib.rs) — تصدير الوحدات.
* [rust_mamba_f405/src/biquad.rs](rust_mamba_f405/src/biquad.rs) — مرشحات `Biquad` (`90 Hz LPF`, `220 Hz Notch`, `70 Hz D-LPF`).
* [rust_mamba_f405/src/mahony.rs](rust_mamba_f405/src/mahony.rs) — مقدّر الزوايا الرباعي `Mahony AHRS`.
* [rust_mamba_f405/src/tiny_nn.rs](rust_mamba_f405/src/tiny_nn.rs) — محرك الشبكة العصبية `TinyMLP` والتكيف المباشر.
* [rust_mamba_f405/src/flight_controller.rs](rust_mamba_f405/src/flight_controller.rs) — متحكم الطيران `AI PID` + مقاومة الأعاصير + `Airmode`.
* [rust_mamba_f405/src/ai_fault_detector.rs](rust_mamba_f405/src/ai_fault_detector.rs) — كاشف الأعطال والتصادم (`32 ms` نافذة دائرية).
* [rust_mamba_f405/src/lora_link.rs](rust_mamba_f405/src/lora_link.rs) — بروتوكول `LoRa` (`CRC-16/CCITT`).
* [rust_mamba_f405/src/gps_nmea.rs](rust_mamba_f405/src/gps_nmea.rs) — محلل الأقمار الصناعية `GPS NMEA ($GPGGA/$GNGGA)`.
* [rust_mamba_f405/src/global_link.rs](rust_mamba_f405/src/global_link.rs) — مدير الاتصال العالمي (`4G LTE -> Satellite -> LoRa`).
* [rust_mamba_f405/src/rth_alt_hold.rs](rust_mamba_f405/src/rth_alt_hold.rs) — العودة التلقائية (`RTH`) وتثبيت الارتفاع (`AltHold`).
* [rust_mamba_f405/src/bin/sim_cli.rs](rust_mamba_f405/src/bin/sim_cli.rs) — محاكي العاصفة `1 kHz` في الطرفية.
* [rust_mamba_f405/src/bin/mamba_gcs_pro.rs](rust_mamba_f405/src/bin/mamba_gcs_pro.rs) — تطبيق سطح المكتب `mamba_gcs_pro.exe` + بث UDP إلى Unity.
* [rust_mamba_f405/tests/flight_tests.rs](rust_mamba_f405/tests/flight_tests.rs) — 9 اختبارات وحدة شاملة.

### 3. الفيرموير المدمج بلغة C (`firmware/` و `arduino_mamba_f405/`)
* `firmware/inc/` و`firmware/src/` — كود `C11` الكامل (`main.c`, `flight_controller.c`, `tiny_nn.c`, `ai_fault_detector.c`, `attitude_mahony.c`, `biquad.c`, `mpu6000.c`, `motors.c`, `rc_receiver.c`, `telemetry.c`, `blackbox.c`, `safety_monitor.c`, `rth_failsafe.c`, `alt_hold.c`, `gps_nav.c`).
* `firmware/bsp/` — ملفات العتاد المباشر لـ `STM32F405RGT6` والربط (`STM32F405RGTx_FLASH.ld`).
* `tests/test_firmware.c` — حزمة اختبارات الوحدة و`6-DOF SIL` (13 اختباراً).

### 4. المحاكاة في MATLAB / Simulink (`matlab/`)
* [matlab/run_all_simulations.m](matlab/run_all_simulations.m) — المشغّل الشامل لـ 7 مراحل (`init_drone_parameters`, `ai_train_and_export`, `drone_simulation`, `lqr_and_bode_analysis`, `build_simulink_model`, `verify_c_vs_matlab_sil`, `run_verification`).
* `matlab/ai_rl_agent_train.m` — تدريب وكيل التعلم المعزز `DDPG` ومقارنة `AI PID` مع `Pure PID`.

### 5. تطبيق الهاتف والمحطة الأرضية (`tools/`)
* [tools/README.md](tools/README.md) — دليل الأدوات.
* [tools/mobile_app.py](tools/mobile_app.py) — تطبيق الهاتف باللمس (`PWA`) على المنفذ `8085`.
* [tools/web_gcs.py](tools/web_gcs.py) — محطة التحكم عبر الويب (Betaflight-style) على المنفذ `8080`.
* [tools/test_serial.py](tools/test_serial.py) و[tools/gcs_dashboard.py](tools/gcs_dashboard.py) — مسجل الرحلة CSV ولوحة المراقبة.

### 6. التصميم 3D والمحاكاة الواقعية (`cad/` و `unity_sim/`)
* [cad/README.md](cad/README.md) — دليل التصاميم ثلاثية الأبعاد.
* [cad/mamba_f405_quad_frame_fusion360.py](cad/mamba_f405_quad_frame_fusion360.py) — الهيكل القياسي `Quad-X 250mm`.
* [cad/mamba_f405_aero_frame_fusion360.py](cad/mamba_f405_aero_frame_fusion360.py) — الهيكل الأيروديناميكي الخفيف + فتحات التبريد + حوامل `4G/Sat/GPS`.
* [unity_sim/README.md](unity_sim/README.md) و[unity_sim/MambaDroneController.cs](unity_sim/MambaDroneController.cs) — محاكاة Unity 3D مع جسر UDP حي (`127.0.0.1:9005`).
