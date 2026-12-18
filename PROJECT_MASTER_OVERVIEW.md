# 🚁 MAMBA F405 MK2 V2 — الدليل الشامل والهيكلي للمنظومة الكاملة

> [!NOTE]
> هذا المستند هو **المرجع العام والأنيق** الذي يربط جميع مكونات المشروع في مكان واحد: الفيرموير المدمج (`C11`)، نواة التحكم الحديثة (`Rust no_std`)، الذكاء الاصطناعي (`TinyMLP + DDPG`)، الاتصال العالمي (`4G LTE + Satellite + LoRa + GPS`)، تطبيق سطح المكتب (`.exe`) وتطبيق الهاتف (`PWA`)، محاكاة `MATLAB/Simulink` و`Unity 3D`، والتصميم الميكانيكي الأيروديناميكي في `Fusion 360`.

---

## 🧭 المعمارية العامة للنظام (System Architecture)

```mermaid
flowchart TB
    subgraph HARDWARE["العتاد والطائرة (MAMBA F405 MK2 V2)"]
        IMU["MPU6000 / ICM42688-P\n(SPI1 @ 1 kHz)"]
        GPS["GPS NMEA\n(UART4)"]
        LORA["LoRa 915/433MHz\n(UART3)"]
        LTE["4G LTE / Satellite\n(Global Failover)"]
        MOT["4x Brushless Motors\n(PWM 400Hz / DShot600)"]
    end

    subgraph CORE["نواة التحكم والذكاء الاصطناعي (C11 & Rust no_std)"]
        FILT["Biquad 90Hz LPF + 220Hz Notch"]
        AHRS["Quaternion Mahony AHRS\n(بدون Gimbal Lock)"]
        AIPID["Cascaded P-PID + TinyMLP\n(Lyapunov Online Adaptation)"]
        FAULT["AI 4-Class Fault Detector\n(32ms Rolling Window)"]
        RTH["RTH Failsafe & AltHold"]
    end

    subgraph APPS["المحطات الأرضية والمحاكاة"]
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
    MATLAB -. "تصدير الأوزان والتحقق SIL" .-> CORE
```

---

## 🧩 مكونات المشروع بالتفصيل

| المكون | المسار | اللغة / الأداة | الوصف المختصر | التوثيق المفصل |
| :--- | :--- | :--- | :--- | :--- |
| **نواة Rust الاحترافية** | `rust_mamba_f405/` | `Rust (no_std)` | متحكم `AI PID`، `Biquad`، `Mahony`، كاشف الأعطال، `LoRa`، `GPS`، `GlobalLink (4G/Sat)`، `RTH/AltHold`، وتطبيق `mamba_gcs_pro.exe`. | [rust_mamba_f405/README.md](rust_mamba_f405/README.md) |
| **فيرموير STM32F405** | `firmware/` | `C11` | فيرموير Bare-Metal لبطاقة MAMBA F405 (SPI1, TIM2/3, USART1/6, ADC1, Blackbox). | [FULL_PROJECT_GUIDE_AR.md](FULL_PROJECT_GUIDE_AR.md) |
| **محاكاة MATLAB/Simulink** | `matlab/` | `MATLAB` | محاكاة `6-DOF`، تحليل `LQR & Bode`، تدريب `TinyMLP` و`DDPG RL`، والتحقق `SIL`. | [matlab/run_all_simulations.m](matlab/run_all_simulations.m) |
| **تطبيق الهاتف والمحطة** | `tools/` | `Python 3` | تطبيق الهاتف باللمس `mobile_app.py` (PWA)، محطة الويب `web_gcs.py`، ومسجل CSV. | [tools/README.md](tools/README.md) |
| **محاكاة Unity 3D** | `unity_sim/` | `C# (Unity)` | محرك فيزياء `6-DOF` مع رياح الأعاصير وجسر `UDP` حي مع Rust. | [unity_sim/README.md](unity_sim/README.md) |
| **التصميم الهندسي 3D** | `cad/` | `Fusion 360 API` | هيكل `Quad-X 250mm` كربوني أيروديناميكي خفيف مع فتحات تبريد وحوامل هوائيات `4G/Sat/GPS`. | [cad/README.md](cad/README.md) |
| **الاختبارات التلقائية** | `tests/` | `C11 + GCC` | `13` حزمة اختبار وحدة ومحاكاة `SIL` كاملة. | [tests/test_firmware.c](tests/test_firmware.c) |

---

## 🌐 منظومة الاتصال العالمية ومقاومة الأعاصير

1. **التحويل التلقائي للروابط (`GlobalLinkManager`)**:
   - يراقب جودة الإشارة باستمرار ويبدّل تلقائياً دون انقطاع:
     $$\text{4G LTE Global} \longrightarrow \text{Satellite (Iridium/Starlink)} \longrightarrow \text{LoRa 915/433MHz}$$
2. **الاستقرار تحت الأعاصير (`AI Neuro-Adaptive PID`)**:
   - يجمع بين `Cascaded P-PID` وشبكة `TinyMLP (6→12→8→3)` التي تتكيف في الوقت الحقيقي (`1 kHz`) لتعويض عزم الرياح العنيفة وأعطال المحركات، مع `Airmode` لمنع فقدان التحكم عند أطراف الخانق.

---

## ⚡ أوامر التشغيل السريع

```powershell
# 1. تشغيل جميع اختبارات Rust (9 اختبارات) وبناء تطبيق سطح المكتب (.exe)
cd rust_mamba_f405
cargo test
cargo build --release --bin mamba_gcs_pro
.\target\release\mamba_gcs_pro.exe

# 2. تشغيل اختبارات فيرموير C (13 اختبار)
.\build.bat test

# 3. تشغيل تطبيق الهاتف (PWA)
python tools/mobile_app.py
```

```matlab
% 4. تشغيل جميع محاكيات MATLAB وSimulink والتحقق (7 مراحل)
cd('matlab');
run_all_simulations
```

> [!CAUTION]
> **قاعدة السلامة الأساسية**: انزع المراوح الأربعة دائماً قبل توصيل البطارية أو كابل USB أو الـ ST-Link على طاولة العمل!
