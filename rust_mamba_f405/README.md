# 🦀 MAMBA F405 MK2 V2 — نواة التحكم الاحترافية بلغة Rust (`no_std`)

حزمة `mamba_f405_core` هي منظومة طيران متكاملة مكتوبة بلغة **Rust (`#![no_std]`)** لتعمل بكفاءة عالية على المتحكمات الدقيقة (`STM32F405`) وكذلك كمحاكي وتطبيق سطح مكتب (`.exe`) على الحاسوب.

---

## 📂 هيكل الملفات والوحدات (`src/`)

| الملف | الوظيفة الهندسية |
| :--- | :--- |
| `src/lib.rs` | نقطة الدخول الرئيسية للمكتبة وتصدير جميع الوحدات بدون اعتماد على `std`. |
| `src/biquad.rs` | مرشحات رقمية من الدرجة الثانية (`90 Hz LPF`, `220 Hz Notch`, `70 Hz D-LPF`) بصيغة *Transposed Direct Form II*. |
| `src/mahony.rs` | مقدّر الزوايا الرباعي **Quaternion Mahony AHRS** (خالي من *Gimbal Lock* أثناء الشقلبات `360°`). |
| `src/tiny_nn.rs` | محرك الشبكة العصبية المدمجة **TinyMLP (`6→12→8→3`)** مع التكيف المباشر الآمن (*Lyapunov $\sigma$-modification*). |
| `src/flight_controller.rs` | متحكم الطيران `1 kHz` (`Acro / Angle / Horizon` + `Rate PID` + `AI PID` + `TPA` + `Vbat Comp` + `Airmode`). |
| `src/ai_fault_detector.rs` | كاشف الأعطال بالنافذة الدائرية (`32 ms`) لتصنيف: `Normal`, `PropVibration`, `MotorLoss`, `Collision`. |
| `src/lora_link.rs` | بروتوكول اتصال **LoRa** مضغوط (`16 bytes`) محمي بـ `CRC-16/CCITT` للمدى الطويل. |
| `src/gps_nmea.rs` | محلل جمل الأقمار الصناعية **GPS NMEA (`$GPGGA` / `$GNGGA`)** لاستخراج الإحداثيات والارتفاع. |
| `src/global_link.rs` | مدير الاتصال العالمي (`GlobalLinkManager`) مع التحويل التلقائي: **4G LTE $\leftarrow$ Satellite $\leftarrow$ LoRa**. |
| `src/rth_alt_hold.rs` | نظام العودة التلقائية إلى نقطة الإقلاع (**RTH**) وتثبيت الارتفاع (**AltHold**). |
| `src/bin/sim_cli.rs` | محاكي سطر الأوامر `1 kHz` لاختبار الطيران تحت عاصفة رياح قوية. |
| `src/bin/mamba_gcs_pro.rs` | تطبيق سطح المكتب المستقل **`mamba_gcs_pro.exe`** بواجهة Figma-style + بث UDP حي لـ Unity. |

---

## 🧪 تشغيل الاختبارات والتطبيق التنفيذي

```powershell
# تشغيل جميع اختبارات الوحدة (9 اختبارات)
cargo test

# تشغيل محاكي العاصفة في الطرفية
cargo run --bin sim_cli

# بناء وتشغيل تطبيق سطح المكتب الاحترافي (.exe)
cargo build --release --bin mamba_gcs_pro
.\target\release\mamba_gcs_pro.exe
```
