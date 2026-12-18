# 🎮 محاكاة الطيران ثلاثية الأبعاد الواقعية — Unity (`unity_sim/`)

يوفر ملف [MambaDroneController.cs](MambaDroneController.cs) محرك فيزياء `6-DOF` متكامل لتمثيل درون **MAMBA F405 MK2 V2** داخل **Unity 3D** مع طريقتين للتشغيل:

---

## ⚙️ أوضاع التشغيل

1. **وضع الفيزياء المستقل (`useExternalUdpTelemetry = false`)**:
   - يحاكي كتلة الدرون (`0.65 kg`)، خلط المحركات الأربعة (`Quad-X`)، دوران المراوح، وهبوط جهد بطارية `4S LiPo`.
   - يدعم حقن رياح وعزم إعصار مباشر (`windForceN`, `windTorqueNm`) من نافذة Inspector.
   - التحكم: `WASD / الأسهم` للميلان، `Space / LeftShift` للخانق، `Q / E` للدوران (`Yaw`).

2. **وضع الربط الحي مع Rust (`useExternalUdpTelemetry = true`)**:
   - يستقبل زوايا الدوران الحية عبر **UDP** على المنفذ `127.0.0.1:9005` مباشرة من تطبيق سطح المكتب `mamba_gcs_pro.exe`.
   - يعرض حركات الـ `AI PID` الحقيقية على المجسم ثلاثي الأبعاد في الوقت الحقيقي.

---

## 🚀 خطوات الإعداد في Unity
1. افتح مشروع **3D (URP)** في Unity Editor.
2. اسحب `MambaDroneController.cs` إلى مجلد `Assets/`.
3. أرفق السكريبت بمجسم الدرون (يضيف `Rigidbody` تلقائياً)، ثم اضغط **Play**.
