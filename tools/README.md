# 📡 أدوات المحطة الأرضية وتطبيق الهاتف (`tools/`)

يضم مجلد `tools/` جميع واجهات المراقبة والتحكم الأرضية بالدرون:

| الأداة | الوصف وطريقة التشغيل |
| :--- | :--- |
| **[mobile_app.py](mobile_app.py)** | **تطبيق الهاتف (PWA)**: واجهة تحكم باللمس ثنائية العصا + أفق اصطناعي حي + أشرطة المحركات + `ARM/MODE/RTH`. شغّله بالأمر:<br>`python tools/mobile_app.py` ثم افتح `http://<PC_IP>:8085` من متصفح الهاتف وثبّته على الشاشة الرئيسية. |
| **[web_gcs.py](web_gcs.py)** | **محطة الويب (Betaflight-Style)**: ضبط الـ 13 معامل للـ PID، اختبار المحركات، والـ CLI.<br>`python tools/web_gcs.py --sim` (أو `--port COMx` للبطاقة الحقيقية). |
| **[test_serial.py](test_serial.py)** | **مسجل الرحلة CSV**: قراءة حزم `$TLM` و`$AI` عبر USB وحفظها في `flight_log.csv`.<br>`python tools/test_serial.py` |
| **[gcs_dashboard.py](gcs_dashboard.py)** | لوحة قياس ومراقبة تفاعلية لسطح المكتب بلغة Python. |
