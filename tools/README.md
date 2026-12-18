# 📡 Ground Control Stations & Mobile Pilot App (`tools/`)

The `tools/` directory provides ground-station interfaces for telemetry, PID tuning, and mobile flight control:

| Tool | Description & Usage |
| :--- | :--- |
| **[mobile_app.py](mobile_app.py)** | **Mobile Pilot App (PWA)**: Dual virtual touch joysticks, live Artificial Horizon, `M1..M4` motor bars, and `ARM / MODE / RTH` controls.<br>Run `python tools/mobile_app.py`, open `http://<PC_IP>:8085` on your phone, and tap **Add to Home Screen**. |
| **[web_gcs.py](web_gcs.py)** | **Betaflight-Style Web Configurator**: 13-parameter PID & AI tuning, motor test sliders, and interactive CLI.<br>Run `python tools/web_gcs.py --sim` (or `--port COMx` for hardware). |
| **[test_serial.py](test_serial.py)** | **CSV Flight Logger**: Streams `$TLM` and `$AI` packets over USB serial and saves `flight_log.csv`.<br>Run `python tools/test_serial.py`. |
| **[gcs_dashboard.py](gcs_dashboard.py)** | Python desktop telemetry dashboard. |
