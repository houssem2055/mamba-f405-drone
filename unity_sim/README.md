# 🎮 Realistic 3D Flight Simulation — Unity (`unity_sim/`)

[MambaDroneController.cs](MambaDroneController.cs) provides a `6-DOF` rigid-body quadcopter physics controller and HUD for **Unity 3D**, supporting two operating modes:

---

## ⚙️ Operating Modes

1. **Standalone Unity 6-DOF Physics (`useExternalUdpTelemetry = false`)**:
   - Models `0.65 kg` mass, `Quad-X` motor mixing, spinning propeller visuals, and `4S LiPo` voltage sag.
   - Supports live hurricane wind & torque injection (`windForceN`, `windTorqueNm`) in the Unity Inspector.
   - Controls: `WASD / Arrow Keys` (Roll/Pitch), `Space / LeftShift` (Throttle), `Q / E` (Yaw).

2. **Live Rust UDP Telemetry Bridge (`useExternalUdpTelemetry = true`)**:
   - Listens on UDP `127.0.0.1:9005` for live attitude packets from `mamba_gcs_pro.exe`.
   - Mirrors real-time `AI PID` stabilization on the 3D drone model.

---

## 🚀 Unity Setup
1. Create or open a **3D (URP)** project in Unity Editor.
2. Drag `MambaDroneController.cs` into `Assets/`.
3. Attach the script to your drone GameObject (automatically adds `Rigidbody`) and press **Play**.
