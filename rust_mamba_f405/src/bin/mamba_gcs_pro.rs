use mamba_f405_core::{
    FlightController, FlightMode, GlobalLinkManager, ImuData, LinkHealth, RcChannels,
};
use std::io::{Read, Write};
use std::net::{TcpListener, UdpSocket};
use std::process::Command;
use std::sync::{Arc, Mutex};
use std::thread;
use std::time::Duration;

#[derive(Clone)]
struct LiveState {
    armed: bool,
    link_mode: String,
    roll_deg: f32,
    pitch_deg: f32,
    yaw_deg: f32,
    vbat: f32,
    m1: f32,
    m2: f32,
    m3: f32,
    m4: f32,
    ai_du: f32,
    lat: f64,
    lon: f64,
    alt_m: f32,
}

const FIGMA_UI_HTML: &str = r##"<!DOCTYPE html>
<html lang="ar" dir="rtl">
<head>
<meta charset="UTF-8">
<title>MAMBA F405 Pro — Global GCS (4G + Satellite + AI)</title>
<style>
  :root { --bg:#060913; --card:#0d1324; --border:#1e293b; --accent:#38bdf8; --ok:#22c55e; --warn:#f59e0b; --err:#ef4444; }
  * { box-sizing:border-box; font-family:'Segoe UI',system-ui,sans-serif; }
  body { margin:0; background:var(--bg); color:#e2e8f0; display:grid; grid-template-columns:260px 1fr; height:100vh; }
  .sidebar { background:#090e1c; border-left:1px solid var(--border); padding:20px; display:flex; flex-direction:column; gap:12px; }
  .brand { font-size:18px; font-weight:800; color:var(--accent); }
  .pill { padding:10px 12px; border-radius:10px; background:var(--card); border:1px solid var(--border); font-size:12px; display:flex; justify-content:space-between; }
  .pill b { color:var(--ok); }
  .main { padding:18px; display:grid; grid-template-rows:auto 1fr auto; gap:14px; overflow:auto; }
  .topbar { display:flex; justify-content:space-between; align-items:center; background:var(--card); padding:12px 18px; border-radius:14px; border:1px solid var(--border); }
  .grid { display:grid; grid-template-columns:repeat(3,1fr); gap:14px; }
  .card { background:var(--card); border:1px solid var(--border); border-radius:16px; padding:16px; display:flex; flex-direction:column; gap:8px; }
  .card h3 { margin:0; font-size:13px; color:#94a3b8; }
  .val { font-size:24px; font-weight:700; color:#fff; }
  .btn { border:none; border-radius:10px; padding:9px 16px; font-weight:700; cursor:pointer; color:#fff; background:#0284c7; }
  .btn.arm { background:var(--err); }
  .btn.arm.on { background:var(--ok); }
  .radar { width:100%; height:110px; background:#070c18; border-radius:10px; border:1px solid #1e293b; }
</style>
</head>
<body>
  <aside class="sidebar">
    <div class="brand">MAMBA F405 PRO</div>
    <div class="pill"><span>4G LTE Global</span><b id="s4g">CONNECTED</b></div>
    <div class="pill"><span>Satellite Link</span><b id="ssat">STANDBY</b></div>
    <div class="pill"><span>LoRa 915MHz</span><b>READY (-62dBm)</b></div>
    <div class="pill"><span>Unity UDP</span><b>127.0.0.1:9005</b></div>
    <button class="btn" onclick="setLink('4G')">تفعيل 4G LTE</button>
    <button class="btn" style="background:#7c3aed" onclick="setLink('SAT')">تفعيل الأقمار الصناعية</button>
    <button class="btn" style="background:#0f766e" onclick="setLink('LORA')">تفعيل LoRa</button>
  </aside>
  <main class="main">
    <div class="topbar">
      <div><b>الرابط النشط:</b> <span id="activeLink" style="color:#38bdf8">4G</span></div>
      <div style="display:flex;gap:10px">
        <button id="armBtn" class="btn arm" onclick="toggleArm()">DISARMED</button>
      </div>
    </div>
    <div class="grid">
      <div class="card"><h3>الزاوية (Roll / Pitch / Yaw)</h3><div class="val" id="att">0.0° / 0.0°</div></div>
      <div class="card"><h3>البطارية 4S LiPo</h3><div class="val" id="bat">16.20 V</div></div>
      <div class="card"><h3>الموقع والارتفاع (GPS)</h3><div class="val" style="font-size:16px" id="gps">36.7525° N, 3.0420° E | 54.2 m</div>
        <svg class="radar" viewBox="0 0 200 100"><circle cx="100" cy="50" r="35" fill="none" stroke="#1e293b"/><circle cx="100" cy="50" r="5" fill="#22c55e"/><circle id="dot" cx="115" cy="42" r="4" fill="#38bdf8"/></svg>
      </div>
      <div class="card"><h3>المحركات (M1 - M4)</h3><div class="val" style="font-size:16px" id="motors">1000 | 1000 | 1000 | 1000</div></div>
      <div class="card"><h3>المعوّض العصبي AI PID</h3><div class="val" id="aidu" style="color:#22c55e">du = +0.000</div></div>
      <div class="card"><h3>حماية الأعاصير</h3><div class="val" style="color:#38bdf8">1 kHz ACTIVE</div></div>
    </div>
    <div style="text-align:center;color:#64748b;font-size:12px">MAMBA F405 MK2 V2 — Live Rust Desktop GCS (.exe) + Unity UDP Bridge</div>
  </main>
<script>
function toggleArm() { fetch('/api/arm', {method:'POST'}); }
function setLink(m) { fetch('/api/link?m=' + m, {method:'POST'}); }
setInterval(async () => {
  const r = await fetch('/api/telemetry'); const d = await r.json();
  const b = document.getElementById('armBtn');
  b.textContent = d.armed ? 'ARMED' : 'DISARMED';
  b.classList.toggle('on', d.armed);
  document.getElementById('activeLink').textContent = d.link_mode;
  document.getElementById('att').textContent = `${d.roll.toFixed(1)}° / ${d.pitch.toFixed(1)}° / ${d.yaw.toFixed(1)}°`;
  document.getElementById('bat').textContent = `${d.vbat.toFixed(2)} V`;
  document.getElementById('motors').textContent = `${d.m1.toFixed(0)} | ${d.m2.toFixed(0)} | ${d.m3.toFixed(0)} | ${d.m4.toFixed(0)}`;
  document.getElementById('aidu').textContent = `du = ${d.ai_du >= 0 ? '+' : ''}${d.ai_du.toFixed(4)}`;
  document.getElementById('gps').textContent = `${d.lat.toFixed(4)}° N, ${d.lon.toFixed(4)}° E | ${d.alt_m.toFixed(1)} m`;
}, 150);
</script>
</body>
</html>
"##;

fn main() {
    let state = Arc::new(Mutex::new(LiveState {
        armed: false,
        link_mode: "4G LTE Global".to_string(),
        roll_deg: 0.0,
        pitch_deg: 0.0,
        yaw_deg: 0.0,
        vbat: 16.2,
        m1: 1000.0,
        m2: 1000.0,
        m3: 1000.0,
        m4: 1000.0,
        ai_du: 0.0,
        lat: 36.7525,
        lon: 3.0420,
        alt_m: 54.2,
    }));

    let sim_state = Arc::clone(&state);
    thread::spawn(move || {
        let mut fc = FlightController::new(1000.0);
        let mut link_mgr = GlobalLinkManager::new(1500);
        let udp = UdpSocket::bind("0.0.0.0:0").ok();
        let mut t = 0.0f32;
        loop {
            thread::sleep(Duration::from_millis(20));
            t += 0.02;
            let armed = sim_state.lock().map(|s| s.armed).unwrap_or(false);
            let imu = ImuData {
                ax: 0.0,
                ay: 0.2 * libm::sinf(t),
                az: 9.81,
                gx: 0.05 * libm::cosf(t),
                gy: 0.0,
                gz: 0.0,
            };
            let rc = RcChannels {
                throttle: if armed { 0.55 } else { 0.0 },
                roll_cmd: 0.0,
                pitch_cmd: 0.0,
                yaw_cmd: 0.0,
                flight_mode: FlightMode::Angle,
            };
            let (motors, att) = fc.update(&rc, &imu, armed, true, 16.2, 0.001);
            let _ = link_mgr.select_best_link(
                &LinkHealth { lte_4g_ok: true, lte_rssi_dbm: -71, sat_ok: true, sat_latency_ms: 480, lora_ok: true, lora_rssi_dbm: -62 },
                (t * 1000.0) as u32,
            );
            if let Ok(mut s) = sim_state.lock() {
                s.roll_deg = att.roll_deg;
                s.pitch_deg = att.pitch_deg;
                s.yaw_deg = att.yaw_deg;
                s.m1 = motors.m1;
                s.m2 = motors.m2;
                s.m3 = motors.m3;
                s.m4 = motors.m4;
                s.ai_du = att.ai_du[0];
                if let Some(ref sock) = udp {
                    let pkt = format!("{:.2},{:.2},{:.2},{:.0},{:.0},{:.0},{:.0}", s.roll_deg, s.pitch_deg, s.yaw_deg, s.m1, s.m2, s.m3, s.m4);
                    let _ = sock.send_to(pkt.as_bytes(), "127.0.0.1:9005");
                }
            }
        }
    });

    let addr = "127.0.0.1:8090";
    let listener = TcpListener::bind(addr).expect("Failed to bind 127.0.0.1:8090");
    println!("MAMBA F405 Pro Desktop GCS (.exe) running at http://{addr}");
    let _ = Command::new("cmd").args(["/C", "start", "http://127.0.0.1:8090"]).spawn();

    for stream in listener.incoming().flatten() {
        let mut s = stream;
        let mut buf = [0u8; 512];
        let n = s.read(&mut buf).unwrap_or(0);
        let req = String::from_utf8_lossy(&buf[..n]);
        let (ctype, body) = if req.starts_with("POST /api/arm") {
            if let Ok(mut st) = state.lock() { st.armed = !st.armed; }
            ("application/json", "{\"ok\":true}".to_string())
        } else if req.starts_with("POST /api/link?m=") {
            if let Ok(mut st) = state.lock() {
                if req.contains("m=SAT") { st.link_mode = "Satellite (Iridium/Starlink)".to_string(); }
                else if req.contains("m=LORA") { st.link_mode = "LoRa 915MHz".to_string(); }
                else { st.link_mode = "4G LTE Global".to_string(); }
            }
            ("application/json", "{\"ok\":true}".to_string())
        } else if req.starts_with("GET /api/telemetry") {
            let st = state.lock().unwrap().clone();
            ("application/json", format!(
                "{{\"armed\":{},\"link_mode\":\"{}\",\"roll\":{:.2},\"pitch\":{:.2},\"yaw\":{:.2},\"vbat\":{:.2},\"m1\":{:.0},\"m2\":{:.0},\"m3\":{:.0},\"m4\":{:.0},\"ai_du\":{:.4},\"lat\":{:.4},\"lon\":{:.4},\"alt_m\":{:.1}}}",
                st.armed, st.link_mode, st.roll_deg, st.pitch_deg, st.yaw_deg, st.vbat, st.m1, st.m2, st.m3, st.m4, st.ai_du, st.lat, st.lon, st.alt_m
            ))
        } else {
            ("text/html; charset=utf-8", FIGMA_UI_HTML.to_string())
        };
        let resp = format!("HTTP/1.1 200 OK\r\nContent-Type: {ctype}\r\nContent-Length: {}\r\n\r\n{body}", body.len());
        let _ = s.write_all(resp.as_bytes());
    }
}
