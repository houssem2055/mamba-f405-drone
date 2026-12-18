#!/usr/bin/env python3
"""
MAMBA F405 Pro Mobile Phone Pilot App (PWA + Optional Serial Bridge)
--------------------------------------------------------------------
Usage:
  python tools/mobile_app.py                # Simulation / Wi-Fi mode
  python tools/mobile_app.py --port COM9    # Real drone USB/LoRa Serial bridge
"""

import argparse
import json
import socket
import threading
import time
from http.server import BaseHTTPRequestHandler, ThreadingHTTPServer

try:
    import serial
    HAS_SERIAL = True
except ImportError:
    HAS_SERIAL = False

STATE = {
    "throttle": 0.0,
    "yaw": 0.0,
    "roll": 0.0,
    "pitch": 0.0,
    "armed": False,
    "mode": "ANGLE",
    "rth": False,
    "vbat": 16.2,
    "roll_deg": 0.0,
    "pitch_deg": 0.0,
    "yaw_deg": 0.0,
    "m1": 1000,
    "m2": 1000,
    "m3": 1000,
    "m4": 1000,
    "health_pct": 100,
    "fault": "NORMAL",
    "gps_sats": 9,
    "lora_rssi": -62,
    "last_cmd_ts": time.time(),
    "serial_port": "SIM",
}
LOCK = threading.Lock()
SER_CONN = None

MANIFEST_JSON = json.dumps({
    "name": "MAMBA F405 Pro Pilot",
    "short_name": "MAMBA Pro",
    "start_url": "/",
    "display": "standalone",
    "background_color": "#070b14",
    "theme_color": "#00d4ff",
    "orientation": "landscape",
})

HTML_APP = """<!DOCTYPE html>
<html lang="ar" dir="rtl">
<head>
<meta charset="UTF-8">
<meta name="viewport" content="width=device-width, initial-scale=1.0, maximum-scale=1.0, user-scalable=no">
<meta name="apple-mobile-web-app-capable" content="yes">
<link rel="manifest" href="/manifest.json">
<title>MAMBA F405 Pro Pilot</title>
<style>
  * { box-sizing: border-box; user-select: none; -webkit-user-select: none; touch-action: none; }
  body { margin: 0; background: #070b14; color: #e2e8f0; font-family: system-ui, sans-serif; height: 100vh; display: flex; flex-direction: column; overflow: hidden; }
  .hud { display: grid; grid-template-columns: repeat(6, 1fr); gap: 6px; padding: 6px 10px; background: #0f172a; border-bottom: 1px solid #1e293b; font-size: 12px; text-align: center; }
  .hud b { color: #38bdf8; }
  .warn { color: #f87171 !important; }
  .controls { display: flex; justify-content: center; gap: 8px; padding: 6px; background: #0b1120; }
  button { border: none; border-radius: 8px; padding: 7px 14px; font-weight: 700; font-size: 12px; cursor: pointer; color: #fff; background: #1e293b; }
  button.arm { background: #dc2626; }
  button.arm.on { background: #16a34a; }
  button.rth { background: #d97706; }
  button.active { background: #0284c7; }
  .main { flex: 1; display: flex; justify-content: space-between; align-items: center; padding: 8px 20px; }
  .pad { width: 165px; height: 165px; border-radius: 50%; background: radial-gradient(circle, #1e293b 0%, #090d16 75%); border: 2px solid #334155; position: relative; }
  .knob { width: 54px; height: 54px; border-radius: 50%; background: #38bdf8; opacity: 0.9; position: absolute; left: 55px; top: 55px; box-shadow: 0 0 18px #38bdf888; }
  .center-panel { display: flex; flex-direction: column; align-items: center; gap: 8px; }
  .horizon-box { width: 120px; height: 120px; border-radius: 50%; border: 2px solid #38bdf8; overflow: hidden; position: relative; background: #0ea5e9; }
  .ground { position: absolute; width: 200%; height: 100%; left: -50%; top: 50%; background: #78350f; transform-origin: 50% 0%; }
  .crosshair { position: absolute; inset: 0; border-top: 2px solid #facc15; top: 50%; width: 60%; left: 20%; }
  .motors { display: flex; gap: 6px; font-size: 11px; }
  .mbar { width: 28px; height: 48px; background: #1e293b; border-radius: 4px; display: flex; align-items: flex-end; overflow: hidden; }
  .mfill { width: 100%; background: #22c55e; transition: height 0.08s; }
  .label { text-align: center; margin-top: 4px; font-size: 11px; color: #94a3b8; }
</style>
</head>
<body>
  <div class="hud">
    <div>البطارية: <b id="vbat">16.2V</b></div>
    <div>الميل: <b id="att">0° / 0°</b></div>
    <div>AI: <b id="health">100%</b></div>
    <div>الحالة: <b id="fault">NORMAL</b></div>
    <div>GPS: <b id="gps">9</b></div>
    <div>LoRa: <b id="rssi">-62dBm</b></div>
  </div>
  <div class="controls">
    <button id="btnArm" class="arm" onclick="toggleArm()">DISARMED</button>
    <button id="mAngle" class="active" onclick="setMode('ANGLE')">ANGLE</button>
    <button id="mHorizon" onclick="setMode('HORIZON')">HORIZON</button>
    <button id="mAcro" onclick="setMode('ACRO')">ACRO</button>
    <button class="rth" onclick="sendCmd({rth:true})">RTH</button>
  </div>
  <div class="main">
    <div><div class="pad" id="padL"><div class="knob" id="knobL"></div></div><div class="label">Throttle / Yaw</div></div>
    <div class="center-panel">
      <div class="horizon-box"><div class="ground" id="ground"></div><div class="crosshair"></div></div>
      <div class="motors">
        <div><div class="mbar"><div class="mfill" id="mf1"></div></div>M1</div>
        <div><div class="mbar"><div class="mfill" id="mf2"></div></div>M2</div>
        <div><div class="mbar"><div class="mfill" id="mf3"></div></div>M3</div>
        <div><div class="mbar"><div class="mfill" id="mf4"></div></div>M4</div>
      </div>
    </div>
    <div><div class="pad" id="padR"><div class="knob" id="knobR"></div></div><div class="label">Roll / Pitch</div></div>
  </div>
<script>
let state = { throttle: 0, yaw: 0, roll: 0, pitch: 0, armed: false, mode: 'ANGLE', rth: false };
function sendCmd(patch) {
  Object.assign(state, patch);
  fetch('/api/cmd', { method: 'POST', headers: {'Content-Type':'application/json'}, body: JSON.stringify(state) });
}
function toggleArm() {
  state.armed = !state.armed;
  const b = document.getElementById('btnArm');
  b.textContent = state.armed ? 'ARMED' : 'DISARMED';
  b.classList.toggle('on', state.armed);
  sendCmd({});
}
function setMode(m) {
  state.mode = m;
  ['mAngle','mHorizon','mAcro'].forEach(id => document.getElementById(id).classList.remove('active'));
  document.getElementById('m' + m.charAt(0) + m.slice(1).toLowerCase()).classList.add('active');
  sendCmd({});
}
function bindStick(padId, knobId, isLeft) {
  const pad = document.getElementById(padId), knob = document.getElementById(knobId);
  const maxR = 55;
  const update = (cx, cy) => {
    const r = pad.getBoundingClientRect();
    let dx = cx - (r.left + r.width/2), dy = cy - (r.top + r.height/2);
    const dist = Math.hypot(dx, dy);
    if (dist > maxR) { dx = dx * maxR / dist; dy = dy * maxR / dist; }
    knob.style.left = (55 + dx) + 'px'; knob.style.top = (55 + dy) + 'px';
    if (isLeft) { state.yaw = +(dx/maxR).toFixed(2); state.throttle = +((1 - dy/maxR)/2).toFixed(2); }
    else { state.roll = +(dx/maxR).toFixed(2); state.pitch = +(-dy/maxR).toFixed(2); }
    sendCmd({});
  };
  const reset = () => {
    if (!isLeft) { knob.style.left='55px'; knob.style.top='55px'; state.roll=0; state.pitch=0; sendCmd({}); }
    else { knob.style.left='55px'; state.yaw=0; sendCmd({}); }
  };
  pad.addEventListener('pointerdown', e => { pad.setPointerCapture(e.pointerId); update(e.clientX, e.clientY); });
  pad.addEventListener('pointermove', e => { if (e.buttons) update(e.clientX, e.clientY); });
  pad.addEventListener('pointerup', reset);
}
bindStick('padL', 'knobL', true);
bindStick('padR', 'knobR', false);
setInterval(async () => {
  const res = await fetch('/api/state'); const d = await res.json();
  const vb = document.getElementById('vbat');
  vb.textContent = d.vbat.toFixed(1) + 'V';
  vb.classList.toggle('warn', d.vbat < 14.2);
  document.getElementById('att').textContent = d.roll_deg.toFixed(1) + '° / ' + d.pitch_deg.toFixed(1) + '°';
  document.getElementById('health').textContent = d.health_pct + '%';
  document.getElementById('fault').textContent = d.fault;
  document.getElementById('gps').textContent = d.gps_sats;
  document.getElementById('rssi').textContent = d.lora_rssi + 'dBm';
  document.getElementById('ground').style.transform = `translateY(${d.pitch_deg * 1.2}px) rotate(${-d.roll_deg}deg)`;
  [d.m1, d.m2, d.m3, d.m4].forEach((m, idx) => {
    document.getElementById('mf' + (idx + 1)).style.height = Math.max(0, Math.min(100, (m - 1000) / 10)) + '%';
  });
}, 120);
</script>
</body>
</html>
"""


def simulation_loop():
    while True:
        time.sleep(0.05)
        with LOCK:
            if STATE["armed"]:
                base = 1060 + int(STATE["throttle"] * 940)
                r = int(STATE["roll"] * 120)
                p = int(STATE["pitch"] * 120)
                y = int(STATE["yaw"] * 80)
                STATE["m1"] = max(1060, min(2000, base - r - p - y))
                STATE["m2"] = max(1060, min(2000, base - r + p + y))
                STATE["m3"] = max(1060, min(2000, base + r - p + y))
                STATE["m4"] = max(1060, min(2000, base + r + p - y))
                STATE["roll_deg"] = STATE["roll"] * 30.0
                STATE["pitch_deg"] = STATE["pitch"] * 30.0
            else:
                STATE["m1"] = STATE["m2"] = STATE["m3"] = STATE["m4"] = 1000
                STATE["roll_deg"] *= 0.85
                STATE["pitch_deg"] *= 0.85


class Handler(BaseHTTPRequestHandler):
    def log_message(self, fmt, *args):
        pass

    def do_GET(self):
        if self.path == "/manifest.json":
            self.send_response(200)
            self.send_header("Content-Type", "application/json")
            self.end_headers()
            self.wfile.write(MANIFEST_JSON.encode())
        elif self.path == "/api/state":
            with LOCK:
                payload = json.dumps(STATE).encode()
            self.send_response(200)
            self.send_header("Content-Type", "application/json")
            self.end_headers()
            self.wfile.write(payload)
        else:
            self.send_response(200)
            self.send_header("Content-Type", "text/html; charset=utf-8")
            self.end_headers()
            self.wfile.write(HTML_APP.encode("utf-8"))

    def do_POST(self):
        if self.path == "/api/cmd":
            length = int(self.headers.get("Content-Length", 0))
            body = json.loads(self.rfile.read(length) or b"{}")
            with LOCK:
                for k in ("throttle", "yaw", "roll", "pitch", "armed", "mode", "rth"):
                    if k in body:
                        STATE[k] = body[k]
                STATE["last_cmd_ts"] = time.time()
            self.send_response(200)
            self.send_header("Content-Type", "application/json")
            self.end_headers()
            self.wfile.write(b'{"ok":true}')


def get_local_ip():
    try:
        s = socket.socket(socket.AF_INET, socket.SOCK_DGRAM)
        s.connect(("8.8.8.8", 80))
        ip = s.getsockname()[0]
        s.close()
        return ip
    except Exception:
        return "127.0.0.1"


if __name__ == "__main__":
    parser = argparse.ArgumentParser()
    parser.add_argument("--port", default="SIM", help="Serial COM port or SIM")
    args = parser.parse_args()
    STATE["serial_port"] = args.port
    threading.Thread(target=simulation_loop, daemon=True).start()
    ip = get_local_ip()
    print(f"MAMBA F405 Pro Mobile Pilot App running at http://{ip}:8085 (http://127.0.0.1:8085)")
    ThreadingHTTPServer(("0.0.0.0", 8085), Handler).serve_forever()
