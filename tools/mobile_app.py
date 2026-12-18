#!/usr/bin/env python3
"""
MAMBA F405 Mobile Phone Touch Control App (PWA + HTTP/JSON)
-----------------------------------------------------------
Run on PC and open on your phone (same Wi-Fi): http://<PC_LOCAL_IP>:8085
Features:
  - Dual virtual touch joysticks (Throttle/Yaw & Roll/Pitch)
  - ARM / DISARM safety switch, Flight Mode (ANGLE/HORIZON/ACRO), RTH button
  - Live Telemetry HUD (Roll, Pitch, Vbat, AI Health, GPS)
  - Installable as a Phone App ("Add to Home Screen")
"""

import json
import socket
import threading
import time
from http.server import BaseHTTPRequestHandler, ThreadingHTTPServer

STATE = {
    "throttle": 0.0,
    "yaw": 0.0,
    "roll": 0.0,
    "pitch": 0.0,
    "armed": False,
    "mode": "ANGLE",
    "rth": False,
    "vbat": 16.1,
    "roll_deg": 0.0,
    "pitch_deg": 0.0,
    "health_pct": 100,
    "gps_sats": 9,
}
LOCK = threading.Lock()

MANIFEST_JSON = json.dumps({
    "name": "MAMBA F405 Drone Pilot",
    "short_name": "MAMBA Pilot",
    "start_url": "/",
    "display": "standalone",
    "background_color": "#0b0f19",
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
<title>MAMBA F405 Mobile Pilot</title>
<style>
  * { box-sizing: border-box; user-select: none; -webkit-user-select: none; touch-action: none; }
  body { margin: 0; background: #0b0f19; color: #e2e8f0; font-family: system-ui, sans-serif; height: 100vh; display: flex; flex-direction: column; overflow: hidden; }
  .hud { display: flex; justify-content: space-around; align-items: center; padding: 8px 12px; background: #111827; border-bottom: 1px solid #1f2937; font-size: 13px; }
  .hud span b { color: #00d4ff; }
  .controls { display: flex; justify-content: center; gap: 10px; padding: 8px; background: #0f172a; }
  button { border: none; border-radius: 8px; padding: 8px 14px; font-weight: bold; font-size: 13px; cursor: pointer; color: #fff; background: #1e293b; }
  button.arm { background: #dc2626; }
  button.arm.on { background: #16a34a; }
  button.rth { background: #d97706; }
  button.active { background: #0284c7; }
  .sticks { flex: 1; display: flex; justify-content: space-between; align-items: center; padding: 12px 24px; }
  .pad { width: 170px; height: 170px; border-radius: 50%; background: radial-gradient(circle, #1e293b 0%, #0f172a 70%); border: 2px solid #334155; position: relative; }
  .knob { width: 56px; height: 56px; border-radius: 50%; background: #00d4ff; opacity: 0.85; position: absolute; left: 57px; top: 57px; box-shadow: 0 0 15px #00d4ff88; }
  .label { text-align: center; margin-top: 6px; font-size: 12px; color: #94a3b8; }
</style>
</head>
<body>
  <div class="hud">
    <span>البطارية: <b id="vbat">16.1V</b></span>
    <span>الميل: <b id="att">0.0° / 0.0°</b></span>
    <span>AI: <b id="health">100%</b></span>
    <span>GPS: <b id="gps">9</b></span>
  </div>
  <div class="controls">
    <button id="btnArm" class="arm" onclick="toggleArm()">DISARMED</button>
    <button id="mAngle" class="active" onclick="setMode('ANGLE')">ANGLE</button>
    <button id="mHorizon" onclick="setMode('HORIZON')">HORIZON</button>
    <button id="mAcro" onclick="setMode('ACRO')">ACRO</button>
    <button class="rth" onclick="sendCmd({rth:true})">RTH</button>
  </div>
  <div class="sticks">
    <div><div class="pad" id="padL"><div class="knob" id="knobL"></div></div><div class="label">Throttle / Yaw</div></div>
    <div><div class="pad" id="padR"><div class="knob" id="knobR"></div></div><div class="label">Roll / Pitch</div></div>
  </div>
<script>
let state = { throttle: 0, yaw: 0, roll: 0, pitch: 0, armed: false, mode: 'ANGLE' };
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
  const maxR = 57;
  const update = (cx, cy) => {
    const r = pad.getBoundingClientRect();
    let dx = cx - (r.left + r.width/2), dy = cy - (r.top + r.height/2);
    const dist = Math.hypot(dx, dy);
    if (dist > maxR) { dx = dx * maxR / dist; dy = dy * maxR / dist; }
    knob.style.left = (57 + dx) + 'px'; knob.style.top = (57 + dy) + 'px';
    if (isLeft) { state.yaw = +(dx/maxR).toFixed(2); state.throttle = +((1 - dy/maxR)/2).toFixed(2); }
    else { state.roll = +(dx/maxR).toFixed(2); state.pitch = +(-dy/maxR).toFixed(2); }
    sendCmd({});
  };
  const reset = () => {
    if (!isLeft) { knob.style.left='57px'; knob.style.top='57px'; state.roll=0; state.pitch=0; sendCmd({}); }
    else { knob.style.left='57px'; state.yaw=0; sendCmd({}); }
  };
  pad.addEventListener('pointerdown', e => { pad.setPointerCapture(e.pointerId); update(e.clientX, e.clientY); });
  pad.addEventListener('pointermove', e => { if (e.buttons) update(e.clientX, e.clientY); });
  pad.addEventListener('pointerup', reset);
}
bindStick('padL', 'knobL', true);
bindStick('padR', 'knobR', false);
setInterval(async () => {
  const res = await fetch('/api/state'); const d = await res.json();
  document.getElementById('vbat').textContent = d.vbat.toFixed(1) + 'V';
  document.getElementById('att').textContent = d.roll_deg.toFixed(1) + '° / ' + d.pitch_deg.toFixed(1) + '°';
  document.getElementById('health').textContent = d.health_pct + '%';
  document.getElementById('gps').textContent = d.gps_sats;
}, 200);
</script>
</body>
</html>
"""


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
                STATE["roll_deg"] = STATE["roll"] * 25.0
                STATE["pitch_deg"] = STATE["pitch"] * 25.0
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
    port = 8085
    ip = get_local_ip()
    print(f"MAMBA F405 Mobile Pilot App running at http://{ip}:{port} (and http://127.0.0.1:{port})")
    ThreadingHTTPServer(("0.0.0.0", port), Handler).serve_forever()
