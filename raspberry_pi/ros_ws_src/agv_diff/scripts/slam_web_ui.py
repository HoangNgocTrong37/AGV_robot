#!/usr/bin/env python3
"""
Lightweight ROS 1 SLAM Web Dashboard + Teleop + Map Saver for Raspberry Pi 3.
Serves an HTML5 Canvas live map viewer + WASD/Arrow teleop + Save Map button on port 8080.
Uses Python 3 stdlib only (no external web frameworks required).
"""

import base64
import json
import math
import os
import subprocess
import threading
import time
from http.server import BaseHTTPRequestHandler, ThreadingHTTPServer

import rospy
import tf
from geometry_msgs.msg import Twist
from nav_msgs.msg import OccupancyGrid, Odometry
from sensor_msgs.msg import BatteryState, LaserScan

HTML_PAGE = r"""<!DOCTYPE html>
<html lang="vi">
<head>
<meta charset="utf-8">
<meta name="viewport" content="width=device-width,initial-scale=1">
<title>AGV ROS 1 SLAM Dashboard</title>
<style>
  * { box-sizing: border-box; font-family: system-ui, -apple-system, sans-serif; }
  body { margin: 0; background: #0f172a; color: #e2e8f0; display: flex; flex-direction: column; height: 100vh; }
  header { padding: 10px 16px; background: #1e293b; border-bottom: 1px solid #334155; display: flex; flex-wrap: wrap; gap: 14px; align-items: center; justify-content: space-between; }
  .stats { display: flex; gap: 14px; font-size: 13px; flex-wrap: wrap; }
  .pill { background: #0f172a; padding: 4px 10px; border-radius: 6px; border: 1px solid #334155; }
  main { flex: 1; display: flex; min-height: 0; }
  #canvasWrap { flex: 1; position: relative; background: #020617; overflow: hidden; }
  canvas { width: 100%; height: 100%; display: block; }
  aside { width: 270px; background: #1e293b; border-left: 1px solid #334155; padding: 14px; display: flex; flex-direction: column; gap: 14px; overflow-y: auto; }
  h3 { margin: 0 0 6px; font-size: 14px; color: #94a3b8; text-transform: uppercase; letter-spacing: .04em; }
  .dpad { display: grid; grid-template-columns: repeat(3, 1fr); gap: 8px; }
  button { background: #334155; color: #f8fafc; border: 1px solid #475569; border-radius: 8px; padding: 12px 8px; font-size: 15px; font-weight: 600; cursor: pointer; user-select: none; }
  button:hover { background: #475569; }
  button:active, button.active { background: #0284c7; border-color: #38bdf8; }
  button.stop { background: #dc2626; border-color: #f87171; }
  button.stop:hover { background: #b91c1c; }
  button.save { background: #059669; border-color: #34d399; width: 100%; }
  button.save:hover { background: #047857; }
  label { display: flex; justify-content: space-between; font-size: 13px; margin-bottom: 4px; }
  input[type=range] { width: 100%; }
  #msg { font-size: 12px; color: #38bdf8; min-height: 32px; word-break: break-word; }
  .hint { font-size: 12px; color: #94a3b8; line-height: 1.45; }
</style>
</head>
<body>
<header>
  <strong>AGV Differential Drive — SLAM gmapping</strong>
  <div class="stats">
    <span class="pill" id="stPose">Pose: --</span>
    <span class="pill" id="stBatt">Pin: --</span>
    <span class="pill" id="stMap">Map: --</span>
    <span class="pill" id="stZoom">Zoom: 100%</span>
  </div>
</header>
<main>
  <div id="canvasWrap"><canvas id="mapCanvas"></canvas></div>
  <aside>
    <div>
      <h3>Điều khiển (WASD / Phím mũi tên)</h3>
      <div class="dpad">
        <div></div>
        <button id="btnW" onmousedown="startMove(1,0)" onmouseup="stopMove()" onmouseleave="stopMove()" ontouchstart="startMove(1,0);return false" ontouchend="stopMove()">▲ W</button>
        <div></div>
        <button id="btnA" onmousedown="startMove(0,1)" onmouseup="stopMove()" onmouseleave="stopMove()" ontouchstart="startMove(0,1);return false" ontouchend="stopMove()">◀ A</button>
        <button class="stop" onclick="stopMove()">STOP</button>
        <button id="btnD" onmousedown="startMove(0,-1)" onmouseup="stopMove()" onmouseleave="stopMove()" ontouchstart="startMove(0,-1);return false" ontouchend="stopMove()">▶ D</button>
        <div></div>
        <button id="btnS" onmousedown="startMove(-1,0)" onmouseup="stopMove()" onmouseleave="stopMove()" ontouchstart="startMove(-1,0);return false" ontouchend="stopMove()">▼ S</button>
        <div></div>
      </div>
    </div>
    <div>
      <h3>Tốc độ</h3>
      <label><span>Tốc độ thẳng (m/s)</span><span id="linVal">0.18</span></label>
      <input id="linSlider" type="range" min="0.08" max="0.30" step="0.02" value="0.18" oninput="linVal.textContent=this.value">
      <label><span>Tốc độ quay (rad/s)</span><span id="angVal">0.70</span></label>
      <input id="angSlider" type="range" min="0.30" max="1.20" step="0.05" value="0.70" oninput="angVal.textContent=this.value">
    </div>
    <div>
      <h3>Bản đồ</h3>
      <button class="save" onclick="saveMap()">Lưu bản đồ (.pgm / .yaml)</button>
      <div id="msg"></div>
    </div>
    <div class="hint">
      • Giữ phím <b>W / A / S / D</b> hoặc <b>mũi tên</b> để lái, nhả phím xe tự dừng.<br>
      • <b>Space</b>: Dừng khẩn cấp.<br>
      • Cuộn chuột trên bản đồ để phóng to / thu nhỏ.<br>
      • Mẹo SLAM: chạy chậm và quay chậm để bản đồ sắc nét.
    </div>
  </aside>
</main>
<script>
const canvas = document.getElementById('mapCanvas');
const ctx = canvas.getContext('2d');
let zoom = 1.0;
let moveTimer = null;
let curCmd = {v: 0, w: 0};
let keysDown = new Set();

function resize() {
  canvas.width = canvas.parentElement.clientWidth;
  canvas.height = canvas.parentElement.clientHeight;
}
window.addEventListener('resize', resize);
resize();

canvas.addEventListener('wheel', (e) => {
  e.preventDefault();
  zoom *= (e.deltaY < 0 ? 1.15 : 0.87);
  zoom = Math.max(0.3, Math.min(8.0, zoom));
  document.getElementById('stZoom').textContent = 'Zoom: ' + Math.round(zoom * 100) + '%';
}, {passive: false});

function sendCmd(v, w) {
  fetch('/api/cmd', {
    method: 'POST',
    headers: {'Content-Type': 'application/json'},
    body: JSON.stringify({v, w})
  }).catch(() => {});
}

function startMove(linDir, angDir) {
  const v = linDir * parseFloat(document.getElementById('linSlider').value);
  const w = angDir * parseFloat(document.getElementById('angSlider').value);
  curCmd = {v, w};
  sendCmd(v, w);
  if (moveTimer) clearInterval(moveTimer);
  moveTimer = setInterval(() => sendCmd(curCmd.v, curCmd.w), 120);
}

function stopMove() {
  if (moveTimer) { clearInterval(moveTimer); moveTimer = null; }
  curCmd = {v: 0, w: 0};
  sendCmd(0, 0);
}

function updateFromKeys() {
  let lin = 0, ang = 0;
  if (keysDown.has('KeyW') || keysDown.has('ArrowUp')) lin += 1;
  if (keysDown.has('KeyS') || keysDown.has('ArrowDown')) lin -= 1;
  if (keysDown.has('KeyA') || keysDown.has('ArrowLeft')) ang += 1;
  if (keysDown.has('KeyD') || keysDown.has('ArrowRight')) ang -= 1;
  if (lin === 0 && ang === 0) stopMove();
  else startMove(lin, ang);
}

window.addEventListener('keydown', (e) => {
  if (e.code === 'Space') { e.preventDefault(); keysDown.clear(); stopMove(); return; }
  if (['KeyW','KeyA','KeyS','KeyD','ArrowUp','ArrowDown','ArrowLeft','ArrowRight'].includes(e.code)) {
    e.preventDefault();
    if (!keysDown.has(e.code)) { keysDown.add(e.code); updateFromKeys(); }
  }
});
window.addEventListener('keyup', (e) => {
  if (keysDown.delete(e.code)) updateFromKeys();
});
window.addEventListener('blur', () => { keysDown.clear(); stopMove(); });

async function saveMap() {
  const msg = document.getElementById('msg');
  msg.textContent = 'Đang lưu bản đồ...';
  try {
    const r = await fetch('/api/save_map', {method: 'POST'});
    const d = await r.json();
    msg.textContent = d.ok ? ('Đã lưu: ' + d.path) : ('Lỗi: ' + d.error);
  } catch (err) {
    msg.textContent = 'Lỗi kết nối khi lưu map';
  }
}

let mapImgCanvas = document.createElement('canvas');
let mapImgCtx = mapImgCanvas.getContext('2d');

function drawState(s) {
  ctx.fillStyle = '#020617';
  ctx.fillRect(0, 0, canvas.width, canvas.height);

  const rx = s.pose.x, ry = s.pose.y, ryaw = s.pose.yaw;
  document.getElementById('stPose').textContent =
    `Pose: (${rx.toFixed(2)}, ${ry.toFixed(2)}) m, ${(ryaw * 180 / Math.PI).toFixed(0)}°`;
  document.getElementById('stBatt').textContent =
    `Pin: ${s.battery.v.toFixed(2)}V | ${(s.battery.i * 1000).toFixed(0)}mA`;

  const ppm = 80 * zoom; // pixels per meter
  const cx = canvas.width / 2;
  const cy = canvas.height / 2;
  const toScreen = (wx, wy) => [cx + (wx - rx) * ppm, cy - (wy - ry) * ppm];

  // Draw occupancy grid if present
  if (s.map && s.map.w > 0 && s.map.h > 0) {
    document.getElementById('stMap').textContent = `Map: ${s.map.w}x${s.map.h} (${s.map.res}m)`;
    const raw = Uint8Array.from(atob(s.map.b64), c => c.charCodeAt(0));
    if (mapImgCanvas.width !== s.map.w || mapImgCanvas.height !== s.map.h) {
      mapImgCanvas.width = s.map.w;
      mapImgCanvas.height = s.map.h;
    }
    const img = mapImgCtx.createImageData(s.map.w, s.map.h);
    const d = img.data;
    for (let gy = 0; gy < s.map.h; gy++) {
      const dstRow = (s.map.h - 1 - gy) * s.map.w;
      const srcRow = gy * s.map.w;
      for (let gx = 0; gx < s.map.w; gx++) {
        const val = raw[srcRow + gx]; // 255 = unknown, 0 = free, 100 = occupied
        const idx = (dstRow + gx) * 4;
        if (val === 255) { d[idx]=15; d[idx+1]=23; d[idx+2]=42; d[idx+3]=255; }
        else if (val > 50) { d[idx]=248; d[idx+1]=250; d[idx+2]=252; d[idx+3]=255; }
        else { d[idx]=51; d[idx+1]=65; d[idx+2]=85; d[idx+3]=255; }
      }
    }
    mapImgCtx.putImageData(img, 0, 0);
    const [ox, oyTop] = toScreen(s.map.ox, s.map.oy + s.map.h * s.map.res);
    ctx.imageSmoothingEnabled = false;
    ctx.drawImage(mapImgCanvas, ox, oyTop, s.map.w * s.map.res * ppm, s.map.h * s.map.res * ppm);
  } else {
    document.getElementById('stMap').textContent = 'Map: chờ /map...';
  }

  // Draw grid 1m rings around origin
  ctx.strokeStyle = 'rgba(148,163,184,0.18)';
  ctx.lineWidth = 1;
  const [gx0, gy0] = toScreen(0, 0);
  ctx.beginPath(); ctx.moveTo(gx0 - 12, gy0); ctx.lineTo(gx0 + 12, gy0);
  ctx.moveTo(gx0, gy0 - 12); ctx.lineTo(gx0, gy0 + 12); ctx.stroke();

  // Draw laser scan points
  ctx.fillStyle = '#f43f5e';
  for (const pt of s.scan) {
    const [sx, sy] = toScreen(pt[0], pt[1]);
    ctx.fillRect(sx - 1.5, sy - 1.5, 3, 3);
  }

  // Draw robot footprint & heading arrow
  ctx.save();
  ctx.translate(cx, cy);
  ctx.rotate(-ryaw);
  ctx.strokeStyle = '#38bdf8';
  ctx.fillStyle = 'rgba(56,189,248,0.25)';
  ctx.lineWidth = 2;
  ctx.beginPath();
  ctx.rect(-0.04 * ppm, -0.105 * ppm, 0.24 * ppm, 0.21 * ppm);
  ctx.fill(); ctx.stroke();
  ctx.strokeStyle = '#22d3ee';
  ctx.beginPath(); ctx.moveTo(0, 0); ctx.lineTo(0.22 * ppm, 0); ctx.stroke();
  ctx.restore();
}

async function poll() {
  try {
    const r = await fetch('/api/state');
    if (r.ok) drawState(await r.json());
  } catch (_) {}
  setTimeout(poll, 250);
}
poll();
</script>
</body>
</html>
"""


class SlamWebBridge:
    def __init__(self):
        rospy.init_node("slam_web_ui", anonymous=False)
        self.http_port = int(rospy.get_param("~port", 8080))
        self.map_dir = os.path.expanduser(
            rospy.get_param("~map_dir", "~/robot_ws/src/agv_diff/maps")
        )
        os.makedirs(self.map_dir, exist_ok=True)

        self.lock = threading.Lock()
        self.map_payload = None
        self.scan_pts = []
        self.pose = {"x": 0.0, "y": 0.0, "yaw": 0.0}
        self.battery = {"v": 0.0, "i": 0.0}

        self.cmd_pub = rospy.Publisher("/cmd_vel", Twist, queue_size=5)
        self.tf_listener = tf.TransformListener()
        self.last_cmd_ts = 0.0
        self.cmd_active = False

        rospy.Subscriber("/map", OccupancyGrid, self.map_cb, queue_size=1)
        rospy.Subscriber("/scan", LaserScan, self.scan_cb, queue_size=1)
        rospy.Subscriber("/battery_state", BatteryState, self.batt_cb, queue_size=1)
        rospy.Subscriber("/odom", Odometry, self.odom_cb, queue_size=1)

        # Safety stop timer for web teleop
        rospy.Timer(rospy.Duration(0.1), self.watchdog_cb)

    def map_cb(self, msg):
        # Crop to bounding box of known cells so payload stays tiny for Pi 3
        w = msg.info.width
        h = msg.info.height
        data = msg.data
        min_x, max_x, min_y, max_y = w, -1, h, -1
        for gy in range(h):
            row = gy * w
            for gx in range(w):
                if data[row + gx] != -1:
                    if gx < min_x: min_x = gx
                    if gx > max_x: max_x = gx
                    if gy < min_y: min_y = gy
                    if gy > max_y: max_y = gy
        if max_x < min_x:
            return
        pad = 4
        min_x = max(0, min_x - pad)
        min_y = max(0, min_y - pad)
        max_x = min(w - 1, max_x + pad)
        max_y = min(h - 1, max_y + pad)
        cw = max_x - min_x + 1
        ch = max_y - min_y + 1
        buf = bytearray(cw * ch)
        idx = 0
        for gy in range(min_y, max_y + 1):
            row = gy * w
            for gx in range(min_x, max_x + 1):
                v = data[row + gx]
                buf[idx] = 255 if v < 0 else min(100, v)
                idx += 1
        payload = {
            "w": cw,
            "h": ch,
            "res": round(msg.info.resolution, 4),
            "ox": round(msg.info.origin.position.x + min_x * msg.info.resolution, 4),
            "oy": round(msg.info.origin.position.y + min_y * msg.info.resolution, 4),
            "b64": base64.b64encode(bytes(buf)).decode("ascii"),
        }
        with self.lock:
            self.map_payload = payload

    def odom_cb(self, msg):
        # Use map->base_link if available, else fall back to odom pose
        try:
            trans, rot = self.tf_listener.lookupTransform("map", "base_link", rospy.Time(0))
            yaw = tf.transformations.euler_from_quaternion(rot)[2]
            with self.lock:
                self.pose = {"x": trans[0], "y": trans[1], "yaw": yaw}
            return
        except Exception:
            pass
        p = msg.pose.pose.position
        o = msg.pose.pose.orientation
        yaw = tf.transformations.euler_from_quaternion([o.x, o.y, o.z, o.w])[2]
        with self.lock:
            self.pose = {"x": p.x, "y": p.y, "yaw": yaw}

    def scan_cb(self, msg):
        # Project laser points into map (or odom) frame
        frame = "map"
        try:
            trans, rot = self.tf_listener.lookupTransform("map", msg.header.frame_id, rospy.Time(0))
        except Exception:
            try:
                frame = "odom"
                trans, rot = self.tf_listener.lookupTransform("odom", msg.header.frame_id, rospy.Time(0))
            except Exception:
                return
        yaw = tf.transformations.euler_from_quaternion(rot)[2]
        tx, ty = trans[0], trans[1]
        pts = []
        ang = msg.angle_min
        inc = msg.angle_increment
        for i, r in enumerate(msg.ranges):
            if i % 2 == 0 and math.isfinite(r) and msg.range_min <= r <= msg.range_max:
                a = yaw + ang
                pts.append([round(tx + r * math.cos(a), 3), round(ty + r * math.sin(a), 3)])
            ang += inc
        with self.lock:
            self.scan_pts = pts

    def batt_cb(self, msg):
        with self.lock:
            self.battery = {"v": msg.voltage, "i": msg.current}

    def set_cmd(self, v, w):
        tw = Twist()
        tw.linear.x = max(-0.35, min(0.35, float(v)))
        tw.angular.z = max(-1.5, min(1.5, float(w)))
        self.cmd_pub.publish(tw)
        self.last_cmd_ts = time.time()
        self.cmd_active = (abs(tw.linear.x) > 1e-4 or abs(tw.angular.z) > 1e-4)

    def watchdog_cb(self, _event):
        if self.cmd_active and (time.time() - self.last_cmd_ts > 0.35):
            self.cmd_pub.publish(Twist())
            self.cmd_active = False

    def save_map(self):
        stamp = time.strftime("%Y%m%d_%H%M%S")
        base = os.path.join(self.map_dir, "map_" + stamp)
        latest = os.path.join(self.map_dir, "latest_map")
        try:
            subprocess.check_call(
                ["rosrun", "map_server", "map_saver", "-f", base],
                timeout=15,
            )
            subprocess.call(["cp", base + ".pgm", latest + ".pgm"])
            subprocess.call(["cp", base + ".yaml", latest + ".yaml"])
            return {"ok": True, "path": base + ".yaml"}
        except Exception as exc:
            return {"ok": False, "error": str(exc)}

    def get_state(self):
        with self.lock:
            return {
                "pose": dict(self.pose),
                "battery": dict(self.battery),
                "map": self.map_payload,
                "scan": list(self.scan_pts),
            }


def run_server(bridge):
    class Handler(BaseHTTPRequestHandler):
        def log_message(self, fmt, *args):
            pass

        def _json(self, code, obj):
            body = json.dumps(obj).encode("utf-8")
            self.send_response(code)
            self.send_header("Content-Type", "application/json")
            self.send_header("Content-Length", str(len(body)))
            self.end_headers()
            self.wfile.write(body)

        def do_GET(self):
            if self.path == "/" or self.path.startswith("/?"):
                body = HTML_PAGE.encode("utf-8")
                self.send_response(200)
                self.send_header("Content-Type", "text/html; charset=utf-8")
                self.send_header("Content-Length", str(len(body)))
                self.end_headers()
                self.wfile.write(body)
            elif self.path == "/api/state":
                self._json(200, bridge.get_state())
            else:
                self.send_error(404)

        def do_POST(self):
            length = int(self.headers.get("Content-Length", "0"))
            raw = self.rfile.read(length) if length > 0 else b"{}"
            if self.path == "/api/cmd":
                try:
                    data = json.loads(raw.decode("utf-8"))
                    bridge.set_cmd(data.get("v", 0.0), data.get("w", 0.0))
                    self._json(200, {"ok": True})
                except Exception as exc:
                    self._json(400, {"ok": False, "error": str(exc)})
            elif self.path == "/api/save_map":
                self._json(200, bridge.save_map())
            else:
                self.send_error(404)

    server = ThreadingHTTPServer(("0.0.0.0", bridge.http_port), Handler)
    rospy.loginfo("SLAM Web Dashboard running at http://0.0.0.0:%d", bridge.http_port)
    th = threading.Thread(target=server.serve_forever, daemon=True)
    th.start()
    rospy.spin()
    server.shutdown()


if __name__ == "__main__":
    bridge = SlamWebBridge()
    run_server(bridge)
